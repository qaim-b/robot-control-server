#include "rcs/jobs/job_planner.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <amc/collision/path_check.hpp>
#include <amc/dynamics/dynamics_model.hpp>
#include <amc/kinematics/forward_kinematics.hpp>
#include <amc/planning/fetch.hpp>
#include <amc/planning/pick_place.hpp>
#include <amc/planning/random.hpp>
#include <amc/planning/rrt_connect.hpp>
#include <amc/planning/shortcut.hpp>
#include <amc/sim/cell_obstacles.hpp>
#include <amc/sim/kitchen.hpp>
#include <amc/sim/simulation.hpp>
#include <amc/trajectory/spline_path.hpp>
#include <amc/trajectory/toppra.hpp>
#include <amc/trajectory/trajectory.hpp>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <deque>
#include <limits>
#include <mutex>
#include <optional>
#include <span>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <utility>

#include "rcs/common/log.hpp"
#include "rcs/rt/clock.hpp"

namespace rcs::jobs {

namespace planning = amc::planning;
namespace trajectory = amc::trajectory;

using control::JobEvent;
using control::JobEventKind;
using control::JobRequest;
using motion::PayloadSpec;
using motion::StreamSample;
using motion::TrajectoryChunk;

namespace {

constexpr double kDt = 1e-3;  // stream sample period, s (the RT loop's 1 kHz)
constexpr std::array<double, 4> kSubdivide{0.2, 0.1, 0.05, 0.025};  // rad (as pick_place_run)
constexpr double kCheckResolution = 1e-3;                           // m
constexpr double kOnCounterTolerance = 0.01;                        // m, item at its initial pose
constexpr auto kPollPeriod = std::chrono::milliseconds(1);
constexpr auto kVerdictTimeout = std::chrono::seconds(5);  // RT verdict after a cancel

double seconds(std::int64_t ns) {
  return static_cast<double>(ns) * 1e-9;
}

std::string fmt(double v, int digits = 6) {
  if (!std::isfinite(v)) {
    return "null";
  }
  char buf[64];
  std::snprintf(buf, sizeof(buf), "%.*f", digits, v);
  return buf;
}

std::string json_escape(const std::string& s) {
  std::string out;
  for (const char c : s) {
    if (c == '"' || c == '\\') {
      out += '\\';
      out += c;
    } else if (static_cast<unsigned char>(c) < 0x20) {
      out += ' ';
    } else {
      out += c;
    }
  }
  return out;
}

PayloadSpec to_spec(const amc::dynamics::Payload& p) {
  PayloadSpec s;
  s.mass = p.mass;
  s.com = {p.com.x(), p.com.y(), p.com.z()};
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      s.inertia_com[static_cast<std::size_t>(3 * r + c)] = p.inertia_com(r, c);
    }
  }
  return s;
}

amc::JointVector to_amc(const driver::JointVector& v) {
  amc::JointVector out;
  for (std::size_t i = 0; i < driver::kNumJoints; ++i) {
    out[static_cast<Eigen::Index>(i)] = v[i];
  }
  return out;
}

void to_rcs(const amc::JointVector& v, driver::JointVector& out) {
  for (std::size_t i = 0; i < driver::kNumJoints; ++i) {
    out[i] = v[static_cast<Eigen::Index>(i)];
  }
}

amc::Pose pose_of(const std::array<double, 7>& p) {
  amc::Pose pose = amc::Pose::Identity();
  pose.translation() = amc::Vector3(p[0], p[1], p[2]);
  pose.linear() = Eigen::Quaterniond(p[3], p[4], p[5], p[6]).normalized().toRotationMatrix();
  return pose;
}

std::vector<amc::JointVector> subdivide(const std::vector<amc::JointVector>& w, double spacing) {
  std::vector<amc::JointVector> out{w.front()};
  for (std::size_t k = 1; k < w.size(); ++k) {
    const amc::JointVector d = w[k] - w[k - 1];
    const int n = std::max(1, static_cast<int>(std::ceil(d.norm() / spacing)));
    for (int i = 1; i <= n; ++i) {
      out.emplace_back(w[k - 1] + d * (static_cast<double>(i) / static_cast<double>(n)));
    }
  }
  return out;
}

// What the item-moving part of a motion does.
enum class ToolChange : std::uint8_t { kNone, kGrasp, kRelease };

// One motion as planned: for the report and for the world update on tool events.
struct MotionMeta {
  std::string kind;  // segment kind ("approach", ...), "hold" or "movej"
  int item{-1};      // scenario index of the item it concerns, -1 = none
  ToolChange change{ToolChange::kNone};
  double duration_s{0.0};
  double prepare_s{0.0};  // planner time to time and sample it (smoothing share + TOPP-RA)
  std::size_t samples{0};
  std::int64_t start_ns{-1};  // RT cycle stamps from the events
  std::int64_t end_ns{-1};
  std::uint64_t start_cycle{0};
  std::uint64_t end_cycle{0};
};

// kCounter: at its initial pose (on the counter in a seeded kitchen, in its shelf spot in a
// fixed kitchen); kShelf: anywhere else, an obstacle where it is (put away on a shelf, or
// fetched to the counter).
enum class ItemState : std::uint8_t { kCounter, kHeld, kShelf };

amc::sim::Kitchen load_kitchen(const PlannerConfig& cfg) {
  if (cfg.kitchen.empty()) {
    return {};
  }
  return amc::sim::loadKitchen(cfg.kitchen == "standard" ? amc::sim::standardKitchenPath()
                                                         : cfg.kitchen);
}

}  // namespace

// ------------------------------------------------------------------------------------------------

struct JobPlanner::Impl {
  Impl(PlannerConfig cfg, control::ControlCycle& c, SceneReader reader)
      : config(std::move(cfg)),
        cycle(c),
        stream(checked_stream(c)),
        scene_reader(std::move(reader)),
        kitchen(load_kitchen(config)),
        sim(make_sim(config, kitchen)),
        cell(amc::sim::makeCellCollisionModel(sim.model(), sim.scenario())),
        nominal(sim.robot()),
        limits(trajectory::KinematicLimits::ur5e()) {
    const auto& boxes = sim.scenario().boxes;
    for (const auto& b : boxes) {
      names.push_back(b.name);
    }
    item_state.assign(boxes.size(), ItemState::kCounter);
    item_pose.resize(boxes.size());
    for (std::size_t i = 0; i < boxes.size(); ++i) {
      item_pose[i] = boxes[i].pose;
    }
    if (!config.report_path.empty()) {
      report = std::fopen(config.report_path.c_str(), "a");
      if (report == nullptr) {
        throw std::runtime_error("cannot open job report " + config.report_path);
      }
    }
  }

  ~Impl() {
    if (report != nullptr) {
      std::fclose(report);
    }
  }
  Impl(const Impl&) = delete;
  Impl& operator=(const Impl&) = delete;
  Impl(Impl&&) = delete;
  Impl& operator=(Impl&&) = delete;

  static motion::TrajectoryStream& checked_stream(control::ControlCycle& c) {
    if (c.stream() == nullptr) {
      throw std::invalid_argument("JobPlanner: the ControlCycle has no trajectory stream");
    }
    return *c.stream();
  }

  static amc::sim::Simulation make_sim(const PlannerConfig& cfg, const amc::sim::Kitchen& k) {
    if (!k.items.empty()) {
      return amc::sim::Simulation::create(k);  // a fixed kitchen: its own item count
    }
    if (cfg.items < 1 || cfg.items > static_cast<int>(fieldbus::kMaxSceneItems)) {
      throw std::invalid_argument("JobPlanner: items must be 1..16");
    }
    if (!(cfg.settle_s >= 0.0) || cfg.grid < 1 || cfg.knot_stages < 0 ||
        !(cfg.torque_limit_scale > 0.0 && cfg.torque_limit_scale <= 1.0)) {
      throw std::invalid_argument("JobPlanner: bad timing options");
    }
    amc::sim::ScenarioConfig sc;
    sc.seed = cfg.seed;
    sc.n_boxes = cfg.items;
    return amc::sim::Simulation::create(sc);
  }

  // ---- the running job (planner thread) ------------------------------------------------------

  struct Run {
    JobSpec spec;
    std::uint64_t epoch{0};
    std::optional<JobEventKind> verdict;  // terminal event from the RT thread
    std::int64_t verdict_ns{0};
    std::int64_t started_ns{-1};  // Planning -> Moving
    std::int64_t start_sent_ns{0};
    std::vector<MotionMeta> motions;
    std::uint32_t published{0};  // motions published
    double planning_s{0.0};
    std::string failure;
    std::string order;  // item names in the order planned
    std::vector<int> skipped;
    std::vector<std::pair<int, amc::Pose>> planned_places;  // item, planned centre pose
    std::uint64_t overruns_before{0};
    bool canceled{false};
  };

  bool canceled(const Run& run) const {
    return cancel_epoch.load(std::memory_order_acquire) != run.epoch;
  }

  // Drains the RT thread's events into `run` (and the world model).
  void poll_events(Run& run) {
    JobEvent ev;
    while (cycle.poll_event(ev)) {
      if (ev.job_id != run.spec.id) {
        continue;  // a late event of an earlier job
      }
      MotionMeta* m = ev.motion < run.motions.size() ? &run.motions[ev.motion] : nullptr;
      switch (ev.kind) {
        case JobEventKind::kStarted:
          run.started_ns = ev.stamp_ns;
          break;
        case JobEventKind::kMotionStarted:
          if (m != nullptr) {
            m->start_ns = ev.stamp_ns;
            m->start_cycle = ev.cycle;
          }
          break;
        case JobEventKind::kMotionEnded:
          if (m != nullptr) {
            m->end_ns = ev.stamp_ns;
            m->end_cycle = ev.cycle;
          }
          break;
        case JobEventKind::kToolOn:
          if (m != nullptr && m->change == ToolChange::kGrasp && m->item >= 0) {
            item_state[static_cast<std::size_t>(m->item)] = ItemState::kHeld;
          }
          break;
        case JobEventKind::kToolOff:
          if (m != nullptr && m->change == ToolChange::kRelease && m->item >= 0) {
            const auto i = static_cast<std::size_t>(m->item);
            item_state[i] = ItemState::kShelf;
            for (const auto& [item, pose] : run.planned_places) {
              if (item == m->item) {
                item_pose[i] = pose;
              }
            }
          }
          break;
        case JobEventKind::kDone:
        case JobEventKind::kFailed:
        case JobEventKind::kAborted:
        case JobEventKind::kRejected:
          run.verdict = ev.kind;
          run.verdict_ns = ev.stamp_ns;
          break;
      }
    }
  }

  // Waits until the RT thread has taken the job (Idle -> Planning; its snapshot shows the id),
  // so that the start configuration read next is the one the arm holds for this job. False if
  // it refused the job (kRejected) or the job was cancelled meanwhile.
  bool wait_accepted(Run& run) {
    while (alive(run)) {
      if (cycle.snapshot().job_id == run.spec.id) {
        return true;
      }
      std::this_thread::sleep_for(kPollPeriod);
    }
    return false;
  }

  // True while the job should go on producing samples.
  bool alive(Run& run) {
    poll_events(run);
    if (!run.canceled && canceled(run)) {
      run.canceled = true;
      // The RT thread may not have seen the Stop/EStop yet, or the job may still be queued in
      // its ring: cancel it there too (a no-op if it already ended).
      cycle.submit_job(JobRequest{JobRequest::Kind::kDiscardUpTo, run.spec.id});
    }
    return !run.canceled && !run.verdict.has_value();
  }

  // Publishes one motion in chunks, waiting for free chunks. False if the job ended meanwhile.
  bool publish(Run& run, const std::vector<StreamSample>& samples, std::uint8_t tool,
               const PayloadSpec& payload) {
    const auto index = run.published;
    std::size_t k = 0;
    bool first = true;
    while (k < samples.size()) {
      TrajectoryChunk* chunk = nullptr;
      while ((chunk = stream.acquire()) == nullptr) {
        if (!alive(run)) {
          return false;
        }
        std::this_thread::sleep_for(kPollPeriod);
      }
      chunk->job_id = run.spec.id;
      chunk->motion = index;
      chunk->tool = tool;
      chunk->payload = payload;
      while (chunk->count < motion::kChunkSamples && k < samples.size()) {
        chunk->samples[chunk->count++] = samples[k++];
      }
      chunk->flags = (first ? motion::kChunkMotionStart : 0U) |
                     (k == samples.size() ? motion::kChunkMotionEnd : 0U);
      first = false;
      stream.publish(chunk);
    }
    ++run.published;
    return true;
  }

  bool publish_end(Run& run, bool job_failed) {
    TrajectoryChunk* chunk = nullptr;
    while ((chunk = stream.acquire()) == nullptr) {
      if (!alive(run)) {
        return false;
      }
      std::this_thread::sleep_for(kPollPeriod);
    }
    chunk->job_id = run.spec.id;
    chunk->motion = run.published;
    chunk->flags = motion::kChunkJobEnd | (job_failed ? motion::kChunkJobFailed : 0U);
    stream.publish(chunk);
    return true;
  }

  // Without pipelining: wait until the RT thread reports the last published motion ended.
  bool wait_previous_motion(Run& run) {
    if (config.pipelined || run.published == 0) {
      return alive(run);
    }
    const MotionMeta& last = run.motions[run.published - 1];
    while (alive(run)) {
      if (last.end_ns >= 0) {
        return true;
      }
      std::this_thread::sleep_for(kPollPeriod);
    }
    return false;
  }

  // ---- world ----------------------------------------------------------------------------------

  // Reads the world from the plant's scene (if there is one).
  void sync_world() {
    fieldbus::SceneMsg scene{};
    if (!scene_reader || !scene_reader(scene)) {
      return;
    }
    const auto& boxes = sim.scenario().boxes;
    const std::size_t n = std::min<std::size_t>(scene.num_items, boxes.size());
    for (std::size_t i = 0; i < n; ++i) {
      const amc::Pose pose = pose_of(scene.poses[i]);
      item_pose[i] = pose;
      if (scene.held_item == static_cast<std::int32_t>(i)) {
        item_state[i] = ItemState::kHeld;
      } else if ((pose.translation() - boxes[i].pose.translation()).norm() < kOnCounterTolerance) {
        item_state[i] = ItemState::kCounter;
        item_pose[i] = boxes[i].pose;
      } else {
        item_state[i] = ItemState::kShelf;
      }
    }
  }

  int held_item() const {
    for (std::size_t i = 0; i < item_state.size(); ++i) {
      if (item_state[i] == ItemState::kHeld) {
        return static_cast<int>(i);
      }
    }
    return -1;
  }

  // The world as an amc scene: items off the counter removed from their initial poses, the ones
  // on the shelves (or anywhere else) placed where they are.
  planning::SceneState world_scene() const {
    planning::SceneState s;
    for (std::size_t i = 0; i < item_state.size(); ++i) {
      if (item_state[i] == ItemState::kCounter) {
        continue;
      }
      s.removed_boxes.push_back(static_cast<int>(i));
      if (item_state[i] == ItemState::kShelf) {
        s.placed.push_back(planning::PlacedBox{static_cast<int>(i), item_pose[i]});
      }
    }
    return s;
  }

  // ---- motions ---------------------------------------------------------------------------------

  // The paths TOPP-RA times for one segment (pick_place_run's smoothSegment): one spline through
  // the waypoints if it stays as clear as the plan, else subdivided edges, else edge by edge.
  std::vector<std::unique_ptr<trajectory::SplinePath>> smooth(
      const std::vector<amc::JointVector>& waypoints,
      const amc::collision::CollisionChecker& checker, double margin) const {
    std::vector<amc::JointVector> w;
    for (const amc::JointVector& q : waypoints) {
      if (w.empty() || (q - w.back()).norm() > 1e-9) {
        w.push_back(q);
      }
    }
    std::vector<std::unique_ptr<trajectory::SplinePath>> out;
    if (w.size() < 2) {
      return out;
    }
    amc::collision::PathCheckOptions o;
    o.resolution = kCheckResolution;
    o.compute_clearance = true;
    const amc::collision::PathCheckResult poly = amc::collision::checkPath(checker, w, o);
    const double required = std::min(margin, poly.min_clearance);
    for (std::size_t attempt = 0; attempt <= kSubdivide.size(); ++attempt) {
      auto path = std::make_unique<trajectory::SplinePath>(
          attempt == 0 ? w : subdivide(w, kSubdivide[attempt - 1]));
      const amc::collision::PathCheckResult r = amc::collision::checkPath(
          checker, [&path](double s) { return path->q(s); }, 0.0, path->sEnd(), o);
      if (r.min_clearance >= required) {
        out.push_back(std::move(path));
        return out;
      }
    }
    for (std::size_t k = 1; k < w.size(); ++k) {
      const std::array<amc::JointVector, 2> edge{w[k - 1], w[k]};
      out.push_back(std::make_unique<trajectory::SplinePath>(edge));
    }
    return out;
  }

  // TOPP-RA on one path, sampled at 1 kHz from t = dt to the end (at rest). Throws on failure.
  std::vector<StreamSample> time_path(const trajectory::SplinePath& path,
                                      const amc::dynamics::DynamicsModel& model,
                                      const trajectory::KinematicLimits& lim) const {
    trajectory::ToppraOptions options;
    options.torque_limit_scale = config.torque_limit_scale;
    options.grid_intervals = config.grid;
    const trajectory::Toppra toppra(lim, model, options);
    trajectory::PathParameterization p =
        config.knot_stages == 0
            ? toppra.solve(path)
            : toppra.solve(path, path.knotGrid(config.grid, config.knot_stages));
    if (!p.ok()) {
      throw std::runtime_error(std::string("TOPP-RA failed: ") + trajectory::toString(p.status));
    }
    const trajectory::TimedPath timed(path, std::move(p));
    const double duration = timed.duration();
    const auto count = static_cast<std::size_t>(std::max(1.0, std::ceil(duration / kDt - 1e-9)));
    std::vector<StreamSample> samples(count);
    trajectory::TrajectoryPoint point;
    for (std::size_t k = 0; k < count; ++k) {
      const double t = std::min(static_cast<double>(k + 1) * kDt, duration);
      timed.evaluate(t, point);
      to_rcs(point.q, samples[k].q);
      to_rcs(point.qd, samples[k].qd);
      to_rcs(point.qdd, samples[k].qdd);
    }
    // The end of the path, exactly at rest.
    to_rcs(path.q(path.sEnd()), samples.back().q);
    samples.back().qd = {};
    return samples;
  }

  static std::vector<StreamSample> hold(const amc::JointVector& q, double duration_s) {
    const auto count = static_cast<std::size_t>(std::max(1.0, std::round(duration_s / kDt)));
    StreamSample s;
    to_rcs(q, s.q);
    return std::vector<StreamSample>(count, s);
  }

  // Prepares and publishes the motions of one planned segment: its timed path(s), then the holds
  // and the tool switch of its end action. False if the job ended or failed meanwhile.
  bool run_segment(Run& run, const std::vector<amc::JointVector>& waypoints,
                   const amc::collision::CollisionChecker& checker, double margin,
                   const amc::dynamics::DynamicsModel& model,
                   const trajectory::KinematicLimits& lim, const std::string& kind, int item,
                   std::uint8_t tool, const PayloadSpec& payload) {
    if (!wait_previous_motion(run)) {
      return false;
    }
    auto t0 = std::chrono::steady_clock::now();
    const auto paths = smooth(waypoints, checker, margin);
    double smoothing_s =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    for (std::size_t p = 0; p < paths.size(); ++p) {
      if (p > 0 && !wait_previous_motion(run)) {
        return false;
      }
      t0 = std::chrono::steady_clock::now();
      std::vector<StreamSample> samples;
      try {
        samples = time_path(*paths[p], model, lim);
      } catch (const std::exception& e) {
        run.failure = kind + " segment: " + e.what();
        return false;
      }
      MotionMeta meta;
      meta.kind = kind;
      meta.item = item;
      meta.samples = samples.size();
      meta.duration_s = static_cast<double>(samples.size()) * kDt;
      meta.prepare_s = smoothing_s +
                       std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
      smoothing_s = 0.0;
      run.motions.push_back(meta);
      if (!publish(run, samples, tool, payload)) {
        return false;
      }
    }
    return true;
  }

  // A hold of settle_s at q with the given tool and payload, as one motion.
  bool run_hold(Run& run, const amc::JointVector& q, int item, ToolChange change, std::uint8_t tool,
                const PayloadSpec& payload) {
    if (!wait_previous_motion(run)) {
      return false;
    }
    const std::vector<StreamSample> samples = hold(q, config.settle_s);
    MotionMeta meta;
    meta.kind = change == ToolChange::kGrasp     ? "grasp"
                : change == ToolChange::kRelease ? "release"
                                                 : "hold";
    meta.item = item;
    meta.change = change;
    meta.samples = samples.size();
    meta.duration_s = static_cast<double>(samples.size()) * kDt;
    run.motions.push_back(meta);
    return publish(run, samples, tool, payload);
  }

  // ---- jobs -------------------------------------------------------------------------------------

  amc::JointVector start_configuration() const {
    const control::ControlSnapshot snap = cycle.snapshot();
    // In Idle the controller holds q_ref (its hold position); the planner starts from there.
    return to_amc(snap.q_ref);
  }

  void plan_pick_place(Run& run) {
    const amc::sim::Scenario& scenario = sim.scenario();
    // The items of this job still on the counter; the rest of the request is skipped.
    std::vector<int> todo;
    for (const int i : run.spec.items) {
      if (item_state[static_cast<std::size_t>(i)] == ItemState::kCounter) {
        todo.push_back(i);
      } else {
        run.skipped.push_back(i);
      }
    }
    std::sort(todo.begin(), todo.end());
    if (held_item() >= 0) {
      run.failure = "item " + names[static_cast<std::size_t>(held_item())] +
                    " is on the suction cup (left there by an aborted job)";
      return;
    }
    if (todo.empty()) {
      return;  // nothing left to do: an empty, successful job
    }

    // The job's own scenario: its items, in scenario order; every other item stays in the base
    // checker where the world has it (counter, shelf).
    const planning::SceneState world = world_scene();
    const amc::collision::CollisionChecker base =
        planning::sceneChecker(cell.checker, cell.box_ids, scenario, world);
    amc::sim::Scenario sub = scenario;
    sub.boxes.clear();
    std::vector<int> sub_ids;
    for (const int i : todo) {
      sub.boxes.push_back(scenario.boxes[static_cast<std::size_t>(i)]);
      sub_ids.push_back(cell.box_ids[static_cast<std::size_t>(i)]);
    }

    planning::PickPlaceOptions options;
    options.seed = config.seed;
    options.start = start_configuration();
    options.return_home = true;  // back to the start configuration
    const auto t0 = std::chrono::steady_clock::now();
    const planning::PickPlacePlan plan = planning::planPickPlace(base, sub_ids, sub, options);
    run.planning_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    if (!plan.success) {
      run.failure = "planning failed: " + plan.failure;
      return;
    }
    for (const planning::BoxPlan& b : plan.boxes) {
      const int item = todo[static_cast<std::size_t>(b.box)];
      run.order += (run.order.empty() ? "" : ",") + names[static_cast<std::size_t>(item)];
      run.planned_places.emplace_back(item, b.place_pose);
    }
    rcs::log::info("job %llu: planned %zu items in %.3f s: %zu segments, %d deferrals",
                   static_cast<unsigned long long>(run.spec.id), plan.boxes.size(), run.planning_s,
                   plan.segments.size(), plan.deferrals);
    execute(run, plan, base, sub_ids, sub, todo, options);
  }

  // Fixed kitchen (PlannerConfig::kitchen): every requested item still in its shelf spot is
  // fetched to a handover spot on the counter (amc::planning::planFetch), one after the other in
  // the request's order, each planned in the world the previous ones leave.
  void plan_fetch(Run& run) {
    const amc::sim::Scenario& scenario = sim.scenario();
    std::vector<int> todo;
    for (const int i : run.spec.items) {
      if (item_state[static_cast<std::size_t>(i)] == ItemState::kCounter &&
          std::find(todo.begin(), todo.end(), i) == todo.end()) {
        todo.push_back(i);
      } else {
        run.skipped.push_back(i);
      }
    }
    if (held_item() >= 0) {
      run.failure = "item " + names[static_cast<std::size_t>(held_item())] +
                    " is on the suction cup (left there by an aborted job)";
      return;
    }
    if (todo.empty()) {
      return;
    }
    planning::PickPlaceOptions options;
    options.seed = config.seed;
    options.start = start_configuration();
    options.return_home = true;
    planning::PickPlacePlan plan;
    planning::SceneState world = world_scene();
    const auto t0 = std::chrono::steady_clock::now();
    for (const int item : todo) {
      const amc::collision::CollisionChecker base =
          planning::sceneChecker(cell.checker, cell.box_ids, scenario, world);
      planning::PickPlacePlan one =
          planning::planFetch(base, cell.box_ids, scenario, item, kitchen.handover, options);
      if (!one.success) {
        run.planning_s =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        run.failure = "planning failed: " + one.failure;
        return;
      }
      // The fetch's scenes are relative to `world`; merge it in so that every segment's scene
      // is relative to the cell (sceneChecker applies removals, then placements).
      for (planning::PathSegment& seg : one.segments) {
        seg.scene.removed_boxes.insert(seg.scene.removed_boxes.begin(), world.removed_boxes.begin(),
                                       world.removed_boxes.end());
        seg.scene.placed.insert(seg.scene.placed.begin(), world.placed.begin(), world.placed.end());
        plan.segments.push_back(std::move(seg));
      }
      const amc::Pose placed = one.boxes[0].place_pose;
      world.removed_boxes.push_back(item);
      world.placed.push_back(planning::PlacedBox{item, placed});
      run.order += (run.order.empty() ? "" : ",") + names[static_cast<std::size_t>(item)];
      run.planned_places.emplace_back(item, placed);
      plan.boxes.push_back(std::move(one.boxes[0]));
    }
    run.planning_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    rcs::log::info("job %llu: planned fetching %zu items in %.3f s: %zu segments",
                   static_cast<unsigned long long>(run.spec.id), plan.boxes.size(), run.planning_s,
                   plan.segments.size());
    std::vector<int> identity(scenario.boxes.size());
    for (std::size_t i = 0; i < identity.size(); ++i) {
      identity[i] = static_cast<int>(i);
    }
    execute(run, plan, cell.checker, cell.box_ids, scenario, identity, options);
  }

  // Times and streams a planned job, segment by segment. Segment scenes are relative to `base`
  // with obstacle ids `ids` for the items of `sc`; item_of maps an item of `sc` to the world's.
  void execute(Run& run, const planning::PickPlacePlan& plan,
               const amc::collision::CollisionChecker& base, std::span<const int> ids,
               const amc::sim::Scenario& sc, const std::vector<int>& item_of,
               const planning::PickPlaceOptions& options) {
    for (std::size_t i = 0; i < plan.segments.size(); ++i) {
      const planning::PathSegment& s = plan.segments[i];
      const int item = s.box >= 0 ? item_of[static_cast<std::size_t>(s.box)] : -1;
      const amc::collision::CollisionChecker checker =
          planning::sceneChecker(base, ids, sc, s.scene);
      const double margin = s.cartesian ? options.cartesian.margin : options.rrt.margin;
      amc::dynamics::DynamicsModel model = nominal;
      PayloadSpec payload;
      std::uint8_t tool = 0;
      if (s.scene.held_box >= 0) {
        const amc::sim::BoxSpec& box = sc.boxes[static_cast<std::size_t>(s.scene.held_box)];
        const amc::dynamics::Payload p =
            amc::dynamics::Payload::solidBox(box.mass, box.size, s.scene.tool_T_box);
        model.setPayload(p);
        payload = to_spec(p);
        tool = 1;
      }
      if (!run_segment(run, s.waypoints, checker, margin, model, limits, planning::toString(s.kind),
                       item, tool, payload)) {
        return;
      }
      if (s.action_at_end == planning::SegmentAction::kNone) {
        continue;
      }
      const amc::JointVector& q = s.waypoints.back();
      const amc::sim::BoxSpec& box = sc.boxes[static_cast<std::size_t>(s.box)];
      if (s.action_at_end == planning::SegmentAction::kGrasp) {
        // The tool_T_box of the lift that follows (the grasp as planned).
        const amc::Pose tool_T_box = i + 1 < plan.segments.size()
                                         ? plan.segments[i + 1].scene.tool_T_box
                                         : amc::Pose::Identity();
        const PayloadSpec held =
            to_spec(amc::dynamics::Payload::solidBox(box.mass, box.size, tool_T_box));
        if (!run_hold(run, q, item, ToolChange::kNone, 0, {}) ||
            !run_hold(run, q, item, ToolChange::kGrasp, 1, held)) {
          return;
        }
      } else {
        if (!run_hold(run, q, item, ToolChange::kNone, 1, payload) ||
            !run_hold(run, q, item, ToolChange::kRelease, 0, {})) {
          return;
        }
      }
    }
  }

  void plan_movej(Run& run) {
    const amc::sim::Scenario& scenario = sim.scenario();
    planning::SceneState scene = world_scene();
    const amc::JointVector start = start_configuration();
    const int held = held_item();
    PayloadSpec payload;
    std::uint8_t tool = 0;
    amc::dynamics::DynamicsModel model = nominal;
    if (held >= 0) {
      const amc::sim::BoxSpec& box = scenario.boxes[static_cast<std::size_t>(held)];
      scene.held_box = held;
      scene.tool_T_box =
          amc::toolPose(sim.robot(), start).inverse() * item_pose[static_cast<std::size_t>(held)];
      const amc::dynamics::Payload p =
          amc::dynamics::Payload::solidBox(box.mass, box.size, scene.tool_T_box);
      model.setPayload(p);
      payload = to_spec(p);
      tool = 1;
    }
    const amc::collision::CollisionChecker checker =
        planning::sceneChecker(cell.checker, cell.box_ids, scenario, scene);
    const planning::PickPlaceOptions defaults;
    planning::RrtConnectOptions rrt = defaults.rrt;
    const amc::JointVector target = to_amc(run.spec.target);
    const std::array<amc::JointVector, 1> goals{target};
    const auto t0 = std::chrono::steady_clock::now();
    // Like amc's sequencer: a few attempts, each with its own seed and time limit.
    planning::PlanResult r;
    for (int attempt = 0; attempt < defaults.max_attempts; ++attempt) {
      rrt.seed = planning::mixSeed(planning::mixSeed(config.seed, run.spec.id),
                                   static_cast<std::uint64_t>(attempt));
      r = planning::planRrtConnect(checker, start, goals, rrt);
      if (r.status == planning::PlanStatus::kSuccess ||
          r.status == planning::PlanStatus::kInvalidStart ||
          r.status == planning::PlanStatus::kNoValidGoal) {
        break;  // success, or another seed cannot help
      }
    }
    if (r.status != planning::PlanStatus::kSuccess) {
      run.planning_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
      run.failure = std::string("no collision-free path to the target (RRT-Connect: ") +
                    planning::toString(r.status) + ")";
      return;
    }
    planning::ShortcutOptions shortcut = defaults.shortcut;
    shortcut.margin = rrt.margin;
    shortcut.seed = rrt.seed;
    const std::vector<amc::JointVector> path = planning::shortcutPath(checker, r.path, shortcut);
    run.planning_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    trajectory::KinematicLimits lim = limits;
    lim.velocity *= run.spec.speed_scale;
    lim.acceleration *= run.spec.speed_scale * run.spec.speed_scale;
    run_segment(run, path, checker, rrt.margin, model, lim, "movej", held, tool, payload);
  }

  // Where the job's items came to rest, against their planned poses (from the scene).
  std::string rest_report(const Run& run) const {
    fieldbus::SceneMsg scene{};
    if (!scene_reader || !scene_reader(scene)) {
      return "null";
    }
    std::string out = "[";
    bool first = true;
    for (const auto& [item, planned] : run.planned_places) {
      const auto i = static_cast<std::size_t>(item);
      if (i >= scene.num_items) {
        continue;
      }
      const amc::Pose actual = pose_of(scene.poses[i]);
      const Eigen::Vector3d d = actual.translation() - planned.translation();
      out += first ? "" : ",";
      first = false;
      // error_m includes the planned drop: items are released place_clearance (2 mm) above the
      // shelf board, so a perfect placement still shows that much in z.
      out += "{\"item\":\"" + names[i] + "\",\"error_m\":" + fmt(d.norm()) +
             ",\"xy_error_m\":" + fmt(d.head<2>().norm()) + ",\"dz_m\":" + fmt(d.z()) +
             ",\"z_m\":" + fmt(actual.translation().z(), 4) + "}";
    }
    return out + "]";
  }

  void finish(Run& run) {
    // The RT thread's verdict: it comes when the last sample has played and the arm is at rest,
    // or at once after a Stop/EStop/fault. After a cancel, wait at most kVerdictTimeout.
    std::optional<std::chrono::steady_clock::time_point> deadline;
    while (!run.verdict.has_value()) {
      alive(run);
      if (run.canceled && !deadline) {
        deadline = std::chrono::steady_clock::now() + kVerdictTimeout;
      }
      if (deadline && std::chrono::steady_clock::now() >= *deadline) {
        break;
      }
      std::this_thread::sleep_for(kPollPeriod);
    }
    const JobEventKind verdict = run.verdict.value_or(JobEventKind::kAborted);
    switch (verdict) {
      case JobEventKind::kDone:
        ++done;
        break;
      case JobEventKind::kFailed:
        ++failed;
        break;
      case JobEventKind::kRejected:
        ++rejected;
        break;
      default:
        ++aborted;
        break;
    }

    // Timing from the RT thread's stamps.
    double first_motion_s = std::numeric_limits<double>::quiet_NaN();
    if (!run.motions.empty() && run.motions[0].start_ns >= 0) {
      first_motion_s = seconds(run.motions[0].start_ns - run.spec.received_ns);
    }
    std::string gaps = "[";
    std::string prepare = "[";
    std::string kinds = "[";
    double gap_total = 0.0;
    double gap_max = 0.0;
    double motion_total = 0.0;
    int gaps_counted = 0;
    for (std::size_t k = 0; k < run.motions.size(); ++k) {
      const MotionMeta& m = run.motions[k];
      motion_total += m.start_ns >= 0 ? m.duration_s : 0.0;
      prepare += (k == 0 ? "" : ",") + fmt(m.prepare_s * 1e3, 3);
      kinds += (k == 0 ? "\"" : ",\"") + m.kind + "\"";
      if (k == 0) {
        continue;
      }
      const MotionMeta& prev = run.motions[k - 1];
      if (m.start_ns < 0 || prev.end_ns < 0) {
        continue;
      }
      // Back to back, a motion's first sample plays the cycle after the previous one's last.
      const double gap = static_cast<double>(m.start_cycle - prev.end_cycle - 1) * kDt;
      gaps += (gaps_counted == 0 ? "" : ",") + fmt(gap * 1e3, 0);
      gap_total += gap;
      gap_max = std::max(gap_max, gap);
      ++gaps_counted;
    }
    gaps += "]";
    prepare += "]";
    kinds += "]";
    const std::uint64_t overruns_after = config.overruns ? config.overruns() : 0;
    const double job_s = run.started_ns >= 0 && run.verdict_ns > 0
                             ? seconds(run.verdict_ns - run.started_ns)
                             : std::numeric_limits<double>::quiet_NaN();

    rcs::log::info(
        "job %llu %s: %zu motions, first motion %.3f s after the command (planning %.3f s), "
        "job %.3f s, idle gaps %.3f s total (max %.0f ms)%s%s",
        static_cast<unsigned long long>(run.spec.id), control::to_string(verdict),
        run.motions.size(), first_motion_s, run.planning_s, job_s, gap_total, gap_max * 1e3,
        run.failure.empty() ? "" : ": ", run.failure.c_str());

    if (report == nullptr) {
      return;
    }
    std::string skipped = "[";
    for (std::size_t k = 0; k < run.skipped.size(); ++k) {
      skipped += (k == 0 ? "\"" : ",\"") + names[static_cast<std::size_t>(run.skipped[k])] + "\"";
    }
    skipped += "]";
    std::ostringstream line;
    line << "{\"job_id\":" << run.spec.id << ",\"kind\":\""
         << (run.spec.kind == JobSpec::Kind::kMoveJ ? "movej"
             : kitchen.items.empty()                ? "pick_place"
                                                    : "fetch")
         << "\",\"seed\":" << config.seed << ",\"items\":" << config.items
         << ",\"pipelined\":" << (config.pipelined ? "true" : "false") << ",\"outcome\":\""
         << control::to_string(verdict) << "\",\"failure\":\"" << json_escape(run.failure)
         << "\",\"order\":\"" << run.order << "\",\"skipped\":" << skipped
         << ",\"command_to_first_motion_s\":" << fmt(first_motion_s)
         << ",\"planning_s\":" << fmt(run.planning_s)
         << ",\"first_prepare_s\":" << fmt(run.motions.empty() ? 0.0 : run.motions[0].prepare_s)
         << ",\"job_s\":" << fmt(job_s, 3) << ",\"motion_s\":" << fmt(motion_total, 3)
         << ",\"motions\":" << run.motions.size() << ",\"gap_total_s\":" << fmt(gap_total, 3)
         << ",\"gap_max_ms\":" << fmt(gap_max * 1e3, 0) << ",\"gaps_ms\":" << gaps
         << ",\"prepare_ms\":" << prepare << ",\"motion_kinds\":" << kinds
         << ",\"overruns\":" << (overruns_after - run.overruns_before)
         << ",\"rest\":" << rest_report(run) << "}\n";
    std::fputs(line.str().c_str(), report);
    std::fflush(report);
  }

  void run_job(JobSpec spec, std::uint64_t epoch) {
    Run run;
    run.spec = std::move(spec);
    run.epoch = epoch;
    run.overruns_before = config.overruns ? config.overruns() : 0;
    running_id.store(run.spec.id, std::memory_order_relaxed);
    if (canceled(run)) {
      ++aborted;
      running_id.store(0, std::memory_order_relaxed);
      return;  // cancelled while queued: the RT thread never heard of it
    }
    while (!cycle.submit_job(JobRequest{JobRequest::Kind::kStart, run.spec.id})) {
      std::this_thread::sleep_for(kPollPeriod);
    }
    run.start_sent_ns = rt::now_ns();
    if (!wait_accepted(run)) {
      finish(run);  // refused (kRejected) or cancelled meanwhile
      running_id.store(0, std::memory_order_relaxed);
      return;
    }
    sync_world();
    try {
      if (run.spec.kind == JobSpec::Kind::kMoveJ) {
        plan_movej(run);
      } else if (!kitchen.items.empty()) {
        plan_fetch(run);
      } else {
        plan_pick_place(run);
      }
    } catch (const std::exception& e) {
      run.failure = std::string("planner error: ") + e.what();
    }
    if (alive(run)) {
      publish_end(run, !run.failure.empty());
    }
    finish(run);
    running_id.store(0, std::memory_order_relaxed);
  }

  void thread_main() {
    while (true) {
      JobSpec job;
      std::uint64_t epoch = 0;
      {
        std::unique_lock lock(mu);
        cv.wait(lock, [this] { return stopping || !queue.empty(); });
        if (stopping) {
          return;
        }
        job = std::move(queue.front());
        queue.pop_front();
        epoch = cancel_epoch.load(std::memory_order_acquire);
      }
      run_job(std::move(job), epoch);
    }
  }

  PlannerConfig config;
  control::ControlCycle& cycle;
  motion::TrajectoryStream& stream;
  SceneReader scene_reader;
  amc::sim::Kitchen kitchen;  // empty: the seeded kitchen of config.seed / config.items
  amc::sim::Simulation sim;
  amc::sim::CellCollisionModel cell;
  amc::dynamics::DynamicsModel nominal;
  trajectory::KinematicLimits limits;
  std::vector<std::string> names;
  std::FILE* report{nullptr};

  // World model (planner thread).
  std::vector<ItemState> item_state;
  std::vector<amc::Pose> item_pose;

  // Queue (API thread -> planner thread).
  mutable std::mutex mu;
  std::condition_variable cv;
  std::deque<JobSpec> queue;
  bool stopping{false};
  std::atomic<std::uint64_t> cancel_epoch{0};
  std::atomic<std::uint64_t> running_id{0};
  std::thread thread;

  std::atomic<std::uint64_t> done{0};
  std::atomic<std::uint64_t> failed{0};
  std::atomic<std::uint64_t> aborted{0};
  std::atomic<std::uint64_t> rejected{0};
};

// ------------------------------------------------------------------------------------------------

JobPlanner::JobPlanner(PlannerConfig config, control::ControlCycle& cycle, SceneReader scene)
    : impl_(std::make_unique<Impl>(std::move(config), cycle, std::move(scene))) {}

JobPlanner::~JobPlanner() {
  stop();
}

void JobPlanner::start() {
  if (impl_->thread.joinable()) {
    return;
  }
  impl_->thread = std::thread([this] { impl_->thread_main(); });
}

void JobPlanner::stop() {
  {
    const std::lock_guard lock(impl_->mu);
    impl_->stopping = true;
    impl_->queue.clear();
  }
  impl_->cancel_epoch.fetch_add(1, std::memory_order_acq_rel);
  impl_->cv.notify_all();
  if (impl_->thread.joinable()) {
    impl_->thread.join();
  }
}

bool JobPlanner::enqueue(JobSpec job) {
  if (job.received_ns == 0) {
    job.received_ns = rt::now_ns();  // command-to-first-motion starts here
  }
  {
    const std::lock_guard lock(impl_->mu);
    if (impl_->stopping || impl_->queue.size() >= impl_->config.queue_capacity) {
      return false;
    }
    impl_->queue.push_back(std::move(job));
  }
  impl_->cv.notify_one();
  return true;
}

void JobPlanner::cancel_all() {
  const std::lock_guard lock(impl_->mu);
  impl_->queue.clear();
  impl_->cancel_epoch.fetch_add(1, std::memory_order_acq_rel);
}

std::size_t JobPlanner::queued() const {
  const std::lock_guard lock(impl_->mu);
  return impl_->queue.size();
}

std::uint64_t JobPlanner::running() const noexcept {
  return impl_->running_id.load(std::memory_order_relaxed);
}

const amc::RobotModel& JobPlanner::robot() const noexcept {
  return impl_->sim.robot();
}

int JobPlanner::num_items() const noexcept {
  return static_cast<int>(impl_->names.size());
}

const std::vector<std::string>& JobPlanner::item_names() const noexcept {
  return impl_->names;
}

std::vector<int> JobPlanner::pick_order() const {
  if (!impl_->kitchen.items.empty()) {
    std::vector<int> order(impl_->kitchen.items.size());  // a fetch goes in request order
    for (std::size_t i = 0; i < order.size(); ++i) {
      order[i] = static_cast<int>(i);
    }
    return order;
  }
  return planning::pickOrder(impl_->sim.scenario());
}

std::string JobPlanner::check_scene(const fieldbus::SceneMsg& scene) const {
  const auto& boxes = impl_->sim.scenario().boxes;
  if (scene.num_items != boxes.size()) {
    return "the plant has " + std::to_string(scene.num_items) + " items, the planner's kitchen " +
           std::to_string(boxes.size()) + " (--items must match the plant's --boxes)";
  }
  std::size_t at_start = 0;
  for (std::size_t i = 0; i < boxes.size(); ++i) {
    const auto& p = scene.poses[i];
    const amc::Vector3 actual(p[0], p[1], p[2]);
    if ((actual - boxes[i].pose.translation()).norm() < kOnCounterTolerance) {
      ++at_start;
    }
  }
  if (at_start == 0) {
    return "no plant item stands at its initial pose (--seed must match the plant's --seed)";
  }
  return {};
}

driver::JointVector kitchen_home() {
  driver::JointVector q{};
  to_rcs(amc::sim::homeConfiguration(), q);
  return q;
}

JobPlanner::Counters JobPlanner::counters() const noexcept {
  return Counters{impl_->done.load(), impl_->failed.load(), impl_->aborted.load(),
                  impl_->rejected.load()};
}

}  // namespace rcs::jobs
