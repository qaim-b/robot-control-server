#include "rcs/plant/plant.hpp"

#include <mujoco/mujoco.h>

#include <Eigen/Geometry>
#include <amc/sim/scenario.hpp>
#include <amc/sim/simulation.hpp>
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "rcs/rt/clock.hpp"

namespace rcs::plant {
namespace {

std::atomic<std::uint64_t> g_mujoco_warnings{0};

// Replaces MuJoCo's default warning handler, which prints (and appends to MUJOCO_LOG.TXT) from
// whichever thread hit the warning: here that would be the RT thread. Count instead; the main
// thread reports the count.
void count_mujoco_warning(const char* /*message*/) {
  g_mujoco_warnings.fetch_add(1, std::memory_order_relaxed);
}

template <typename T>
void add(std::atomic<T>& counter, T delta) noexcept {
  counter.store(counter.load(std::memory_order_relaxed) + delta, std::memory_order_relaxed);
}
void bump(std::atomic<std::uint64_t>& counter) noexcept {
  add(counter, std::uint64_t{1});
}

PlantOptions validated(PlantOptions options) {
  options.validate();
  return options;
}

amc::sim::Simulation make_simulation(const PlantOptions& options) {
  if (!options.kitchen.empty()) {
    return amc::sim::Simulation::create(amc::sim::loadKitchen(
        options.kitchen == "standard" ? amc::sim::standardKitchenPath() : options.kitchen));
  }
  if (options.boxes == 0) {
    return amc::sim::Simulation::fromXmlFile(amc::sim::defaultCellXmlPath());
  }
  amc::sim::ScenarioConfig scenario;
  scenario.seed = options.seed;
  scenario.n_boxes = options.boxes;
  return amc::sim::Simulation::create(scenario);
}

fieldbus::PlantLinkConfig link_config(const PlantOptions& options) {
  fieldbus::PlantLinkConfig config;
  config.shm_name = options.shm_name;
  config.stale_tolerance = options.server_stale_tolerance;
  config.unlink_on_exit = options.unlink_on_exit;
  return config;
}

}  // namespace

void PlantOptions::validate() const {
  fieldbus::validate_shm_name(shm_name);
  if (boxes < 0 || boxes > 16) {
    throw std::invalid_argument("Plant: boxes must be 0..16");
  }
  if (period_ns <= 0) {
    throw std::invalid_argument("Plant: period_ns must be positive");
  }
  if (!(velocity_gain > 0.0) || !std::isfinite(velocity_gain)) {
    throw std::invalid_argument("Plant: velocity_gain must be positive");
  }
  for (const double limit : brake_tau_limit) {
    if (!(limit >= 0.0) || !std::isfinite(limit)) {
      throw std::invalid_argument("Plant: brake_tau_limit must be >= 0");
    }
  }
}

struct Plant::Impl {
  explicit Impl(PlantOptions opts)
      : options(validated(std::move(opts))),
        sim(make_simulation(options)),
        link(link_config(options)) {
    const mjModel& m = sim.model();
    const double dt = sim.timestep();
    const double steps = static_cast<double>(options.period_ns) * 1e-9 / dt;
    substeps = static_cast<int>(std::lround(steps));
    if (substeps < 1 || std::abs(steps - substeps) > 1e-6) {
      throw std::invalid_argument("Plant: period " + std::to_string(options.period_ns) +
                                  " ns is not a whole multiple of the model timestep " +
                                  std::to_string(dt) + " s");
    }
    if (!(options.velocity_gain * dt < 1.0)) {
      throw std::invalid_argument("Plant: velocity_gain * timestep must be < 1");
    }

    // Drive parameters. Torque limits from the motors' ctrlrange (through amc's RobotModel);
    // nominal inertia = diagonal of the joint-space mass matrix at the home pose (armature
    // included), fixed from then on like a drive tuned once at commissioning.
    const amc::JointVector q_home = sim.jointPositions();
    const amc::JointVector limits = sim.robot().torqueLimits();
    const auto nv = static_cast<std::size_t>(m.nv);
    std::vector<mjtNum> dense(nv * nv);
    mj_fullM(&m, &sim.data(), dense.data());
    for (std::size_t i = 0; i < kNumJoints; ++i) {
      const int j = static_cast<int>(i);
      dof[i] = sim.robot().link(j).mj_dof_adr;
      const auto d = static_cast<std::size_t>(dof[i]);
      drive.inertia[i] = dense[d * nv + d];
      drive.tau_max[i] = limits[j];
      home[i] = q_home[j];
    }
    // The suction grasp point of each item: the centre of its top face, half its height above
    // its centre along its own z axis.
    num_items = std::min(sim.numBoxes(), static_cast<int>(fieldbus::kMaxSceneItems));
    for (int i = 0; i < num_items; ++i) {
      half_height[static_cast<std::size_t>(i)] =
          0.5 * sim.scenario().boxes[static_cast<std::size_t>(i)].size.z();
    }
    // Payload for the drive's gravity compensation. A held item hangs on the tool through the
    // weld constraint, so its weight is not in qfrc_bias of the arm dofs. The drive adds it
    // itself, as a real controller does once the payload mass is set.
    tool_body = mj_name2id(&m, mjOBJ_BODY, "suction_tool");
    for (int i = 0; i < num_items; ++i) {
      item_body[static_cast<std::size_t>(i)] = mj_name2id(
          &m, mjOBJ_BODY, sim.scenario().boxes[static_cast<std::size_t>(i)].name.c_str());
    }
    jacp.assign(3 * nv, 0.0);

    drive.brake_tau_limit = options.brake_tau_limit;
    drive.velocity_gain = options.velocity_gain;
    drive.gravity_compensation = options.gravity_compensation;

    // From here on MuJoCo warnings are counted, not printed (the RT thread calls mj_step).
    mju_user_warning = &count_mujoco_warning;
  }

  rt::CycleResult step(const rt::CycleInfo& info) noexcept;
  void apply_tool(bool vacuum) noexcept;
  void publish_scene() noexcept;

  PlantOptions options;
  amc::sim::Simulation sim;
  fieldbus::PlantLink link;
  DriveConfig drive;
  std::array<int, kNumJoints> dof{};
  int substeps{1};
  JointVector home{};
  int num_items{0};
  std::array<double, fieldbus::kMaxSceneItems> half_height{};
  int tool_body{-1};
  std::array<int, fieldbus::kMaxSceneItems> item_body{};
  std::vector<mjtNum> jacp;  // 3 x nv, allocated once for add_payload_bias()

  void add_payload_bias(JointVector& bias) noexcept;

  // RT-thread state.
  std::uint64_t heartbeat{0};
  bool braking{false};
  std::uint64_t brake_heartbeat{0};
  std::int64_t brake_ns{0};
  bool sim_fault{false};
  bool vacuum{false};

  // Published (single writer, relaxed).
  std::atomic<std::uint64_t> cycles{0};
  std::atomic<std::uint64_t> brake_cycles{0};
  std::atomic<std::uint64_t> brake_engagements{0};
  std::atomic<std::uint64_t> bad_commands{0};
  std::atomic<std::uint64_t> saturated_cycles{0};
  std::atomic<std::uint64_t> grasps{0};        // vacuum on with an item under the cup
  std::atomic<std::uint64_t> empty_grasps{0};  // vacuum on with nothing within reach
  std::atomic<std::int32_t> held_item{-1};
  std::atomic<bool> braking_pub{false};
  std::atomic<bool> sim_fault_pub{false};
  std::atomic<std::uint32_t> status_pub{0};
  std::atomic<std::uint64_t> last_brake_heartbeat{0};
  std::atomic<std::int64_t> last_brake_ns{0};
  std::atomic<double> sim_time{0.0};
};

// Suction (M5). Vacuum on: the item whose grasp point (top-face centre) is nearest the tool
// point, if it is within kSuctionReach, is welded to the tool where it is (Simulation::attachBox
// keeps the current relative pose). Vacuum off: released. Nothing under the cup: the vacuum is on
// but holds nothing, as on a real gripper (counted in empty_grasps).
void Plant::Impl::apply_tool(bool on) noexcept {
  constexpr double kSuctionReach = 0.015;  // m
  if (on == vacuum) {
    return;
  }
  vacuum = on;
  if (!on) {
    sim.detachBox();
    held_item.store(-1, std::memory_order_relaxed);
    return;
  }
  const amc::Vector3 tcp = sim.toolPose().translation();
  int best = -1;
  double best_distance = kSuctionReach;
  for (int i = 0; i < num_items; ++i) {
    const amc::Vector3 top =
        sim.boxPose(i) * amc::Vector3(0.0, 0.0, half_height[static_cast<std::size_t>(i)]);
    const double distance = (top - tcp).norm();
    if (distance <= best_distance) {
      best_distance = distance;
      best = i;
    }
  }
  if (best >= 0) {
    sim.attachBox(best);
    bump(grasps);
  } else {
    bump(empty_grasps);
  }
  held_item.store(best, std::memory_order_relaxed);
}

// Torque that holds the held item against gravity: -J^T (m g), with J the translational Jacobian
// of the tool body at the item's centre of mass. Nothing held: no change.
void Plant::Impl::add_payload_bias(JointVector& bias) noexcept {
  const int held = sim.attachedBox();
  if (held < 0 || held >= num_items || tool_body < 0) {
    return;
  }
  const int b = item_body[static_cast<std::size_t>(held)];
  if (b < 0) {
    return;
  }
  const mjModel& m = sim.model();
  const mjData& d = sim.data();
  const double mass = m.body_mass[b];
  mj_jac(&m, &d, jacp.data(), nullptr, d.xipos + 3 * b, tool_body);
  const auto nv = static_cast<std::size_t>(m.nv);
  for (std::size_t i = 0; i < kNumJoints; ++i) {
    const auto c = static_cast<std::size_t>(dof[i]);
    double t = 0.0;
    for (std::size_t k = 0; k < 3; ++k) {
      t -= jacp[k * nv + c] * mass * m.opt.gravity[k];
    }
    bias[i] += t;
  }
}

void Plant::Impl::publish_scene() noexcept {
  fieldbus::SceneMsg scene{};
  scene.heartbeat = heartbeat;
  scene.stamp_ns = rt::now_ns();
  scene.num_items = static_cast<std::uint32_t>(num_items);
  scene.held_item = sim.attachedBox();
  scene.tool = vacuum ? 1U : 0U;
  for (int i = 0; i < num_items; ++i) {
    const amc::Pose pose = sim.boxPose(i);
    const Eigen::Quaterniond q(pose.linear());
    auto& out = scene.poses[static_cast<std::size_t>(i)];
    out = {pose.translation().x(),
           pose.translation().y(),
           pose.translation().z(),
           q.w(),
           q.x(),
           q.y(),
           q.z()};
  }
  link.write_scene(scene);
}

rt::CycleResult Plant::Impl::step(const rt::CycleInfo& info) noexcept {
  ++heartbeat;
  const fieldbus::CommandInput in = link.read_command();

  // State before the step, and the bias (gravity + Coriolis) torque MuJoCo computed for it.
  const mjData& d = sim.data();
  const amc::JointVector qd_now = sim.jointVelocities();
  JointVector qd{};
  JointVector bias{};
  for (std::size_t i = 0; i < kNumJoints; ++i) {
    qd[i] = qd_now[static_cast<int>(i)];
    bias[i] = d.qfrc_bias[dof[i]];
  }
  add_payload_bias(bias);

  std::uint32_t status = 0;
  bool apply = in.apply;
  if (!apply) {
    status |= in.reason;
  } else if (!command_valid(in.cmd)) {
    apply = false;
    status |= fieldbus::kStatusBadCommand;
    bump(bad_commands);
  }
  if (sim_fault) {
    apply = false;
    status |= fieldbus::kStatusSimFault;
  }
  if ((in.reason & fieldbus::kStatusServerTimeout) == 0) {
    status |= fieldbus::kStatusServerLink;
  }

  const DriveOutput out =
      apply ? command_torque(drive, in.cmd, qd, bias) : brake_torque(drive, qd, bias);
  if (out.saturated) {
    status |= fieldbus::kStatusTorqueSaturated;
    bump(saturated_cycles);
  }

  // The vacuum follows the command whenever the command is applied; while braking it stays as
  // it is, so a server crash never drops an item.
  if (apply) {
    apply_tool(in.cmd.tool != 0);
  }

  if (!sim_fault) {
    amc::JointVector tau;
    for (std::size_t i = 0; i < kNumJoints; ++i) {
      tau[static_cast<int>(i)] = out.tau[i];
    }
    sim.setJointTorques(tau);
    sim.step(substeps);
  }

  // Brake bookkeeping: the cycle in which the current brake began.
  if (!apply) {
    status |= fieldbus::kStatusBraking;
    bump(brake_cycles);
    if (!braking) {
      braking = true;
      brake_heartbeat = heartbeat;
      brake_ns = info.wake_ns;
      bump(brake_engagements);
      last_brake_heartbeat.store(brake_heartbeat, std::memory_order_relaxed);
      last_brake_ns.store(brake_ns, std::memory_order_relaxed);
      braking_pub.store(true, std::memory_order_relaxed);
    }
  } else if (braking) {
    braking = false;
    brake_heartbeat = 0;
    brake_ns = 0;
    braking_pub.store(false, std::memory_order_relaxed);
  }

  fieldbus::FeedbackMsg fb{};
  const amc::JointVector q_after = sim.jointPositions();
  const amc::JointVector qd_after = sim.jointVelocities();
  bool finite = true;
  for (std::size_t i = 0; i < kNumJoints; ++i) {
    const int j = static_cast<int>(i);
    fb.q[i] = q_after[j];
    fb.qd[i] = qd_after[j];
    fb.tau[i] = sim_fault ? 0.0 : out.tau[i];
    finite = finite && std::isfinite(fb.q[i]) && std::isfinite(fb.qd[i]);
  }
  if (!finite && !sim_fault) {
    // The physics diverged. Latch: stop stepping and report it; the server treats it as a
    // device fault. The heartbeat keeps running, so this is not mistaken for a dead plant.
    sim_fault = true;
    sim_fault_pub.store(true, std::memory_order_relaxed);
    status |= fieldbus::kStatusSimFault;
  }

  fb.heartbeat = heartbeat;
  fb.cycle_wake_ns = info.wake_ns;
  fb.cmd_read_ns = in.read_ns;
  // Echo the latest command received, also while braking: the server can then tell that the
  // plant is not following *its* commands.
  fb.cmd_heartbeat = in.cmd.heartbeat;
  fb.cmd_session = in.cmd.session;
  fb.cmd_stamp_ns = in.cmd.stamp_ns;
  fb.brake_since_heartbeat = brake_heartbeat;
  fb.brake_since_ns = brake_ns;
  fb.status = status;
  fb.cmd_stale_cycles = in.stale_cycles;
  fb.sim_time_s = sim.time();
  fb.stamp_ns = rt::now_ns();
  link.write_feedback(fb);
  publish_scene();

  status_pub.store(status, std::memory_order_relaxed);
  sim_time.store(fb.sim_time_s, std::memory_order_relaxed);
  bump(cycles);
  return rt::CycleResult::kContinue;
}

Plant::Plant(PlantOptions options) : impl_(std::make_unique<Impl>(std::move(options))) {}

Plant::~Plant() = default;

rt::CycleResult Plant::step(const rt::CycleInfo& info) noexcept {
  return impl_->step(info);
}

PlantStats Plant::stats() const noexcept {
  const Impl& s = *impl_;
  PlantStats out;
  out.cycles = s.cycles.load(std::memory_order_relaxed);
  out.brake_cycles = s.brake_cycles.load(std::memory_order_relaxed);
  out.brake_engagements = s.brake_engagements.load(std::memory_order_relaxed);
  out.bad_commands = s.bad_commands.load(std::memory_order_relaxed);
  out.saturated_cycles = s.saturated_cycles.load(std::memory_order_relaxed);
  out.grasps = s.grasps.load(std::memory_order_relaxed);
  out.empty_grasps = s.empty_grasps.load(std::memory_order_relaxed);
  out.held_item = s.held_item.load(std::memory_order_relaxed);
  out.mujoco_warnings = g_mujoco_warnings.load(std::memory_order_relaxed);
  out.braking = s.braking_pub.load(std::memory_order_relaxed);
  out.sim_fault = s.sim_fault_pub.load(std::memory_order_relaxed);
  out.status = s.status_pub.load(std::memory_order_relaxed);
  out.last_brake_heartbeat = s.last_brake_heartbeat.load(std::memory_order_relaxed);
  out.last_brake_ns = s.last_brake_ns.load(std::memory_order_relaxed);
  out.sim_time_s = s.sim_time.load(std::memory_order_relaxed);
  out.link = s.link.stats();
  return out;
}

fieldbus::FeedbackMsg Plant::last_feedback() const noexcept {
  fieldbus::FeedbackMsg fb{};
  static_cast<void>(impl_->link.image().feedback.load_bounded(fb, 1000));
  return fb;
}

const PlantOptions& Plant::options() const noexcept {
  return impl_->options;
}

const DriveConfig& Plant::drive() const noexcept {
  return impl_->drive;
}

std::uint64_t Plant::session() const noexcept {
  return impl_->link.session();
}

double Plant::timestep_s() const noexcept {
  return impl_->sim.timestep();
}

int Plant::substeps() const noexcept {
  return impl_->substeps;
}

JointVector Plant::home() const noexcept {
  return impl_->home;
}

}  // namespace rcs::plant
