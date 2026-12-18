// JobPlanner: the planner thread of the job pipeline (M5).
//
// It turns a job (put these grocery items away; or move to this joint configuration) into 1 kHz
// samples in the ControlCycle's TrajectoryStream, and follows the job through the RT thread's
// events. Everything here runs on the planner thread, except enqueue(), cancel_all() and the
// const accessors (API thread) and the constructor/start()/stop() (main thread).
//
// One job, step by step:
//   1. kStart goes to the RT thread (Idle -> Planning; the client sees PLANNING).
//   2. The world: which items are on the counter, on the shelves or on the suction cup. With a
//      scene reader (the plant's SceneMsg, --driver shm) it is read from the plant at the start
//      of every job: an item within 1 cm of its initial pose is on the counter, the held one is
//      held, any other is an obstacle where it is. Without one it follows the job's own tool
//      events (assumed success).
//   3. Path planning, with arm-motion-control's sequencer (amc::planning::planPickPlace) for the
//      whole job at once: pick order (tallest first, deferring items it cannot plan yet), the
//      lift height, the shelf spot, RRT-Connect transits with shortcuts, Cartesian descents and
//      lifts. Items already put away are obstacles at their shelf poses. A MoveJ is one
//      RRT-Connect transit (+ shortcuts) in the current world.
//   4. Motions. Each planned segment becomes a C2 spline through its waypoints, re-checked for
//      collisions at 1 mm in the segment's own scene (subdivided, or edge by edge, if it cuts a
//      corner: the same smoothing as amc's apps/pick_place_run), timed by TOPP-RA on
//      SplinePath::knotGrid with the joint speed, acceleration and 90 % of the torque limits of
//      the dynamics model, which carries the held item on lift, transfer and place. Around every
//      grasp and release the arm holds for settle_s, the suction switches, and it holds again.
//      Every motion and hold is sampled at 1 kHz into chunks.
//      Pipelined (default): the next motion is prepared while the current one plays, as far
//      ahead as the chunk pool allows. Not pipelined (--no-pipeline): a motion is prepared only
//      after the RT thread reports the previous one ended, so the arm waits at rest meanwhile.
//   5. An end-of-job marker, then the RT thread's verdict (done, failed, aborted).
//   6. A report: command-to-first-motion time, path-planning time, each motion's preparation
//      time and the idle gap before it (from the RT thread's cycle stamps), where the items came
//      to rest against their planned poses. One JSON line per job to PlannerConfig::report_path.
//
// Stop / EStop: cancel_all() drops the queued jobs and makes the running one stop producing
// samples; the RT thread ends it (its Stop/EStop handling) and drops its queued chunks.
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "rcs/control/control_cycle.hpp"
#include "rcs/fieldbus/process_image.hpp"
#include "rcs/jobs/job_queue.hpp"

namespace amc {
class RobotModel;
}

namespace rcs::jobs {

struct PlannerConfig {
  std::uint64_t seed{0};  ///< kitchen scenario seed: must match the plant's --seed
  int items{8};           ///< grocery items: must match the plant's --boxes
  /// A fixed kitchen file (amc::sim::loadKitchen; "standard" = amc's standard kitchen). When
  /// set, seed and items are ignored, and a PickPlace or RunJob fetches its items from their
  /// shelf spots to the kitchen's handover spots on the counter (amc::planning::planFetch).
  std::string kitchen;
  bool pipelined{true};
  double settle_s{0.2};  ///< hold before and after a grasp or release, s
  int grid{1000};        ///< TOPP-RA stages, SplinePath::knotGrid(grid, knot_stages)
  int knot_stages{16};
  double torque_limit_scale{0.9};
  std::size_t queue_capacity{4};  ///< jobs waiting behind the running one
  std::string report_path;        ///< JSON lines, one per job; empty = none
  /// RT overrun counter, read at the start and end of a job for its report (optional).
  std::function<std::uint64_t()> overruns;
};

/// Reads the plant's scene (ShmDriver::read_scene). Any thread. False if none is available.
using SceneReader = std::function<bool(fieldbus::SceneMsg&)>;

/// The arm's start configuration in the kitchen (rcs_plant starts there): where a FakeDriver
/// must start for the planner's paths to be collision-free.
[[nodiscard]] driver::JointVector kitchen_home();

class JobPlanner final : public JobQueue {
 public:
  /// Builds the kitchen (amc::sim::Simulation for the scenario and the collision model; it is
  /// never stepped). `cycle` must have a stream (ControlConfig::stream_chunks > 0) and outlive
  /// this object. Throws std::invalid_argument / std::runtime_error.
  JobPlanner(PlannerConfig config, control::ControlCycle& cycle, SceneReader scene = {});
  ~JobPlanner() override;  ///< stop()
  JobPlanner(const JobPlanner&) = delete;
  JobPlanner& operator=(const JobPlanner&) = delete;
  JobPlanner(JobPlanner&&) = delete;
  JobPlanner& operator=(JobPlanner&&) = delete;

  void start();
  /// Cancels everything and joins the thread. Idempotent.
  void stop();

  // --- API thread -----------------------------------------------------------------------------
  bool enqueue(JobSpec job) override;
  void cancel_all() override;
  [[nodiscard]] std::size_t queued() const override;
  [[nodiscard]] int num_items() const noexcept override;
  /// The running job's id, 0 = none.
  [[nodiscard]] std::uint64_t running() const noexcept;

  // --- any thread (immutable after construction) ----------------------------------------------
  [[nodiscard]] const amc::RobotModel& robot() const noexcept;
  [[nodiscard]] const std::vector<std::string>& item_names() const noexcept;
  /// amc's preferred pick order for the fresh kitchen (planning may defer items); with a fixed
  /// kitchen, file order (a fetch follows the request's order).
  [[nodiscard]] std::vector<int> pick_order() const;
  /// Compares a scene with this kitchen: "" if it has as many items and at least one stands at
  /// its initial pose, else what differs (a plant started with another --seed or --boxes).
  [[nodiscard]] std::string check_scene(const fieldbus::SceneMsg& scene) const;

  struct Counters {
    std::uint64_t done{0};
    std::uint64_t failed{0};
    std::uint64_t aborted{0};
    std::uint64_t rejected{0};
  };
  [[nodiscard]] Counters counters() const noexcept;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace rcs::jobs
