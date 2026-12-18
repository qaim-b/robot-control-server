// Plant: the simulated robot on the far side of the fieldbus, run by the rcs_plant process.
//
// It owns arm-motion-control's MuJoCo Simulation (the UR5e cell with seeded boxes), the plant
// end of the shared-memory process image (fieldbus::PlantLink) and the simulated servo drive
// (rcs/plant/drive.hpp). step() is the body of the plant's own 1 kHz RtThread:
//
//   1. read     PlantLink::read_command(): the server's latest command, or "brake" when the
//               server timed out (no fresh command for more than server_stale_tolerance cycles),
//               disabled the drive, or sent an invalid command
//   2. drive    torque from the command (velocity loop + gravity compensation, or torque mode),
//               or the safe brake (zero velocity at brake_tau_limit + gravity compensation)
//   3. physics  Simulation::setJointTorques + step (period / timestep MuJoCo steps)
//   4. publish  FeedbackMsg: heartbeat, q, qd, applied tau, status word, the echo of the command
//               applied, brake bookkeeping and timestamps -> PlantLink::write_feedback(); then
//               the SceneMsg (every item's pose, the held item) -> PlantLink::write_scene()
//
// Suction (M5): the command's tool bit drives a vacuum. Switched on, it welds the item under
// the cup (grasp point within 15 mm of the tool point) to the tool; switched off, it releases it.
// While the plant brakes, the vacuum keeps its state.
//
// step() is noexcept, allocation-free and does no I/O: MuJoCo works in its preallocated mjData
// arena, and MuJoCo's own warning printer is replaced by a counter (it would print from the RT
// thread). Physics runs on the plant's clock: one step per plant cycle, whether or not the
// server is there, as a real arm keeps moving whatever its controller does.
//
// Threads: step() on the plant's RT thread; stats(), last_feedback() from any thread.
// Construction loads and compiles the MuJoCo model (hundreds of ms) and maps the image.
#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>

#include "rcs/fieldbus/plant_link.hpp"
#include "rcs/fieldbus/process_image.hpp"
#include "rcs/plant/drive.hpp"
#include "rcs/rt/rt_thread.hpp"

namespace rcs::plant {

struct PlantOptions {
  /// POSIX shared-memory name of the process image.
  std::string shm_name{"/rcs_fieldbus"};
  /// Scenario seed (amc::sim::ScenarioConfig::seed).
  std::uint64_t seed{0};
  /// Grocery items on the kitchen counter, 1..16; 0 = the kitchen without items (faster, used by
  /// tests).
  int boxes{8};
  /// A fixed kitchen file (amc::sim::loadKitchen; "standard" = amc's standard kitchen): its
  /// items stand in their shelf spots, and seed and boxes are ignored. Empty = seeded kitchen.
  std::string kitchen;
  /// Plant cycle period, ns; a whole multiple of the model's timestep (1 ms in cell.xml).
  std::int64_t period_ns{1'000'000};
  /// Plant cycles without a fresh command that reuse the previous one before the brake.
  std::uint32_t server_stale_tolerance{1};
  /// Velocity-loop bandwidth of the simulated drive, 1/s.
  double velocity_gain{200.0};
  /// Safe-brake torque limit, N·m.
  JointVector brake_tau_limit{75.0, 75.0, 75.0, 14.0, 14.0, 14.0};
  bool gravity_compensation{true};
  /// Remove the shared-memory name on destruction.
  bool unlink_on_exit{false};

  /// Throws std::invalid_argument on a bad value.
  void validate() const;
};

/// Counters since construction, readable from any thread.
struct PlantStats {
  std::uint64_t cycles{0};
  std::uint64_t brake_cycles{0};       ///< cycles that applied the safe brake
  std::uint64_t brake_engagements{0};  ///< transitions into the brake
  std::uint64_t bad_commands{0};
  std::uint64_t saturated_cycles{0};
  std::uint64_t grasps{0};           ///< vacuum switched on with an item under the cup
  std::uint64_t empty_grasps{0};     ///< vacuum switched on with nothing within reach
  std::int32_t held_item{-1};        ///< item on the cup, -1 = none
  std::uint64_t mujoco_warnings{0};  ///< process-wide MuJoCo warning count
  bool braking{false};
  bool sim_fault{false};
  std::uint32_t status{0};                ///< last status word
  std::uint64_t last_brake_heartbeat{0};  ///< cycle in which the latest brake began (0 = never)
  std::int64_t last_brake_ns{0};
  double sim_time_s{0.0};
  fieldbus::PlantLinkStats link{};
};

class Plant {
 public:
  /// Builds the simulation and maps the image. Throws on a bad option, a MuJoCo error, or when
  /// another plant is already writing to the image.
  explicit Plant(PlantOptions options);
  ~Plant();

  Plant(const Plant&) = delete;
  Plant& operator=(const Plant&) = delete;
  Plant(Plant&&) = delete;
  Plant& operator=(Plant&&) = delete;

  /// One plant cycle. RT-safe: noexcept, no allocation, no I/O, bounded time.
  rt::CycleResult step(const rt::CycleInfo& info) noexcept;

  [[nodiscard]] PlantStats stats() const noexcept;
  /// The latest published feedback (seqlock read of the image), any thread.
  [[nodiscard]] fieldbus::FeedbackMsg last_feedback() const noexcept;
  [[nodiscard]] const PlantOptions& options() const noexcept;
  /// The drive parameters in use (nominal inertia measured from the model at the home pose).
  [[nodiscard]] const DriveConfig& drive() const noexcept;
  [[nodiscard]] std::uint64_t session() const noexcept;
  /// The model's physics timestep, s, and the MuJoCo steps per plant cycle.
  [[nodiscard]] double timestep_s() const noexcept;
  [[nodiscard]] int substeps() const noexcept;
  /// Joint positions at the home pose (where the plant starts), rad.
  [[nodiscard]] JointVector home() const noexcept;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace rcs::plant
