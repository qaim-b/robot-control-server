// The job stream (M5) on simulated time: a test plays the planner thread, filling the
// TrajectoryStream by hand, and checks what the RT side does with it, cycle by cycle.
#include <gtest/gtest.h>

#include <cmath>
#include <set>
#include <string>
#include <vector>

#include "rcs/control/control_cycle.hpp"
#include "rcs/motion/trajectory_stream.hpp"
#include "rcs/rt/alloc_guard.hpp"
#include "sim_harness.hpp"

namespace {

using rcs::control::ControlConfig;
using rcs::control::FaultCode;
using rcs::control::JobEvent;
using rcs::control::JobEventKind;
using rcs::control::JobRequest;
using rcs::control::RequestKind;
using rcs::driver::CommandMode;
using rcs::driver::JointVector;
using rcs::driver::kNumJoints;
using rcs::motion::kChunkJobEnd;
using rcs::motion::kChunkJobFailed;
using rcs::motion::kChunkMotionEnd;
using rcs::motion::kChunkMotionStart;
using rcs::motion::kChunkSamples;
using rcs::motion::PayloadSpec;
using rcs::motion::StreamSample;
using rcs::motion::TrajectoryChunk;
using rcs::motion::TrajectoryStream;
using rcs::safety::State;
using rcs::testing::SimHarness;

bool contains(const std::string& text, const std::string& needle) {
  return text.find(needle) != std::string::npos;
}

// ---- TrajectoryStream alone ----------------------------------------------------------------

TEST(TrajectoryStream, RejectsAPoolThatIsNotAPowerOfTwo) {
  EXPECT_THROW(TrajectoryStream(0), std::invalid_argument);
  EXPECT_THROW(TrajectoryStream(1), std::invalid_argument);
  EXPECT_THROW(TrajectoryStream(12), std::invalid_argument);
  EXPECT_NO_THROW(TrajectoryStream(2));
}

TEST(TrajectoryStream, ChunksCirculateWithoutLossInFifoOrder) {
  TrajectoryStream stream(4);
  EXPECT_EQ(stream.capacity(), 4U);
  EXPECT_EQ(stream.available(), 4U);
  std::vector<TrajectoryChunk*> taken;
  for (int i = 0; i < 4; ++i) {
    TrajectoryChunk* c = stream.acquire();
    ASSERT_NE(c, nullptr);
    c->motion = static_cast<std::uint32_t>(i);
    c->count = 1;
    taken.push_back(c);
  }
  EXPECT_EQ(stream.acquire(), nullptr) << "every chunk is in the planner's hands";
  EXPECT_EQ(stream.front(), nullptr) << "nothing published yet";
  for (TrajectoryChunk* c : taken) {
    stream.publish(c);
  }
  EXPECT_EQ(stream.queued(), 4U);
  for (std::uint32_t i = 0; i < 4; ++i) {
    const TrajectoryChunk* c = stream.front();
    ASSERT_NE(c, nullptr);
    EXPECT_EQ(c->motion, i);
    EXPECT_EQ(stream.front(), c) << "front() does not consume";
    stream.release_front();
  }
  EXPECT_EQ(stream.front(), nullptr);
  EXPECT_EQ(stream.available(), 4U);
  TrajectoryChunk* again = stream.acquire();
  ASSERT_NE(again, nullptr);
  EXPECT_EQ(again->count, 0U) << "acquire() resets the header";
  EXPECT_EQ(again->motion, 0U);
}

// ---- The planner's side, played by the test ----------------------------------------------

// A rest-to-rest quintic from `a` to `b` over `samples` 1 kHz samples (the last one at b).
std::vector<StreamSample> quintic(const JointVector& a, const JointVector& b, int samples) {
  std::vector<StreamSample> out(static_cast<std::size_t>(samples));
  const double T = static_cast<double>(samples) * 1e-3;
  for (int k = 0; k < samples; ++k) {
    const double tau = static_cast<double>(k + 1) / samples;
    const double s = tau * tau * tau * (10 - 15 * tau + 6 * tau * tau);
    const double sd = 30 * tau * tau * (1 - tau) * (1 - tau) / T;
    const double sdd = 60 * tau * (1 - tau) * (1 - 2 * tau) / (T * T);
    for (std::size_t j = 0; j < kNumJoints; ++j) {
      const double d = b[j] - a[j];
      out[static_cast<std::size_t>(k)].q[j] = a[j] + d * s;
      out[static_cast<std::size_t>(k)].qd[j] = d * sd;
      out[static_cast<std::size_t>(k)].qdd[j] = d * sdd;
    }
  }
  return out;
}

struct Planner {
  TrajectoryStream& stream;

  // Publishes one motion; `end` false leaves it open (no kChunkMotionEnd on its last chunk).
  void motion(std::uint64_t job, std::uint32_t index, const std::vector<StreamSample>& samples,
              std::uint8_t tool = 0, PayloadSpec payload = {}, bool end = true) {
    std::size_t k = 0;
    bool first = true;
    while (k < samples.size()) {
      TrajectoryChunk* c = stream.acquire();
      ASSERT_NE(c, nullptr) << "pool too small for the test";
      c->job_id = job;
      c->motion = index;
      c->tool = tool;
      c->payload = payload;
      while (c->count < kChunkSamples && k < samples.size()) {
        c->samples[c->count++] = samples[k++];
      }
      c->flags =
          (first ? kChunkMotionStart : 0U) | (k == samples.size() && end ? kChunkMotionEnd : 0U);
      first = false;
      stream.publish(c);
    }
  }

  void end(std::uint64_t job, bool failed = false) {
    TrajectoryChunk* c = stream.acquire();
    ASSERT_NE(c, nullptr);
    c->job_id = job;
    c->flags = kChunkJobEnd | (failed ? kChunkJobFailed : 0U);
    stream.publish(c);
  }
};

ControlConfig stream_config() {
  ControlConfig c;
  c.stream_chunks = 16;
  return c;
}

std::vector<JobEvent> events(SimHarness& h) {
  std::vector<JobEvent> out;
  JobEvent e;
  while (h.cycle.poll_event(e)) {
    out.push_back(e);
  }
  return out;
}

std::vector<JobEventKind> kinds(const std::vector<JobEvent>& evs) {
  std::vector<JobEventKind> out;
  for (const auto& e : evs) {
    out.push_back(e.kind);
  }
  return out;
}

bool start_job(SimHarness& h, std::uint64_t id) {
  return h.cycle.submit_job(JobRequest{JobRequest::Kind::kStart, id});
}

const JointVector kQ0{};  // FakeDriver starts at zero
const JointVector kQ1{0.3, -0.2, 0.1, 0.2, -0.1, 0.05};
const JointVector kQ2{0.1, 0.1, -0.1, 0.0, 0.2, -0.05};

TEST(JobStream, WithoutAStreamJobsAreRejected) {
  SimHarness h;  // stream_chunks = 0
  EXPECT_EQ(h.cycle.stream(), nullptr);
  ASSERT_TRUE(start_job(h, 1));
  h.step();
  EXPECT_EQ(h.cycle.state(), State::kIdle);
  EXPECT_TRUE(events(h).empty()) << "the job ring is only read when there is a stream";
}

TEST(JobStream, PlaysEverySampleInOrderAndEndsAtRest) {
  SimHarness h(stream_config());
  Planner p{*h.cycle.stream()};
  ASSERT_TRUE(start_job(h, 7));
  h.beat();
  h.step();
  EXPECT_EQ(h.cycle.state(), State::kPlanning) << "waits for the first chunk";
  for (int i = 0; i < 20; ++i) {
    h.beat();
    h.step();
  }
  EXPECT_EQ(h.cycle.state(), State::kPlanning);
  EXPECT_EQ(h.cycle.snapshot().job_id, 7U);

  const auto m0 = quintic(kQ0, kQ1, 300);  // 3 chunks: 128 + 128 + 44
  p.motion(7, 0, m0);
  p.end(7);
  h.beat();
  h.step();  // Planning -> Moving (PlanReady); the first sample plays in the same cycle
  ASSERT_EQ(h.cycle.state(), State::kMoving);
  EXPECT_EQ(h.cycle.snapshot().q_ref, m0[0].q);
  for (std::size_t k = 1; k < m0.size(); ++k) {
    h.beat();
    h.step();
    ASSERT_EQ(h.cycle.snapshot().q_ref, m0[k].q) << "sample " << k;
  }
  ASSERT_TRUE(h.run_until_state(State::kIdle, 500));
  for (std::size_t j = 0; j < kNumJoints; ++j) {
    EXPECT_NEAR(h.cycle.snapshot().q[j], kQ1[j], 2e-3) << j;
  }
  const auto evs = events(h);
  EXPECT_EQ(kinds(evs),
            (std::vector<JobEventKind>{JobEventKind::kStarted, JobEventKind::kMotionStarted,
                                       JobEventKind::kMotionEnded, JobEventKind::kDone}));
  EXPECT_EQ(evs[2].cycle - evs[1].cycle, 299U) << "first to last sample: 300 cycles";
  for (const auto& e : evs) {
    EXPECT_EQ(e.job_id, 7U);
  }
  EXPECT_EQ(evs.back().state, State::kIdle);
  EXPECT_EQ(h.cycle.stream()->available(), 16U) << "every chunk went back to the pool";
  EXPECT_EQ(h.cycle.snapshot().job_id, 0U);
  const std::string text = h.registry.render();
  EXPECT_TRUE(contains(text, "rcs_stream_samples_total 300\n"));
  EXPECT_TRUE(contains(text, "rcs_jobs_total{outcome=\"done\"} 1\n"));
}

TEST(JobStream, AnIdleGapBetweenMotionsHoldsTheArmAndIsCounted) {
  SimHarness h(stream_config());
  Planner p{*h.cycle.stream()};
  ASSERT_TRUE(start_job(h, 1));
  p.motion(1, 0, quintic(kQ0, kQ1, 200));
  ASSERT_TRUE(h.run_until_state(State::kMoving, 5));  // sample 0 plays in this cycle
  // Play motion 0 to its end; then the "planner" is late by 50 cycles.
  for (int i = 0; i < 199; ++i) {
    h.beat();
    h.step();
  }
  for (int i = 0; i < 50; ++i) {
    h.beat();
    h.step();
    ASSERT_EQ(h.cycle.state(), State::kMoving);
    ASSERT_EQ(h.cycle.snapshot().q_ref, kQ1) << "holds the last sample";
  }
  p.motion(1, 1, quintic(kQ1, kQ2, 200));
  p.end(1);
  ASSERT_TRUE(h.run_until_state(State::kIdle, 1000));
  const std::string text = h.registry.render();
  EXPECT_TRUE(contains(text, "rcs_stream_starved_cycles_total 50\n")) << text;
  EXPECT_TRUE(contains(text, "rcs_faults_total{reason=\"trajectory_underrun\"} 0\n"));
}

TEST(JobStream, ARunDryMidMotionIsATrajectoryUnderrunFault) {
  SimHarness h(stream_config());
  Planner p{*h.cycle.stream()};
  ASSERT_TRUE(start_job(h, 3));
  // A motion whose end has not arrived: its last published chunk has no kChunkMotionEnd.
  p.motion(3, 0, quintic(kQ0, kQ1, 256), 0, {}, /*end=*/false);
  ASSERT_TRUE(h.run_until_state(State::kMoving, 5));
  ASSERT_TRUE(h.run_until_state(State::kFault, 300));
  EXPECT_EQ(h.k, 257U) << "256 samples from the first cycle on, the fault in the next one";
  EXPECT_EQ(h.cycle.snapshot().fault, FaultCode::kTrajectoryUnderrun);
  const auto evs = events(h);
  ASSERT_FALSE(evs.empty());
  EXPECT_EQ(evs.back().kind, JobEventKind::kAborted);
  EXPECT_EQ(evs.back().state, State::kFault);
  EXPECT_EQ(h.cycle.snapshot().mode, CommandMode::kVelocity) << "brake";
}

TEST(JobStream, StopAbortsTheJobAndItsQueuedChunksAreDropped) {
  SimHarness h(stream_config());
  Planner p{*h.cycle.stream()};
  ASSERT_TRUE(start_job(h, 4));
  p.motion(4, 0, quintic(kQ0, kQ1, 1500));  // 12 chunks
  p.end(4);
  ASSERT_TRUE(h.run_until_state(State::kMoving, 5));
  for (int i = 0; i < 400; ++i) {
    h.beat();
    h.step();
  }
  ASSERT_TRUE(h.submit(RequestKind::kStop));
  h.beat();
  h.step();
  EXPECT_EQ(h.cycle.state(), State::kStopping);
  ASSERT_TRUE(h.run_until_state(State::kIdle, 2000));
  const auto evs = events(h);
  EXPECT_EQ(evs.back().kind, JobEventKind::kAborted);
  EXPECT_EQ(evs.back().state, State::kStopping);
  for (int i = 0; i < 5; ++i) {
    h.step();
  }
  EXPECT_EQ(h.cycle.stream()->available(), 16U) << "the rest of job 4 was discarded";
  EXPECT_TRUE(contains(h.registry.render(), "rcs_jobs_total{outcome=\"aborted\"} 1\n"));

  // The next job runs normally; job 4's id cannot be reused.
  ASSERT_TRUE(start_job(h, 4));
  h.step();
  EXPECT_EQ(events(h).back().kind, JobEventKind::kRejected);
  ASSERT_TRUE(start_job(h, 5));
  const JointVector here = h.cycle.snapshot().q;
  p.motion(5, 0, quintic(here, kQ2, 300));
  p.end(5);
  ASSERT_TRUE(h.run_until_state(State::kMoving, 5));
  ASSERT_TRUE(h.run_until_state(State::kIdle, 2000));
  EXPECT_EQ(events(h).back().kind, JobEventKind::kDone);
}

TEST(JobStream, RequestEstopBypassesTheQueuesAndAbortsTheJob) {
  SimHarness h(stream_config());
  Planner p{*h.cycle.stream()};
  ASSERT_TRUE(start_job(h, 9));
  p.motion(9, 0, quintic(kQ0, kQ1, 1000));
  ASSERT_TRUE(h.run_until_state(State::kMoving, 5));
  for (int i = 0; i < 300; ++i) {
    h.beat();
    h.step();
  }
  // Fill the request ring: an EStop through request_estop() must still win at once.
  int queued = 0;
  while (h.submit(RequestKind::kReset)) {
    ++queued;
  }
  ASSERT_GT(queued, 0);
  h.cycle.request_estop();
  h.step();
  EXPECT_EQ(h.cycle.state(), State::kEStop);
  const auto evs = events(h);
  EXPECT_EQ(evs.back().kind, JobEventKind::kAborted);
  EXPECT_EQ(evs.back().state, State::kEStop);
  EXPECT_TRUE(contains(h.registry.render(), "rcs_requests_total{kind=\"estop\"} 1\n"));
}

TEST(JobStream, AStartOutsideIdleIsRejectedAndItsChunksDropped) {
  SimHarness h(stream_config());
  Planner p{*h.cycle.stream()};
  h.cycle.request_estop();
  h.step();
  ASSERT_EQ(h.cycle.state(), State::kEStop);
  p.motion(2, 0, quintic(kQ0, kQ1, 300));
  p.end(2);
  ASSERT_TRUE(start_job(h, 2));
  h.step();
  h.step();
  const auto evs = events(h);
  ASSERT_EQ(evs.size(), 1U);
  EXPECT_EQ(evs[0].kind, JobEventKind::kRejected);
  EXPECT_EQ(evs[0].job_id, 2U);
  EXPECT_EQ(h.cycle.stream()->available(), 16U);
  EXPECT_EQ(h.cycle.state(), State::kEStop);
}

TEST(JobStream, DiscardUpToCancelsAJobStillPlanning) {
  SimHarness h(stream_config());
  ASSERT_TRUE(start_job(h, 6));
  ASSERT_TRUE(h.run_until_state(State::kPlanning, 3));
  ASSERT_TRUE(h.cycle.submit_job(JobRequest{JobRequest::Kind::kDiscardUpTo, 6}));
  h.beat();
  h.step();
  EXPECT_EQ(h.cycle.state(), State::kIdle);
  const auto evs = events(h);
  ASSERT_EQ(evs.size(), 1U);
  EXPECT_EQ(evs[0].kind, JobEventKind::kAborted);
  // Chunks the planner still publishes for job 6 are dropped.
  Planner p{*h.cycle.stream()};
  p.motion(6, 0, quintic(kQ0, kQ1, 300));
  h.step();
  EXPECT_EQ(h.cycle.stream()->available(), 16U);
}

TEST(JobStream, AJobThatEndsBeforeItsFirstMotionReportsFailedOrDone) {
  SimHarness h(stream_config());
  Planner p{*h.cycle.stream()};
  ASSERT_TRUE(start_job(h, 1));
  p.end(1, /*failed=*/true);
  h.step();  // Planning, and at once PlanFailed -> Idle
  EXPECT_EQ(h.cycle.state(), State::kIdle);
  auto evs = events(h);
  ASSERT_EQ(evs.size(), 1U);
  EXPECT_EQ(evs[0].kind, JobEventKind::kFailed);
  ASSERT_TRUE(start_job(h, 2));
  p.end(2);
  ASSERT_TRUE(h.run_until([&] { return h.k > 5; }, 10));
  evs = events(h);
  ASSERT_EQ(evs.size(), 1U);
  EXPECT_EQ(evs[0].kind, JobEventKind::kDone);
  EXPECT_EQ(h.cycle.state(), State::kIdle);
}

TEST(JobStream, HeartbeatLossDuringAJobIsAControlledStop) {
  ControlConfig config = stream_config();
  config.heartbeat_timeout_ns = 50'000'000;
  SimHarness h(config);
  Planner p{*h.cycle.stream()};
  ASSERT_TRUE(start_job(h, 1));
  p.motion(1, 0, quintic(kQ0, kQ1, 1500));
  ASSERT_TRUE(h.run_until_state(State::kMoving, 5));
  ASSERT_TRUE(h.run_until_state(State::kStopping, 100, /*beat_each=*/false));
  EXPECT_EQ(events(h).back().kind, JobEventKind::kAborted);
  ASSERT_TRUE(h.run_until_state(State::kIdle, 2000, false));
}

// A stand-in for the computed-torque tracker: computed torque on FakeDriver's double
// integrators (I q'' = tau), and records what the RT thread asks of it.
class FakeTracker final : public rcs::control::TorqueTracker {
 public:
  void compute(const rcs::motion::Setpoint& reference, const rcs::driver::JointState& measured,
               JointVector& tau) noexcept override {
    ++calls;
    if (fixed_output) {
      tau = JointVector{500.0, -1.0, 2.0, -3.0, 4.0, -500.0};
      return;
    }
    constexpr double kWn = 30.0;
    const JointVector inertia = rcs::driver::FakeDriverConfig{}.inertia;
    for (std::size_t j = 0; j < kNumJoints; ++j) {
      const double e = reference.q[j] - measured.q[j];
      const double ed = reference.qd[j] - measured.qd[j];
      tau[j] = inertia[j] * (reference.qdd[j] + kWn * kWn * e + 2.0 * kWn * ed);
    }
  }
  void set_payload(const PayloadSpec& payload) noexcept override {
    payloads[static_cast<std::size_t>(payload_changes) % payloads.size()] = payload;
    ++payload_changes;
  }
  bool fixed_output{false};
  int calls{0};
  int payload_changes{0};
  std::array<PayloadSpec, 4> payloads{};
};

TEST(JobStream, ToolAndPayloadFollowTheChunksAndTheTrackerDrivesMoving) {
  SimHarness h(stream_config());
  FakeTracker tracker;
  tracker.fixed_output = true;
  h.cycle.set_tracker(&tracker);
  Planner p{*h.cycle.stream()};
  PayloadSpec item;
  item.mass = 0.8;
  item.com = {0.0, 0.0, 0.05};
  ASSERT_TRUE(start_job(h, 1));
  const auto m0 = quintic(kQ0, kQ0, 100);
  p.motion(1, 0, m0);           // tool off, no payload
  p.motion(1, 1, m0, 1, item);  // grasp: tool on, payload on
  p.motion(1, 2, m0, 1, item);  // carry
  p.motion(1, 3, m0, 0, {});    // release
  p.end(1);
  ASSERT_TRUE(h.run_until_state(State::kMoving, 5));
  const auto moving = h.cycle.snapshot();
  EXPECT_EQ(moving.mode, CommandMode::kTorque);
  const auto& limit = h.cycle.config().tau_limit;
  EXPECT_EQ(moving.cmd[0], limit[0]) << "clamped to tau_limit";
  EXPECT_EQ(moving.cmd[5], -limit[5]);
  EXPECT_EQ(moving.cmd[1], -1.0);
  tracker.fixed_output = false;
  ASSERT_TRUE(h.run_until([&] { return h.k > 150; }, 200));
  EXPECT_EQ(h.cycle.snapshot().tool, 1U);
  ASSERT_TRUE(h.run_until_state(State::kIdle, 1000));
  EXPECT_EQ(h.cycle.snapshot().tool, 0U);
  EXPECT_EQ(h.cycle.snapshot().mode, CommandMode::kVelocity) << "Idle holds in velocity mode";
  EXPECT_EQ(tracker.payload_changes, 2) << "set at the grasp, cleared at the release";
  EXPECT_EQ(tracker.payloads[0], item);
  EXPECT_EQ(tracker.payloads[1], PayloadSpec{});
  EXPECT_GE(tracker.calls, 400);
  const auto evs = kinds(events(h));
  std::vector<JobEventKind> tools;
  for (const auto k : evs) {
    if (k == JobEventKind::kToolOn || k == JobEventKind::kToolOff) {
      tools.push_back(k);
    }
  }
  EXPECT_EQ(tools, (std::vector<JobEventKind>{JobEventKind::kToolOn, JobEventKind::kToolOff}));
}

TEST(JobStream, TheToolStaysOnThroughAnEStop) {
  SimHarness h(stream_config());
  Planner p{*h.cycle.stream()};
  ASSERT_TRUE(start_job(h, 1));
  p.motion(1, 0, quintic(kQ0, kQ1, 600), 1);
  ASSERT_TRUE(h.run_until([&] { return h.k > 200; }, 300));
  ASSERT_EQ(h.cycle.snapshot().tool, 1U);
  h.cycle.request_estop();
  h.step();
  ASSERT_EQ(h.cycle.state(), State::kEStop);
  for (int i = 0; i < 100; ++i) {
    h.step();
  }
  EXPECT_EQ(h.cycle.snapshot().tool, 1U) << "an item on the cup must not drop";
}

TEST(JobStream, AWholeJobDoesNotAllocateInTheRtThread) {
  ControlConfig config = stream_config();
  SimHarness h(config);
  FakeTracker tracker;
  h.cycle.set_tracker(&tracker);
  Planner p{*h.cycle.stream()};
  PayloadSpec item;
  item.mass = 0.5;
  const auto m0 = quintic(kQ0, kQ1, 300);
  const auto m1 = quintic(kQ1, kQ0, 300);
  auto rt_steps = [&](int n) {
    const rcs::rt::ScopedRtFlag rt;
    for (int i = 0; i < n; ++i) {
      h.beat();
      h.step();
    }
  };
  ASSERT_TRUE(start_job(h, 1));
  rt_steps(10);  // Planning, waiting
  p.motion(1, 0, m0);
  rt_steps(350);  // play + idle gap
  p.motion(1, 1, m1, 1, item);
  p.end(1);
  rt_steps(1500);  // play, settle, Done
  ASSERT_TRUE(start_job(h, 2));
  p.motion(2, 0, m0, 1, item, /*end=*/false);
  rt_steps(400);  // underrun -> Fault
  EXPECT_EQ(h.cycle.state(), State::kFault);
  EXPECT_GE(events(h).size(), 8U);
}

}  // namespace
