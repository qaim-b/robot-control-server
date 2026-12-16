// Semantic validation: NaN/Inf, joint limits, ranges.
#include <gtest/gtest.h>

#include <limits>

#include "fakes.hpp"
#include "rcs/api/validation.hpp"

namespace rcs::api {
namespace {

constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
constexpr double kInf = std::numeric_limits<double>::infinity();

class Validation : public ::testing::Test {
 protected:
  // Expect `cmd` to be rejected with a message containing `fragment`.
  void rejects(const Command& cmd, const std::string& fragment) {
    const auto err = validate(cmd, lim);
    ASSERT_TRUE(err.has_value()) << "expected rejection mentioning '" << fragment << "'";
    EXPECT_NE(err->find(fragment), std::string::npos) << *err;
  }
  void accepts(const Command& cmd) {
    const auto err = validate(cmd, lim);
    EXPECT_FALSE(err.has_value()) << *err;
  }
  ValidationLimits lim;
};

TEST_F(Validation, MoveJWithinLimitsIsAccepted) {
  accepts(test::valid_movej());
  MoveJ at_limits;
  at_limits.q = lim.q_max;
  accepts(at_limits);
  at_limits.q = lim.q_min;
  accepts(at_limits);
}

TEST_F(Validation, MoveJOutsideJointLimitsIsRejectedPerJoint) {
  for (Eigen::Index j = 0; j < 6; ++j) {
    MoveJ m = test::valid_movej();
    m.q[j] = lim.q_max[j] + 1e-3;
    rejects(m, "args.q[" + std::to_string(j) + "]");
    m.q[j] = lim.q_min[j] - 1e-3;
    rejects(m, "args.q[" + std::to_string(j) + "]");
  }
}

TEST_F(Validation, ElbowHasTheTighterLimit) {
  MoveJ m = test::valid_movej();
  m.q[2] = 3.2;  // fine for every other joint, outside the elbow's +-pi
  rejects(m, "args.q[2] = 3.2 rad is outside");
  m.q[2] = 0.0;
  m.q[0] = 3.2;
  accepts(m);
}

TEST_F(Validation, NonFiniteJointValuesAreRejected) {
  for (double bad : {kNan, kInf, -kInf}) {
    MoveJ m = test::valid_movej();
    m.q[4] = bad;
    rejects(m, "args.q[4]");
    rejects(m, "must be finite");
  }
}

TEST_F(Validation, SpeedScaleMustBeInHalfOpenUnitInterval) {
  for (double bad : {0.0, -0.1, 1.0001, kNan, kInf}) {
    MoveJ m = test::valid_movej();
    m.speed_scale = bad;
    rejects(m, "speed_scale");
  }
  MoveJ m = test::valid_movej();
  m.speed_scale = 1.0;
  accepts(m);
  m.speed_scale = 1e-6;
  accepts(m);
}

TEST_F(Validation, MoveLChecksWorkspaceQuaternionAndFiniteness) {
  MoveL ml;
  ml.pose.position = {0.4, 0.2, 0.3};
  ml.speed_scale = 0.5;
  accepts(ml);

  MoveL far = ml;
  far.pose.position = {1.5, 0.0, 0.0};
  rejects(far, "outside the workspace");

  MoveL unnormalised = ml;
  unnormalised.pose.orientation = Eigen::Quaterniond(2.0, 0.0, 0.0, 0.0);
  rejects(unnormalised, "unit quaternion");

  MoveL nan_pos = ml;
  nan_pos.pose.position.y() = kNan;
  rejects(nan_pos, "args.pose.position[1]");

  MoveL nan_quat = ml;
  nan_quat.pose.orientation.x() = kNan;
  rejects(nan_quat, "args.pose.orientation[1]");
}

TEST_F(Validation, BoxIdsMustExist) {
  accepts(PickPlace{0});
  accepts(PickPlace{11});
  rejects(PickPlace{12}, "not a box of this cell");
}

TEST_F(Validation, RunJobListMustBeNonEmptyUniqueAndBounded) {
  accepts(RunJob{{0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11}});
  rejects(RunJob{{}}, "empty");
  rejects(RunJob{{1, 2, 1}}, "args.box_ids[2] = 1 is listed twice");
  rejects(RunJob{{1, 99}}, "args.box_ids[1]");
  lim.max_job_boxes = 3;
  rejects(RunJob{{0, 1, 2, 3}}, "max 3");
}

TEST_F(Validation, PayloadMassAndCentreOfMass) {
  accepts(SetPayload{0.0, Eigen::Vector3d::Zero()});
  accepts(SetPayload{5.0, Eigen::Vector3d(0, 0, 0.1)});
  rejects(SetPayload{-0.1, Eigen::Vector3d::Zero()}, "args.mass");
  rejects(SetPayload{5.01, Eigen::Vector3d::Zero()}, "args.mass");
  rejects(SetPayload{kNan, Eigen::Vector3d::Zero()}, "args.mass");
  rejects(SetPayload{1.0, Eigen::Vector3d(0, 0, 0.6)}, "args.com");
  rejects(SetPayload{1.0, Eigen::Vector3d(0, kInf, 0)}, "args.com[1]");
}

TEST_F(Validation, CommandsWithoutArgumentsAreAlwaysValid) {
  for (const Command& c : {Command{Stop{}}, Command{EStop{}}, Command{Reset{}}, Command{GetState{}},
                           Command{Ping{}}}) {
    accepts(c);
  }
}

}  // namespace
}  // namespace rcs::api
