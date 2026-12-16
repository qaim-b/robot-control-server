// Forward kinematics against MuJoCo 4.1.0's mj_kinematics on the same model
// (tests/bridge/data/fk_mujoco.csv, written by tests/bridge/make_fk_fixture.py).
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "rcs/bridge/kinematics.hpp"

namespace {

using rcs::bridge::Ur5eKinematics;

std::vector<std::vector<double>> load_fixture() {
  std::ifstream f(std::string(RCS_BRIDGE_TEST_DATA_DIR) + "/data/fk_mujoco.csv");
  std::vector<std::vector<double>> rows;
  std::string line;
  bool header = true;
  while (std::getline(f, line)) {
    if (line.empty() || line[0] == '#') continue;
    if (header) {
      header = false;
      continue;
    }
    std::vector<double> row;
    std::stringstream ss(line);
    std::string cell;
    while (std::getline(ss, cell, ',')) row.push_back(std::stod(cell));
    rows.push_back(std::move(row));
  }
  return rows;
}

TEST(Kinematics, MatchesMujocoOnEveryFixtureConfiguration) {
  const auto rows = load_fixture();
  ASSERT_EQ(rows.size(), 64U);
  constexpr std::size_t kCols = 6 + 7 * Ur5eKinematics::kNumBodies + 3;
  double max_p = 0.0;
  double max_angle = 0.0;
  for (const auto& row : rows) {
    ASSERT_EQ(row.size(), kCols);
    std::array<double, 6> q{};
    for (std::size_t j = 0; j < 6; ++j) q[j] = row[j];
    Ur5eKinematics::Result r;
    Ur5eKinematics::compute(q, r);
    for (std::size_t b = 0; b < Ur5eKinematics::kNumBodies; ++b) {
      const double* m = &row[6 + 7 * b];
      const Eigen::Vector3d p(m[0], m[1], m[2]);
      const Eigen::Quaterniond o(m[3], m[4], m[5], m[6]);
      max_p = std::max(max_p, (r.bodies[b].position - p).cwiseAbs().maxCoeff());
      // q and -q are the same rotation.
      max_angle = std::max(max_angle, r.bodies[b].orientation.angularDistance(o));
      EXPECT_NEAR(r.bodies[b].orientation.norm(), 1.0, 1e-12);
    }
    const double* t = &row[6 + 7 * Ur5eKinematics::kNumBodies];
    max_p = std::max(max_p, (r.tcp - Eigen::Vector3d(t[0], t[1], t[2])).cwiseAbs().maxCoeff());
  }
  // Double precision on both sides: agreement to round-off.
  EXPECT_LT(max_p, 1e-12) << "max position difference " << max_p << " m";
  EXPECT_LT(max_angle, 1e-12) << "max rotation difference " << max_angle << " rad";
  char buf[96];
  std::snprintf(buf, sizeof buf, "max position difference %.3e m, max rotation difference %.3e rad",
                max_p, max_angle);
  RecordProperty("fk_vs_mujoco", buf);
  std::printf("FK vs MuJoCo, 64 configurations x 7 bodies + tcp: %s\n", buf);
}

TEST(Kinematics, BodyNamesMatchTheModel) {
  const auto& n = Ur5eKinematics::body_names();
  EXPECT_EQ(n.front(), "shoulder_link");
  EXPECT_EQ(n[5], "wrist_3_link");
  EXPECT_EQ(n.back(), "suction_tool");
}

}  // namespace
