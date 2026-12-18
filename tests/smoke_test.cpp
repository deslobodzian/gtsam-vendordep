#include "gtsam_bridge/GtsamPoseGraphBridge.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <utility>
#include <vector>

namespace {

int g_failures = 0;

void Check(bool cond, const char* expr, int line) {
  if (!cond) {
    std::cerr << "FAIL (line " << line << "): " << expr << "\n";
    ++g_failures;
  }
}

#define CHECK(expr) Check(static_cast<bool>(expr), #expr, __LINE__)

bool Near(double a, double b, double tol) {
  return std::isfinite(a) && std::isfinite(b) && std::abs(a - b) <= tol;
}

double WrapToPi(double angle) {
  constexpr double kPi = 3.14159265358979323846;
  constexpr double kTwoPi = 2.0 * kPi;
  double a = std::fmod(angle + kPi, kTwoPi);
  if (a < 0.0) {
    a += kTwoPi;
  }
  return a - kPi;
}

void TestNormalLifecycleAndBoundedLag() {
  using namespace frc5687::detail;

  BridgeConfig cfg{};
  cfg.smootherLagSec = 0.5;
  cfg.relinearizeThreshold = 0.01;
  cfg.relinearizeSkip = 1;
  cfg.initialPriorXYStdDev = 0.1;
  cfg.initialPriorThetaStdDev = 0.05;

  GtsamPoseGraphBridge bridge{cfg};
  CHECK(bridge.ActiveVariableCount() == 0);
  CHECK(!bridge.QueryEstimate(0).valid);
  CHECK(!bridge.QueryPose(0).has_value());
  CHECK(bridge.QueryActivePoses().empty());

  bridge.Reset(0, 1.0, BridgePose2d{1.0, -2.0, 0.25});
  CHECK(bridge.ActiveVariableCount() == 1);

  const auto est0 = bridge.QueryEstimate(0);
  CHECK(est0.valid);
  CHECK(Near(est0.pose.x, 1.0, 1e-6));
  CHECK(Near(est0.pose.y, -2.0, 1e-6));
  CHECK(Near(est0.pose.theta, 0.25, 1e-6));
  CHECK(est0.covariance[0] > 0.0 && est0.covariance[4] > 0.0 &&
        est0.covariance[8] > 0.0);

  const auto pose0 = bridge.QueryPose(0);
  CHECK(pose0.has_value());
  CHECK(Near(pose0->x, 1.0, 1e-6));

  // Duplicate/same-key and negative sigma rejections
  CHECK(!bridge.AddOdometryKeyframe(0, 0, 1.02, BridgePose2d{0.1, 0.0, 0.0},
                                    {0.02, 0.02, 0.01}));
  CHECK(!bridge.AddOdometryKeyframe(0, 1, 1.02, BridgePose2d{0.1, 0.0, 0.0},
                                    {-0.01, 0.02, 0.01}));

  // 0.0 sigmas must clamp safely to kMinPositiveSigma without dropping keyframes
  for (std::uint64_t k = 1; k <= 60; ++k) {
    const double t = 1.0 + 0.02 * static_cast<double>(k);
    const std::array<double, 3> sigmas =
        (k <= 5) ? std::array<double, 3>{0.0, 0.0, 0.0}
                 : std::array<double, 3>{0.02, 0.02, 0.005};
    CHECK(bridge.AddOdometryKeyframe(k - 1, k, t, BridgePose2d{0.05, 0.0, 0.0},
                                     sigmas));
  }

  // Re-inserting an existing active key must fail cleanly without corrupting state
  CHECK(!bridge.AddOdometryKeyframe(60, 59, 2.22, BridgePose2d{0.05, 0.0, 0.0},
                                    {0.02, 0.02, 0.005}));

  const std::size_t activeCount = bridge.ActiveVariableCount();
  CHECK(activeCount >= 15 && activeCount <= 35);

  const auto activePoses = bridge.QueryActivePoses();
  CHECK(activePoses.size() == activeCount);
  for (const auto& kp : activePoses) {
    CHECK(std::isfinite(kp.pose.x) && std::isfinite(kp.pose.y) &&
          std::isfinite(kp.pose.theta));
  }

  // Key 0 should have been marginalized out after 1.2s > 0.5s lag
  CHECK(!bridge.QueryPose(0).has_value());
  CHECK(bridge.AddVisionFactor(0, BridgePose2d{1.0, -2.0, 0.25},
                               {0.05, 0.05, 0.05}, true) ==
        VisionFactorStatus::kInactiveKey);

  const auto estLast = bridge.QueryEstimate(60);
  CHECK(estLast.valid);
  CHECK(Near(estLast.pose.x, 1.0 + 3.0 * std::cos(0.25), 1e-3));
  CHECK(Near(estLast.pose.y, -2.0 + 3.0 * std::sin(0.25), 1e-3));
}

void TestVisionWorldFrameAnisotropicAndIncludeYaw() {
  using namespace frc5687::detail;
  constexpr double kHalfPi = 1.57079632679489661923;
  const double qNaN = std::numeric_limits<double>::quiet_NaN();

  // 1. includeYaw == true with robot rotated +90 deg (facing world +Y) and
  //    anisotropic world-frame sigmas: tight world X (0.02), loose world Y (2.0).
  {
    BridgeConfig cfg{};
    cfg.initialPriorXYStdDev = 0.5;
    cfg.initialPriorThetaStdDev = 0.1;

    GtsamPoseGraphBridge bridge{cfg};
    bridge.Reset(0, 1.0, BridgePose2d{0.0, 0.0, kHalfPi});

    const auto status = bridge.AddVisionFactor(
        0, BridgePose2d{1.0, 1.0, kHalfPi}, {0.02, 2.0, 0.05}, true);
    CHECK(status == VisionFactorStatus::kAdded);

    const auto est = bridge.QueryEstimate(0);
    CHECK(est.valid);
    // Tight world X pulls close to 1.0; loose world Y stays close to 0.0.
    // If world-to-body rotation were omitted or transposed, X and Y would swap!
    CHECK(est.pose.x > 0.90);
    CHECK(est.pose.y < 0.20);
    CHECK(Near(WrapToPi(est.pose.theta - kHalfPi), 0.0, 0.02));
  }

  // 2. includeYaw == true Mahalanobis gate under rotated +90 deg heading
  {
    BridgeConfig cfg{};
    cfg.initialPriorXYStdDev = 0.05;
    cfg.initialPriorThetaStdDev = 0.05;
    cfg.maxMahalanobisDistanceSq = 9.0;  // 3-sigma threshold

    GtsamPoseGraphBridge bridge{cfg};
    bridge.Reset(0, 1.0, BridgePose2d{0.0, 0.0, kHalfPi});

    // World-Y offset of +1.0 m with loose world-Y sigma (1.0 m) -> d2 ~ 1.0^2 / (0.05^2 + 1.0^2) < 1.0 -> ACCEPTED
    CHECK(bridge.AddVisionFactor(0, BridgePose2d{0.0, 1.0, kHalfPi},
                                 {0.02, 1.0, 0.05}, true) ==
          VisionFactorStatus::kAdded);

    // World-X offset of +1.0 m with tight world-X sigma (0.02 m) -> d2 >> 9.0 -> REJECTED
    CHECK(bridge.AddVisionFactor(0, BridgePose2d{1.0, 0.0, kHalfPi},
                                 {0.02, 1.0, 0.05}, true) ==
          VisionFactorStatus::kRejectedOutlier);
  }

  // 3. includeYaw == false must ignore measurement.theta and sigmas[2] (even if NaN)
  {
    BridgeConfig cfg{};
    cfg.initialPriorXYStdDev = 0.5;
    cfg.initialPriorThetaStdDev = 0.1;
    cfg.maxMahalanobisDistanceSq = 100.0;

    GtsamPoseGraphBridge bridge{cfg};
    bridge.Reset(0, 1.0, BridgePose2d{0.0, 0.0, 0.3});

    const auto status = bridge.AddVisionFactor(
        0, BridgePose2d{2.0, -1.0, qNaN}, {0.05, 0.05, qNaN}, false);
    CHECK(status == VisionFactorStatus::kAdded);

    const auto est = bridge.QueryEstimate(0);
    CHECK(est.valid);
    CHECK(est.pose.x > 1.8);
    CHECK(est.pose.y < -0.9);
    CHECK(Near(est.pose.theta, 0.3, 1e-4));

    // Gross outlier in XY rejected when includeYaw == false
    CHECK(bridge.AddVisionFactor(0, BridgePose2d{50.0, 50.0, qNaN},
                                 {0.05, 0.05, qNaN}, false) ==
          VisionFactorStatus::kRejectedOutlier);
  }
}

void TestHuberRobustVision() {
  using namespace frc5687::detail;

  BridgeConfig gaussianCfg{};
  gaussianCfg.initialPriorXYStdDev = 0.1;
  gaussianCfg.initialPriorThetaStdDev = 0.05;
  gaussianCfg.useRobustVision = false;

  BridgeConfig robustCfg = gaussianCfg;
  robustCfg.useRobustVision = true;
  robustCfg.huberK = 1.5;

  GtsamPoseGraphBridge gaussian{gaussianCfg};
  GtsamPoseGraphBridge robust{robustCfg};

  gaussian.Reset(0, 1.0, BridgePose2d{0.0, 0.0, 0.0});
  robust.Reset(0, 1.0, BridgePose2d{0.0, 0.0, 0.0});
  CHECK(gaussian.AddOdometryKeyframe(0, 1, 1.02, BridgePose2d{0.1, 0.0, 0.0},
                                     {0.02, 0.02, 0.01}));
  CHECK(robust.AddOdometryKeyframe(0, 1, 1.02, BridgePose2d{0.1, 0.0, 0.0},
                                   {0.02, 0.02, 0.01}));

  // Inject gross outlier at key 1
  CHECK(gaussian.AddVisionFactor(1, BridgePose2d{10.0, 0.0, 0.0},
                                 {0.05, 0.05, 0.05}, true) ==
        VisionFactorStatus::kAdded);
  CHECK(robust.AddVisionFactor(1, BridgePose2d{10.0, 0.0, 0.0},
                               {0.05, 0.05, 0.05}, true) ==
        VisionFactorStatus::kAdded);

  const auto gEst = gaussian.QueryEstimate(1);
  const auto rEst = robust.QueryEstimate(1);
  CHECK(gEst.valid && rEst.valid);
  CHECK(std::abs(rEst.pose.x - 0.1) < std::abs(gEst.pose.x - 0.1) * 0.5);
}

void TestHostileInputsAndSanitization() {
  using namespace frc5687::detail;
  const double qNaN = std::numeric_limits<double>::quiet_NaN();
  const double pInf = std::numeric_limits<double>::infinity();
  const std::uint64_t kInvalidKeyBoundary = std::uint64_t{1} << 56;
  const std::uint64_t kMaxU64 = std::numeric_limits<std::uint64_t>::max();

  // Hostile configs must sanitize cleanly without throwing or crashing
  for (const double badHuber : {0.0, -1.0, qNaN, pInf}) {
    BridgeConfig hostile{};
    hostile.smootherLagSec = qNaN;
    hostile.relinearizeThreshold = -0.5;
    hostile.relinearizeSkip = 0;
    hostile.initialPriorXYStdDev = qNaN;
    hostile.initialPriorThetaStdDev = -2.0;
    hostile.useRobustVision = true;
    hostile.huberK = badHuber;
    hostile.maxMahalanobisDistanceSq = qNaN;

    GtsamPoseGraphBridge bridge{hostile};
    bridge.Reset(0, 1.0, BridgePose2d{0.0, 0.0, 0.0});
    CHECK(bridge.ActiveVariableCount() == 1);
    CHECK(bridge.AddOdometryKeyframe(0, 1, 1.02, BridgePose2d{0.1, 0.0, 0.0},
                                     {0.02, 0.02, 0.01}));
    CHECK(bridge.AddVisionFactor(1, BridgePose2d{0.12, 0.01, 0.0},
                                 {0.05, 0.05, 0.02}, true) ==
          VisionFactorStatus::kAdded);
    CHECK(bridge.AddVisionFactor(1, BridgePose2d{0.12, 0.01, qNaN},
                                 {0.05, 0.05, qNaN}, false) ==
          VisionFactorStatus::kAdded);
    CHECK(bridge.QueryEstimate(1).valid);
  }

  // Hostile key IDs & non-finite inputs at every entry point must not throw or poison state
  BridgeConfig cfg{};
  cfg.maxMahalanobisDistanceSq = 16.0;
  GtsamPoseGraphBridge bridge{cfg};
  bridge.Reset(10, 1.0, BridgePose2d{1.0, 2.0, 0.5});
  CHECK(bridge.ActiveVariableCount() == 1);

  // Invalid Reset calls must leave existing smoother intact
  bridge.Reset(kMaxU64, 2.0, BridgePose2d{0.0, 0.0, 0.0});
  bridge.Reset(kInvalidKeyBoundary, 2.0, BridgePose2d{0.0, 0.0, 0.0});
  bridge.Reset(11, qNaN, BridgePose2d{0.0, 0.0, 0.0});
  bridge.Reset(11, 2.0, BridgePose2d{qNaN, 0.0, 0.0});
  bridge.Reset(11, 2.0, BridgePose2d{0.0, pInf, 0.0});
  CHECK(bridge.ActiveVariableCount() == 1);
  CHECK(bridge.QueryPose(10).has_value());

  // Invalid Odometry calls
  CHECK(!bridge.AddOdometryKeyframe(10, kMaxU64, 1.02, {0.1, 0.0, 0.0},
                                    {0.02, 0.02, 0.01}));
  CHECK(!bridge.AddOdometryKeyframe(kMaxU64, 11, 1.02, {0.1, 0.0, 0.0},
                                    {0.02, 0.02, 0.01}));
  CHECK(!bridge.AddOdometryKeyframe(10, kInvalidKeyBoundary, 1.02,
                                    {0.1, 0.0, 0.0}, {0.02, 0.02, 0.01}));
  CHECK(!bridge.AddOdometryKeyframe(10, 11, qNaN, {0.1, 0.0, 0.0},
                                    {0.02, 0.02, 0.01}));
  CHECK(!bridge.AddOdometryKeyframe(10, 11, 1.02, {qNaN, 0.0, 0.0},
                                    {0.02, 0.02, 0.01}));
  CHECK(!bridge.AddOdometryKeyframe(10, 11, 1.02, {0.1, 0.0, 0.0},
                                    {qNaN, 0.02, 0.01}));

  // Invalid Vision calls
  CHECK(bridge.AddVisionFactor(kMaxU64, {1.0, 2.0, 0.5}, {0.05, 0.05, 0.05},
                               true) == VisionFactorStatus::kError);
  CHECK(bridge.AddVisionFactor(kInvalidKeyBoundary, {1.0, 2.0, 0.5},
                               {0.05, 0.05, 0.05}, true) ==
        VisionFactorStatus::kError);
  CHECK(bridge.AddVisionFactor(10, {qNaN, 2.0, 0.5}, {0.05, 0.05, 0.05},
                               true) == VisionFactorStatus::kError);
  CHECK(bridge.AddVisionFactor(10, {1.0, 2.0, qNaN}, {0.05, 0.05, 0.05},
                               true) == VisionFactorStatus::kError);
  CHECK(bridge.AddVisionFactor(10, {1.0, 2.0, 0.5}, {-0.05, 0.05, 0.05},
                               true) == VisionFactorStatus::kError);
  CHECK(bridge.AddVisionFactor(10, {1.0, 2.0, 0.5}, {0.05, 0.05, qNaN},
                               true) == VisionFactorStatus::kError);

  // Invalid Query calls
  CHECK(!bridge.QueryEstimate(kMaxU64).valid);
  CHECK(!bridge.QueryEstimate(kInvalidKeyBoundary).valid);
  CHECK(!bridge.QueryPose(kMaxU64).has_value());
  CHECK(!bridge.QueryPose(kInvalidKeyBoundary).has_value());

  // Move semantics & moved-from safety
  GtsamPoseGraphBridge moved{std::move(bridge)};
  CHECK(moved.ActiveVariableCount() == 1);
  CHECK(bridge.ActiveVariableCount() == 0);
  CHECK(!bridge.QueryEstimate(10).valid);
  CHECK(!bridge.QueryPose(10).has_value());
  CHECK(bridge.QueryActivePoses().empty());
  CHECK(!bridge.AddOdometryKeyframe(10, 11, 1.02, {0.1, 0.0, 0.0},
                                    {0.02, 0.02, 0.01}));
  CHECK(bridge.AddVisionFactor(10, {1.0, 2.0, 0.5}, {0.05, 0.05, 0.05}, true) ==
        VisionFactorStatus::kError);
}

}  // namespace

int main() {
  TestNormalLifecycleAndBoundedLag();
  TestVisionWorldFrameAnisotropicAndIncludeYaw();
  TestHuberRobustVision();
  TestHostileInputsAndSanitization();

  if (g_failures != 0) {
    std::cerr << "GtsamBridge smoke test FAILED with " << g_failures
              << " failure(s).\n";
    return 1;
  }
  std::cout << "GtsamBridge smoke test PASSED.\n";
  return 0;
}
