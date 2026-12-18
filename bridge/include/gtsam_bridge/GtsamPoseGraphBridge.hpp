#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

#if defined(__GNUC__) || defined(__clang__)
#define FRC5687_BRIDGE_EXPORT __attribute__((visibility("default")))
#else
#define FRC5687_BRIDGE_EXPORT
#endif

namespace frc5687::detail {

struct BridgePose2d {
  double x{0.0};
  double y{0.0};
  double theta{0.0};  // radians
};

struct BridgeKeyPose {
  std::uint64_t keyId{0};
  BridgePose2d pose{};
};

struct BridgeConfig {
  double smootherLagSec{1.5};
  double relinearizeThreshold{0.01};
  int relinearizeSkip{1};
  double initialPriorXYStdDev{0.25};
  double initialPriorThetaStdDev{0.10};
  bool useRobustVision{false};
  double huberK{1.5};
  double maxMahalanobisDistanceSq{0.0};  // <= 0 disables hard chi2 gate
};

struct BridgeEstimate {
  BridgePose2d pose{};
  std::array<double, 9> covariance{};  // row-major world-frame (x, y, theta)
  bool valid{false};
};

enum class VisionFactorStatus {
  kAdded,
  kRejectedOutlier,
  kInactiveKey,
  kError,
};

class FRC5687_BRIDGE_EXPORT GtsamPoseGraphBridge {
 public:
  explicit GtsamPoseGraphBridge(const BridgeConfig& config);
  ~GtsamPoseGraphBridge();

  GtsamPoseGraphBridge(const GtsamPoseGraphBridge&) = delete;
  GtsamPoseGraphBridge& operator=(const GtsamPoseGraphBridge&) = delete;
  GtsamPoseGraphBridge(GtsamPoseGraphBridge&&) noexcept;
  GtsamPoseGraphBridge& operator=(GtsamPoseGraphBridge&&) noexcept;

  /// Clears and re-initializes the fixed-lag smoother with a prior at the passed `keyId`.
  void Reset(std::uint64_t keyId, double timestampSec, const BridgePose2d& pose);

  /// Adds an odometry BetweenFactor from prevKeyId -> newKeyId and runs iSAM2/FLS update.
  /// `delta` is the SE(2) relative motion in prevKeyId's body frame.
  /// `sigmas` are body-frame (x, y, theta) standard deviations (> 0).
  /// Returns false if a transient GTSAM numerical error occurs (leaving state consistent).
  bool AddOdometryKeyframe(std::uint64_t prevKeyId, std::uint64_t newKeyId,
                           double timestampSec, const BridgePose2d& delta,
                           const std::array<double, 3>& sigmas);

  /// Adds a vision PriorFactor on existing `targetKeyId` (already in active smoother).
  /// When `includeYaw == false`, attaches a 2D (x, y) translation-only factor on Pose2
  /// so untrusted/infinite yaw stdDevs never introduce NaN or 1e9 conditioning issues.
  VisionFactorStatus AddVisionFactor(std::uint64_t targetKeyId,
                                     const BridgePose2d& measurement,
                                     const std::array<double, 3>& sigmas,
                                     bool includeYaw);

  /// Queries latest estimate and world-frame 3x3 covariance for `keyId`.
  BridgeEstimate QueryEstimate(std::uint64_t keyId) const;

  /// Queries current smoothed pose for any active key (returns nullopt if marginalized).
  std::optional<BridgePose2d> QueryPose(std::uint64_t keyId) const;

  /// Batch-queries all currently active key poses in a single smoother pass.
  std::vector<BridgeKeyPose> QueryActivePoses() const;

  /// Number of variables currently active in the fixed-lag smoother (for bounded-memory tests).
  std::size_t ActiveVariableCount() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> m_impl;
};

}  // namespace frc5687::detail
