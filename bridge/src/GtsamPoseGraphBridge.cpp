#include "gtsam_bridge/GtsamPoseGraphBridge.hpp"

#include <gtsam/base/Matrix.h>
#include <gtsam/base/Vector.h>
#include <gtsam/geometry/Point2.h>
#include <gtsam/geometry/Pose2.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/ISAM2Params.h>
#include <gtsam/nonlinear/IncrementalFixedLagSmoother.h>
#include <gtsam/nonlinear/NoiseModelFactorN.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>

#include <algorithm>
#include <cmath>
#include <exception>
#include <utility>

namespace frc5687::detail {
namespace {

constexpr double kMinPositiveSigma = 1e-4;

bool IsFinitePose(const BridgePose2d& pose) {
  return std::isfinite(pose.x) && std::isfinite(pose.y) &&
         std::isfinite(pose.theta);
}

bool IsFiniteSigmas(const std::array<double, 3>& sigmas) {
  return std::isfinite(sigmas[0]) && std::isfinite(sigmas[1]) &&
         std::isfinite(sigmas[2]);
}

gtsam::Key KeyFor(std::uint64_t keyId) {
  return gtsam::Symbol('x', keyId);
}

gtsam::Pose2 ToGtsamPose(const BridgePose2d& pose) {
  return gtsam::Pose2(pose.x, pose.y, pose.theta);
}

BridgePose2d FromGtsamPose(const gtsam::Pose2& pose) {
  return BridgePose2d{pose.x(), pose.y(), pose.theta()};
}

gtsam::Matrix3 BodyToWorldCovariance(const gtsam::Matrix3& covBody, double theta) {
  const double c = std::cos(theta);
  const double s = std::sin(theta);
  gtsam::Matrix3 J = gtsam::Matrix3::Identity();
  J(0, 0) = c;
  J(0, 1) = -s;
  J(1, 0) = s;
  J(1, 1) = c;
  return J * covBody * J.transpose();
}

std::unique_ptr<gtsam::IncrementalFixedLagSmoother> MakeSmoother(
    const BridgeConfig& config) {
  gtsam::ISAM2Params params;
  params.findUnusedFactorSlots = true;
  params.relinearizeThreshold = config.relinearizeThreshold;
  params.relinearizeSkip = config.relinearizeSkip;
  params.enablePartialRelinearizationCheck = true;
  return std::make_unique<gtsam::IncrementalFixedLagSmoother>(
      config.smootherLagSec, params);
}

class Pose2XYPriorFactor final : public gtsam::NoiseModelFactorN<gtsam::Pose2> {
 public:
  using Base = gtsam::NoiseModelFactorN<gtsam::Pose2>;
  using Base::evaluateError;

  Pose2XYPriorFactor(gtsam::Key key, const gtsam::Point2& target,
                     const gtsam::SharedNoiseModel& noiseModel)
      : Base(noiseModel, key), target_(target) {}

  gtsam::Vector evaluateError(
      const gtsam::Pose2& p,
      gtsam::OptionalMatrixType H = nullptr) const override {
    gtsam::Matrix23 H_trans;
    const gtsam::Point2 t = p.translation(H ? &H_trans : nullptr);
    if (H) {
      *H = H_trans;
    }
    return t - target_;
  }

  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::make_shared<Pose2XYPriorFactor>(*this);
  }

 private:
  gtsam::Point2 target_;
};

}  // namespace

struct GtsamPoseGraphBridge::Impl {
  explicit Impl(const BridgeConfig& cfg)
      : config(cfg), smoother(MakeSmoother(cfg)) {}

  BridgeConfig config;
  std::unique_ptr<gtsam::IncrementalFixedLagSmoother> smoother;
};

GtsamPoseGraphBridge::GtsamPoseGraphBridge(const BridgeConfig& config)
    : m_impl(std::make_unique<Impl>(config)) {}

GtsamPoseGraphBridge::~GtsamPoseGraphBridge() = default;

GtsamPoseGraphBridge::GtsamPoseGraphBridge(GtsamPoseGraphBridge&&) noexcept =
    default;

GtsamPoseGraphBridge& GtsamPoseGraphBridge::operator=(
    GtsamPoseGraphBridge&&) noexcept = default;

void GtsamPoseGraphBridge::Reset(std::uint64_t keyId, double timestampSec,
                                 const BridgePose2d& pose) {
  if (!m_impl || !std::isfinite(timestampSec) || !IsFinitePose(pose)) {
    return;
  }

  auto freshSmoother = MakeSmoother(m_impl->config);

  const double xyStd =
      std::max(m_impl->config.initialPriorXYStdDev, kMinPositiveSigma);
  const double thetaStd =
      std::max(m_impl->config.initialPriorThetaStdDev, kMinPositiveSigma);

  const gtsam::Key key = KeyFor(keyId);
  const gtsam::Pose2 gtsamPose = ToGtsamPose(pose);
  const auto priorNoise =
      gtsam::noiseModel::Diagonal::Sigmas(gtsam::Vector3(xyStd, xyStd, thetaStd));

  gtsam::NonlinearFactorGraph graph;
  graph.emplace_shared<gtsam::PriorFactor<gtsam::Pose2>>(key, gtsamPose,
                                                         priorNoise);

  gtsam::Values initial;
  initial.insert(key, gtsamPose);

  gtsam::FixedLagSmoother::KeyTimestampMap timestamps;
  timestamps[key] = timestampSec;

  try {
    freshSmoother->update(graph, initial, timestamps);
    m_impl->smoother = std::move(freshSmoother);
  } catch (const std::exception&) {
    if (!m_impl->smoother) {
      m_impl->smoother = MakeSmoother(m_impl->config);
    }
  }
}

bool GtsamPoseGraphBridge::AddOdometryKeyframe(
    std::uint64_t prevKeyId, std::uint64_t newKeyId, double timestampSec,
    const BridgePose2d& delta, const std::array<double, 3>& sigmas) {
  if (!m_impl || !m_impl->smoother || !std::isfinite(timestampSec) ||
      !IsFinitePose(delta) || !IsFiniteSigmas(sigmas)) {
    return false;
  }

  const gtsam::Key prevKey = KeyFor(prevKeyId);
  const gtsam::Key newKey = KeyFor(newKeyId);
  if (!m_impl->smoother->getLinearizationPoint().exists(prevKey)) {
    return false;
  }

  std::unique_ptr<gtsam::IncrementalFixedLagSmoother> snapshot;
  try {
    const gtsam::Pose2 prevPose =
        m_impl->smoother->calculateEstimate<gtsam::Pose2>(prevKey);
    const gtsam::Pose2 deltaPose = ToGtsamPose(delta);
    const gtsam::Pose2 initialNewPose = prevPose * deltaPose;

    const double sx = std::max(sigmas[0], kMinPositiveSigma);
    const double sy = std::max(sigmas[1], kMinPositiveSigma);
    const double sth = std::max(sigmas[2], kMinPositiveSigma);
    const auto odomNoise =
        gtsam::noiseModel::Diagonal::Sigmas(gtsam::Vector3(sx, sy, sth));

    gtsam::NonlinearFactorGraph graph;
    graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose2>>(
        prevKey, newKey, deltaPose, odomNoise);

    gtsam::Values initial;
    initial.insert(newKey, initialNewPose);

    gtsam::FixedLagSmoother::KeyTimestampMap timestamps;
    timestamps[newKey] = timestampSec;

    snapshot = std::make_unique<gtsam::IncrementalFixedLagSmoother>(
        *m_impl->smoother);
    m_impl->smoother->update(graph, initial, timestamps);
    return true;
  } catch (const std::exception&) {
    if (snapshot) {
      m_impl->smoother = std::move(snapshot);
    }
    return false;
  }
}

VisionFactorStatus GtsamPoseGraphBridge::AddVisionFactor(
    std::uint64_t targetKeyId, const BridgePose2d& measurement,
    const std::array<double, 3>& sigmas, bool includeYaw) {
  if (!m_impl || !m_impl->smoother || !std::isfinite(measurement.x) ||
      !std::isfinite(measurement.y) ||
      (includeYaw && !std::isfinite(measurement.theta)) ||
      !std::isfinite(sigmas[0]) || !std::isfinite(sigmas[1]) ||
      (includeYaw && !std::isfinite(sigmas[2]))) {
    return VisionFactorStatus::kError;
  }

  const gtsam::Key targetKey = KeyFor(targetKeyId);
  if (!m_impl->smoother->getLinearizationPoint().exists(targetKey)) {
    return VisionFactorStatus::kInactiveKey;
  }

  const double sx = std::max(sigmas[0], kMinPositiveSigma);
  const double sy = std::max(sigmas[1], kMinPositiveSigma);
  const double sth = std::max(sigmas[2], kMinPositiveSigma);

  if (m_impl->config.maxMahalanobisDistanceSq > 0.0) {
    try {
      const gtsam::Pose2 estPose =
          m_impl->smoother->calculateEstimate<gtsam::Pose2>(targetKey);
      const gtsam::Matrix covMat =
          m_impl->smoother->marginalCovariance(targetKey);
      if (covMat.rows() != 3 || covMat.cols() != 3) {
        return VisionFactorStatus::kError;
      }
      const gtsam::Matrix3 covBody = covMat;

      double d2 = 0.0;
      if (includeYaw) {
        const gtsam::Pose2 measPose = ToGtsamPose(measurement);
        const gtsam::Vector3 residual = estPose.localCoordinates(measPose);
        gtsam::Matrix3 measCov = gtsam::Matrix3::Zero();
        measCov(0, 0) = sx * sx;
        measCov(1, 1) = sy * sy;
        measCov(2, 2) = sth * sth;
        const gtsam::Matrix3 innovation = covBody + measCov;
        const auto ldlt = innovation.ldlt();
        if (ldlt.info() != Eigen::Success) {
          return VisionFactorStatus::kError;
        }
        d2 = residual.transpose() * ldlt.solve(residual);
      } else {
        const gtsam::Matrix3 covWorld =
            BodyToWorldCovariance(covBody, estPose.theta());
        const gtsam::Vector2 residual(measurement.x - estPose.x(),
                                      measurement.y - estPose.y());
        gtsam::Matrix2 measCov = gtsam::Matrix2::Zero();
        measCov(0, 0) = sx * sx;
        measCov(1, 1) = sy * sy;
        const gtsam::Matrix2 innovation = covWorld.topLeftCorner<2, 2>() + measCov;
        const auto ldlt = innovation.ldlt();
        if (ldlt.info() != Eigen::Success) {
          return VisionFactorStatus::kError;
        }
        d2 = residual.transpose() * ldlt.solve(residual);
      }

      if (!std::isfinite(d2)) {
        return VisionFactorStatus::kError;
      }
      if (d2 > m_impl->config.maxMahalanobisDistanceSq) {
        return VisionFactorStatus::kRejectedOutlier;
      }
    } catch (const std::exception&) {
      return VisionFactorStatus::kError;
    }
  }

  gtsam::NonlinearFactorGraph graph;
  if (includeYaw) {
    gtsam::SharedNoiseModel noise =
        gtsam::noiseModel::Diagonal::Sigmas(gtsam::Vector3(sx, sy, sth));
    if (m_impl->config.useRobustVision) {
      noise = gtsam::noiseModel::Robust::Create(
          gtsam::noiseModel::mEstimator::Huber::Create(m_impl->config.huberK),
          noise);
    }
    graph.emplace_shared<gtsam::PriorFactor<gtsam::Pose2>>(
        targetKey, ToGtsamPose(measurement), noise);
  } else {
    gtsam::SharedNoiseModel noise =
        gtsam::noiseModel::Diagonal::Sigmas(gtsam::Vector2(sx, sy));
    if (m_impl->config.useRobustVision) {
      noise = gtsam::noiseModel::Robust::Create(
          gtsam::noiseModel::mEstimator::Huber::Create(m_impl->config.huberK),
          noise);
    }
    graph.emplace_shared<Pose2XYPriorFactor>(
        targetKey, gtsam::Point2(measurement.x, measurement.y), noise);
  }

  std::unique_ptr<gtsam::IncrementalFixedLagSmoother> snapshot;
  try {
    snapshot = std::make_unique<gtsam::IncrementalFixedLagSmoother>(
        *m_impl->smoother);
    m_impl->smoother->update(graph);
    return VisionFactorStatus::kAdded;
  } catch (const std::exception&) {
    if (snapshot) {
      m_impl->smoother = std::move(snapshot);
    }
    return VisionFactorStatus::kError;
  }
}

BridgeEstimate GtsamPoseGraphBridge::QueryEstimate(std::uint64_t keyId) const {
  BridgeEstimate out{};
  if (!m_impl || !m_impl->smoother) {
    return out;
  }

  const gtsam::Key key = KeyFor(keyId);
  if (!m_impl->smoother->getLinearizationPoint().exists(key)) {
    return out;
  }

  try {
    const gtsam::Pose2 pose =
        m_impl->smoother->calculateEstimate<gtsam::Pose2>(key);
    const gtsam::Matrix covMat = m_impl->smoother->marginalCovariance(key);
    if (covMat.rows() != 3 || covMat.cols() != 3) {
      return out;
    }
    const gtsam::Matrix3 covWorld =
        BodyToWorldCovariance(covMat, pose.theta());
    out.pose = FromGtsamPose(pose);
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        out.covariance[static_cast<std::size_t>(r * 3 + c)] = covWorld(r, c);
      }
    }
    out.valid = true;
    return out;
  } catch (const std::exception&) {
    return BridgeEstimate{};
  }
}

std::optional<BridgePose2d> GtsamPoseGraphBridge::QueryPose(
    std::uint64_t keyId) const {
  if (!m_impl || !m_impl->smoother) {
    return std::nullopt;
  }

  const gtsam::Key key = KeyFor(keyId);
  if (!m_impl->smoother->getLinearizationPoint().exists(key)) {
    return std::nullopt;
  }

  try {
    return FromGtsamPose(
        m_impl->smoother->calculateEstimate<gtsam::Pose2>(key));
  } catch (const std::exception&) {
    return std::nullopt;
  }
}

std::vector<BridgeKeyPose> GtsamPoseGraphBridge::QueryActivePoses() const {
  if (!m_impl || !m_impl->smoother) {
    return {};
  }

  try {
    const gtsam::Values est = m_impl->smoother->calculateEstimate();
    std::vector<BridgeKeyPose> result;
    result.reserve(est.size());
    for (const auto kv : est) {
      const gtsam::Symbol sym(kv.key);
      if (sym.chr() != 'x') {
        continue;
      }
      const auto& pose = kv.value.cast<gtsam::Pose2>();
      result.push_back(BridgeKeyPose{sym.index(), FromGtsamPose(pose)});
    }
    return result;
  } catch (const std::exception&) {
    return {};
  }
}

std::size_t GtsamPoseGraphBridge::ActiveVariableCount() const {
  if (!m_impl || !m_impl->smoother) {
    return 0;
  }
  return m_impl->smoother->getLinearizationPoint().size();
}

}  // namespace frc5687::detail
