#include "gtsam_bridge/GtsamPoseGraphBridge.hpp"

#include <Eigen/Cholesky>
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
#include <cstdint>
#include <exception>
#include <iostream>
#include <string>
#include <utility>

namespace frc5687::detail {
namespace {

constexpr double kMinPositiveSigma = 1e-4;
constexpr double kDefaultSmootherLagSec = 1.5;
constexpr double kDefaultRelinearizeThreshold = 0.01;
constexpr double kDefaultInitialPriorXYStdDev = 0.25;
constexpr double kDefaultInitialPriorThetaStdDev = 0.10;
constexpr double kDefaultHuberK = 1.5;
constexpr std::uint64_t kMaxKeyId = std::uint64_t{1} << 56;

bool IsValidKeyId(std::uint64_t keyId) {
  return keyId < kMaxKeyId;
}

bool IsFinitePose(const BridgePose2d& pose) {
  return std::isfinite(pose.x) && std::isfinite(pose.y) &&
         std::isfinite(pose.theta);
}

bool IsValidNonNegativeSigma(double sigma) {
  return std::isfinite(sigma) && sigma >= 0.0;
}

bool IsValidOdometrySigmas(const std::array<double, 3>& sigmas) {
  return IsValidNonNegativeSigma(sigmas[0]) &&
         IsValidNonNegativeSigma(sigmas[1]) &&
         IsValidNonNegativeSigma(sigmas[2]);
}

BridgeConfig SanitizeConfig(const BridgeConfig& cfg) {
  BridgeConfig out{};
  out.smootherLagSec =
      (std::isfinite(cfg.smootherLagSec) && cfg.smootherLagSec > 0.0)
          ? cfg.smootherLagSec
          : kDefaultSmootherLagSec;
  out.relinearizeThreshold = (std::isfinite(cfg.relinearizeThreshold) &&
                              cfg.relinearizeThreshold > 0.0)
                                 ? cfg.relinearizeThreshold
                                 : kDefaultRelinearizeThreshold;
  out.relinearizeSkip = std::max(1, cfg.relinearizeSkip);
  out.initialPriorXYStdDev = (std::isfinite(cfg.initialPriorXYStdDev) &&
                              cfg.initialPriorXYStdDev >= 0.0)
                                 ? std::max(cfg.initialPriorXYStdDev,
                                            kMinPositiveSigma)
                                 : kDefaultInitialPriorXYStdDev;
  out.initialPriorThetaStdDev = (std::isfinite(cfg.initialPriorThetaStdDev) &&
                                 cfg.initialPriorThetaStdDev >= 0.0)
                                    ? std::max(cfg.initialPriorThetaStdDev,
                                               kMinPositiveSigma)
                                    : kDefaultInitialPriorThetaStdDev;
  out.useRobustVision = cfg.useRobustVision;
  out.huberK = (std::isfinite(cfg.huberK) && cfg.huberK > 0.0)
                   ? cfg.huberK
                   : kDefaultHuberK;
  out.maxMahalanobisDistanceSq = (std::isfinite(cfg.maxMahalanobisDistanceSq) &&
                                  cfg.maxMahalanobisDistanceSq > 0.0)
                                     ? cfg.maxMahalanobisDistanceSq
                                     : 0.0;
  return out;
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

gtsam::Matrix3 WorldToBodyDiagonalCovariance(double sx, double sy, double sth,
                                             double theta) {
  const double c = std::cos(theta);
  const double s = std::sin(theta);
  // R(theta)^T maps world-frame XY vectors into the pose's body frame.
  gtsam::Matrix3 Rt = gtsam::Matrix3::Identity();
  Rt(0, 0) = c;
  Rt(0, 1) = s;
  Rt(1, 0) = -s;
  Rt(1, 1) = c;

  gtsam::Matrix3 covWorld = gtsam::Matrix3::Zero();
  covWorld(0, 0) = sx * sx;
  covWorld(1, 1) = sy * sy;
  covWorld(2, 2) = sth * sth;

  const gtsam::Matrix3 covBody = Rt * covWorld * Rt.transpose();
  return 0.5 * (covBody + covBody.transpose());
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

  void print(const std::string& s = "",
             const gtsam::KeyFormatter& keyFormatter =
                 gtsam::DefaultKeyFormatter) const override {
    std::cout << s << "Pose2XYPriorFactor on " << keyFormatter(this->key())
              << "\n";
    gtsam::traits<gtsam::Point2>::Print(target_, "  target: ");
    if (this->noiseModel_) {
      this->noiseModel_->print("  noise model: ");
    } else {
      std::cout << "  no noise model\n";
    }
  }

  bool equals(const gtsam::NonlinearFactor& expected,
              double tol = 1e-9) const override {
    const auto* other = dynamic_cast<const Pose2XYPriorFactor*>(&expected);
    return other != nullptr && Base::equals(*other, tol) &&
           gtsam::traits<gtsam::Point2>::Equals(target_, other->target_, tol);
  }

 private:
  gtsam::Point2 target_;
};

}  // namespace

struct GtsamPoseGraphBridge::Impl {
  explicit Impl(const BridgeConfig& cfg)
      : config(SanitizeConfig(cfg)), smoother(MakeSmoother(config)) {}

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
  if (!m_impl || !IsValidKeyId(keyId) || !std::isfinite(timestampSec) ||
      !IsFinitePose(pose)) {
    return;
  }

  try {
    auto freshSmoother = MakeSmoother(m_impl->config);

    const double xyStd =
        std::max(m_impl->config.initialPriorXYStdDev, kMinPositiveSigma);
    const double thetaStd =
        std::max(m_impl->config.initialPriorThetaStdDev, kMinPositiveSigma);

    const gtsam::Key key = KeyFor(keyId);
    const gtsam::Pose2 gtsamPose = ToGtsamPose(pose);
    const auto priorNoise = gtsam::noiseModel::Diagonal::Sigmas(
        gtsam::Vector3(xyStd, xyStd, thetaStd));

    gtsam::NonlinearFactorGraph graph;
    graph.emplace_shared<gtsam::PriorFactor<gtsam::Pose2>>(key, gtsamPose,
                                                           priorNoise);

    gtsam::Values initial;
    initial.insert(key, gtsamPose);

    gtsam::FixedLagSmoother::KeyTimestampMap timestamps;
    timestamps[key] = timestampSec;

    freshSmoother->update(graph, initial, timestamps);
    m_impl->smoother = std::move(freshSmoother);
  } catch (...) {
    if (!m_impl->smoother) {
      try {
        m_impl->smoother = MakeSmoother(m_impl->config);
      } catch (...) {
      }
    }
  }
}

bool GtsamPoseGraphBridge::AddOdometryKeyframe(
    std::uint64_t prevKeyId, std::uint64_t newKeyId, double timestampSec,
    const BridgePose2d& delta, const std::array<double, 3>& sigmas) {
  if (!m_impl || !m_impl->smoother || !IsValidKeyId(prevKeyId) ||
      !IsValidKeyId(newKeyId) || prevKeyId == newKeyId ||
      !std::isfinite(timestampSec) || !IsFinitePose(delta) ||
      !IsValidOdometrySigmas(sigmas)) {
    return false;
  }

  std::unique_ptr<gtsam::IncrementalFixedLagSmoother> snapshot;
  try {
    const gtsam::Key prevKey = KeyFor(prevKeyId);
    const gtsam::Key newKey = KeyFor(newKeyId);
    const gtsam::Values& linPoint = m_impl->smoother->getLinearizationPoint();
    if (!linPoint.exists(prevKey) || linPoint.exists(newKey)) {
      return false;
    }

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
  } catch (...) {
    if (snapshot) {
      m_impl->smoother = std::move(snapshot);
    }
    return false;
  }
}

VisionFactorStatus GtsamPoseGraphBridge::AddVisionFactor(
    std::uint64_t targetKeyId, const BridgePose2d& measurement,
    const std::array<double, 3>& sigmas, bool includeYaw) {
  if (!m_impl || !m_impl->smoother || !IsValidKeyId(targetKeyId) ||
      !std::isfinite(measurement.x) || !std::isfinite(measurement.y) ||
      !IsValidNonNegativeSigma(sigmas[0]) ||
      !IsValidNonNegativeSigma(sigmas[1])) {
    return VisionFactorStatus::kError;
  }
  if (includeYaw &&
      (!std::isfinite(measurement.theta) || !IsValidNonNegativeSigma(sigmas[2]))) {
    return VisionFactorStatus::kError;
  }

  std::unique_ptr<gtsam::IncrementalFixedLagSmoother> snapshot;
  try {
    const gtsam::Key targetKey = KeyFor(targetKeyId);
    if (!m_impl->smoother->getLinearizationPoint().exists(targetKey)) {
      return VisionFactorStatus::kInactiveKey;
    }

    const double sx = std::max(sigmas[0], kMinPositiveSigma);
    const double sy = std::max(sigmas[1], kMinPositiveSigma);

    if (m_impl->config.maxMahalanobisDistanceSq > 0.0) {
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
        const double sth = std::max(sigmas[2], kMinPositiveSigma);
        const gtsam::Pose2 measPose = ToGtsamPose(measurement);
        const gtsam::Vector3 residual = estPose.localCoordinates(measPose);
        const gtsam::Matrix3 measCovBody =
            WorldToBodyDiagonalCovariance(sx, sy, sth, estPose.theta());
        const gtsam::Matrix3 innovationRaw = covBody + measCovBody;
        const gtsam::Matrix3 innovation =
            0.5 * (innovationRaw + innovationRaw.transpose());
        const Eigen::LLT<gtsam::Matrix3> llt(innovation);
        if (llt.info() != Eigen::Success) {
          return VisionFactorStatus::kError;
        }
        d2 = residual.transpose() * llt.solve(residual);
      } else {
        const gtsam::Matrix3 covWorld =
            BodyToWorldCovariance(covBody, estPose.theta());
        const gtsam::Vector2 residual(measurement.x - estPose.x(),
                                      measurement.y - estPose.y());
        gtsam::Matrix2 measCov = gtsam::Matrix2::Zero();
        measCov(0, 0) = sx * sx;
        measCov(1, 1) = sy * sy;
        const gtsam::Matrix2 innovationRaw =
            covWorld.topLeftCorner<2, 2>() + measCov;
        const gtsam::Matrix2 innovation =
            0.5 * (innovationRaw + innovationRaw.transpose());
        const Eigen::LLT<gtsam::Matrix2> llt(innovation);
        if (llt.info() != Eigen::Success) {
          return VisionFactorStatus::kError;
        }
        d2 = residual.transpose() * llt.solve(residual);
      }

      if (!std::isfinite(d2) || d2 < 0.0) {
        return VisionFactorStatus::kError;
      }
      if (d2 > m_impl->config.maxMahalanobisDistanceSq) {
        return VisionFactorStatus::kRejectedOutlier;
      }
    }

    gtsam::NonlinearFactorGraph graph;
    if (includeYaw) {
      const double sth = std::max(sigmas[2], kMinPositiveSigma);
      const gtsam::Matrix3 measCovBody =
          WorldToBodyDiagonalCovariance(sx, sy, sth, measurement.theta);
      gtsam::SharedNoiseModel noise =
          gtsam::noiseModel::Gaussian::Covariance(measCovBody);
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

    snapshot = std::make_unique<gtsam::IncrementalFixedLagSmoother>(
        *m_impl->smoother);
    m_impl->smoother->update(graph);
    return VisionFactorStatus::kAdded;
  } catch (...) {
    if (snapshot) {
      m_impl->smoother = std::move(snapshot);
    }
    return VisionFactorStatus::kError;
  }
}

BridgeEstimate GtsamPoseGraphBridge::QueryEstimate(std::uint64_t keyId) const {
  BridgeEstimate out{};
  if (!m_impl || !m_impl->smoother || !IsValidKeyId(keyId)) {
    return out;
  }

  try {
    const gtsam::Key key = KeyFor(keyId);
    if (!m_impl->smoother->getLinearizationPoint().exists(key)) {
      return out;
    }

    const gtsam::Pose2 pose =
        m_impl->smoother->calculateEstimate<gtsam::Pose2>(key);
    const BridgePose2d bridgePose = FromGtsamPose(pose);
    if (!IsFinitePose(bridgePose)) {
      return BridgeEstimate{};
    }

    const gtsam::Matrix covMat = m_impl->smoother->marginalCovariance(key);
    if (covMat.rows() != 3 || covMat.cols() != 3) {
      return BridgeEstimate{};
    }
    const gtsam::Matrix3 covWorld =
        BodyToWorldCovariance(covMat, pose.theta());
    out.pose = bridgePose;
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        const double val = covWorld(r, c);
        if (!std::isfinite(val)) {
          return BridgeEstimate{};
        }
        out.covariance[static_cast<std::size_t>(r * 3 + c)] = val;
      }
    }
    out.valid = true;
    return out;
  } catch (...) {
    return BridgeEstimate{};
  }
}

std::optional<BridgePose2d> GtsamPoseGraphBridge::QueryPose(
    std::uint64_t keyId) const {
  if (!m_impl || !m_impl->smoother || !IsValidKeyId(keyId)) {
    return std::nullopt;
  }

  try {
    const gtsam::Key key = KeyFor(keyId);
    if (!m_impl->smoother->getLinearizationPoint().exists(key)) {
      return std::nullopt;
    }

    const BridgePose2d pose = FromGtsamPose(
        m_impl->smoother->calculateEstimate<gtsam::Pose2>(key));
    if (!IsFinitePose(pose)) {
      return std::nullopt;
    }
    return pose;
  } catch (...) {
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
      const BridgePose2d bridgePose = FromGtsamPose(pose);
      if (!IsFinitePose(bridgePose)) {
        continue;
      }
      result.push_back(BridgeKeyPose{sym.index(), bridgePose});
    }
    return result;
  } catch (...) {
    return {};
  }
}

std::size_t GtsamPoseGraphBridge::ActiveVariableCount() const {
  if (!m_impl || !m_impl->smoother) {
    return 0;
  }
  try {
    return m_impl->smoother->getLinearizationPoint().size();
  } catch (...) {
    return 0;
  }
}

}  // namespace frc5687::detail
