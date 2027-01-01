/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

// RegistrationFactor.cpp
// Weighted point registration and Gauss-Newton linearization.
// Author: inuex35

#include <gtsam/linear/HessianFactor.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/RegistrationFactor.h>

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <iostream>
#include <stdexcept>
#include <utility>

namespace gtsam {
namespace {

RegistrationFactor::Correspondences checked(
    RegistrationFactor::Correspondences matches) {
  if (matches.empty()) {
    throw std::invalid_argument(
        "RegistrationFactor requires at least one match");
  }
  for (auto& match : matches) {
    Matrix3& W = match.information;
    if (!match.source.allFinite() || !match.target.allFinite() ||
        !W.allFinite()) {
      throw std::invalid_argument("RegistrationFactor requires finite matches");
    }
    if (!W.isApprox(W.transpose(), 1e-12)) {
      throw std::invalid_argument(
          "RegistrationFactor requires symmetric information");
    }
    W = (0.5 * W + 0.5 * W.transpose()).eval();
    // Most GICP weights are positive definite. Cholesky tests that common case
    // without an eigendecomposition; singular or indefinite weights fall back
    // to the eigenvalue test, which also handles projector roundoff.
    if (Eigen::LLT<Matrix3>(W).info() == Eigen::Success) continue;
    Eigen::SelfAdjointEigenSolver<Matrix3> solver(W, Eigen::EigenvaluesOnly);
    if (solver.info() != Eigen::Success ||
        solver.eigenvalues().minCoeff() < -1e-12 * W.cwiseAbs().maxCoeff()) {
      throw std::invalid_argument(
          "RegistrationFactor requires positive semidefinite information");
    }
    if (solver.eigenvalues().minCoeff() < 0.0) {
      // Project tolerated roundoff onto the PSD cone instead of retaining
      // negative curvature. Do not add information along the nullspace.
      solver.compute(W);
      if (solver.info() != Eigen::Success) {
        throw std::invalid_argument(
            "RegistrationFactor requires positive semidefinite information");
      }
      W = solver.eigenvectors() *
          solver.eigenvalues().cwiseMax(0.0).asDiagonal() *
          solver.eigenvectors().transpose();
    }
  }
  return matches;
}

}  // namespace

RegistrationFactor::RegistrationFactor(
    const KeyVector& keys, bool fixedTarget, const Pose3& fixedTargetPose,
    ExtrinsicMode extrinsicMode, const Pose3& body_P_sensor,
    Correspondences matches)
    : NonlinearFactor(keys),
      fixedTarget_(fixedTarget),
      fixedTargetPose_(fixedTargetPose),
      extrinsicMode_(extrinsicMode),
      body_P_sensor_(body_P_sensor),
      correspondences_(checked(std::move(matches))) {
  for (auto it = keys.begin(); it != keys.end(); ++it) {
    if (std::find(it + 1, keys.end(), *it) != keys.end()) {
      throw std::invalid_argument("RegistrationFactor requires distinct keys");
    }
  }
}

RegistrationFactor::RegistrationFactor(Key targetKey, Key sourceKey,
                                       Correspondences matches)
    : RegistrationFactor({targetKey, sourceKey}, false, Pose3(),
                         ExtrinsicMode::None, Pose3(), std::move(matches)) {}

RegistrationFactor::RegistrationFactor(const Pose3& fixedTargetPose,
                                       Key sourceKey, Correspondences matches)
    : RegistrationFactor({sourceKey}, true, fixedTargetPose,
                         ExtrinsicMode::None, Pose3(), std::move(matches)) {}

RegistrationFactor::RegistrationFactor(Key targetKey, Key sourceKey,
                                       Correspondences matches,
                                       const Pose3& body_P_sensor)
    : RegistrationFactor({targetKey, sourceKey}, false, Pose3(),
                         ExtrinsicMode::Fixed, body_P_sensor,
                         std::move(matches)) {}

RegistrationFactor::RegistrationFactor(Key targetKey, Key sourceKey,
                                       Correspondences matches,
                                       Key sensorFrameKey)
    : RegistrationFactor({targetKey, sourceKey, sensorFrameKey}, false,
                         Pose3(), ExtrinsicMode::Keyed, Pose3(),
                         std::move(matches)) {}

RegistrationFactor::RegistrationFactor(const Pose3& fixedTargetPose,
                                       Key sourceKey, Correspondences matches,
                                       const Pose3& body_P_sensor)
    : RegistrationFactor({sourceKey}, true, fixedTargetPose,
                         ExtrinsicMode::Fixed, body_P_sensor,
                         std::move(matches)) {}

RegistrationFactor::RegistrationFactor(const Pose3& fixedTargetPose,
                                       Key sourceKey, Correspondences matches,
                                       Key sensorFrameKey)
    : RegistrationFactor({sourceKey, sensorFrameKey}, true, fixedTargetPose,
                         ExtrinsicMode::Keyed, Pose3(), std::move(matches)) {}

Pose3 RegistrationFactor::relativePose(
    const Values& values, OptionalJacobian<6, 6> Htarget,
    OptionalJacobian<6, 6> Hsource, OptionalJacobian<6, 6> Hsensor) const {
  const Pose3& source = values.at<Pose3>(sourceKey());
  if (!hasExtrinsic()) {
    if (Hsource) Hsource->setIdentity();
    if (fixedTarget_) return fixedTargetPose_.between(source);
    return values.at<Pose3>(front()).between(source, Htarget);
  }

  const Pose3& E =
      estimatesExtrinsic() ? values.at<Pose3>(back()) : body_P_sensor_;
  // Both body poses have the same compose derivative Ad(E^-1).
  Matrix6 Hbody;
  const Pose3 sourceSensor = source.compose(
      E, (Htarget || Hsource) ? OptionalJacobian<6, 6>(Hbody)
                              : OptionalJacobian<6, 6>());
  if (Hsource) *Hsource = Hbody;
  if (fixedTarget_) {
    if (Hsensor) Hsensor->setIdentity();
    return fixedTargetPose_.between(sourceSensor);
  }

  Matrix6 A;
  const Pose3 targetSensor = values.at<Pose3>(front()).compose(E);
  const Pose3 delta = targetSensor.between(
      sourceSensor, (Htarget || Hsensor) ? OptionalJacobian<6, 6>(A)
                                          : OptionalJacobian<6, 6>());
  if (Htarget) Htarget->noalias() = A * Hbody;
  // One shared extrinsic appears in both poses: add both chain-rule terms.
  if (Hsensor) *Hsensor = A + Matrix6::Identity();
  return delta;
}

double RegistrationFactor::error(const Values& values) const {
  const Pose3 delta = relativePose(values);
  double cost = 0;
  for (const auto& match : correspondences_) {
    const Vector3 r = delta.transformFrom(match.source) - match.target;
    cost += r.dot(match.information * r);
  }
  return 0.5 * cost;
}

std::shared_ptr<GaussianFactor> RegistrationFactor::linearize(
    const Values& values) const {
  Matrix6 Htarget, Hsource, Hsensor;
  const Pose3 delta = relativePose(
      values, fixedTarget_ ? OptionalJacobian<6, 6>()
                           : OptionalJacobian<6, 6>(Htarget),
      hasExtrinsic() ? OptionalJacobian<6, 6>(Hsource)
                     : OptionalJacobian<6, 6>(),
      estimatesExtrinsic() ? OptionalJacobian<6, 6>(Hsensor)
                           : OptionalJacobian<6, 6>());
  Matrix6 G = Matrix6::Zero();
  Vector6 g = Vector6::Zero();
  double f = 0;
  for (const auto& match : correspondences_) {
    Matrix36 J;
    const Vector3 r = delta.transformFrom(match.source, J) - match.target;
    const Vector3 Wr = match.information * r;
    G.noalias() += J.transpose() * match.information * J;
    g.noalias() -= J.transpose() * Wr;
    f += r.dot(Wr);
  }

  // Retain the original fast path when the pose keys are sensor poses.
  if (!hasExtrinsic()) {
    if (fixedTarget_)
      return std::make_shared<HessianFactor>(sourceKey(), G, g, f);
    const Matrix6 cross = Htarget.transpose() * G;
    return std::make_shared<HessianFactor>(front(), sourceKey(),
                                           cross * Htarget, cross,
                                           Htarget.transpose() * g, G, g, f);
  }

  // Transform the accumulated relative-pose system once per batch, not once
  // per point. The additional key has six DOFs only when estimated.
  const Matrix6 sourceTransposeG = Hsource.transpose() * G;
  const Matrix6 Gss = sourceTransposeG * Hsource;
  const Vector6 gs = Hsource.transpose() * g;
  if (fixedTarget_) {
    if (!estimatesExtrinsic())
      return std::make_shared<HessianFactor>(sourceKey(), Gss, gs, f);
    return std::make_shared<HessianFactor>(
        sourceKey(), back(), Gss, sourceTransposeG * Hsensor, gs,
        Hsensor.transpose() * G * Hsensor, Hsensor.transpose() * g, f);
  }

  const Matrix6 targetTransposeG = Htarget.transpose() * G;
  const Matrix6 Gtt = targetTransposeG * Htarget;
  const Matrix6 Gts = targetTransposeG * Hsource;
  const Vector6 gt = Htarget.transpose() * g;
  if (!estimatesExtrinsic())
    return std::make_shared<HessianFactor>(front(), sourceKey(), Gtt, Gts, gt,
                                           Gss, gs, f);
  return std::make_shared<HessianFactor>(
      front(), sourceKey(), back(), Gtt, Gts, targetTransposeG * Hsensor, gt,
      Gss, sourceTransposeG * Hsensor, gs, Hsensor.transpose() * G * Hsensor,
      Hsensor.transpose() * g, f);
}

NonlinearFactor::shared_ptr RegistrationFactor::clone() const {
  return std::make_shared<RegistrationFactor>(*this);
}

bool RegistrationFactor::equals(const NonlinearFactor& other,
                                double tol) const {
  const auto* factor = dynamic_cast<const RegistrationFactor*>(&other);
  if (!factor || !NonlinearFactor::equals(other, tol) ||
      dim() != factor->dim() || fixedTarget_ != factor->fixedTarget_ ||
      extrinsicMode_ != factor->extrinsicMode_ ||
      !fixedTargetPose_.equals(factor->fixedTargetPose_, tol) ||
      !body_P_sensor_.equals(factor->body_P_sensor_, tol))
    return false;
  for (size_t i = 0; i < correspondences_.size(); ++i) {
    const auto& a = correspondences_[i];
    const auto& b = factor->correspondences_[i];
    if (!(a.source - b.source).isZero(tol) ||
        !(a.target - b.target).isZero(tol) ||
        !(a.information - b.information).isZero(tol))
      return false;
  }
  return true;
}

void RegistrationFactor::print(const std::string& s,
                               const KeyFormatter& formatter) const {
  printKeys(s + "RegistrationFactor", formatter);
  std::cout << "  matches: " << correspondences_.size() << '\n';
  if (fixedTarget_) fixedTargetPose_.print("  world_T_target");
  if (extrinsicMode_ == ExtrinsicMode::Fixed)
    body_P_sensor_.print("  body_P_sensor");
  if (estimatesExtrinsic())
    std::cout << "  sensor frame key: " << formatter(back()) << '\n';
}

}  // namespace gtsam
