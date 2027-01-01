/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file SmartGeometryFactor.h
 * @brief Fit a shared geometric primitive to pose-local observations.
 * @author inuex35
 */

// Adapted from the MIT-licensed implementation in gtsam_points.
// MIT License
//
// Copyright (c) 2024 koide3
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPose AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.

#pragma once

#include <gtsam/geometry/Pose2.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/linear/HessianFactor.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/nonlinear/Values.h>

#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <iterator>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

namespace gtsam {

/**
 * Constrains poses that observe a common plane, line, or point. Each point
 * belongs to one pose and is expressed in that pose's local coordinates.
 * The caller supplies the grouping. Finish adding points before inserting
 * the factor into a graph.
 *
 * For N transformed points with population covariance C, the error is
 * 0.5 * scale * weights.dot(eigenvalues(C)), in ascending eigenvalue order.
 * The factories select the directions normal to the fitted primitive.
 * Use scale = N / (sigma * sigma) for independent isotropic point noise.
 *
 * Stores one homogeneous second moment per pose. For K poses, evaluation
 * costs O(K) and Hessian assembly O(K^2). The default Gauss-Newton
 * linearization eliminates the fitted frame, preserving the null space
 * of common rigid motions even when the residuals are nonzero.
 *
 * @tparam Pose Pose2 or Pose3.
 */
template <class Pose>
class SmartGeometryFactor : public NonlinearFactor {
 public:
  using Base = NonlinearFactor;
  using This = SmartGeometryFactor<Pose>;
  using shared_ptr = std::shared_ptr<This>;

  static_assert(std::is_same_v<Pose, Pose2> || std::is_same_v<Pose, Pose3>);
  static constexpr int Dim = std::is_same_v<Pose, Pose3> ? 3 : 2;
  static constexpr int DoF = traits<Pose>::dimension;
  using Point = std::conditional_t<Dim == 3, Point3, Point2>;
  using VectorD = Eigen::Matrix<double, Dim, 1>;
  using MatrixD = Eigen::Matrix<double, Dim, Dim>;
  using MatrixH = Eigen::Matrix<double, Dim + 1, Dim + 1>;

 private:
  struct Distribution {
    VectorD mean = VectorD::Zero();
    VectorD eigenvalues = VectorD::Zero();
    MatrixD eigenvectors = MatrixD::Identity();
  };

 public:
  /**
   * @param weights Multipliers for the covariance eigenvalues, smallest first.
   * @param scale Positive multiplier for the entire cost.
   * @param gaussNewton Use the reduced Gauss-Newton Hessian. Set to false
   * to use the exact, potentially indefinite second derivative.
   * @throws std::invalid_argument for nonfinite inputs, nonpositive scale,
   * negative weights or all-zero weights.
   */
  explicit SmartGeometryFactor(const VectorD& weights, double scale = 1.0,
                               bool gaussNewton = true)
      : weights_(weights), scale_(scale), gaussNewton_(gaussNewton) {
    if (!weights.allFinite() || weights.minCoeff() < 0 || weights.isZero(0) ||
        !std::isfinite(scale) || scale <= 0) {
      throw std::invalid_argument(
          "SmartGeometryFactor requires finite nonnegative weights with "
          "positive sum and finite positive scale");
    }
  }

  /// Penalize squared distances to the best-fit plane in 3D.
  static shared_ptr Plane(double scale = 1.0, bool gaussNewton = true) {
    static_assert(Dim == 3, "Plane requires Pose3");
    return makeGeometry(1, scale, gaussNewton);
  }

  /// Penalize squared distances to the best-fit line in 3D.
  static shared_ptr Edge(double scale = 1.0, bool gaussNewton = true) {
    static_assert(Dim == 3, "Edge requires Pose3");
    return makeGeometry(2, scale, gaussNewton);
  }

  /// Penalize squared distances to the best-fit point in 3D.
  static shared_ptr PointClusterFactor(double scale = 1.0,
                                       bool gaussNewton = true) {
    static_assert(Dim == 3, "PointClusterFactor requires Pose3");
    return makeGeometry(3, scale, gaussNewton);
  }

  /// Penalize squared distances to the best-fit line in 2D.
  static shared_ptr Line2D(double scale = 1.0, bool gaussNewton = true) {
    static_assert(Dim == 2, "Line2D requires Pose2");
    return makeGeometry(1, scale, gaussNewton);
  }

  /**
   * Accumulate a local point under its observing pose key.
   * @throws std::invalid_argument if any coordinate is nonfinite.
   */
  void add(const Point& point, Key key) {
    if (!point.allFinite())
      throw std::invalid_argument("SmartGeometryFactor requires finite points");
    const auto it = std::find(keys_.begin(), keys_.end(), key);
    const size_t index = std::distance(keys_.begin(), it);
    if (it == keys_.end()) {
      keys_.push_back(key);
      moments_.push_back(MatrixH::Zero());
    }
    const Eigen::Matrix<double, Dim + 1, 1> p = point.homogeneous();
    moments_[index].noalias() += p * p.transpose();
    ++totalPoints_;
  }

  /// Total number of observations, including repeated pose keys.
  size_t numPoints() const { return totalPoints_; }

  /// Multipliers in ascending eigenvalue order.
  const VectorD& weights() const { return weights_; }

  /// Number of scalar point-to-primitive residuals before elimination.
  size_t dim() const override {
    return totalPoints_ * (weights_.array() > 0).count();
  }

  NonlinearFactor::shared_ptr clone() const override {
    return std::make_shared<This>(*this);
  }

  void print(
      const std::string& s = "",
      const KeyFormatter& keyFormatter = DefaultKeyFormatter) const override {
    std::cout << s << "SmartGeometryFactor<" << Dim << "D>(";
    for (size_t i = 0; i < keys_.size(); ++i) {
      if (i > 0) std::cout << ", ";
      std::cout << keyFormatter(keys_[i]);
    }
    std::cout << ") |points|=" << totalPoints_ << " weights=["
              << weights_.transpose() << "] scale=" << scale_ << std::endl;
  }

  bool equals(const NonlinearFactor& expected,
              double tol = 1e-9) const override {
    const auto* e = dynamic_cast<const This*>(&expected);
    if (!e || !Base::equals(expected, tol)) return false;

    if (totalPoints_ != e->totalPoints_ || gaussNewton_ != e->gaussNewton_ ||
        std::abs(scale_ - e->scale_) > tol ||
        !weights_.isApprox(e->weights_, tol))
      return false;
    for (size_t i = 0; i < moments_.size(); ++i)
      if (!moments_[i].isApprox(e->moments_[i], tol)) return false;
    return true;
  }

  double error(const Values& values) const override {
    return cost(distribution(poseMatrices(values)));
  }

  GaussianFactor::shared_ptr linearize(const Values& values) const override {
    if (empty()) return std::make_shared<HessianFactor>();
    const auto poses = poseMatrices(values);
    const auto dist = distribution(poses);
    const size_t n = DoF * size();
    Vector gradient = Vector::Zero(n);
    Matrix hessian = Matrix::Zero(n, n);
    // A rigid transformation of a single cloud leaves its spectrum unchanged.
    if (size() > 1) {
      if (gaussNewton_)
        gaussNewton(poses, dist, gradient, hessian);
      else
        derivatives(poses, dist, gradient, hessian);
    }
    Matrix full(n + 1, n + 1);
    full.topLeftCorner(n, n) = hessian;
    full.topRightCorner(n, 1) = -gradient;
    full(n, n) = 2.0 * cost(dist);
    SymmetricBlockMatrix info(std::vector<size_t>(size(), DoF), full, true);
    return std::make_shared<HessianFactor>(keys_, std::move(info));
  }

 private:
  // The squared distance to a fitted subspace is the sum of the smallest
  // eigenvalues, one for each dimension normal to that subspace.
  static shared_ptr makeGeometry(int codimension, double scale,
                                 bool gaussNewton) {
    VectorD weights = VectorD::Zero();
    weights.head(codimension).setOnes();
    return std::make_shared<This>(weights, scale, gaussNewton);
  }

  static const std::array<MatrixH, DoF>& generators() {
    static const auto basis = [] {
      std::array<MatrixH, DoF> result;
      using Tangent = typename Pose::TangentVector;
      for (int a = 0; a < DoF; ++a) result[a] = Pose::Hat(Tangent::Unit(a));
      return result;
    }();
    return basis;
  }

  std::vector<MatrixH> poseMatrices(const Values& values) const {
    std::vector<MatrixH> poses;
    poses.reserve(keys_.size());
    for (auto key : keys_) poses.push_back(values.at<Pose>(key).matrix());
    // Subtract a common origin before forming second moments to avoid
    // cancellation when the world coordinates are large.
    if (!poses.empty()) {
      const VectorD origin = poses.front().template topRightCorner<Dim, 1>();
      for (auto& pose : poses) pose.template topRightCorner<Dim, 1>() -= origin;
    }
    return poses;
  }

  Distribution distribution(const std::vector<MatrixH>& poses) const {
    Distribution dist;
    if (!totalPoints_) return dist;
    MatrixH moment = MatrixH::Zero();
    for (size_t k = 0; k < poses.size(); ++k)
      moment.noalias() += poses[k] * moments_[k] * poses[k].transpose();
    moment /= totalPoints_;
    dist.mean = moment.template topRightCorner<Dim, 1>();
    const MatrixD covariance = moment.template topLeftCorner<Dim, Dim>() -
                               dist.mean * dist.mean.transpose();
    const MatrixD symmetric = 0.5 * (covariance + covariance.transpose());
    Eigen::SelfAdjointEigenSolver<MatrixD> eig(symmetric);
    if (eig.info() != Eigen::Success) {
      throw std::runtime_error(
          "SmartGeometryFactor covariance decomposition failed");
    }
    dist.eigenvalues = eig.eigenvalues();
    dist.eigenvectors = eig.eigenvectors();
    return dist;
  }

  double cost(const Distribution& dist) const {
    return 0.5 * scale_ * weights_.dot(dist.eigenvalues.cwiseMax(0.0));
  }

  // Linearize y = U' * (T*p - mean) jointly in the poses and fitted
  // frame. Each residual coordinate and its pose derivatives are linear
  // in [p; 1], so their inner products only need the per-pose moments.
  void gaussNewton(const std::vector<MatrixH>& poses, const Distribution& dist,
                   Vector& gradient, Matrix& hessian) const {
    const auto& basis = generators();
    const auto& U = dist.eigenvectors;
    Matrix coupling = Matrix::Zero(gradient.size(), DoF);
    for (size_t k = 0; k < poses.size(); ++k) {
      const auto R = poses[k].template topLeftCorner<Dim, Dim>();
      const auto t = poses[k].template topRightCorner<Dim, 1>();
      Eigen::Matrix<double, Dim, Dim + 1> Y;
      Y.template leftCols<Dim>() = U.transpose() * R;
      Y.col(Dim) = U.transpose() * (t - dist.mean);
      const MatrixH moment = moments_[k] / totalPoints_;
      for (int m = 0; m < Dim; ++m) {
        if (weights_[m] == 0) continue;
        Eigen::Matrix<double, DoF, Dim + 1> J;
        for (int a = 0; a < DoF; ++a) J.row(a) = Y.row(m) * basis[a];
        const Eigen::Matrix<double, DoF, Dim + 1> JM = weights_[m] * J * moment;
        const size_t i = k * DoF;
        hessian.block(i, i, DoF, DoF).noalias() += JM * J.transpose();
        gradient.segment(i, DoF).noalias() += JM * Y.row(m).transpose();

        // Frame columns are offsets followed by rotations of axis pairs.
        // Keep rotations within the normal space too: they can absorb a
        // common rotation of a noisy line or point cluster.
        coupling.block(i, m, DoF, 1) = JM.col(Dim);
        int col = Dim;
        for (int a = 0; a < Dim; ++a) {
          for (int b = a + 1; b < Dim; ++b, ++col) {
            if (m == a)
              coupling.block(i, col, DoF, 1).noalias() +=
                  JM * Y.row(b).transpose();
            if (m == b)
              coupling.block(i, col, DoF, 1).noalias() -=
                  JM * Y.row(a).transpose();
          }
        }
      }
    }

    // In the centered principal frame E[y] = 0 and E[yy'] is diagonal.
    // Thus the frame gradient vanishes and its normal matrix is diagonal.
    // Eliminate each observable column by a rank-one Schur update.
    auto eliminate = [&](int col, double diagonal) {
      if (diagonal > 0) {
        hessian.noalias() -=
            (coupling.col(col) / diagonal) * coupling.col(col).transpose();
      }
    };
    for (int a = 0; a < Dim; ++a) eliminate(a, weights_[a]);
    const auto variance = dist.eigenvalues.cwiseMax(0.0);
    const double tol =
        64 * std::numeric_limits<double>::epsilon() * variance.maxCoeff();
    int col = Dim;
    for (int a = 0; a < Dim; ++a) {
      for (int b = a + 1; b < Dim; ++b, ++col) {
        const double diagonal =
            weights_[a] * variance[b] + weights_[b] * variance[a];
        if (diagonal > tol * (weights_[a] + weights_[b]))
          eliminate(col, diagonal);
      }
    }
    gradient *= scale_;
    hessian *= scale_;
  }

  // Differentiate E[xx'] - mean * mean' for a homogeneous moment variation.
  MatrixD centered(const MatrixH& moment, const VectorD& mean) const {
    const VectorD first = moment.template topRightCorner<Dim, 1>();
    return (moment.template topLeftCorner<Dim, Dim>() -
            first * mean.transpose() - mean * first.transpose()) /
           totalPoints_;
  }

  void derivatives(const std::vector<MatrixH>& poses, const Distribution& dist,
                   Vector& gradient, Matrix& hessian) const {
    const auto& basis = generators();
    const auto& U = dist.eigenvectors;
    const MatrixD projector = U * weights_.asDiagonal() * U.transpose();
    const double tolerance = 64 * std::numeric_limits<double>::epsilon() *
                             dist.eigenvalues.cwiseAbs().maxCoeff();
    MatrixD curvature = MatrixD::Zero();
    for (int m = 0; m < Dim; ++m) {
      for (int r = m + 1; r < Dim; ++r) {
        // Equal weights cancel the singular term even for repeated eigenvalues.
        // For unequal weights a tie has no unique derivative. Keep the
        // solver's basis and omit the undefined eigenvector variation.
        const double gap = dist.eigenvalues[m] - dist.eigenvalues[r];
        if (std::abs(gap) > tolerance)
          curvature(m, r) = (weights_[m] - weights_[r]) / gap;
      }
    }

    struct Variation {
      VectorD mean;
      MatrixD spectral;
    };
    std::vector<Variation> changes(poses.size() * DoF);
    for (size_t i = 0; i < changes.size(); ++i) {
      const auto& T = poses[i / DoF];
      const auto& P = moments_[i / DoF];
      const auto& A = basis[i % DoF];
      const MatrixH d = T * (A * P + P * A.transpose()) * T.transpose();
      changes[i].mean = d.template topRightCorner<Dim, 1>() / totalPoints_;
      changes[i].spectral = U.transpose() * centered(d, dist.mean) * U;
      gradient[i] = 0.5 * scale_ * weights_.dot(changes[i].spectral.diagonal());
    }

    for (size_t i = 0; i < changes.size(); ++i) {
      const auto& x = changes[i];
      for (size_t j = i; j < changes.size(); ++j) {
        const auto& y = changes[j];
        // Different poses interact through the mean and the eigenvectors.
        double h = -x.mean.dot(projector * y.mean);
        for (int m = 0; m < Dim; ++m) {
          for (int r = m + 1; r < Dim; ++r) {
            h += curvature(m, r) * x.spectral(r, m) * y.spectral(r, m);
          }
        }
        // Only a diagonal pose block has a second moment derivative.
        if (i / DoF == j / DoF) {
          const auto& T = poses[i / DoF];
          const auto& P = moments_[i / DoF];
          const auto& A = basis[i % DoF];
          const auto& B = basis[j % DoF];
          MatrixH AB = 0.5 * (A * B + B * A);
          // Split charts retract the translation independently of rotation.
#ifndef GTSAM_POSE3_EXPMAP
          if constexpr (Dim == 3) AB.col(Dim).setZero();
#endif
#ifndef GTSAM_SLOW_BUT_CORRECT_EXPMAP
          if constexpr (Dim == 2) AB.col(Dim).setZero();
#endif
          const MatrixH d2 = T *
                             (AB * P + A * P * B.transpose() +
                              B * P * A.transpose() + P * AB.transpose()) *
                             T.transpose();
          h += 0.5 * projector.cwiseProduct(centered(d2, dist.mean)).sum();
        }
        hessian(i, j) = hessian(j, i) = scale_ * h;
      }
    }
  }

  VectorD weights_;
  double scale_;
  bool gaussNewton_;
  size_t totalPoints_ = 0;
  // Sum of [p; 1] [p; 1]^T for each key, in factor key order.
  std::vector<MatrixH> moments_;
};

}  // namespace gtsam
