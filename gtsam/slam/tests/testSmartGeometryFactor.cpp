/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

// testSmartGeometryFactor.cpp checks geometric costs and pose derivatives.
// Author: inuex35

#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/numericalDerivative.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/slam/SmartGeometryFactor.h>

#include <Eigen/QR>
#include <cmath>
#include <limits>

using namespace gtsam;
using Geometry3 = SmartGeometryFactor<Pose3>;
using Geometry2 = SmartGeometryFactor<Pose2>;

// The eight corners have population variances 9, 4 and 1. Observations
// alternate between two local frames, with the second translated by 5.
TEST(SmartGeometryFactor, GeometricCosts) {
  const auto plane = Geometry3::Plane(8);
  const auto edge = Geometry3::Edge(8);
  const auto point = Geometry3::PointClusterFactor(8);
  const auto line = Geometry2::Line2D(8);
  for (double x : {-3., 3.}) {
    for (double y : {-2., 2.}) {
      for (Key key : {9, 3}) {
        const Point3 p(x - (key == 3 ? 5 : 0), y, key == 3 ? 1 : -1);
        plane->add(p, key);
        edge->add(p, key);
        point->add(p, key);
        line->add(p.head<2>(), key);
      }
    }
  }
  const KeyVector keys{9, 3};
  CHECK(plane->keys() == keys);
  CHECK(plane->numPoints() == 8);
  CHECK(plane->dim() == 8);
  CHECK(edge->dim() == 16);
  CHECK(point->dim() == 24);
  Values poses;
  poses.insert(9, Pose3());
  poses.insert(3, Pose3(Rot3(), Point3(5, 0, 0)));
  DOUBLES_EQUAL(4, plane->error(poses), 1e-10);
  DOUBLES_EQUAL(20, edge->error(poses), 1e-10);
  DOUBLES_EQUAL(56, point->error(poses), 1e-10);
  Values poses2;
  poses2.insert(9, Pose2());
  poses2.insert(3, Pose2(5, 0, 0));
  DOUBLES_EQUAL(16, line->error(poses2), 1e-10);

  Values shifted;
  shifted.insert(9, Pose3(Rot3(), Point3(1e9, 0, 0)));
  shifted.insert(3, Pose3(Rot3(), Point3(1e9 + 5, 0, 0)));
  DOUBLES_EQUAL(56, point->error(shifted), 1e-10);
}

namespace derivatives {
// Difference the scalar cost in a single chart so mixed derivatives include
// the second derivative of the configured pose retraction.
template <class Pose>
Matrix discrepancy(SmartGeometryFactor<Pose>& factor) {
  using Geometry = SmartGeometryFactor<Pose>;
  constexpr int d = Geometry::DoF;
  constexpr int n = 2 * d;
  using Delta = Eigen::Matrix<double, n, 1>;
  for (int i = 0; i < 16; ++i) {
    typename Geometry::Point p;
    for (int j = 0; j < Geometry::Dim; ++j)
      p[j] = std::sin((j + 1.1) * i) / (j + 1);
    factor.add(p, i % 2 == 0 ? 9 : 3);
  }
  using Tangent = typename Pose::TangentVector;
  const Pose second = Pose::Expmap(Tangent::LinSpaced(d, -0.15, 0.25));
  auto values = [&](const Delta& delta) {
    Values poses;
    poses.insert(9, Pose().retract(delta.template head<d>()));
    poses.insert(3, second.retract(delta.template tail<d>()));
    return poses;
  };
  auto cost = [&](const Delta& delta) { return factor.error(values(delta)); };
  const Delta zero = Delta::Zero();
  Matrix expected(n + 1, n + 1);
  expected.topLeftCorner(n, n) = numericalHessian<Delta>(cost, zero, 1e-4);
  expected.topRightCorner(n, 1) = -numericalGradient<Delta>(cost, zero);
  expected.bottomLeftCorner(1, n) = expected.topRightCorner(n, 1).transpose();
  expected(n, n) = 2 * cost(zero);
  return factor.linearize(values(zero))->augmentedInformation() - expected;
}
}  // namespace derivatives

// Check every block, the sign of the linear term and the constant.
TEST(SmartGeometryFactor, ExactLinearization) {
  for (const auto& factor :
       {Geometry3::Plane(2.5, false), Geometry3::Edge(2.5, false),
        Geometry3::PointClusterFactor(2.5, false)}) {
    CHECK(derivatives::discrepancy(*factor).isZero(1e-5));
  }
  CHECK(derivatives::discrepancy(*Geometry2::Line2D(2.5, false)).isZero(1e-5));
}

// Compare the compressed linearization against pointwise Jacobians. The
// principal directions of this box are the coordinate axes in reverse order.
TEST(SmartGeometryFactor, EliminateFrame) {
  const Pose3 first(Rot3::RzRyRx(0.2, -0.1, 0.4), Point3(1, -2, 3));
  const Pose3 second(Rot3::RzRyRx(-0.2, 0.3, -0.1), Point3(-1, 1, 2));
  Values poses;
  poses.insert(9, first);
  poses.insert(3, second);
  Matrix gauge(12, 6);
  gauge.topRows(6) = first.inverse().AdjointMap();
  gauge.bottomRows(6) = second.inverse().AdjointMap();
  for (const auto& factor : {Geometry3::Plane(8), Geometry3::Edge(8),
                             Geometry3::PointClusterFactor(8)}) {
    Geometry3 exact(factor->weights(), 8, false);
    const Eigen::Index d = static_cast<Eigen::Index>(factor->weights().sum());
    Matrix J = Matrix::Zero(8 * d, 12);
    Eigen::Index row = 0;
    for (double x : {-3., 3.}) {
      for (double y : {-2., 2.}) {
        for (Key key : {9, 3}) {
          const Pose3& pose = key == 9 ? first : second;
          const Point3 p = pose.transformTo(Point3(x, y, key == 9 ? 1 : -1));
          factor->add(p, key);
          exact.add(p, key);
          Matrix36 H;
          pose.transformFrom(p, H);
          J.block(row, key == 9 ? 0 : 6, d, 6) = H.bottomRows(d);
          row += d;
        }
      }
    }
    const Matrix frame = J * gauge;
    const Matrix reduced = J - frame * frame.colPivHouseholderQr().solve(J);
    const Matrix info = factor->linearize(poses)->augmentedInformation();
    const Matrix H = info.topLeftCorner(12, 12);
    CHECK(H.isApprox(reduced.transpose() * reduced, 1e-10));
    CHECK((H * gauge).isZero(1e-9));
    const Matrix raw = exact.linearize(poses)->augmentedInformation();
    CHECK((info.rightCols(1) - raw.rightCols(1)).isZero(1e-10));
  }
}

// Nonzero residuals must not constrain a common rotation or translation.
TEST(SmartGeometryFactor, LineGauge) {
  auto line = Geometry2::Line2D(3);
  const Pose2 second(2, -1, 0.3);
  Values poses;
  poses.insert(1, Pose2());
  poses.insert(2, second);
  for (int i = 0; i < 10; ++i) line->add(Point2(i, std::sin(i)), 1 + i % 2);
  Matrix gauge(6, 3);
  gauge.topRows(3).setIdentity();
  gauge.bottomRows(3) = second.inverse().AdjointMap();
  const Matrix H = line->linearize(poses)->information();
  CHECK((H * gauge).isZero(1e-9));
  CHECK(H.norm() > 0);
  CHECK(Eigen::SelfAdjointEigenSolver<Matrix>(H).eigenvalues().minCoeff() >=
        -1e-10);
}

// An empty factor has zero cost. A single pose can only contribute a constant.
TEST(SmartGeometryFactor, Constant) {
  Values poses;
  auto factor = Geometry3::PointClusterFactor();
  DOUBLES_EQUAL(0, factor->error(poses), 0);
  CHECK(factor->linearize(poses)->empty());
  poses.insert(1, Pose3());
  factor->add(Point3(-1, 0, 0), 1);
  factor->add(Point3(1, 0, 0), 1);
  const Matrix info = factor->linearize(poses)->augmentedInformation();
  CHECK(info.topRows(6).isZero());
  DOUBLES_EQUAL(1, info(6, 6), 1e-12);
}

// A line has two identical zero eigenvalues. Their weights are equal.
TEST(SmartGeometryFactor, RepeatedEigenvalues) {
  auto factor = Geometry3::Edge();
  Values poses;
  for (Key key : {1, 2}) {
    poses.insert(key, Pose3());
    factor->add(Point3(-1, 0, 0), key);
    factor->add(Point3(1, 0, 0), key);
  }
  const Matrix h = factor->linearize(poses)->information();
  CHECK(h.allFinite());
  CHECK(h(4, 4) > 0);
  CHECK(h(3, 3) < 1e-12);
}

// A clone owns independent moments for both existing and new pose keys.
TEST(SmartGeometryFactor, Clone) {
  auto factor = Geometry3::Plane();
  factor->add(Point3::Zero(), 1);
  auto copy = std::dynamic_pointer_cast<Geometry3>(factor->clone());
  CHECK(copy && factor->equals(*copy));
  copy->add(Point3(1, 2, 3), 1);
  CHECK(copy->size() == 1);
  CHECK(!factor->equals(*copy));
  copy->add(Point3::Zero(), 2);
  CHECK(copy->size() == 2);
  CHECK(copy->numPoints() == 3);
  CHECK(factor->size() == 1);
  CHECK(factor->numPoints() == 1);
}

// Reject invalid data before it enters the accumulated moments.
TEST(SmartGeometryFactor, InvalidInput) {
  CHECK_EXCEPTION(Geometry3::Plane(0), std::invalid_argument);
  CHECK_EXCEPTION(Geometry3{Vector3::Zero()}, std::invalid_argument);
  CHECK_EXCEPTION(Geometry3{Vector3(1, -1, 0)}, std::invalid_argument);
  auto factor = Geometry3::Plane();
  CHECK_EXCEPTION(
      factor->add(Point3(0, 0, std::numeric_limits<double>::infinity()), 1),
      std::invalid_argument);
  CHECK(factor->empty());
}

// Three perpendicular planes constrain the relative pose with one pose
// anchored.
TEST(SmartGeometryFactor, IncrementalUpdate) {
  NonlinearFactorGraph graph;
  graph.addPrior(0, Pose3(), noiseModel::Unit::Create(6));
  for (int axis = 0; axis < 3; ++axis) {
    auto plane = Geometry3::Plane(8);
    for (double a : {-1., 1.}) {
      for (double b : {-1., 1.}) {
        Point3 p = Point3::Zero();
        p[(axis + 1) % 3] = a;
        p[(axis + 2) % 3] = b;
        plane->add(p, 0);
        plane->add(p, 1);
      }
    }
    graph.add(plane);
  }
  Values poses;
  poses.insert(0, Pose3());
  poses.insert(1, Pose3(Rot3(), Point3(0.02, -0.01, 0.03)));
  ISAM2 solver;
  solver.update(graph, poses);
  CHECK(graph.error(solver.calculateEstimate()) < graph.error(poses) * 1e-3);
}

int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
