/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    testRobustIncrementalFixedLagSmoother.cpp
 * @brief   Unit tests for RobustIncrementalFixedLagSmoother
 * @author  Dan McGann
 * @date    2026
 */

#include <CppUnitLite/TestHarness.h>
#include <gtsam/geometry/Point2.h>
#include <gtsam/geometry/Pose2.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/IncrementalFixedLagSmoother.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/sam/BearingRangeFactor.h>
#include <gtsam/sam/RobustIncrementalFixedLagSmoother.h>
#include <gtsam/slam/BetweenFactor.h>

#include <stdexcept>

using namespace std;
using namespace gtsam;

/* ************************************************************************* */
namespace robust_fixed_lag_fixture {

using GMLoss = noiseModel::mEstimator::GemanMcClure;
using GradSch = GraduationScheduler;

SharedDiagonal MakeOdoNoise() {
  return noiseModel::Diagonal::Sigmas(
      (Vector(3) << 0.05, 0.05, M_PI / 100.0).finished());
}

SharedDiagonal MakeBrNoise() {
  return noiseModel::Diagonal::Sigmas(
      (Vector(2) << M_PI / 100.0, 0.05).finished());
}

// Verifies that on an inlier-only problem RobustIncrementalFixedLagSmoother
// matches IncrementalFixedLagSmoother.
TEST(RobustIncrementalFixedLagSmoother, InlierEquivalence) {
  const double lag = 2.0;
  IncrementalFixedLagSmoother ifls(lag);
  RobustIncrementalFixedLagSmoother rifls(lag);
  const SharedDiagonal odoNoise = MakeOdoNoise();

  for (size_t k = 0; k < 6; ++k) {
    NonlinearFactorGraph newFactors;
    Values newTheta;
    FixedLagSmoother::KeyTimestampMap timestamps;
    const Key xk = Symbol('x', k);
    newTheta.insert(xk, Pose2(static_cast<double>(k) + 0.05, -0.02, 0.01));
    timestamps[xk] = static_cast<double>(k);

    if (k == 0) {
      newFactors.addPrior(xk, Pose2(0.0, 0.0, 0.0), odoNoise);
    } else {
      newFactors.emplace_shared<BetweenFactor<Pose2>>(
          Symbol('x', k - 1), xk, Pose2(1.0, 0.0, 0.0), odoNoise);
    }

    ifls.update(newFactors, newTheta, timestamps);
    rifls.update(newFactors, newTheta, timestamps);
  }

  const Values expected = ifls.calculateEstimate();
  const Values actual = rifls.calculateEstimate();
  CHECK(assert_equal(expected, actual, 1e-6));
}

// Verifies sliding-window SLAM with graduated factors and gross outliers,
// including marginalization of poses that had outlier measurements.
TEST(RobustIncrementalFixedLagSmoother, SlidingWindowWithOutliers) {
  const double lag = 3.0;
  const SharedDiagonal odoNoise = MakeOdoNoise();
  const SharedDiagonal brNoise = MakeBrNoise();

  GMLoss::shared_ptr robustLoss =
      GMLoss::Create(GMLoss::ShapeParameterFromInfluenceThreshold(0.1, 3, 0.95),
                     GMLoss::GradScheme::SCALE_INVARIANT);
  GradSch::shared_ptr scheduler = std::make_shared<GradSch>();
  auto makeGraduatedBR =
      RISAM::MakeGraduated<BearingRangeFactor<Pose2, Point2>>(robustLoss,
                                                              scheduler);

  RISAMParams risamParams;
  risamParams.isam2Params = ISAM2Params(
      ISAM2DoglegLineSearchParams(0.02, 1.0, 1.5, 1e-3, false, 1e-4));
  risamParams.isam2Params.findUnusedFactorSlots = true;
  RobustIncrementalFixedLagSmoother smoother(lag, risamParams);
  NonlinearFactorGraph fullInlierGraph;
  Values fullInit;

  const Key l0 = Symbol('l', 0);
  const Point2 landmark(2.0, 3.0);

  for (size_t k = 0; k < 7; ++k) {
    NonlinearFactorGraph newFactors;
    Values newTheta;
    FixedLagSmoother::KeyTimestampMap timestamps;
    const Key xk = Symbol('x', k);
    const Pose2 truePose(static_cast<double>(k), 0.0, 0.0);

    newTheta.insert(xk, Pose2(truePose.x() + 0.02, -0.02, 0.01));
    fullInit.insert(xk, Pose2(truePose.x() + 0.02, -0.02, 0.01));
    timestamps[xk] = static_cast<double>(k);

    if (k == 0) {
      newFactors.addPrior(xk, Pose2(0.0, 0.0, 0.0), odoNoise);
      fullInlierGraph.addPrior(xk, Pose2(0.0, 0.0, 0.0), odoNoise);

      newTheta.insert(l0, landmark);
      fullInit.insert(l0, landmark);
      timestamps[l0] = 0.0;
    } else {
      newFactors.emplace_shared<BetweenFactor<Pose2>>(
          Symbol('x', k - 1), xk, Pose2(1.0, 0.0, 0.0), odoNoise);
      fullInlierGraph.emplace_shared<BetweenFactor<Pose2>>(
          Symbol('x', k - 1), xk, Pose2(1.0, 0.0, 0.0), odoNoise);
      // Keep landmark timestamp current so it remains in the window.
      timestamps[l0] = static_cast<double>(k);
    }

    // Inlier bearing-range measurement to l0.
    const Rot2 bearing = truePose.bearing(landmark);
    const double range = truePose.range(landmark);
    auto inlierBR = makeGraduatedBR(xk, l0, bearing, range, brNoise);
    newFactors.push_back(inlierBR);
    fullInlierGraph.emplace_shared<BearingRangeFactor<Pose2, Point2>>(
        xk, l0, bearing, range, brNoise);

    // Inject gross outliers at k = 1 (later marginalized) and k = 5 (active).
    if (k == 1 || k == 5) {
      newFactors.push_back(
          makeGraduatedBR(xk, l0, Rot2::fromAngle(-1.2), 200.0, brNoise));
    }

    smoother.update(newFactors, newTheta, timestamps);
  }

  const Values batch =
      LevenbergMarquardtOptimizer(fullInlierGraph, fullInit).optimize();
  const Values est = smoother.calculateEstimate();

  // Poses 0, 1, 2 should have been marginalized out (timestamp < 6 - 3 = 3).
  CHECK(!est.exists(Symbol('x', 0)));
  CHECK(!est.exists(Symbol('x', 1)));
  CHECK(!est.exists(Symbol('x', 2)));
  for (size_t k = 3; k < 7; ++k) {
    const Key xk = Symbol('x', k);
    CHECK(est.exists(xk));
    CHECK(assert_equal(batch.at<Pose2>(xk), est.at<Pose2>(xk), 0.05));
  }
  CHECK(assert_equal(batch.at<Point2>(l0), est.at<Point2>(l0), 0.05));
  CHECK(1 == smoother.getOutliers(0.95).size());
}

// Verifies retain/release keeps a key in the window until released.
TEST(RobustIncrementalFixedLagSmoother, RetainAndRelease) {
  RobustIncrementalFixedLagSmoother smoother(1.0);
  const SharedDiagonal odoNoise = MakeOdoNoise();

  const Key x0 = Symbol('x', 0);
  const Key x1 = Symbol('x', 1);
  const Key x2 = Symbol('x', 2);

  NonlinearFactorGraph g0;
  g0.addPrior(x0, Pose2(0.0, 0.0, 0.0), odoNoise);
  Values v0;
  v0.insert(x0, Pose2(0.0, 0.0, 0.0));
  smoother.update(g0, v0, {{x0, 0.0}}, {}, KeySet{x0});

  NonlinearFactorGraph g1;
  g1.emplace_shared<BetweenFactor<Pose2>>(x0, x1, Pose2(1.0, 0.0, 0.0),
                                          odoNoise);
  Values v1;
  v1.insert(x1, Pose2(1.0, 0.0, 0.0));
  smoother.update(g1, v1, {{x1, 2.0}});
  CHECK(smoother.calculateEstimate().exists(x0));

  NonlinearFactorGraph g2;
  g2.emplace_shared<BetweenFactor<Pose2>>(x1, x2, Pose2(1.0, 0.0, 0.0),
                                          odoNoise);
  Values v2;
  v2.insert(x2, Pose2(2.0, 0.0, 0.0));
  smoother.update(g2, v2, {{x2, 3.0}}, {}, KeySet(), KeySet{x0});
  CHECK(!smoother.calculateEstimate().exists(x0));
  CHECK(smoother.calculateEstimate().exists(x1));
  CHECK(smoother.calculateEstimate().exists(x2));
}

// Verifies atomic validation of removal indices, timestamps, and retained keys.
TEST(RobustIncrementalFixedLagSmoother, AtomicValidationAndAccessors) {
  RobustIncrementalFixedLagSmoother smoother(2.0);
  const SharedDiagonal odoNoise = MakeOdoNoise();
  const Key x0 = Symbol('x', 0);

  NonlinearFactorGraph g0;
  g0.addPrior(x0, Pose2(0.0, 0.0, 0.0), odoNoise);
  Values v0;
  v0.insert(x0, Pose2(0.0, 0.0, 0.0));
  smoother.update(g0, v0, {{x0, 0.0}});

  // Invalid factor removal index throws std::out_of_range.
  bool threwOutOfRange = false;
  try {
    smoother.update(NonlinearFactorGraph(), Values(), {{x0, 1.0}}, {99});
  } catch (const std::out_of_range&) {
    threwOutOfRange = true;
  }
  CHECK(threwOutOfRange);
  CHECK(assert_equal(0.0, smoother.timestamps().at(x0)));

  // Unknown timestamp key throws std::invalid_argument.
  bool threwInvalidTimestamp = false;
  try {
    smoother.update(NonlinearFactorGraph(), Values(), {{Symbol('x', 99), 1.0}});
  } catch (const std::invalid_argument&) {
    threwInvalidTimestamp = true;
  }
  CHECK(threwInvalidTimestamp);

  // Unknown retained key throws std::invalid_argument.
  bool threwInvalidRetain = false;
  try {
    smoother.update(NonlinearFactorGraph(), Values(), {}, {},
                    KeySet{Symbol('x', 99)});
  } catch (const std::invalid_argument&) {
    threwInvalidRetain = true;
  }
  CHECK(threwInvalidRetain);

  // Accessors.
  CHECK(assert_equal(Pose2(0.0, 0.0, 0.0),
                     smoother.calculateEstimate<Pose2>(x0), 1e-6));
  CHECK(assert_equal(Pose2(0.0, 0.0, 0.0),
                     smoother.calculateEstimate(KeyVector{x0}).at<Pose2>(x0),
                     1e-6));
  CHECK(smoother.marginalCovariance(x0).rows() == 3);
  CHECK(smoother.equals(smoother));
}

}  // namespace robust_fixed_lag_fixture
/* ************************************************************************* */

int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
