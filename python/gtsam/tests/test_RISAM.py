"""
GTSAM Copyright 2010-2026, Georgia Tech Research Corporation,
Atlanta, Georgia 30332-0415
All Rights Reserved

See LICENSE for the license information.

Unit tests for RISAM, GraduatedNonlinearFactor, and
RobustIncrementalFixedLagSmoother.
"""

# pylint: disable=invalid-name, no-name-in-module, no-member

import math
import unittest

import numpy as np
from gtsam.utils.test_case import GtsamTestCase

import gtsam
from gtsam import symbol


class TestRISAM(GtsamTestCase):
    """Tests for RISAM and RobustIncrementalFixedLagSmoother in Python."""

    def test_risam_outlier_rejection(self):
        """Verify RISAM rejects gross outliers using GraduatedNonlinearFactor."""
        odo_noise = gtsam.noiseModel.Diagonal.Sigmas(
            np.array([0.05, 0.05, math.pi / 100.0]))
        br_noise = gtsam.noiseModel.Diagonal.Sigmas(
            np.array([math.pi / 100.0, 0.05]))

        c = gtsam.noiseModel.mEstimator.GemanMcClure.ShapeParameterFromInfluenceThreshold(
            0.1, 3, 0.95)
        robust_loss = gtsam.noiseModel.mEstimator.GemanMcClure.Create(
            c, gtsam.noiseModel.mEstimator.GemanMcClure.GradScheme.SCALE_INVARIANT)
        scheduler = gtsam.GraduationScheduler()

        dogleg = gtsam.ISAM2DoglegLineSearchParams()
        dogleg.setMinDelta(0.02)
        dogleg.setMaxDelta(1.0)
        dogleg.setStepSize(1.5)
        dogleg.setSufficientDecreaseCoeff(1e-3)
        dogleg.setVerbose(False)
        dogleg.setWildfireThreshold(1e-4)

        params = gtsam.RISAMParams()
        isam2_params = gtsam.ISAM2Params()
        isam2_params.setOptimizationParams(dogleg)
        params.isam2Params = isam2_params
        risam = gtsam.RISAM(params)

        x0 = symbol('x', 0)
        x1 = symbol('x', 1)
        l0 = symbol('l', 0)

        g0 = gtsam.NonlinearFactorGraph()
        g0.addPriorPose2(x0, gtsam.Pose2(0.0, 0.0, 0.0), odo_noise)
        v0 = gtsam.Values()
        v0.insert(x0, gtsam.Pose2(0.0, 0.0, 0.0))
        risam.update(g0, v0)

        g1 = gtsam.NonlinearFactorGraph()
        g1.push_back(
            gtsam.BetweenFactorPose2(x0, x1, gtsam.Pose2(1.0, 0.0, 0.0), odo_noise))
        g1.push_back(
            gtsam.GraduatedNonlinearFactor(
                gtsam.BearingRangeFactor2D(
                    x1, l0, gtsam.Rot2.fromAngle(math.pi / 2.0), 5.0, br_noise),
                robust_loss, scheduler))
        g1.push_back(
            gtsam.GraduatedNonlinearFactor(
                gtsam.BearingRangeFactor2D(
                    x1, l0, gtsam.Rot2.fromAngle(-1.0), 200.0, br_noise),
                robust_loss, scheduler))

        v1 = gtsam.Values()
        v1.insert(x1, gtsam.Pose2(1.0, 0.0, 0.0))
        v1.insert(l0, gtsam.Point2(1.0, 5.0))
        risam.update(g1, v1)

        est = risam.calculateEstimate()
        self.gtsamAssertEquals(gtsam.Pose2(1.0, 0.0, 0.0), est.atPose2(x1), 1e-2)
        self.gtsamAssertEquals(gtsam.Point2(1.0, 5.0), est.atPoint2(l0), 1e-2)
        self.assertEqual(len(risam.getOutliers(0.95)), 1)

    def test_robust_incremental_fixed_lag_smoother(self):
        """Verify RobustIncrementalFixedLagSmoother sliding window + outliers."""
        odo_noise = gtsam.noiseModel.Diagonal.Sigmas(
            np.array([0.05, 0.05, math.pi / 100.0]))
        br_noise = gtsam.noiseModel.Diagonal.Sigmas(
            np.array([math.pi / 100.0, 0.05]))

        c = gtsam.noiseModel.mEstimator.GemanMcClure.ShapeParameterFromInfluenceThreshold(
            0.1, 3, 0.95)
        robust_loss = gtsam.noiseModel.mEstimator.GemanMcClure.Create(
            c, gtsam.noiseModel.mEstimator.GemanMcClure.GradScheme.SCALE_INVARIANT)
        scheduler = gtsam.GraduationScheduler()

        dogleg = gtsam.ISAM2DoglegLineSearchParams()
        dogleg.setMinDelta(0.02)
        dogleg.setMaxDelta(1.0)
        dogleg.setStepSize(1.5)
        dogleg.setSufficientDecreaseCoeff(1e-3)
        dogleg.setVerbose(False)
        dogleg.setWildfireThreshold(1e-4)

        risam_params = gtsam.RISAMParams()
        isam2_params = gtsam.ISAM2Params()
        isam2_params.setOptimizationParams(dogleg)
        risam_params.isam2Params = isam2_params
        risam_params.isam2Params.findUnusedFactorSlots = True

        smoother = gtsam.RobustIncrementalFixedLagSmoother(3.0, risam_params)

        l0 = symbol('l', 0)
        landmark = gtsam.Point2(2.0, 3.0)

        for k in range(7):
            new_factors = gtsam.NonlinearFactorGraph()
            new_theta = gtsam.Values()
            timestamps = {}

            xk = symbol('x', k)
            true_pose = gtsam.Pose2(float(k), 0.0, 0.0)
            new_theta.insert(xk, gtsam.Pose2(float(k) + 0.02, -0.02, 0.01))
            timestamps[xk] = float(k)

            if k == 0:
                new_factors.addPriorPose2(xk, gtsam.Pose2(0.0, 0.0, 0.0), odo_noise)
                new_theta.insert(l0, landmark)
                timestamps[l0] = 0.0
            else:
                new_factors.push_back(
                    gtsam.BetweenFactorPose2(
                        symbol('x', k - 1), xk, gtsam.Pose2(1.0, 0.0, 0.0),
                        odo_noise))
                timestamps[l0] = float(k)

            bearing = true_pose.bearing(landmark)
            rng = true_pose.range(landmark)
            new_factors.push_back(
                gtsam.GraduatedNonlinearFactor(
                    gtsam.BearingRangeFactor2D(xk, l0, bearing, rng, br_noise),
                    robust_loss, scheduler))

            if k in (1, 5):
                new_factors.push_back(
                    gtsam.GraduatedNonlinearFactor(
                        gtsam.BearingRangeFactor2D(
                            xk, l0, gtsam.Rot2.fromAngle(-1.2), 200.0, br_noise),
                        robust_loss, scheduler))

            smoother.update(new_factors, new_theta, timestamps)

        est = smoother.calculateEstimate()
        self.assertFalse(est.exists(symbol('x', 0)))
        self.assertFalse(est.exists(symbol('x', 1)))
        self.assertFalse(est.exists(symbol('x', 2)))
        for k in range(3, 7):
            xk = symbol('x', k)
            self.assertTrue(est.exists(xk))
            self.gtsamAssertEquals(
                gtsam.Pose2(float(k), 0.0, 0.0),
                smoother.calculateEstimatePose2(xk), 0.05)

        self.gtsamAssertEquals(landmark, smoother.calculateEstimatePoint2(l0), 0.05)
        self.assertEqual(len(smoother.getOutliers(0.95)), 1)
        self.assertEqual(smoother.marginalCovariance(symbol('x', 6)).shape, (3, 3))
        self.assertTrue(smoother.equals(smoother))


if __name__ == "__main__":
    unittest.main()
