"""
GTSAM Copyright 2010-2026, Georgia Tech Research Corporation,
Atlanta, Georgia 30332-0415
All Rights Reserved

See LICENSE for the license information.

Unit tests for BetweenFactorUnit3.
"""

# pylint: disable=invalid-name, no-name-in-module, no-member

import unittest

import numpy as np

import gtsam
from gtsam.symbol_shorthand import M
from gtsam.utils.test_case import GtsamTestCase


def _values(key, unit3):
    values = gtsam.Values()
    values.insert(key, unit3)
    return values


class TestBetweenFactorUnit3(GtsamTestCase):
    """Calls the wrapped BetweenFactorUnit3 through Python."""

    def test_measured_accessor(self):
        """The measured rotation round-trips."""
        measured = gtsam.Rot3.Ypr(0.3, -0.2, 0.5)
        factor = gtsam.BetweenFactorUnit3(
            M(0), M(1), measured, gtsam.noiseModel.Isotropic.Sigma(2, 0.1))
        self.gtsamAssertEquals(factor.measured(), measured)

    def test_random_walk_pulls_toward_first_direction(self):
        """With an identity measurement the factor enforces p2 ~= p1."""
        p1 = gtsam.Unit3(np.array([0.3, -0.4, 0.8660254]))
        graph = gtsam.NonlinearFactorGraph()
        graph.add(
            gtsam.PriorFactorUnit3(
                M(0), p1, gtsam.noiseModel.Isotropic.Sigma(2, 0.01)))
        graph.add(
            gtsam.BetweenFactorUnit3(
                M(0), M(1), gtsam.Rot3(),
                gtsam.noiseModel.Isotropic.Sigma(2, 0.1)))

        values = gtsam.Values()
        values.insert(M(0), p1)
        values.insert(M(1), p1.retract(np.array([0.2, -0.1])))

        result = gtsam.LevenbergMarquardtOptimizer(
            graph, values, gtsam.LevenbergMarquardtParams()).optimize()
        np.testing.assert_allclose(result.atUnit3(M(1)).unitVector(),
                                   p1.unitVector(), atol=1e-6)

    def test_general_rotation(self):
        """The factor drives p2 to measured * p1."""
        p1 = gtsam.Unit3(np.array([0.1, -0.2, 0.8]))
        measured = gtsam.Rot3.Ypr(0.3, -0.2, 0.5)
        expected = measured.rotate(p1)

        graph = gtsam.NonlinearFactorGraph()
        graph.add(
            gtsam.PriorFactorUnit3(
                M(0), p1, gtsam.noiseModel.Isotropic.Sigma(2, 0.01)))
        graph.add(
            gtsam.BetweenFactorUnit3(
                M(0), M(1), measured,
                gtsam.noiseModel.Isotropic.Sigma(2, 0.1)))

        values = gtsam.Values()
        values.insert(M(0), p1)
        values.insert(M(1), p1)

        result = gtsam.LevenbergMarquardtOptimizer(
            graph, values, gtsam.LevenbergMarquardtParams()).optimize()
        np.testing.assert_allclose(result.atUnit3(M(1)).unitVector(),
                                   expected.unitVector(), atol=1e-6)


if __name__ == "__main__":
    unittest.main()
