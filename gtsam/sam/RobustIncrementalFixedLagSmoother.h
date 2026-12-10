/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    RobustIncrementalFixedLagSmoother.h
 * @brief   A riSAM-based fixed-lag smoother.
 *
 * @author  Dan McGann, Michael Kaess, Stephen Williams
 * @date    2026
 */

#pragma once

#include <gtsam/dllexport.h>
#include <gtsam/nonlinear/FixedLagSmoother.h>
#include <gtsam/sam/RISAM.h>

#include <functional>
#include <optional>
#include <set>

namespace gtsam {

/** Parameters of RobustIncrementalFixedLagSmoother */
struct RobustIncrementalFixedLagSmootherParams {
  /**
   * The riSAM parameters. By default it reuses the slots of removed factors,
   * since the smoother keeps removing factors as they leave the window.
   */
  RISAMParams risam;

  /**
   * In every update, eliminate the keys of the new factors and those at the
   * current timestamp last, so the newest states stay at the root of the Bayes
   * tree. Set it to false for the previous ordering, which only constrains the
   * marginalizable keys.
   */
  bool newestKeysLast = true;

  /// Default constructor enabling unused factor slot reuse.
  RobustIncrementalFixedLagSmootherParams() {
    risam.isam2Params.findUnusedFactorSlots = true;
  }

  /// Construct with the given riSAM parameters.
  explicit RobustIncrementalFixedLagSmootherParams(
      const RISAMParams& risamParams, bool newestKeysLast = true)
      : risam(risamParams), newestKeysLast(newestKeysLast) {}
};

/**
 * A riSAM-based fixed-lag smoother that combines FixedLagSmoother's sliding
 * window marginalization with RISAM's graduated non-convexity outlier rejection.
 */
class GTSAM_EXPORT RobustIncrementalFixedLagSmoother
    : public FixedLagSmoother {
 public:
  /// Typedef for a shared pointer to a RobustIncrementalFixedLagSmoother.
  typedef std::shared_ptr<RobustIncrementalFixedLagSmoother> shared_ptr;

  /// Configuration parameters for RobustIncrementalFixedLagSmoother.
  typedef RobustIncrementalFixedLagSmootherParams Parameters;

  /**
   * Constructor with the given riSAM parameters and default options.
   */
  explicit RobustIncrementalFixedLagSmoother(
      double smootherLag = 0.0,
      const RISAMParams& parameters = DefaultRISAMParams())
      : RobustIncrementalFixedLagSmoother(
            smootherLag, RobustIncrementalFixedLagSmootherParams(parameters)) {}

  /** Constructor with smoother parameters. */
  RobustIncrementalFixedLagSmoother(
      double smootherLag,
      const RobustIncrementalFixedLagSmootherParams& params)
      : FixedLagSmoother(smootherLag), risam_(params.risam), params_(params) {}

  /// Destructor.
  ~RobustIncrementalFixedLagSmoother() override = default;

  /** Print the smoother for debugging and testing (implementing Testable). */
  void print(const std::string& s = "RobustIncrementalFixedLagSmoother:\n",
             const KeyFormatter& keyFormatter =
                 DefaultKeyFormatter) const override;

  /** Check if two RobustIncrementalFixedLagSmoother objects are equal. */
  bool equals(const FixedLagSmoother& rhs, double tol = 1e-9) const override;

  /**
   * Add new factors, updating the solution, rejecting outliers via riSAM, and
   * marginalizing variables older than the smoother lag.
   *
   * Validation of @p factorsToRemove and @p timestamps is atomic: if either
   * fails, the smoother state is left unchanged.
   *
   * @throws std::out_of_range identifying a removal index outside the graph.
   * @throws std::invalid_argument if a key in @p timestamps has no value in
   * the smoother or in @p newTheta.
   */
  Result update(const NonlinearFactorGraph& newFactors = NonlinearFactorGraph(),
                const Values& newTheta = Values(),
                const KeyTimestampMap& timestamps = KeyTimestampMap(),
                const FactorIndices& factorsToRemove =
                    FactorIndices()) override;

  /**
   * Add new factors as in update(), and also change the persistent set of
   * retained keys and optionally pass extra GNC involved keys.
   *
   * @throws std::out_of_range identifying a removal index outside the graph.
   * @throws std::invalid_argument if a key in @p timestamps or @p keysToRetain
   * has no value in the smoother or in @p newTheta.
   */
  Result update(
      const NonlinearFactorGraph& newFactors, const Values& newTheta,
      const KeyTimestampMap& timestamps, const FactorIndices& factorsToRemove,
      const KeySet& keysToRetain, const KeySet& keysToRelease = KeySet(),
      const std::optional<std::set<Key>>& extraGncInvolvedKeys = std::nullopt);

  /// Compute an estimate from the incomplete linear delta.
  Values calculateEstimate() const override {
    return risam_.calculateEstimate();
  }

  /// Compute estimates for a set of variables only, one retract per key.
  Values calculateEstimate(const KeyVector& keys) const override {
    return risam_.calculateEstimate(keys);
  }

  /// Compute an estimate for a single variable.
  template <class VALUE>
  VALUE calculateEstimate(Key key) const {
    return risam_.calculateEstimate<VALUE>(key);
  }

  /// Return the current set of riSAM parameters.
  const RISAMParams& params() const { return risam_.params(); }

  /// Return the smoother parameters.
  const RobustIncrementalFixedLagSmootherParams& smootherParams() const {
    return params_;
  }

  /// Access the current set of factors.
  const NonlinearFactorGraph& getFactors() const {
    return risam_.getFactorsUnsafe();
  }

  /// Access the current linearization point.
  const Values& getLinearizationPoint() const {
    return risam_.getLinearizationPoint();
  }

  /// Access the current set of deltas to the linearization point.
  const VectorValues& getDelta() const { return risam_.getDelta(); }

  /// Calculate marginal covariance on given variable.
  Matrix marginalCovariance(Key key) const {
    return risam_.marginalCovariance(key);
  }

  /// Get results of latest riSAM update.
  const RISAM::UpdateResult& getRISAMResult() const { return risamResult_; }

  /// Get results of latest underlying iSAM2 update.
  const ISAM2Result& getISAM2Result() const {
    return risamResult_.isam2Result;
  }

  /// Get the RISAM object used for inference internally.
  const RISAM& getRISAM() const { return risam_; }

  /// Return the set of active graduated factor indices deemed outliers.
  std::set<size_t> getOutliers(double chiSquaredOutlierThreshold) const {
    return risam_.getOutliers(chiSquaredOutlierThreshold);
  }

 protected:
  /// Create default riSAM parameters for fixed-lag smoothing.
  static RISAMParams DefaultRISAMParams() {
    return RobustIncrementalFixedLagSmootherParams().risam;
  }

  /// Internal riSAM solver.
  RISAM risam_;

  /// Results of the latest riSAM update.
  RISAM::UpdateResult risamResult_;

  /// Smoother parameters.
  RobustIncrementalFixedLagSmootherParams params_;

  /// Shared body of both update() overloads.
  Result updateImpl(
      const NonlinearFactorGraph& newFactors, const Values& newTheta,
      const KeyTimestampMap& timestamps, const FactorIndices& factorsToRemove,
      const KeySet& keysToRetain, const KeySet& keysToRelease,
      const std::optional<std::set<Key>>& extraGncInvolvedKeys);

  /**
   * Fill in an iSAM2 ConstrainedKeys structure such that the marginalizable
   * keys are eliminated before all others and, if newestKeysLast is set, the
   * keys of the new factors and those at the current timestamp after all
   * others.
   */
  void createOrderingConstraints(
      const KeyVector& marginalizableKeys, const KeySet& newFactorKeys,
      double currentTimestamp, const std::function<bool(Key)>& isActive,
      std::optional<FastMap<Key, int>>& constrainedKeys) const;
};

}  // namespace gtsam
