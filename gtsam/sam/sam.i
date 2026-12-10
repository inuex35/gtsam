//*************************************************************************
// sam
//*************************************************************************

namespace gtsam {

#include <gtsam/geometry/Cal3Bundler.h>
#include <gtsam/geometry/Cal3DS2.h>
#include <gtsam/geometry/Cal3_S2.h>
#include <gtsam/geometry/Cal3f.h>
#include <gtsam/geometry/CalibratedCamera.h>
#include <gtsam/geometry/EssentialMatrix.h>
#include <gtsam/geometry/FundamentalMatrix.h>
#include <gtsam/geometry/Gal3.h>
#include <gtsam/geometry/PinholeCamera.h>
#include <gtsam/geometry/Point2.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/Pose2.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/Rot2.h>
#include <gtsam/geometry/Rot3.h>
#include <gtsam/geometry/SL4.h>
#include <gtsam/geometry/Similarity2.h>
#include <gtsam/geometry/Similarity3.h>
#include <gtsam/navigation/ImuBias.h>
#include <gtsam/navigation/NavState.h>

// #####

#include <gtsam/sam/RangeFactor.h>
template <POSE, POINT>
virtual class RangeFactor : gtsam::NoiseModelFactor {
  RangeFactor(gtsam::Key key1, gtsam::Key key2, double measured,
              const gtsam::noiseModel::Base* noiseModel);

  // enabling serialization functionality
  void serialize() const;

  const double& measured() const;
};

// between points:
typedef gtsam::RangeFactor<gtsam::Point2, gtsam::Point2> RangeFactor2;
typedef gtsam::RangeFactor<gtsam::Point3, gtsam::Point3> RangeFactor3;

// between pose and point:
typedef gtsam::RangeFactor<gtsam::Pose2, gtsam::Point2> RangeFactor2D;
typedef gtsam::RangeFactor<gtsam::Pose2, gtsam::Pose2> RangeFactorPose2;

// between poses:
typedef gtsam::RangeFactor<gtsam::Pose3, gtsam::Point3> RangeFactor3D;
typedef gtsam::RangeFactor<gtsam::Pose3, gtsam::Pose3> RangeFactorPose3;

// more specialized types:
typedef gtsam::RangeFactor<gtsam::CalibratedCamera, gtsam::Point3>
    RangeFactorCalibratedCameraPoint;
typedef gtsam::RangeFactor<gtsam::PinholeCamera<gtsam::Cal3_S2>, gtsam::Point3>
    RangeFactorSimpleCameraPoint;
typedef gtsam::RangeFactor<gtsam::CalibratedCamera, gtsam::CalibratedCamera>
    RangeFactorCalibratedCamera;
typedef gtsam::RangeFactor<gtsam::PinholeCamera<gtsam::Cal3_S2>,
                           gtsam::PinholeCamera<gtsam::Cal3_S2>>
    RangeFactorSimpleCamera;

#include <gtsam/sam/RangeFactor.h>
template <POSE, POINT>
virtual class RangeFactorWithTransform : gtsam::NoiseModelFactor {
  RangeFactorWithTransform(gtsam::Key key1, gtsam::Key key2, double measured,
                           const gtsam::noiseModel::Base* noiseModel,
                           const POSE& body_T_sensor);

  // enabling serialization functionality
  void serialize() const;

  // Use `double` instead of template since that is all we need.
  const double& measured() const;
};

typedef gtsam::RangeFactorWithTransform<gtsam::Pose2, gtsam::Point2>
    RangeFactorWithTransform2D;
typedef gtsam::RangeFactorWithTransform<gtsam::Pose3, gtsam::Point3>
    RangeFactorWithTransform3D;
typedef gtsam::RangeFactorWithTransform<gtsam::Pose2, gtsam::Pose2>
    RangeFactorWithTransformPose2;
typedef gtsam::RangeFactorWithTransform<gtsam::Pose3, gtsam::Pose3>
    RangeFactorWithTransformPose3;

#include <gtsam/sam/RangeFactor.h>
template <POSE, POINT>
virtual class RangeFactorWithTransformBias : gtsam::NoiseModelFactor {
  RangeFactorWithTransformBias(gtsam::Key key1, gtsam::Key key2,
                               gtsam::Key key3, double measured,
                               const gtsam::noiseModel::Base* noiseModel,
                               const POSE& body_T_sensor);

  // enabling serialization functionality
  void serialize() const;

  const double& measured() const;
};

typedef gtsam::RangeFactorWithTransformBias<gtsam::Pose2, gtsam::Point2>
    RangeFactorWithTransformBias2D;
typedef gtsam::RangeFactorWithTransformBias<gtsam::Pose3, gtsam::Point3>
    RangeFactorWithTransformBias3D;

#include <gtsam/sam/BearingFactor.h>
template <POSE, POINT, BEARING>
virtual class BearingFactor : gtsam::NoiseModelFactor {
  BearingFactor(gtsam::Key key1, gtsam::Key key2, const BEARING& measured,
                const gtsam::noiseModel::Base* noiseModel);

  // enabling serialization functionality
  void serialize() const;

  const BEARING& measured() const;
};

typedef gtsam::BearingFactor<gtsam::Pose2, gtsam::Point2, gtsam::Rot2>
    BearingFactor2D;
typedef gtsam::BearingFactor<gtsam::Pose3, gtsam::Point3, gtsam::Unit3>
    BearingFactor3D;
typedef gtsam::BearingFactor<gtsam::Pose2, gtsam::Pose2, gtsam::Rot2>
    BearingFactorPose2;

#include <gtsam/sam/BearingRangeFactor.h>
template <POSE, POINT, BEARING, RANGE>
virtual class BearingRangeFactor : gtsam::NoiseModelFactor {
  BearingRangeFactor(gtsam::Key poseKey, gtsam::Key pointKey,
                     const BEARING& measuredBearing, const RANGE& measuredRange,
                     const gtsam::noiseModel::Base* noiseModel);

  const gtsam::BearingRange<POSE, POINT, BEARING, RANGE>& measured() const;

  // enabling serialization functionality
  void serialize() const;
};

typedef gtsam::BearingRangeFactor<gtsam::Pose2, gtsam::Point2, gtsam::Rot2,
                                  double>
    BearingRangeFactor2D;
typedef gtsam::BearingRangeFactor<gtsam::Pose2, gtsam::Pose2, gtsam::Rot2,
                                  double>
    BearingRangeFactorPose2;
typedef gtsam::BearingRangeFactor<gtsam::Pose3, gtsam::Point3, gtsam::Unit3,
                                  double>
    BearingRangeFactor3D;
typedef gtsam::BearingRangeFactor<gtsam::Pose3, gtsam::Pose3, gtsam::Unit3,
                                  double>
    BearingRangeFactorPose3;

#include <gtsam/sam/QuadraticRangeFactor.h>
// Quadratic range measurement for certifiable range-aided SLAM, with d = 2 or
// 3. The auxiliary direction is a Rot2 in 2D and a Unit3 in 3D, `range` is the
// measured distance and `weight` is the measurement precision nu.
template <d = {2, 3}>
virtual class QuadraticRangeFactor : gtsam::NoiseModelFactor {
  QuadraticRangeFactor(gtsam::Key translationKey, gtsam::Key targetKey,
                       gtsam::Key unitVectorKey, double range, double weight);

  double range() const;
  double weight() const;
};

#include <gtsam/sam/RISAMGraduationScheduler.h>
class GraduationScheduler {
  GraduationScheduler();

  double muInit() const;
  double updateMu(const double& mu, const double& residual,
                  const size_t& updateCount) const;
  double updateMuInit(const double& muInit, const bool isInlier) const;
  bool isMuConverged(const double& mu) const;

  static double MuUpdateMcGann2023(const double& mu, const double& residual,
                                   const size_t& updateCount);
  static double MuUpdateStable(const double& mu, const double& residual,
                               const size_t& updateCount);
};

#include <gtsam/sam/RISAMGraduatedFactor.h>
virtual class GraduatedNonlinearFactor : gtsam::NonlinearFactor {
  GraduatedNonlinearFactor(const gtsam::NonlinearFactor* factor,
                           const gtsam::noiseModel::mEstimator::Base* loss);
  GraduatedNonlinearFactor(const gtsam::NonlinearFactor* factor,
                           const gtsam::noiseModel::mEstimator::Base* loss,
                           const gtsam::GraduationScheduler* scheduler);

  double residual(const gtsam::Values& currentEstimate) const;
  double robustLoss(const gtsam::Values& currentEstimate) const;
  gtsam::NonlinearFactor* cloneUngraduated() const;
  gtsam::NonlinearFactor* factor() const;
};

#include <gtsam/sam/RISAM.h>
class RISAMParams {
  RISAMParams();
  RISAMParams(gtsam::ISAM2Params isam2Params);
  RISAMParams(gtsam::ISAM2Params isam2Params, bool incrementOutlierMu,
              double outlierMuChiSquaredUpperBound,
              double outlierMuChiSquaredLowerBound,
              double outlierMuAverageVariableConvergenceThreshold,
              size_t numberExtraIterations);

  gtsam::ISAM2Params isam2Params;
  bool incrementOutlierMu;
  double outlierMuChiSquaredUpperBound;
  double outlierMuChiSquaredLowerBound;
  double outlierMuAverageVariableConvergenceThreshold;
  size_t numberExtraIterations;
};

class RISAMUpdateResult {
  RISAMUpdateResult();

  gtsam::ISAM2Result isam2Result;
  std::set<gtsam::Key> involvedVariables;
  std::set<gtsam::Key> affectedVariables;
  std::set<size_t> convexifiedFactors;
};

class RISAM {
  RISAM();
  RISAM(const gtsam::RISAMParams& params);

  gtsam::RISAMUpdateResult update(
      const gtsam::NonlinearFactorGraph& newFactors =
          gtsam::NonlinearFactorGraph(),
      const gtsam::Values& newTheta = gtsam::Values(),
      const std::optional<std::set<gtsam::Key>> extraGncInvolvedKeys =
          std::nullopt,
      const gtsam::FactorIndices& removeFactorIndices = gtsam::FactorIndices(),
      const std::optional<gtsam::KeyGroupMap>& constrainedKeys = std::nullopt,
      const std::optional<gtsam::KeyList>& noRelinKeys = std::nullopt,
      const std::optional<gtsam::KeyList>& extraReelimKeys = std::nullopt,
      bool force_relinearize = false);

  gtsam::RISAMUpdateResult update(
      const gtsam::NonlinearFactorGraph& newFactors,
      const gtsam::Values& newTheta,
      const std::optional<std::set<gtsam::Key>> extraGncInvolvedKeys,
      const gtsam::ISAM2UpdateParams& updateParams);

  gtsam::Values calculateEstimate() const;
  gtsam::Values calculateEstimate(const gtsam::KeyVector& keys) const;

  template <VALUE = {double,
                     gtsam::Point2,
                     gtsam::Rot2,
                     gtsam::Pose2,
                     gtsam::Point3,
                     gtsam::Gal3,
                     gtsam::Rot3,
                     gtsam::Pose3,
                     gtsam::NavState,
                     gtsam::SL4,
                     gtsam::Similarity2,
                     gtsam::Similarity3,
                     gtsam::Cal3_S2,
                     gtsam::Cal3DS2,
                     gtsam::Cal3f,
                     gtsam::Cal3Bundler,
                     gtsam::imuBias::ConstantBias,
                     gtsam::EssentialMatrix,
                     gtsam::FundamentalMatrix,
                     gtsam::SimpleFundamentalMatrix}>
  VALUE calculateEstimate(gtsam::Key key) const;

  bool valueExists(gtsam::Key key) const;
  const gtsam::VariableIndex& getVariableIndex() const;
  const gtsam::Values& getLinearizationPoint() const;
  const gtsam::VectorValues& getDelta() const;
  gtsam::Matrix marginalCovariance(gtsam::Key key) const;
  const gtsam::RISAMParams& params() const;
  const gtsam::ISAM2& getISAM2() const;
  const gtsam::NonlinearFactorGraph& getFactorsUnsafe() const;
  std::set<size_t> getOutliers(double chiSquaredOutlierThreshold) const;
  bool equals(const gtsam::RISAM& other, double tol = 1e-9) const;
  std::pair<gtsam::FactorIndices, gtsam::FactorIndices>
  marginalizeLeavesWithIndices(const gtsam::KeyList& leafKeys);
};

#include <gtsam/sam/RobustIncrementalFixedLagSmoother.h>
class RobustIncrementalFixedLagSmootherParams {
  RobustIncrementalFixedLagSmootherParams();
  RobustIncrementalFixedLagSmootherParams(const gtsam::RISAMParams& risamParams,
                                          bool newestKeysLast = true);

  gtsam::RISAMParams risam;
  bool newestKeysLast;
};

virtual class RobustIncrementalFixedLagSmoother : gtsam::FixedLagSmoother {
  RobustIncrementalFixedLagSmoother();
  RobustIncrementalFixedLagSmoother(double smootherLag);
  RobustIncrementalFixedLagSmoother(double smootherLag,
                                    const gtsam::RISAMParams& parameters);
  RobustIncrementalFixedLagSmoother(
      double smootherLag,
      const gtsam::RobustIncrementalFixedLagSmootherParams& params);

  gtsam::Matrix marginalCovariance(gtsam::Key key) const;
  const gtsam::RISAMParams& params() const;
  const gtsam::RobustIncrementalFixedLagSmootherParams& smootherParams() const;

  const gtsam::NonlinearFactorGraph& getFactors() const;
  const gtsam::Values& getLinearizationPoint() const;
  const gtsam::VectorValues& getDelta() const;
  const gtsam::RISAM& getRISAM() const;
  const gtsam::RISAMUpdateResult& getRISAMResult() const;
  const gtsam::ISAM2Result& getISAM2Result() const;
  std::set<size_t> getOutliers(double chiSquaredOutlierThreshold) const;

  gtsam::FixedLagSmootherResult update(
      const gtsam::NonlinearFactorGraph& newFactors =
          gtsam::NonlinearFactorGraph(),
      const gtsam::Values& newTheta = gtsam::Values(),
      const gtsam::FixedLagSmootherKeyTimestampMap& timestamps =
          gtsam::FixedLagSmootherKeyTimestampMap(),
      const gtsam::FactorIndices& factorsToRemove = gtsam::FactorIndices());

  gtsam::FixedLagSmootherResult update(
      const gtsam::NonlinearFactorGraph& newFactors,
      const gtsam::Values& newTheta,
      const gtsam::FixedLagSmootherKeyTimestampMap& timestamps,
      const gtsam::FactorIndices& factorsToRemove,
      const gtsam::KeySet& keysToRetain,
      const gtsam::KeySet& keysToRelease = gtsam::KeySet(),
      const std::optional<std::set<gtsam::Key>>& extraGncInvolvedKeys =
          std::nullopt);

  template <VALUE = {double,
                     gtsam::Point2,
                     gtsam::Rot2,
                     gtsam::Pose2,
                     gtsam::Point3,
                     gtsam::Gal3,
                     gtsam::Rot3,
                     gtsam::Pose3,
                     gtsam::NavState,
                     gtsam::SL4,
                     gtsam::Similarity2,
                     gtsam::Similarity3,
                     gtsam::Cal3_S2,
                     gtsam::Cal3DS2,
                     gtsam::Cal3f,
                     gtsam::Cal3Bundler,
                     gtsam::imuBias::ConstantBias,
                     gtsam::EssentialMatrix,
                     gtsam::FundamentalMatrix,
                     gtsam::SimpleFundamentalMatrix}>
  VALUE calculateEstimate(gtsam::Key key) const;
};

}  // namespace gtsam
