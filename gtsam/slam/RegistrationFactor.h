/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file RegistrationFactor.h
 * @brief Batch registration of fixed 3D point correspondences.
 * @author inuex35
 */
#pragma once

#include <gtsam/base/Testable.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

#if GTSAM_ENABLE_BOOST_SERIALIZATION
#include <gtsam/base/MatrixSerialization.h>
#include <boost/serialization/vector.hpp>
#endif

#include <vector>

namespace gtsam {

/**
 * Registers a source frame to a variable or fixed target frame.
 * Without calibration, the pose keys map the sensor frames into world
 * coordinates. With a fixed or keyed body_P_sensor, they instead represent
 * body poses; both sensor poses are composed with the same extrinsic.
 * A known target pose always describes the target point-cloud frame.
 * Each match contributes
 * 0.5 * r' W r with r = target_T_source * source - target. The caller supplies
 * matches and target-frame weights, which stay fixed across linearizations.
 * No correspondence search or covariance update takes place in this factor.
 * Small negative eigenvalues within the numerical tolerance are projected to
 * zero; indefinite information outside that tolerance is rejected.
 */
class GTSAM_EXPORT RegistrationFactor : public NonlinearFactor {
 public:
  /// Target and source points in key order, with a positive semidefinite
  /// weight.
  struct Correspondence {
    Point3 target;                              ///< Point in the target frame.
    Point3 source;                              ///< Point in the source frame.
    Matrix3 information = Matrix3::Identity();  ///< Weight in the target frame.

#if GTSAM_ENABLE_BOOST_SERIALIZATION
   private:
    friend class boost::serialization::access;
    template <class Archive>
    void serialize(Archive& ar, const unsigned int /*version*/) {
      ar & BOOST_SERIALIZATION_NVP(target);
      ar & BOOST_SERIALIZATION_NVP(source);
      ar & BOOST_SERIALIZATION_NVP(information);
    }
#endif
  };

  /// Ordered batch of matches.
  using Correspondences = std::vector<Correspondence>;

  /**
   * Register two variable poses.
   * @param targetKey Key of world_T_target.
   * @param sourceKey Key of world_T_source.
   * @param correspondences Nonempty batch of finite matches.
   * @throws std::invalid_argument for equal keys, empty or nonfinite data,
   * or information matrices that are not symmetric positive semidefinite.
   */
  RegistrationFactor(Key targetKey, Key sourceKey,
                     Correspondences correspondences);

  /**
   * Register a variable source pose to a known target pose.
   * @param fixedTargetPose Constant world_T_target.
   * @param sourceKey Key of world_T_source.
   * @param correspondences Nonempty batch of finite matches.
   * @throws std::invalid_argument for empty or nonfinite matches or information
   * matrices that are not symmetric positive semidefinite.
   */
  RegistrationFactor(const Pose3& fixedTargetPose, Key sourceKey,
                     Correspondences correspondences);

  /** Register two body poses with a known shared sensor mounting pose. */
  RegistrationFactor(Key targetKey, Key sourceKey,
                     Correspondences correspondences,
                     const Pose3& body_P_sensor);

  /** Register two body poses while estimating their shared mounting pose. */
  RegistrationFactor(Key targetKey, Key sourceKey,
                     Correspondences correspondences, Key sensorFrameKey);

  /** Register a body pose to a known target point-cloud pose. */
  RegistrationFactor(const Pose3& fixedTargetPose, Key sourceKey,
                     Correspondences correspondences,
                     const Pose3& body_P_sensor);

  /** Register to a known target while estimating the sensor mounting pose. */
  RegistrationFactor(const Pose3& fixedTargetPose, Key sourceKey,
                     Correspondences correspondences, Key sensorFrameKey);

  /// Return the number of residual coordinates before weighting.
  size_t dim() const override { return 3 * correspondences_.size(); }

  /// Evaluate the sum of weighted squared distances divided by two.
  double error(const Values& values) const override;

  /// Accumulate the Gauss-Newton system directly into a HessianFactor.
  std::shared_ptr<GaussianFactor> linearize(
      const Values& values) const override;

  /// Copy this factor and its measurements.
  NonlinearFactor::shared_ptr clone() const override;

  /// Compare keys, target pose and ordered measurements.
  bool equals(const NonlinearFactor& other, double tol = 1e-9) const override;

  /// Print keys, match count and the fixed target pose when applicable.
  void print(const std::string& s = "", const KeyFormatter& formatter =
                                            DefaultKeyFormatter) const override;

 private:
  enum class ExtrinsicMode { None, Fixed, Keyed };
  bool fixedTarget_ = false;
  Pose3 fixedTargetPose_;
  ExtrinsicMode extrinsicMode_ = ExtrinsicMode::None;
  Pose3 body_P_sensor_;
  Correspondences correspondences_;

  RegistrationFactor(const KeyVector& keys, bool fixedTarget,
                     const Pose3& fixedTargetPose, ExtrinsicMode extrinsicMode,
                     const Pose3& body_P_sensor, Correspondences correspondences);

  bool hasExtrinsic() const { return extrinsicMode_ != ExtrinsicMode::None; }
  bool estimatesExtrinsic() const {
    return extrinsicMode_ == ExtrinsicMode::Keyed;
  }
  Key sourceKey() const { return keys()[fixedTarget_ ? 0 : 1]; }

  Pose3 relativePose(const Values& values,
                     OptionalJacobian<6, 6> Htarget = {},
                     OptionalJacobian<6, 6> Hsource = {},
                     OptionalJacobian<6, 6> Hsensor = {}) const;

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  // Only Boost may construct an empty factor while loading an archive.
  RegistrationFactor() = default;

  friend class boost::serialization::access;
  template <class Archive>
  void serialize(Archive& ar, const unsigned int /*version*/) {
    ar & boost::serialization::make_nvp(
             "NonlinearFactor",
             boost::serialization::base_object<NonlinearFactor>(*this));
    ar & BOOST_SERIALIZATION_NVP(fixedTarget_);
    ar & BOOST_SERIALIZATION_NVP(fixedTargetPose_);
    ar & BOOST_SERIALIZATION_NVP(extrinsicMode_);
    ar & BOOST_SERIALIZATION_NVP(body_P_sensor_);
    ar & BOOST_SERIALIZATION_NVP(correspondences_);
  }
#endif
};

template <>
struct traits<RegistrationFactor> : public Testable<RegistrationFactor> {};

}  // namespace gtsam
