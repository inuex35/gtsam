/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 *  @file  BetweenFactorUnit3.h
 *  @brief Between factor for Unit3 directions using a Rot3 group action
 **/
#pragma once

#include <gtsam/geometry/Rot3.h>
#include <gtsam/geometry/Unit3.h>
#include <gtsam/nonlinear/NoiseModelFactorN.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

#include <iostream>

namespace gtsam {

/**
 * A between factor for two Unit3 directions.
 *
 * Unit3 is the unit sphere S^2, which is not a Lie group, so a relative
 * transform cannot be represented by another Unit3. Instead, the measurement is
 * a Rot3 that acts on directions, and the factor enforces
 *
 *   p2 ~= measured * p1
 *
 * The residual is the geodesic (log-map) error between the predicted direction
 * `measured * p1` and `p2`:
 *
 *   error = (measured * p1).localCoordinates(p2)
 *
 * Unlike Unit3::errorVector (a tangent-plane projection with norm sin(theta)),
 * localCoordinates returns the true geodesic angle, so the residual norm is the
 * angle in radians and there is no spurious zero at the antipode.
 *
 * With measured = Rot3() this is a random-walk / equality constraint p2 ~= p1.
 *
 * @par Noise model
 * Unit3 has no globally continuous tangent basis (Unit3::basis switches its
 * reference axis), so the two residual components are expressed in a basis that
 * can rotate. Use an isotropic 2-D noise model so the cost is invariant under
 * that rotation. An anisotropic diagonal model makes the cost discontinuous
 * across basis switches.
 *
 * The log map is singular at the cut locus (predicted and actual directions
 * antipodal); Jacobians are undefined there.
 *
 * @ingroup slam
 */
class GTSAM_EXPORT BetweenFactorUnit3
    : public NoiseModelFactorT<Vector2, Unit3, Unit3> {
 private:
  typedef BetweenFactorUnit3 This;
  typedef NoiseModelFactorT<Vector2, Unit3, Unit3> Base;

  Rot3 measured_;  ///< Rotation taking p1 to the predicted p2

 public:
  // Provide access to the Matrix& version of evaluateError:
  using Base::evaluateError;

  /// @name Standard Constructors
  /// @{

  /** Default constructor - only use for serialization */
  BetweenFactorUnit3() {}

  /**
   * Constructor
   * @param key1 Key of the first Unit3 variable
   * @param key2 Key of the second Unit3 variable
   * @param measured Rotation such that p2 ~= measured * p1 (Rot3() for random
   *                 walk, i.e. p2 ~= p1)
   * @param model Isotropic 2-D noise model
   */
  BetweenFactorUnit3(Key key1, Key key2, const Rot3& measured,
                     const SharedNoiseModel& model)
      : Base(model, key1, key2), measured_(measured) {}

  /// @}
  ~BetweenFactorUnit3() override {}

  /// @return a deep copy of this factor
  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return gtsam::NonlinearFactor::shared_ptr(new This(*this));
  }

  /// @name Testable
  /// @{

  /// print with optional string
  void print(const std::string& s = "",
             const KeyFormatter& keyFormatter = DefaultKeyFormatter) const override {
    std::cout << s << "BetweenFactorUnit3(" << keyFormatter(this->key1()) << ","
              << keyFormatter(this->key2()) << ")\n";
    measured_.print("  measured: ");
    this->noiseModel_->print("  noise model: ");
  }

  /// assert equality up to a tolerance
  bool equals(const NonlinearFactor& expected, double tol = 1e-9) const override {
    const This* e = dynamic_cast<const This*>(&expected);
    return e != nullptr && Base::equals(*e, tol) &&
           measured_.equals(e->measured_, tol);
  }

  /// @}
  /// @name NoiseModelFactorN methods
  /// @{

  /**
   * Evaluate error.
   *
   * error = (measured_.rotate(p1)).localCoordinates(p2)
   *
   * Jacobians follow from the group action and the Unit3 log map:
   * H1 = d(error)/d(predicted) * d(predicted)/d(p1), H2 = d(error)/d(p2).
   */
  Vector2 evaluateError(const Unit3& p1, const Unit3& p2,
                        OptionalMatrixType H1, OptionalMatrixType H2) const override {
    Matrix22 H_predicted_p1;
    const Unit3 predicted =
        measured_.rotate(p1, {}, H1 ? &H_predicted_p1 : nullptr);

    Matrix22 H_error_predicted, H_error_p2;
    const Vector2 error = predicted.localCoordinates(
        p2, H1 ? &H_error_predicted : nullptr, H2 ? &H_error_p2 : nullptr);

    if (H1) *H1 = H_error_predicted * H_predicted_p1;
    if (H2) *H2 = H_error_p2;

    return error;
  }

  /// @}
  /// @name Standard interface
  /// @{

  /// return the measurement
  const Rot3& measured() const { return measured_; }

  /// @}

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  /** Serialization function */
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(Base);
    ar& BOOST_SERIALIZATION_NVP(measured_);
  }
#endif
};  // \class BetweenFactorUnit3

}  // namespace gtsam
