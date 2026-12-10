/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    RobustIncrementalFixedLagSmoother.cpp
 * @brief   A riSAM-based fixed-lag smoother.
 *
 * @author  Dan McGann, Michael Kaess, Stephen Williams
 * @date    2026
 */

#include <gtsam/nonlinear/BayesTreeMarginalizationHelper.h>
#include <gtsam/sam/RobustIncrementalFixedLagSmoother.h>

#include <algorithm>
#include <iterator>
#include <stdexcept>
#include <unordered_set>

namespace gtsam {

/* ************************************************************************* */
void RobustIncrementalFixedLagSmoother::print(
    const std::string& s, const KeyFormatter& keyFormatter) const {
  FixedLagSmoother::print(s, keyFormatter);
}

/* ************************************************************************* */
bool RobustIncrementalFixedLagSmoother::equals(const FixedLagSmoother& rhs,
                                               double tol) const {
  const auto* e = dynamic_cast<const RobustIncrementalFixedLagSmoother*>(&rhs);
  return e != nullptr && FixedLagSmoother::equals(*e, tol) &&
         risam_.equals(e->risam_, tol);
}

/* ************************************************************************* */
FixedLagSmoother::Result RobustIncrementalFixedLagSmoother::update(
    const NonlinearFactorGraph& newFactors, const Values& newTheta,
    const KeyTimestampMap& timestamps, const FactorIndices& factorsToRemove) {
  return updateImpl(newFactors, newTheta, timestamps, factorsToRemove, KeySet(),
                    KeySet(), std::nullopt);
}

/* ************************************************************************* */
FixedLagSmoother::Result RobustIncrementalFixedLagSmoother::update(
    const NonlinearFactorGraph& newFactors, const Values& newTheta,
    const KeyTimestampMap& timestamps, const FactorIndices& factorsToRemove,
    const KeySet& keysToRetain, const KeySet& keysToRelease,
    const std::optional<std::set<Key>>& extraGncInvolvedKeys) {
  return updateImpl(newFactors, newTheta, timestamps, factorsToRemove,
                    keysToRetain, keysToRelease, extraGncInvolvedKeys);
}

/* ************************************************************************* */
FixedLagSmoother::Result RobustIncrementalFixedLagSmoother::updateImpl(
    const NonlinearFactorGraph& newFactors, const Values& newTheta,
    const KeyTimestampMap& timestamps, const FactorIndices& factorsToRemove,
    const KeySet& keysToRetain, const KeySet& keysToRelease,
    const std::optional<std::set<Key>>& extraGncInvolvedKeys) {
  // Validate against the graph at update entry, before timestamps or riSAM
  // change. New factors cannot make an invalid removal index valid.
  for (const size_t factorIndex : factorsToRemove) {
    if (factorIndex >= risam_.getFactorsUnsafe().size()) {
      throw std::out_of_range(
          "RobustIncrementalFixedLagSmoother::update: factor index " +
          std::to_string(factorIndex) + " is outside the factor graph.");
    }
  }

  for (const auto& keyTimestamp : timestamps) {
    const Key key = keyTimestamp.first;
    if (!risam_.valueExists(key) && !newTheta.exists(key)) {
      throw std::invalid_argument(
          "RobustIncrementalFixedLagSmoother::update: timestamp supplied for "
          "key '" +
          DefaultKeyFormatter(key) +
          "', but no value exists in the smoother or newTheta.");
    }
  }

  for (const Key key : keysToRetain) {
    if (!risam_.valueExists(key) && !newTheta.exists(key)) {
      throw std::invalid_argument(
          "RobustIncrementalFixedLagSmoother::update: cannot retain key '" +
          DefaultKeyFormatter(key) +
          "', because no value exists in the smoother or newTheta.");
    }
  }

  updateKeyTimestampMap(timestamps);
  updateRetainedKeys(keysToRetain, keysToRelease);

  const double currentTimestamp = getCurrentTimestamp();
  KeyVector marginalizableKeys =
      findKeysBefore(currentTimestamp - smootherLag_);

  const KeySet newFactorKeys = newFactors.keys();
  const VariableIndex& variableIndex = risam_.getVariableIndex();
  const auto isActive = [&](Key key) {
    return newFactorKeys.exists(key) ||
           variableIndex.find(key) != variableIndex.end();
  };

  KeyVector expiredPendingKeys;
  KeyVector staleTimestampKeys;
  marginalizableKeys.erase(
      std::remove_if(marginalizableKeys.begin(), marginalizableKeys.end(),
                     [&](Key key) {
                       if (isActive(key)) return false;
                       if (risam_.valueExists(key) || newTheta.exists(key))
                         expiredPendingKeys.push_back(key);
                       else
                         staleTimestampKeys.push_back(key);
                       return true;
                     }),
      marginalizableKeys.end());

  std::optional<FastMap<Key, int>> constrainedKeys;
  createOrderingConstraints(marginalizableKeys, newFactorKeys,
                            currentTimestamp, isActive, constrainedKeys);

  KeyVector existingMarginalizableKeys;
  std::copy_if(marginalizableKeys.begin(), marginalizableKeys.end(),
               std::back_inserter(existingMarginalizableKeys), [&](Key key) {
                 return variableIndex.find(key) != variableIndex.end();
               });
  const std::unordered_set<Key> additionalKeys =
      BayesTreeMarginalizationHelper<ISAM2>::gatherAdditionalKeysToReEliminate(
          risam_.getISAM2(), existingMarginalizableKeys);
  const FastList<Key> additionalMarkedKeys(additionalKeys.begin(),
                                           additionalKeys.end());

  risamResult_ = risam_.update(newFactors, newTheta, extraGncInvolvedKeys,
                               factorsToRemove, constrainedKeys, std::nullopt,
                               additionalMarkedKeys);

  if (!risamResult_.isam2Result.unusedKeys.empty()) {
    eraseKeyTimestampMap(KeyVector{risamResult_.isam2Result.unusedKeys.begin(),
                                   risamResult_.isam2Result.unusedKeys.end()});
    if (!marginalizableKeys.empty()) {
      marginalizableKeys.erase(
          std::remove_if(marginalizableKeys.begin(), marginalizableKeys.end(),
                         [&](const auto& key) {
                           return risamResult_.isam2Result.unusedKeys.find(
                                      key) !=
                                  risamResult_.isam2Result.unusedKeys.end();
                         }),
          marginalizableKeys.end());
    }
  }

  if (!expiredPendingKeys.empty()) {
    risam_.removeVariables(
        KeySet(expiredPendingKeys.begin(), expiredPendingKeys.end()));
  }

  FactorIndices marginalFactorIndices;
  FactorIndices deletedFactorIndices;
  if (!marginalizableKeys.empty()) {
    const FastList<Key> leafKeys(marginalizableKeys.begin(),
                                 marginalizableKeys.end());
    risam_.marginalizeLeaves(leafKeys, &marginalFactorIndices,
                             &deletedFactorIndices);
  }

  eraseKeyTimestampMap(marginalizableKeys);
  eraseKeyTimestampMap(expiredPendingKeys);
  eraseKeyTimestampMap(staleTimestampKeys);

  Result result;
  result.iterations = 1;
  result.linearVariables = 0;
  result.nonlinearVariables = 0;
  result.error = 0;
  result.marginalFactorIndices = std::move(marginalFactorIndices);
  result.deletedFactorIndices = std::move(deletedFactorIndices);
  result.keysOfDeletedNodes = KeySet(marginalizableKeys);
  result.expiredPendingKeys = KeySet(expiredPendingKeys);
  return result;
}

/* ************************************************************************* */
void RobustIncrementalFixedLagSmoother::createOrderingConstraints(
    const KeyVector& marginalizableKeys, const KeySet& newFactorKeys,
    double currentTimestamp, const std::function<bool(Key)>& isActive,
    std::optional<FastMap<Key, int>>& constrainedKeys) const {
  if (marginalizableKeys.empty()) {
    if (params_.newestKeysLast) {
      constrainedKeys = FastMap<Key, int>();
      for (auto it = timestampKeyMap_.lower_bound(currentTimestamp);
           it != timestampKeyMap_.end(); ++it) {
        if (isActive(it->second)) {
          (*constrainedKeys)[it->second] = 1;
        }
      }
      for (Key key : newFactorKeys) {
        (*constrainedKeys)[key] = 1;
      }
    }
  } else {
    constrainedKeys = FastMap<Key, int>();
    for (const auto& timestampKey : timestampKeyMap_) {
      if (isActive(timestampKey.second)) {
        const bool newest =
            params_.newestKeysLast && timestampKey.first >= currentTimestamp;
        (*constrainedKeys)[timestampKey.second] = newest ? 2 : 1;
      }
    }
    if (params_.newestKeysLast) {
      for (Key key : newFactorKeys) {
        (*constrainedKeys)[key] = 2;
      }
    }
    for (Key key : marginalizableKeys) {
      (*constrainedKeys)[key] = 0;
    }
  }
}

}  // namespace gtsam
