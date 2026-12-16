/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    StreamingSparseJacobianLinearizer.cpp
 * @brief   Linearizes a factor graph into a preplanned CSR host buffer
 * @author  Ruogu Li
 * @author  Frank Dellaert
 * @date    Jul 14, 2026
 */

#include <gtsam/base/types.h>
#include <gtsam/config.h>
#include <gtsam/linear/GaussianFactorGraph.h>
#include <gtsam/linear/HessianFactor.h>
#include <gtsam/linear/JacobianFactor.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/cuda/internal/StreamingSparseJacobianLinearizer.h>

#ifdef GTSAM_USE_TBB
#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#endif

#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <typeinfo>
#include <utility>
#include <vector>

namespace gtsam::cuda {
namespace {

using ProfileClock = std::chrono::steady_clock;

struct PerFactorTiming {
  double factorLinearization = 0.0;
  double csrPacking = 0.0;
};

bool columnsMatchValues(const KeyInfo& columns, const Values& values) {
  const auto dimensions = values.dims();
  if (columns.size() != dimensions.size()) return false;
  for (const auto& [key, entry] : columns) {
    const auto found = dimensions.find(key);
    if (found == dimensions.end() || found->second != entry.dim) return false;
  }
  return true;
}

DirectJacobianStatus failureStatus(DirectJacobianFailure failure,
                             std::string detail) {
  DirectJacobianStatus status;
  status.failure = failure;
  status.detail = std::move(detail);
  return status;
}

DirectJacobianStatus factorFailureStatus(DirectJacobianFailure failure,
                                   size_t factorIndex, std::string detail) {
  DirectJacobianStatus status;
  status.failure = failure;
  status.factorIndex = factorIndex;
  status.detail = std::move(detail);
  return status;
}

DirectJacobianStatus validateOutput(const SparseJacobianPlan& plan,
                                    const HostSparseJacobian* output) {
  if (!output) {
    return failureStatus(DirectJacobianFailure::StructuralMismatch, "output is null");
  }
  if (output->structuralFingerprint() != plan.structuralFingerprint()) {
    return failureStatus(
        DirectJacobianFailure::StructuralMismatch,
        "output structural fingerprint does not match the sparse plan");
  }
  if (output->valuesSize() != static_cast<size_t>(plan.nonzeros())) {
    return failureStatus(DirectJacobianFailure::StructuralMismatch,
                   "output values size does not match the sparse plan");
  }
  if (output->rhsSize() != static_cast<size_t>(plan.rows())) {
    return failureStatus(DirectJacobianFailure::StructuralMismatch,
                   "output RHS size does not match the sparse plan");
  }
  if (output->hessianValuesSize() !=
      static_cast<size_t>(plan.hessianNonzeros())) {
    return failureStatus(DirectJacobianFailure::StructuralMismatch,
                   "output Hessian values size does not match the sparse plan");
  }
  const size_t expectedLinear =
      plan.hasHessianFactors() ? static_cast<size_t>(plan.columns()) : 0;
  if (output->hessianLinearSize() != expectedLinear) {
    return failureStatus(DirectJacobianFailure::StructuralMismatch,
                   "output Hessian linear size does not match the sparse plan");
  }
  return {};
}

DirectJacobianStatus scatterOneHessianFactor(
    const std::shared_ptr<GaussianFactor>& gaussian, size_t factorIndex,
    const SparseJacobianPlan& plan, HostSparseJacobian* output) {
  if (!gaussian) {
    return {};
  }
  const auto* hessian = dynamic_cast<const HessianFactor*>(gaussian.get());
  if (!hessian) {
    const GaussianFactor& factor = *gaussian;
    return factorFailureStatus(
        DirectJacobianFailure::UnsupportedGaussianFactor, factorIndex,
        "expected HessianFactor, got " + demangle(typeid(factor).name()));
  }
  const SparseJacobianFactorWritePlan& factorPlan = plan.factor(factorIndex);
  if (hessian->size() != factorPlan.blocks.size()) {
    return factorFailureStatus(DirectJacobianFailure::StructuralMismatch,
                               factorIndex,
                               "Hessian block count does not match the plan");
  }
  for (const SparseJacobianBlockWritePlan& block : factorPlan.blocks) {
    if (hessian->keys()[block.localBlockIndex] != block.key) {
      return factorFailureStatus(DirectJacobianFailure::StructuralMismatch,
                                 factorIndex,
                                 "Hessian key order does not match the plan");
    }
    if (hessian->getDim(hessian->begin() + block.localBlockIndex) !=
        block.width) {
      return factorFailureStatus(DirectJacobianFailure::StructuralMismatch,
                                 factorIndex,
                                 "Hessian block width does not match the plan");
    }
  }
  const double f = hessian->constantTerm();
  if (!std::isfinite(f)) {
    return factorFailureStatus(DirectJacobianFailure::NonFiniteValues,
                               factorIndex,
                               "Hessian constant term is non-finite");
  }
  const size_t nBlocks = factorPlan.blocks.size();
  // Validate finiteness before mutating output.
  for (size_t a = 0; a < nBlocks; ++a) {
    const auto gA = hessian->linearTerm(hessian->begin() + a);
    for (Eigen::Index r = 0; r < gA.rows(); ++r) {
      if (!std::isfinite(gA(r, 0))) {
        return factorFailureStatus(DirectJacobianFailure::NonFiniteValues,
                                   factorIndex,
                                   "Hessian linear term is non-finite");
      }
    }
    const auto dA = hessian->info().diagonalBlock(a);
    for (Eigen::Index r = 0; r < dA.rows(); ++r) {
      for (Eigen::Index c = r; c < dA.cols(); ++c) {
        if (!std::isfinite(dA(r, c))) {
          return factorFailureStatus(DirectJacobianFailure::NonFiniteValues,
                                     factorIndex,
                                     "Hessian diagonal block is non-finite");
        }
      }
    }
    for (size_t b = a + 1; b < nBlocks; ++b) {
      const auto oAB = hessian->info().aboveDiagonalBlock(a, b);
      for (Eigen::Index r = 0; r < oAB.rows(); ++r) {
        for (Eigen::Index c = 0; c < oAB.cols(); ++c) {
          if (!std::isfinite(oAB(r, c))) {
            return factorFailureStatus(
                DirectJacobianFailure::NonFiniteValues, factorIndex,
                "Hessian off-diagonal block is non-finite");
          }
        }
      }
    }
  }

  // Accumulate into pinned host Hessian CSR, linear term, and constant.
  double* hVals = output->hessianValuesData();
  double* hLin = output->hessianLinearData();
  for (size_t a = 0; a < nBlocks; ++a) {
    const auto& bA = factorPlan.blocks[a];
    const auto gA = hessian->linearTerm(hessian->begin() + a);
    for (int r = 0; r < bA.width; ++r) {
      hLin[static_cast<size_t>(bA.globalColumnBegin + r)] += gA(r, 0);
    }
  }
  for (const auto& pairPlan : factorPlan.hessianBlockPairs) {
    const size_t a = pairPlan.blockA;
    const size_t b = pairPlan.blockB;
    const int widthA = factorPlan.blocks[a].width;
    const int widthB = factorPlan.blocks[b].width;
    if (a == b) {
      const auto dA = hessian->info().diagonalBlock(a);
      for (int r = 0; r < widthA; ++r) {
        const int rowOff = pairPlan.rowStartOffsets[static_cast<size_t>(r)];
        for (int c = 0; c < widthB; ++c) {
          const double v = (r <= c) ? dA(r, c) : dA(c, r);
          hVals[static_cast<size_t>(rowOff + c)] += v;
        }
      }
    } else if (a < b) {
      const auto oAB = hessian->info().aboveDiagonalBlock(a, b);
      for (int r = 0; r < widthA; ++r) {
        const int rowOff = pairPlan.rowStartOffsets[static_cast<size_t>(r)];
        for (int c = 0; c < widthB; ++c) {
          hVals[static_cast<size_t>(rowOff + c)] += oAB(r, c);
        }
      }
    } else {
      const auto oBA = hessian->info().aboveDiagonalBlock(b, a);
      for (int r = 0; r < widthA; ++r) {
        const int rowOff = pairPlan.rowStartOffsets[static_cast<size_t>(r)];
        for (int c = 0; c < widthB; ++c) {
          hVals[static_cast<size_t>(rowOff + c)] += oBA(c, r);
        }
      }
    }
  }
  output->addHessianConstant(f);
  return {};
}

DirectJacobianStatus scatterOneFactor(
    const std::shared_ptr<GaussianFactor>& gaussian, size_t factorIndex,
    const SparseJacobianPlan& plan, HostSparseJacobian* output) {
  if (!gaussian) {
    return {};
  }
  if (plan.factor(factorIndex).isHessian) {
    return scatterOneHessianFactor(gaussian, factorIndex, plan, output);
  }

  const auto* jacobian = dynamic_cast<const JacobianFactor*>(gaussian.get());
  if (!jacobian) {
    const GaussianFactor& factor = *gaussian;
    return factorFailureStatus(
        DirectJacobianFailure::UnsupportedGaussianFactor, factorIndex,
        "expected JacobianFactor, got " + demangle(typeid(factor).name()));
  }

  const SparseJacobianFactorWritePlan& factorPlan = plan.factor(factorIndex);
  if (jacobian->rows() != static_cast<size_t>(factorPlan.rowCount)) {
    return factorFailureStatus(DirectJacobianFailure::StructuralMismatch, factorIndex,
                         "Jacobian row count does not match the sparse plan");
  }
  if (jacobian->size() != factorPlan.blocks.size()) {
    return factorFailureStatus(DirectJacobianFailure::StructuralMismatch, factorIndex,
                         "Jacobian block count does not match the sparse plan");
  }
  if (jacobian->isConstrained()) {
    return factorFailureStatus(DirectJacobianFailure::ConstrainedFactor, factorIndex,
                         "constrained JacobianFactor is unsupported");
  }

  std::optional<JacobianFactor> whitened;
  const JacobianFactor* source = jacobian;
  if (source->get_model() && !source->get_model()->isUnit()) {
    whitened.emplace(source->whiten());
    source = &*whitened;
  }

  for (const SparseJacobianBlockWritePlan& block : factorPlan.blocks) {
    if (block.localBlockIndex >= source->size()) {
      return factorFailureStatus(
          DirectJacobianFailure::StructuralMismatch, factorIndex,
          "planned local Jacobian block index is out of range");
    }
    if (source->keys()[block.localBlockIndex] != block.key) {
      return factorFailureStatus(DirectJacobianFailure::StructuralMismatch,
                           factorIndex,
                           "Jacobian key order does not match the sparse plan");
    }

    const auto A = source->getA(source->begin() + block.localBlockIndex);
    if (A.rows() != factorPlan.rowCount) {
      return factorFailureStatus(
          DirectJacobianFailure::StructuralMismatch, factorIndex,
          "Jacobian block row count does not match the sparse plan");
    }
    if (A.cols() != block.width) {
      return factorFailureStatus(
          DirectJacobianFailure::StructuralMismatch, factorIndex,
          "Jacobian block width does not match the sparse plan");
    }
  }

  const auto b = source->getb();
  if (b.size() != factorPlan.rowCount) {
    return factorFailureStatus(DirectJacobianFailure::StructuralMismatch, factorIndex,
                         "Jacobian RHS size does not match the sparse plan");
  }

  for (const SparseJacobianBlockWritePlan& block : factorPlan.blocks) {
    const auto A = source->getA(source->begin() + block.localBlockIndex);
    for (Eigen::Index row = 0; row < A.rows(); ++row) {
      for (Eigen::Index column = 0; column < A.cols(); ++column) {
        if (!std::isfinite(A(row, column))) {
          return factorFailureStatus(
              DirectJacobianFailure::NonFiniteValues, factorIndex,
              "Jacobian block contains a non-finite coefficient");
        }
      }
    }
  }
  for (Eigen::Index row = 0; row < b.size(); ++row) {
    if (!std::isfinite(b(row))) {
      return factorFailureStatus(DirectJacobianFailure::NonFiniteValues, factorIndex,
                           "Jacobian RHS contains a non-finite coefficient");
    }
  }

  for (const SparseJacobianBlockWritePlan& block : factorPlan.blocks) {
    const auto A = source->getA(source->begin() + block.localBlockIndex);
    for (int localRow = 0; localRow < factorPlan.rowCount; ++localRow) {
      const int globalRow = factorPlan.rowBegin + localRow;
      const int valueBegin =
          plan.rowPointers()[static_cast<size_t>(globalRow)] +
          block.valueOffsetWithinRow;
      for (int localColumn = 0; localColumn < block.width; ++localColumn) {
        output->valuesData()[static_cast<size_t>(valueBegin + localColumn)] =
            A(localRow, localColumn);
      }
    }
  }
  for (int localRow = 0; localRow < factorPlan.rowCount; ++localRow) {
    output->rhsData()[static_cast<size_t>(factorPlan.rowBegin + localRow)] =
        b(localRow);
  }
  return {};
}

}  // namespace

DirectJacobianStatus StreamingSparseJacobianLinearizer::linearize(
    const NonlinearFactorGraph& graph, const Values& values,
    const KeyInfo& columns, const SparseJacobianPlan& plan,
    HostSparseJacobian* output, StreamingLinearizationStats* stats,
    bool validateStructure, StreamingLinearizationProfile* profile) const {
  if (stats) {
    *stats = {};
  }
  if (profile) {
    *profile = {};
  }

  DirectJacobianStatus status = validateOutput(plan, output);
  if (!status.ok()) {
    return status;
  }
  if (graph.size() != plan.factors().size()) {
    return failureStatus(DirectJacobianFailure::StructuralMismatch,
                   "nonlinear graph slot count does not match the sparse plan");
  }
  if (validateStructure && !columnsMatchValues(columns, values)) {
    return failureStatus(DirectJacobianFailure::StructuralMismatch,
                   "Values dimensions do not match the column layout");
  }

  DirectJacobianStatus sendabilityStatus;
  for (size_t factorIndex = 0; factorIndex < graph.size(); ++factorIndex) {
    const NonlinearFactor::shared_ptr& factor = graph[factorIndex];
    if (!factor) {
      continue;
    }

    const bool isSendable = factor->sendable();
    if (stats) {
      if (isSendable) {
        ++stats->sendableFactors;
      } else {
        ++stats->nonSendableFactors;
      }
    }
    if (isSendable != plan.factor(factorIndex).sendable &&
        sendabilityStatus.ok()) {
      sendabilityStatus =
          factorFailureStatus(DirectJacobianFailure::StructuralMismatch, factorIndex,
                        "factor sendability does not match the sparse plan");
    }
  }
  if (!sendabilityStatus.ok()) {
    return sendabilityStatus;
  }

  if (validateStructure && !plan.matches(graph, columns)) {
    return failureStatus(DirectJacobianFailure::StructuralMismatch,
                   "nonlinear graph structure does not match the sparse plan");
  }

  std::vector<DirectJacobianStatus> statuses(graph.size());
  std::vector<std::shared_ptr<GaussianFactor>> deferredHessians;
  if (plan.hasHessianFactors()) {
    deferredHessians.resize(graph.size());
  }
  std::vector<PerFactorTiming> timingSlots;
  if (profile) {
    timingSlots.resize(graph.size());
  }

  const auto linearizeAndScatter = [&](size_t factorIndex) {
    const NonlinearFactor::shared_ptr& factor = graph[factorIndex];
    const auto start =
        profile ? ProfileClock::now() : ProfileClock::time_point{};
    const auto gaussian = factor->linearize(values);
    const auto packedStart =
        profile ? ProfileClock::now() : ProfileClock::time_point{};
    if (!gaussian && factor->active(values)) {
      statuses[factorIndex] = factorFailureStatus(
          DirectJacobianFailure::UnsupportedGaussianFactor, factorIndex,
          "active factor returned a null linearization");
    } else if (plan.factor(factorIndex).isHessian) {
      deferredHessians[factorIndex] = gaussian;
    } else {
      statuses[factorIndex] =
          scatterOneFactor(gaussian, factorIndex, plan, output);
    }
    if (profile) {
      auto& timing = timingSlots[factorIndex];
      timing.factorLinearization =
          std::chrono::duration<double>(packedStart - start).count();
      timing.csrPacking =
          std::chrono::duration<double>(ProfileClock::now() - packedStart)
              .count();
    }
  };

#ifdef GTSAM_USE_TBB
  // Preserve NonlinearFactorGraph's sendability rule while writing factors
  // directly into disjoint preplanned CSR ranges. Calling graph.linearize()
  // here would materialize the intermediate GaussianFactorGraph that this
  // transfer-boundary path is specifically designed to avoid.
  TbbOpenMPMixedScope threadLimiter;
  tbb::parallel_for(tbb::blocked_range<size_t>(0, graph.size()),
                    [&](const tbb::blocked_range<size_t>& range) {
                      for (size_t factorIndex = range.begin();
                           factorIndex != range.end(); ++factorIndex) {
                        const NonlinearFactor::shared_ptr& factor =
                            graph[factorIndex];
                        if (!factor || !plan.factor(factorIndex).sendable) {
                          continue;
                        }
                        linearizeAndScatter(factorIndex);
                      }
                    });

  for (size_t factorIndex = 0; factorIndex < graph.size(); ++factorIndex) {
    const NonlinearFactor::shared_ptr& factor = graph[factorIndex];
    if (!factor || plan.factor(factorIndex).sendable) {
      continue;
    }
    linearizeAndScatter(factorIndex);
  }
#else
  for (size_t factorIndex = 0; factorIndex < graph.size(); ++factorIndex) {
    const NonlinearFactor::shared_ptr& factor = graph[factorIndex];
    if (!factor) {
      continue;
    }
    linearizeAndScatter(factorIndex);
  }
#endif

  if (plan.hasHessianFactors()) {
    for (size_t factorIndex = 0; factorIndex < graph.size(); ++factorIndex) {
      if (!plan.factor(factorIndex).isHessian || !statuses[factorIndex].ok()) {
        continue;
      }
      const auto packStart =
          profile ? ProfileClock::now() : ProfileClock::time_point{};
      statuses[factorIndex] = scatterOneHessianFactor(
          deferredHessians[factorIndex], factorIndex, plan, output);
      if (profile) {
        timingSlots[factorIndex].csrPacking +=
            std::chrono::duration<double>(ProfileClock::now() - packStart)
                .count();
      }
    }
  }

  if (profile) {
    for (const PerFactorTiming& timing : timingSlots) {
      profile->factorLinearizationCpuSum += timing.factorLinearization;
      profile->csrPackingCpuSum += timing.csrPacking;
    }
  }

  for (size_t factorIndex = 0; factorIndex < statuses.size(); ++factorIndex) {
    if (!statuses[factorIndex].ok()) {
      return statuses[factorIndex];
    }
  }
  return {};
}

DirectJacobianStatus StreamingSparseJacobianLinearizer::packGaussianFactorGraph(
    const GaussianFactorGraph& linear, const SparseJacobianPlan& plan,
    HostSparseJacobian* output) const {
  DirectJacobianStatus status = validateOutput(plan, output);
  if (!status.ok()) {
    return status;
  }
  if (linear.size() != plan.factors().size()) {
    return failureStatus(DirectJacobianFailure::StructuralMismatch,
                   "Gaussian graph slot count does not match the sparse plan");
  }

  for (size_t factorIndex = 0; factorIndex < linear.size(); ++factorIndex) {
    status = scatterOneFactor(linear[factorIndex], factorIndex, plan, output);
    if (!status.ok()) {
      return status;
    }
  }
  return {};
}

}  // namespace gtsam::cuda
