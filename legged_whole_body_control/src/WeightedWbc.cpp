//
// Created by qiayuan on 22-12-23.
//

// Copyright (c) 2026, Bartłomiej Krajewski
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.

// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.

// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <http://www.gnu.org/licenses/>.

/*
 * Modified by: Bartłomiej Krajewski (https://github.com/BartlomiejK2)
 */

#include <legged_whole_body_control/WeightedWbc.hpp>

#include <cmath>
#include <functional>
#include <iostream>
#include <limits>
#include <sstream>
#include <unordered_set>
#include <vector>

#include <boost/property_tree/info_parser.hpp>
#include <boost/property_tree/ptree.hpp>

#include <ocs2_core/misc/LoadData.h>

namespace legged_whole_body_control 
{
  namespace
  {
    const char* statusName(proxsuite::proxqp::QPSolverOutput status)
    {
      using proxsuite::proxqp::QPSolverOutput;
      switch(status)
      {
        case QPSolverOutput::PROXQP_SOLVED: return "SOLVED";
        case QPSolverOutput::PROXQP_MAX_ITER_REACHED: return "MAX_ITER_REACHED";
        case QPSolverOutput::PROXQP_PRIMAL_INFEASIBLE: return "PRIMAL_INFEASIBLE";
        case QPSolverOutput::PROXQP_SOLVED_CLOSEST_PRIMAL_FEASIBLE: return "SOLVED_CLOSEST_PRIMAL_FEASIBLE";
        case QPSolverOutput::PROXQP_DUAL_INFEASIBLE: return "DUAL_INFEASIBLE";
        case QPSolverOutput::PROXQP_NOT_RUN: return "NOT_RUN";
      }
      return "UNKNOWN";
    }
  } // namespace

  
  using namespace ocs2;
  using namespace floating_base_model;
  using namespace proxsuite;
  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  WeightedWbc::WeightedWbc(const ocs2::PinocchioInterface& pinocchioInterface, 
    floating_base_model::FloatingBaseModelInfo info, 
    WbcBase::Settings settings, Weights weights):
      WbcBase(pinocchioInterface, std::move(info), std::move(settings)), weights_(std::move(weights))
  {
    if(settings_.useTorqueRegularizationTask)
    {
      torqueRegularizationTask_ = std::sqrt(weights_.weightTorqueRegularizationTask) * formulateTorqueRegularizationTask();
    }
  }
  
  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  bool WeightedWbc::calculate(ocs2::scalar_t time)
  {
    WbcBase::calculate(time);

    torqueRateLimitsRelaxationReason_.clear();

    // Stacked tasks always have (rows x numberOfDecisionVariables_) matrices, as expected by the solver
    const Task weightedTask = formulateWeightedTask(time);

    // H = a^T a, only the lower triangle is computed
    matrix_t H = matrix_t::Zero(numberOfDecisionVariables_, numberOfDecisionVariables_);
    H.selfadjointView<Eigen::Lower>().rankUpdate(weightedTask.a_.transpose());
    H.triangularView<Eigen::StrictlyUpper>() = H.transpose();

    vector_t g(numberOfDecisionVariables_);
    g.noalias() = -weightedTask.a_.transpose() * weightedTask.b_;

    // Previous result is kept when QP data is not finite
    if(!H.allFinite() || !g.allFinite())
    {
      failureReason_ = "QP data is not finite";
      return false;
    }

    // Empty without previous solution or when it is outdated
    const Task torqueRateLimits = settings_.useTorqueRateLimitsTask ? formulateTorqueRateLimitsTask(time)
      : Task(numberOfDecisionVariables_);
    const bool torqueRateLimitsActive = torqueRateLimits.d_.rows() > 0;

    std::string failureReason;
    bool solved = solveQp(H, g, formulateConstraints(torqueRateLimitsActive ? &torqueRateLimits : nullptr),
      failureReason);

    // Hard torque rate limits can make the problem infeasible (e.g. after a contact switch) or lead to
    // false infeasibility detections of the solver. Otherwise the previous command would be kept and the
    // problem would stay infeasible, so it is solved again: first with the relaxed maximum torque rate
    // (torque jump stays limited), then without torque rate limits
    if(!solved && torqueRateLimitsActive)
    {
      const Task relaxedTorqueRateLimits = formulateTorqueRateLimitsTask(time,
        settings_.torqueRateLimitsSettings.relaxedMaximumTorqueRate);

      std::string relaxedFailureReason;
      solved = solveQp(H, g, formulateConstraints(&relaxedTorqueRateLimits), relaxedFailureReason);

      if(solved)
      {
        torqueRateLimitsRelaxationReason_ = "solved with relaxed maximum torque rate, with maximum torque rate: "
          + failureReason;
      }
      else
      {
        std::string unlimitedFailureReason;
        solved = solveQp(H, g, formulateConstraints(nullptr), unlimitedFailureReason);

        if(solved)
        {
          torqueRateLimitsRelaxationReason_ = "solved without torque rate limits, with maximum torque rate: "
            + failureReason + "; with relaxed maximum torque rate: " + relaxedFailureReason;
        }
        else
        {
          failureReason += "; with relaxed maximum torque rate: " + relaxedFailureReason
            + "; without torque rate limits: " + unlimitedFailureReason;
        }
      }
    }

    // Previous result is kept when QP is not solved
    if(!solved)
    {
      failureReason_ = failureReason;
      return false;
    }

    failureReason_.clear();
    currentResult_ = qpSolver_->results.x;
    solutionTime_ = time;
    solutionAvailable_ = true;
    return true;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  bool WeightedWbc::solveQp(const matrix_t& H, const vector_t& g, const Task& constraints,
    std::string& failureReason)
  {
    constexpr double infinity = std::numeric_limits<scalar_t>::infinity();

    const size_t equalityConstraintsDimension = constraints.b_.size();
    const size_t inequalityConstraintsDimension = constraints.f_.size();

    // Inequality constraints are formulated as D x <= f
    const vector_t lowerBound = vector_t::Constant(inequalityConstraintsDimension, -infinity);

    const auto& a = constraints.a_;
    const auto& d = constraints.d_;

    if(!a.allFinite() || !constraints.b_.allFinite() || !d.allFinite() || !constraints.f_.allFinite())
    {
      failureReason = "QP data is not finite";
      return false;
    }

    // Number of constraints depends on contact flags (and torque rate limits), solver must be recreated
    // when it changes
    const bool dimensionsChanged = !qpSolver_
      || static_cast<size_t>(qpSolver_->model.n_eq) != equalityConstraintsDimension
      || static_cast<size_t>(qpSolver_->model.n_in) != inequalityConstraintsDimension;

    if(dimensionsChanged)
    {
      qpSolver_ = std::make_unique<proxqp::dense::QP<scalar_t>>(numberOfDecisionVariables_,
        equalityConstraintsDimension, inequalityConstraintsDimension);

      // Warm start with previous result leads to false primal infeasibility detections
      qpSolver_->settings.initial_guess =
        proxqp::InitialGuessStatus::EQUALITY_CONSTRAINED_INITIAL_GUESS;

      qpSolver_->init(H, g, a, constraints.b_, d, lowerBound, constraints.f_);
    }
    else
    {
      // Preconditioner is computed only in init(); recomputing it on every update costs ~80 us
      // and does not reduce the number of iterations, also after contact switches
      constexpr bool updatePreconditioner = false;
      qpSolver_->update(H, g, a, constraints.b_, d, lowerBound, constraints.f_,
        updatePreconditioner);
    }

    qpSolver_->solve();

    // Solver is recreated after a failure
    if(qpSolver_->results.info.status != proxqp::QPSolverOutput::PROXQP_SOLVED
      || !qpSolver_->results.x.allFinite())
    {
      const auto& info = qpSolver_->results.info;
      std::ostringstream reason;
      reason << "QP solver status " << statusName(info.status)
             << (qpSolver_->results.x.allFinite() ? "" : " (solution not finite)")
             << ", iterations " << info.iter << ", primal residual " << info.pri_res
             << ", dual residual " << info.dua_res << ", constraints: " << equalityConstraintsDimension
             << " equality, " << inequalityConstraintsDimension << " inequality"
             << (dimensionsChanged ? ", solver recreated" : "");
      failureReason = reason.str();
      qpSolver_.reset();
      return false;
    }

    return true;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  Task WeightedWbc::formulateWeightedTask(scalar_t time)
  {
    std::vector<Task> tasks;
    tasks.reserve(MAX_TASK_NUMBER);

    // Tasks are scaled in place by sqrt(weight), so that cost is weight * ||a x - b||^2
    if(settings_.useBaseTrackingTask)
    {
      tasks.push_back(std::sqrt(weights_.weightBaseTrackingTask) * formulateBaseTrackingTask());
    }

    if(settings_.useEndEffectorsTrackingTask)
    {
      tasks.push_back(std::sqrt(weights_.weightEndEffectorsTrackingTask) * formulateEndEffectorsTrackingTask());
    }

    if(settings_.useContactForceTrackingTask)
    {
      tasks.push_back(std::sqrt(weights_.weightContactForceTrackingTask) * formulateContactForceTrackingTask());
    }

    // Soft torque rate (empty without a valid previous solution)
    if(weights_.weightTorqueRateTask > 0.0)
    {
      tasks.push_back(std::sqrt(weights_.weightTorqueRateTask) * formulateTorqueRateTask(time));
    }

    // References are taken after all insertions, so they stay valid
    std::vector<std::reference_wrapper<const Task>> weightedTasks(tasks.begin(), tasks.end());

    if(settings_.useTorqueRegularizationTask)
    {
      // Constant task, not copied
      weightedTasks.emplace_back(torqueRegularizationTask_);
    }

    return Task::stack(weightedTasks, numberOfDecisionVariables_);
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  Task WeightedWbc::formulateConstraints(const Task* torqueRateLimits)
  {
    std::vector<Task> tasks;
    tasks.reserve(MAX_TASK_NUMBER);

    std::vector<std::reference_wrapper<const Task>> constraints;
    constraints.reserve(MAX_TASK_NUMBER);

    if(settings_.useDynamicsTask)
    {
      constraints.emplace_back(tasks.emplace_back(formulateDynamicsTask()));
    }

    if(settings_.useTorqueLimitsTask)
    {
      // Constant task, not copied
      constraints.emplace_back(torqueLimitsTask_);
    }

    if(settings_.useKinematicContactTask)
    {
      constraints.emplace_back(tasks.emplace_back(formulateKinematicContactTask()));
    }

    if(settings_.useFrictionConeTask)
    {
      constraints.emplace_back(tasks.emplace_back(formulateFrictionConeTask()));
    }

    if(torqueRateLimits != nullptr)
    {
      constraints.emplace_back(*torqueRateLimits);
    }

    return Task::stack(constraints, numberOfDecisionVariables_);
  }

  WeightedWbc::Weights loadWeightedWbcSettings(const std::string& filename,
    const std::string& fieldName, bool verbose)
  {
    WeightedWbc::Weights weights;

    boost::property_tree::ptree pt;
    read_info(filename, pt);

    if(verbose) 
    {
      std::cerr << "\n #### Legged Weighted Whole Body Controller Weights :";
      std::cerr << "\n #### =============================================================================\n";
    }

    loadData::loadPtreeValue(pt, weights.weightBaseTrackingTask, fieldName + ".weightBaseTrackingTask", verbose);
    if(weights.weightBaseTrackingTask < 0.0)
    {
      throw std::invalid_argument("[WeightedWbc]: Base tracking task weight smaller than 0!");
    }
    
    loadData::loadPtreeValue(pt, weights.weightEndEffectorsTrackingTask, fieldName + ".weightEndEffectorsTrackingTask", verbose);
    if(weights.weightEndEffectorsTrackingTask < 0.0)
    {
      throw std::invalid_argument("[WeightedWbc]: End effector tracking task weight smaller than 0!");
    }
    
    loadData::loadPtreeValue(pt, weights.weightContactForceTrackingTask, fieldName + ".weightContactForceTrackingTask", verbose);
    if(weights.weightContactForceTrackingTask < 0.0)
    {
      throw std::invalid_argument("[WeightedWbc]: Contact force tracking task weight smaller than 0!");
    }

    loadData::loadPtreeValue(pt, weights.weightTorqueRegularizationTask, fieldName + ".weightTorqueRegularizationTask", verbose);
    if(weights.weightTorqueRegularizationTask < 0.0)
    {
      throw std::invalid_argument("[WeightedWbc]: Torque regularization task weight smaller than 0!");
    }

    // Required (0.0: soft torque rate not used)
    if(!pt.get_child_optional(fieldName + ".weightTorqueRateTask"))
    {
      throw std::invalid_argument("[WeightedWbc]: weightTorqueRateTask must be set (0.0: not used)!");
    }
    loadData::loadPtreeValue(pt, weights.weightTorqueRateTask, fieldName + ".weightTorqueRateTask", verbose);
    if(!std::isfinite(weights.weightTorqueRateTask) || weights.weightTorqueRateTask < 0.0)
    {
      throw std::invalid_argument("[WeightedWbc]: Torque rate task weight smaller than 0 or not finite!");
    }

    if(verbose) 
    {
      std::cerr << " #### =============================================================================" <<
      std::endl;
    }

    return weights;
  }
} // namespace legged_whole_body_control