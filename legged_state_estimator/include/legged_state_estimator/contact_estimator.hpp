/******************************************************************************
BSD 3-Clause License

Copyright (c) 2019, Ross Hartley
Copyright (c) 2023, mayataka
Modified by Bartłomiej Krajewski (https://github.com/BartlomiejK2), 2026
All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

1. Redistributions of source code must retain the above copyright notice, this
   list of conditions and the following disclaimer.

2. Redistributions in binary form must reproduce the above copyright notice,
   this list of conditions and the following disclaimer in the documentation
   and/or other materials provided with the distribution.

3. Neither the name of the copyright holder nor the names of its
   contributors may be used to endorse or promote products derived from
   this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
******************************************************************************/

#ifndef __LEGGED_STATE_ESTIMATOR_CONTACT_ESTIMATOR__
#define __LEGGED_STATE_ESTIMATOR_CONTACT_ESTIMATOR__

#include <array>
#include <utility>
#include <vector>

#include <legged_state_estimator/types.hpp>
#include <legged_state_estimator/robot_model.hpp>

namespace legged_state_estimator 
{
  ///
  /// @class ContactEstimatorSettings
  /// @brief Settings of the contact estimator.
  ///
  struct ContactEstimatorSettings 
  {
    ///
    /// @brief A parameter of the logistic regression for the contact state (on/off).
    ///
    std::vector<ocs2::scalar_t> beta0;

    ///
    /// @brief A parameter of the logistic regression for the contact state (on/off).
    ///
    std::vector<ocs2::scalar_t> beta1;

    ///
    /// @brief A parameter in computing the contact force covariances.
    ///
    ocs2::scalar_t contact_force_covariance_alpha = 0.0;

    ///
    /// @brief Threshold to determine the contact state from contact probabilities.
    /// Must be in (0, 1) (zero default is rejected by the contact estimator).
    ///
    ocs2::scalar_t contact_probability_threshold = 0.0;
  };

  ///
  /// @class ContactEstimator
  /// @brief Contact estimator. Contact forces are estimated from the joint torques of
  /// the leg of each contact, legs are found in the robot model, so the order of the
  /// contact frames does not have to match the order of legs (joints) in the URDF.
  ///
  class ContactEstimator
  {
    public:
      ///
      /// @brief Constructor.
      /// @param[in] robot_model Robot model. Every contact must be moved by exactly
      /// 3 joints (3 DoF leg) and contacts must not share joints, otherwise
      /// std::invalid_argument is thrown.
      /// @param[in] settings Contact estimator settings.
      ///
      ContactEstimator(const RobotModel& robot_model,
        const ContactEstimatorSettings& settings);
      
      ///
      /// @brief Default constructor.
      ///
      ContactEstimator();
      
      ///
      /// @brief Default destructor.
      ///
      ~ContactEstimator() = default;
      
      ContactEstimator(const ContactEstimator&) = default;
      ContactEstimator& operator=(const ContactEstimator&) = default;
      ContactEstimator(ContactEstimator&&) noexcept = default;
      ContactEstimator& operator=(ContactEstimator&&) noexcept = default;
      
      ///
      /// @brief Resets the estimation to the state after construction.
      ///
      void reset();

      ///
      /// @brief Contact force covariance of a leg whose force could not be
      /// estimated (singular leg Jacobian), the leg is not in contact then.
      ///
      static constexpr ocs2::scalar_t INVALID_CONTACT_FORCE_COVARIANCE = 1.0e12;
      
      ///
      /// @brief Updates the estimation.
      /// @param[in] robot_model Robot model.
      /// @param[in] tauJ Current joint torque.
      ///
      void update(const RobotModel& robot_model, const ocs2::vector_t& tauJ);
      
      ///
      /// @brief Set the parameters.
      /// @param[in] settings Settings.
      ///
      void setParameters(const ContactEstimatorSettings& settings);
      
      ///
      /// @brief Get the contact state, i.e., on/off of the contacts.
      ///
      const std::vector<std::pair<int, bool>>& getContactState() const;
      
      ///
      /// @brief Get the contact probabilities.
      /// @return const reference to the contact probabilities.
      ///
      const std::vector<ocs2::scalar_t>& getContactProbability() const;
      
      ///
      /// @brief Get the contact force covariances.
      /// @return const reference to the contact force covariances.
      ///
      const std::vector<ocs2::scalar_t>& getContactForceCovariance() const;
      
      ///
      /// @brief Get the contact force estimates.
      /// @return const reference to the contact force estimates, expressed in
      /// the frame of the robot model kinematics (world frame when used by
      /// LeggedStateEstimator).
      ///
      const std::vector<vector3_t>& getContactForceEstimate() const;
      
      ///
      /// @brief Get the normal contact force estimates.
      /// @return const reference to the normal contact force estimates.
      ///
      const std::vector<ocs2::scalar_t>& getNormalContactForceEstimate() const;
      
      ///
      /// @brief Get the contact normal surface.
      /// @return const reference to the contact normal surface.
      ///
      const std::vector<vector3_t>& getContactSurfaceNormal() const;
      
      ///
      /// @brief Sets the contact normal surface.
      /// @param[in] Contact Contact normal vectors, expressed in the same frame
      /// as the contact forces.
      ///
      void setContactSurfaceNormal(
        const std::vector<vector3_t>& contact_surface_normal);
      
      void disp(std::ostream& os) const;
      
      friend std::ostream& operator<<(std::ostream& os, const ContactEstimator& d);
      
      EIGEN_MAKE_ALIGNED_OPERATOR_NEW
      
    private:
      ContactEstimatorSettings settings_;
      std::vector<vector3_t> contact_force_estimate_;
      std::vector<vector3_t> contact_force_estimate_prev_;
      std::vector<vector3_t> contact_surface_normal_;
      std::vector<ocs2::scalar_t> normal_contact_force_estimate_;
      std::vector<ocs2::scalar_t> normal_contact_force_estimate_prev_; 
      std::vector<ocs2::scalar_t> contact_probability_; 
      std::vector<ocs2::scalar_t> contact_force_covariance_;
      std::vector<std::pair<int, bool>> contact_state_;
      // Indices of the joints of the leg of each contact in the joint vectors (qJ, dqJ, tauJ),
      // ordered from the base to the contact
      std::vector<std::array<int, 3>> contact_joint_indices_;
      int num_contacts_;
  };
} // namespace legged_state_estimator

#endif // LEGGED_STATE_ESTIMATOR_CONTACT_ESTIMATOR__ 