#include <legged_state_estimator/legged_state_estimator.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

#include <Eigen/Geometry>


namespace legged_state_estimator 
{
  using namespace ocs2;
  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  LeggedStateEstimator::LeggedStateEstimator(const std::string& urdf_path,
    const LeggedStateEstimatorSettings& settings):
      settings_(settings), inekf_(settings.inekf_noise_params),
      leg_kinematics_(), robot_model_(urdf_path, settings.base_frame,
        settings.imu_frame, settings.contact_frames),
      lpf_gyro_accel_world_(settings.sampling_time, settings.lpf_gyro_accel_cutoff_frequency),
      lpf_lin_accel_world_(settings.sampling_time, settings.lpf_lin_accel_cutoff_frequency),
      lpf_dqJ_(settings.sampling_time, settings.lpf_dqJ_cutoff_frequency, robot_model_.nJ()),
      lpf_ddqJ_(settings.sampling_time, settings.lpf_ddqJ_cutoff_frequency, robot_model_.nJ()),
      lpf_tauJ_(settings.sampling_time, settings.lpf_tauJ_cutoff_frequency, robot_model_.nJ()),
      imu_gyro_raw_world_(vector3_t::Zero()), 
      imu_gyro_raw_world_prev_(vector3_t::Zero()), 
      imu_gyro_accel_world_(vector3_t::Zero()), 
      imu_gyro_accel_local_(vector3_t::Zero()), 
      imu_lin_accel_raw_world_(vector3_t::Zero()), 
      imu_lin_accel_local_(vector3_t::Zero()),
      base_pos_estimate_(vector3_t::Zero()),
      base_lin_vel_world_estimate_(vector3_t::Zero()), 
      base_lin_vel_local_estimate_(vector3_t::Zero()),
      base_ang_vel_world_estimate_(vector3_t::Zero()), 
      base_ang_vel_local_estimate_(vector3_t::Zero()),
      imu_gyro_bias_estimate_(vector3_t::Zero()), 
      imu_lin_acc_bias_estimate_(vector3_t::Zero()),
      base_rot_estimate_(matrix3_t::Identity()),
      imu_raw_(vector6_t::Zero()),
      base_quat_estimate_(Eigen::Quaterniond::Identity().coeffs()),
      imu_filters_initialized_(false),
      joint_filters_initialized_(false),
      imu_measurement_available_(false),
      joint_measurement_available_(false),
      estimate_time_available_(false),
      estimate_time_(0.0),
      last_imu_time_(0.0),
      last_joint_time_(0.0),
      contacts_available_(false),
      last_contacts_time_(0.0)
  {
    if(settings.sampling_time <= 0.0) 
    {
      throw std::invalid_argument(
        "[LeggedStateEstimator] invalid argment: sampling_time must be positive");
    }

    if(!std::isfinite(settings.initial_gyroscope_bias_noise) || !(settings.initial_gyroscope_bias_noise > 0.0) ||
       !std::isfinite(settings.initial_accelerometer_bias_noise) || !(settings.initial_accelerometer_bias_noise > 0.0))
    {
      throw std::invalid_argument(
        "[LeggedStateEstimator] invalid argment: initial gyroscope and accelerometer bias noises must be positive");
    }

    // One radius for each contact, 0.0 for point or surface contacts
    contact_sphere_radiuses_ = settings.contact_sphere_radiuses;
    if(contact_sphere_radiuses_.size() != robot_model_.numContacts())
    {
      throw std::invalid_argument(
        "[LeggedStateEstimator] invalid argment: contact_sphere_radiuses.size() must be " + std::to_string(robot_model_.numContacts()));
    }
    for(const scalar_t radius: contact_sphere_radiuses_)
    {
      if(!std::isfinite(radius) || radius < 0.0)
      {
        throw std::invalid_argument(
          "[LeggedStateEstimator] invalid argment: contact sphere radiuses must be finite and not negative");
      }
    }
    if(!std::isfinite(settings.liftoff_velocity_threshold) || settings.liftoff_velocity_threshold < 0.0 ||
       settings.liftoff_samples < 1 ||
       !std::isfinite(settings.liftoff_noise_velocity) || settings.liftoff_noise_velocity < 0.0)
    {
      throw std::invalid_argument(
        "[LeggedStateEstimator] invalid argment: liftoff velocity threshold and noise velocity must be finite "
        "and not negative, liftoff samples at least 1");
    }
    contact_inputs_.assign(robot_model_.numContacts(), false);
    liftoff_detected_.assign(robot_model_.numContacts(), false);
    liftoff_samples_above_.assign(robot_model_.numContacts(), 0);
    previous_contact_positions_in_imu_.assign(robot_model_.numContacts(), vector3_t::Zero());
    previous_contact_positions_valid_.assign(robot_model_.numContacts(), false);
    contact_normal_velocities_.assign(robot_model_.numContacts(), 0.0);

    rolling_offsets_.assign(robot_model_.numContacts(), vector3_t::Zero());
    previous_contact_rotations_.assign(robot_model_.numContacts(), matrix3_t::Identity());
    previous_rolling_contacts_.assign(robot_model_.numContacts(), false);

    if(settings.use_contact_estimator)
    {
      contact_estimator_ptr_ = std::make_unique<ContactEstimator>(robot_model_, 
        settings.contact_estimator_settings);
    }

    const scalar_t contact_position_cov = settings.contact_position_noise * settings.contact_position_noise;
    const scalar_t contact_rotation_cov = settings.contact_rotation_noise * settings.contact_rotation_noise;
    
    // InEKF covariance convention: rotation first, then position
    matrix6_t cov_leg = matrix6_t::Zero();
    cov_leg.topLeftCorner<3, 3>() = contact_rotation_cov * matrix3_t::Identity();
    cov_leg.bottomRightCorner<3, 3>() = contact_position_cov * matrix3_t::Identity();
    for(int  i = 0;  i < settings.contact_frames.size(); ++i) 
    {
      leg_kinematics_.emplace_back(i, Eigen::Matrix4d::Identity(), cov_leg);
    }
    imu_raw_.setZero();
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LeggedStateEstimator::init(const vector3_t& base_pos, 
    const vector4_t& base_quat, const vector3_t& base_lin_vel_world, 
    const vector3_t& imu_gyro_bias, const vector3_t& imu_lin_accel_bias) 
  {
    // InEKF estimates the IMU state, IMU is rigidly attached to the base
    // (angular velocity is assumed to be zero at initialization)
    const pinocchio::SE3& imu_in_base = robot_model_.getImuPlacementInBase();
    const matrix3_t base_rotation = Eigen::Quaterniond(base_quat).toRotationMatrix();
    InEKFState initial_state;
    initial_state.setPosition(base_pos + base_rotation * imu_in_base.translation());
    initial_state.setRotation(base_rotation * imu_in_base.rotation());
    initial_state.setVelocity(base_lin_vel_world);
    initial_state.setGyroscopeBias(imu_gyro_bias);
    initial_state.setAccelerometerBias(imu_lin_accel_bias);

    // Biases are known from calibration. Default (identity) covariance would let kinematics change them at once
    const scalar_t gyro_bias_cov = settings_.initial_gyroscope_bias_noise * settings_.initial_gyroscope_bias_noise;
    const scalar_t accel_bias_cov = settings_.initial_accelerometer_bias_noise * settings_.initial_accelerometer_bias_noise;
    initial_state.setGyroscopeBiasCovariance(gyro_bias_cov * matrix3_t::Identity());
    initial_state.setAccelerometerBiasCovariance(accel_bias_cov * matrix3_t::Identity());

    // Contact points of previous estimation are not in the new state, filter would still index them.
    // clear() also resets noise parameters, so they are set again
    inekf_.clear();
    inekf_.setNoiseParams(settings_.inekf_noise_params);
    inekf_.setState(initial_state);

    lpf_gyro_accel_world_.reset();
    lpf_lin_accel_world_.reset();
    lpf_dqJ_.reset();
    lpf_ddqJ_.reset();
    lpf_tauJ_.reset();
    // Filters are started from the first measurements in the next update,
    // propagation needs a new IMU measurement and estimate time comes from the first measurement
    imu_filters_initialized_ = false;
    joint_filters_initialized_ = false;
    imu_measurement_available_ = false;
    joint_measurement_available_ = false;
    estimate_time_available_ = false;
    // Contact states were cleared with the filter
    contacts_available_ = false;
    std::fill(rolling_offsets_.begin(), rolling_offsets_.end(), vector3_t::Zero());
    std::fill(previous_rolling_contacts_.begin(), previous_rolling_contacts_.end(), false);
    std::fill(contact_inputs_.begin(), contact_inputs_.end(), false);
    std::fill(liftoff_detected_.begin(), liftoff_detected_.end(), false);
    std::fill(liftoff_samples_above_.begin(), liftoff_samples_above_.end(), 0);
    std::fill(previous_contact_positions_valid_.begin(), previous_contact_positions_valid_.end(), false);
    std::fill(contact_normal_velocities_.begin(), contact_normal_velocities_.end(), 0.0);

    if(contact_estimator_ptr_)
    {
      contact_estimator_ptr_->reset();
    }

    // Estimates are for the initial state right away (angular velocity is assumed to be zero),
    // IMU measurement is set again before it is used
    imu_raw_.setZero();
    restoreEstimates();
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LeggedStateEstimator::init(const vector3_t& base_pos,
    const vector4_t& base_quat, const vector_t& qJ, 
    const std::vector<scalar_t>& ground_height, 
    const vector3_t& base_lin_vel_world, const vector3_t& imu_gyro_bias,
    const vector3_t& imu_lin_accel_bias) 
  {
    if(qJ.size() != robot_model_.nJ()) 
    {
      throw std::invalid_argument(
        "[LeggedStateEstimator] invalid argment: qJ.size() must be " + std::to_string(robot_model_.nJ()));
    }
    if(ground_height.size() != robot_model_.numContacts()) 
    {
      throw std::invalid_argument(
        "[LeggedStateEstimator] invalid argment: ground_height.size() must be " + std::to_string(robot_model_.numContacts()));
    }
    // Kinematics is computed for the floating base (root joint), base frame is rigidly attached to it
    const matrix3_t base_rotation = Eigen::Quaterniond(base_quat).toRotationMatrix();
    const matrix3_t root_rotation = base_rotation * robot_model_.getBasePlacementInRoot().rotation().transpose();
    robot_model_.updateKinematics(vector3_t::Zero(), Eigen::Quaterniond(root_rotation).coeffs(), qJ);

    scalar_t base_height = 0;
    for(int  i = 0;  i < robot_model_.numContacts(); ++i) 
    {
      base_height += (robot_model_.getBasePosition().coeff(2)
        - robot_model_.getContactPosition(i).coeff(2) + ground_height[i]);
    }

    base_height /= robot_model_.numContacts();

    const vector3_t base_pos_correct = {base_pos.coeff(0), base_pos.coeff(1), 
      base_height};

    init(base_pos_correct, base_quat, base_lin_vel_world, 
      imu_gyro_bias, imu_lin_accel_bias);
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LeggedStateEstimator::update(const vector3_t& imu_gyro_raw, 
    const vector3_t& imu_lin_accel_raw, const vector_t& qJ, 
    const vector_t& dqJ, const vector_t& tauJ) 
  {
    update(imu_gyro_raw, imu_lin_accel_raw, qJ, dqJ, tauJ, settings_.sampling_time);
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LeggedStateEstimator::update(const vector3_t& imu_gyro_raw, 
    const vector3_t& imu_lin_accel_raw, const vector_t& qJ, 
    const vector_t& dqJ, const vector_t& tauJ, const scalar_t dt) 
  {
    if(!settings_.use_contact_estimator)
    {
      throw std::invalid_argument(
        "[LeggedStateEstimator] wrong version of update() method used, use_contact_estimator is set to false");
    }

    checkUpdateArguments(qJ, dqJ, tauJ, dt);

    // New IMU measurement is used for the whole time step
    setImuMeasurement(imu_gyro_raw, imu_lin_accel_raw);
    inekf_.Propagate(imu_raw_, dt);
    processImuMeasurement(dt);

    processJointMeasurements(qJ, dqJ, tauJ, dt);

    if(contact_estimator_ptr_)
    {
      contact_estimator_ptr_->update(robot_model_, lpf_tauJ_.getEstimate());
      setContactInputs(contact_estimator_ptr_->getContactState());
    }

    correctKinematics(dt);
    restoreEstimates();
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LeggedStateEstimator::update(const vector3_t& imu_gyro_raw, 
    const vector3_t& imu_lin_accel_raw, 
    const ocs2::vector_t& qJ, const ocs2::vector_t& dqJ, const ocs2::vector_t& tauJ, 
    const std::vector<std::pair<int,bool>>& contacts)
  {
    update(imu_gyro_raw, imu_lin_accel_raw, qJ, dqJ, tauJ, contacts, settings_.sampling_time);
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LeggedStateEstimator::update(const vector3_t& imu_gyro_raw, 
    const vector3_t& imu_lin_accel_raw, 
    const ocs2::vector_t& qJ, const ocs2::vector_t& dqJ, const ocs2::vector_t& tauJ, 
    const std::vector<std::pair<int,bool>>& contacts, const scalar_t dt)
  {
    if(settings_.use_contact_estimator)
    {
      throw std::invalid_argument(
        "[LeggedStateEstimator] wrong version of update() method used, use_contact_estimator is set to true");
    }

    checkUpdateArguments(qJ, dqJ, tauJ, dt);

    // New IMU measurement is used for the whole time step
    setImuMeasurement(imu_gyro_raw, imu_lin_accel_raw);
    inekf_.Propagate(imu_raw_, dt);
    processImuMeasurement(dt);

    processJointMeasurements(qJ, dqJ, tauJ, dt);

    setContactInputs(contacts);

    correctKinematics(dt);
    restoreEstimates();
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LeggedStateEstimator::updateImu(const vector3_t& imu_gyro_raw,
    const vector3_t& imu_lin_accel_raw, const scalar_t time)
  {
    if(imu_measurement_available_ && !(time > last_imu_time_))
    {
      throw std::invalid_argument(
        "[LeggedStateEstimator] invalid argment: IMU measurement times must increase, got "
        + std::to_string(time) + " after " + std::to_string(last_imu_time_));
    }

    // First measurement after init() only starts the filters, time step is not used
    const scalar_t dt = imu_measurement_available_ ? time - last_imu_time_ : settings_.sampling_time;

    if(imu_measurement_available_)
    {
      // Trapezoidal integration between the previous and the new measurement
      propagateToImuMeasurement(imu_gyro_raw, imu_lin_accel_raw, time);
      setImuMeasurement(imu_gyro_raw, imu_lin_accel_raw);
    }
    else
    {
      // Nothing to hold yet, new measurement is also used up to its time
      setImuMeasurement(imu_gyro_raw, imu_lin_accel_raw);
      propagateTo(time);
    }

    processImuMeasurement(dt);
    last_imu_time_ = time;

    // Angular velocity estimate comes from the newest gyro measurement
    restoreEstimates();
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LeggedStateEstimator::updateContacts(const std::vector<std::pair<int,bool>>& contacts,
    const scalar_t time)
  {
    if(settings_.use_contact_estimator)
    {
      throw std::invalid_argument(
        "[LeggedStateEstimator] updateContacts() used, but use_contact_estimator is set to true");
    }

    // Contact stamps are often not set, so equal times are accepted, only older ones are rejected
    if(contacts_available_ && time < last_contacts_time_)
    {
      throw std::invalid_argument(
        "[LeggedStateEstimator] invalid argment: contact states older than previous ones, got "
        + std::to_string(time) + " after " + std::to_string(last_contacts_time_));
    }

    // Unknown contact would be ignored by the filter, duplicated one would make the state ambiguous
    std::vector<bool> contact_seen(robot_model_.numContacts(), false);
    for(const auto& [contact_id, in_contact]: contacts)
    {
      if(contact_id < 0 || contact_id >= robot_model_.numContacts() || contact_seen[contact_id])
      {
        throw std::invalid_argument(
          "[LeggedStateEstimator] invalid argment: unknown or duplicated contact id " + std::to_string(contact_id));
      }
      contact_seen[contact_id] = true;
    }

    // Contact states are used by the following corrections
    setContactInputs(contacts);
    last_contacts_time_ = time;
    contacts_available_ = true;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LeggedStateEstimator::correct(const vector_t& qJ, const vector_t& dqJ,
    const vector_t& tauJ, const scalar_t time)
  {
    if(!settings_.use_contact_estimator && !contacts_available_)
    {
      throw std::logic_error(
        "[LeggedStateEstimator] correct() needs contact states, call updateContacts() after init() first");
    }

    const scalar_t dt = prepareCorrection(qJ, dqJ, tauJ, time);

    processJointMeasurements(qJ, dqJ, tauJ, dt);

    // Contact estimator gives contact states, otherwise last ones from updateContacts() are used
    if(contact_estimator_ptr_)
    {
      contact_estimator_ptr_->update(robot_model_, lpf_tauJ_.getEstimate());
      setContactInputs(contact_estimator_ptr_->getContactState());
    }

    correctKinematics(dt);
    restoreEstimates();
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  scalar_t LeggedStateEstimator::getEstimateTime() const
  {
    return estimate_time_;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  scalar_t LeggedStateEstimator::prepareCorrection(const vector_t& qJ, const vector_t& dqJ,
    const vector_t& tauJ, const scalar_t time)
  {
    if(joint_measurement_available_ && !(time > last_joint_time_))
    {
      throw std::invalid_argument(
        "[LeggedStateEstimator] invalid argment: joint measurement times must increase, got "
        + std::to_string(time) + " after " + std::to_string(last_joint_time_));
    }

    // First measurement after init() only starts the filters, time step is not used
    const scalar_t dt = joint_measurement_available_ ? time - last_joint_time_ : settings_.sampling_time;

    checkUpdateArguments(qJ, dqJ, tauJ, dt);

    // Last IMU measurement is held until the joint measurement, the next one adds difference to trapezoid
    propagateTo(time);

    last_joint_time_ = time;
    joint_measurement_available_ = true;

    return dt;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LeggedStateEstimator::propagateTo(const scalar_t time)
  {
    // First measurement after init() sets the time of the estimate
    if(!estimate_time_available_)
    {
      estimate_time_ = time;
      estimate_time_available_ = true;
      return;
    }

    // Estimate is never propagated back in time, older measurement is used at the estimate time.
    // Without IMU measurement there is nothing to propagate with, estimate is kept
    if(time > estimate_time_)
    {
      if(imu_measurement_available_)
      {
        inekf_.Propagate(imu_raw_, time - estimate_time_);
      }
      estimate_time_ = time;
    }
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LeggedStateEstimator::propagateToImuMeasurement(const vector3_t& imu_gyro_raw,
    const vector3_t& imu_lin_accel_raw, const scalar_t time)
  {
    vector6_t imu_new;
    imu_new << imu_gyro_raw, imu_lin_accel_raw;

    // Measurement is assumed to change linearly between the previous and the new one
    const scalar_t imu_dt = time - last_imu_time_;
    const vector6_t imu_difference = imu_new - imu_raw_;

    // Part of the time step is already propagated (joint measurement was processed first) with the previous
    // measurement held. Difference to the linear one is added, so result does not depend on the order
    // of IMU and joint measurements
    const scalar_t held_dt = std::clamp(estimate_time_ - last_imu_time_, 0.0, imu_dt);

    // Estimate newer than the new measurement: previous one was held also after the new one
    const scalar_t late_dt = std::max(estimate_time_ - time, 0.0);

    if(held_dt > 0.0)
    {
      // Integrals of (linear - held) measurement over the held part
      const scalar_t held_integral = 0.5 * held_dt * held_dt / imu_dt;
      const scalar_t held_double_integral = held_dt * held_dt * held_dt / (6.0 * imu_dt);

      const scalar_t integral = held_integral + late_dt;
      const scalar_t double_integral = held_double_integral + held_integral * late_dt + 0.5 * late_dt * late_dt;

      const vector3_t gyro_difference = imu_difference.head<3>();
      const vector3_t accel_difference = imu_difference.tail<3>();

      // Biases and gravity are the same in both, only the mean of the state is changed
      InEKFState state = inekf_.getState();
      const matrix3_t rotation = state.getRotation();
      state.setPosition(state.getPosition() + rotation * accel_difference * double_integral);
      state.setVelocity(state.getVelocity() + rotation * accel_difference * integral);
      state.setRotation(rotation * Exp_SO3(gyro_difference * integral));
      inekf_.setState(state);
    }

    // Rest of the time step, mean of the measurement at its start and end
    if(time > estimate_time_)
    {
      const vector6_t imu_start = imu_raw_ + imu_difference * (held_dt / imu_dt);
      const vector6_t imu_mean = 0.5 * (imu_start + imu_new);
      inekf_.Propagate(imu_mean, time - estimate_time_);
      estimate_time_ = time;
    }
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LeggedStateEstimator::checkUpdateArguments(const vector_t& qJ, 
    const vector_t& dqJ, const vector_t& tauJ, const scalar_t dt) const
  {
    if(qJ.size() != robot_model_.nJ()) 
    {
      throw std::invalid_argument(
        "[LeggedStateEstimator] invalid argment: qJ.size() must be " + std::to_string(robot_model_.nJ()));
    }

    if(dqJ.size() != robot_model_.nJ()) 
    {
      throw std::invalid_argument(
        "[LeggedStateEstimator] invalid argment: dqJ.size() must be " + std::to_string(robot_model_.nJ()));
    }

    if(tauJ.size() != robot_model_.nJ()) 
    {
      throw std::invalid_argument(
        "[LeggedStateEstimator] invalid argment: tauJ.size() must be " + std::to_string(robot_model_.nJ()));
    }

    if(!(dt > 0.0)) 
    {
      throw std::invalid_argument(
        "[LeggedStateEstimator] invalid argment: dt must be positive, got " + std::to_string(dt));
    }
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LeggedStateEstimator::setImuMeasurement(const vector3_t& imu_gyro_raw,
    const vector3_t& imu_lin_accel_raw)
  {
    imu_raw_.template head<3>() = imu_gyro_raw;
    imu_raw_.template tail<3>() = imu_lin_accel_raw;
    imu_measurement_available_ = true;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LeggedStateEstimator::processImuMeasurement(const scalar_t dt)
  {
    // Bias corrected IMU measurements expressed with the current state
    const InEKFState& state = inekf_.getState();
    const matrix3_t rotation = state.getRotation();
    const vector3_t imu_gyro_local = imu_raw_.template head<3>() - state.getGyroscopeBias();
    imu_gyro_raw_world_.noalias() = rotation * imu_gyro_local;
    // Accelerometer measures specific force, gravity is added to get the acceleration
    imu_lin_accel_raw_world_.noalias() = rotation * (imu_raw_.template tail<3>() - state.getAccelerometerBias());
    imu_lin_accel_raw_world_.coeffRef(2) += MINUS_GRAVITY_VALUE;

    // Start filters from the first measurements instead of zero
    if(!imu_filters_initialized_)
    {
      lpf_lin_accel_world_.reset(imu_lin_accel_raw_world_);
      lpf_gyro_accel_world_.reset();
      imu_gyro_raw_world_prev_ = imu_gyro_raw_world_;
      imu_filters_initialized_ = true;
    }

    // Process IMU measurements in LPFs (linear acceleration)
    lpf_lin_accel_world_.update(imu_lin_accel_raw_world_, dt);
    imu_lin_accel_local_.noalias() = rotation.transpose() * lpf_lin_accel_world_.getEstimate();

    // Process IMU measurements in LPFs (angular acceleration via a finite difference)
    if(settings_.dynamic_contact_estimation)
    {
      imu_gyro_accel_world_.noalias() = (imu_gyro_raw_world_ - imu_gyro_raw_world_prev_) / dt;
      lpf_gyro_accel_world_.update(imu_gyro_accel_world_, dt);
      imu_gyro_accel_local_.noalias() = rotation.transpose() * lpf_gyro_accel_world_.getEstimate();
    }
    imu_gyro_raw_world_prev_ = imu_gyro_raw_world_;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LeggedStateEstimator::processJointMeasurements(const vector_t& qJ, 
    const vector_t& dqJ, const vector_t& tauJ, const scalar_t dt)
  {
    // Start filters from the first measurements instead of zero
    if(!joint_filters_initialized_)
    {
      lpf_dqJ_.reset(dqJ);
      lpf_ddqJ_.reset();
      lpf_tauJ_.reset(tauJ);
      joint_filters_initialized_ = true;
    }

    // Process joint measurements in LPFs
    if(settings_.dynamic_contact_estimation)
    {
      lpf_ddqJ_.update((dqJ - lpf_dqJ_.getEstimate()) / dt, dt);
    }
    lpf_dqJ_.update(dqJ, dt);
    lpf_tauJ_.update(tauJ, dt);

    // Update contact info (dynamics and contact Jacobians are used only by the contact estimator)
    if(!contact_estimator_ptr_)
    {
      robot_model_.updateLegKinematics(qJ, pinocchio::LOCAL_WORLD_ALIGNED, false);
      return;
    }

    // Kinematics and dynamics use the estimated floating base orientation: gravity points in world -z
    // and contact Jacobians (so also contact forces) are expressed in the world frame
    const InEKFState& state = inekf_.getState();
    const matrix3_t rotation = state.getRotation();
    const pinocchio::SE3& imu_in_root = robot_model_.getImuPlacementInRoot();
    const matrix3_t root_rotation = rotation * imu_in_root.rotation().transpose();
    const vector4_t root_quat = Eigen::Quaterniond(root_rotation).coeffs();
    robot_model_.updateKinematics(vector3_t::Zero(), root_quat, qJ);
    if(settings_.dynamic_contact_estimation)
    {
      // Floating base (root joint) state from the IMU state, IMU is rigidly attached at root_to_imu.
      // Angular velocity uses the current orientation, last IMU measurement can be older than the state
      const vector3_t root_to_imu = root_rotation * imu_in_root.translation();
      const vector3_t imu_gyro_local = imu_raw_.template head<3>() - state.getGyroscopeBias();
      const vector3_t ang_vel_world = rotation * imu_gyro_local;
      const vector3_t& ang_accel_world = lpf_gyro_accel_world_.getEstimate();
      const vector3_t root_lin_vel_world = state.getVelocity() - ang_vel_world.cross(root_to_imu);
      const vector3_t root_lin_accel_world = lpf_lin_accel_world_.getEstimate() - ang_accel_world.cross(root_to_imu)
        - ang_vel_world.cross(ang_vel_world.cross(root_to_imu));
      const vector3_t root_ang_vel_local = imu_in_root.rotation() * imu_gyro_local;
      const vector3_t root_ang_accel_local = imu_in_root.rotation() * imu_gyro_accel_local_;
      const vector3_t root_lin_vel_local = root_rotation.transpose() * root_lin_vel_world;
      // Pinocchio's free-flyer acceleration is the derivative of the local velocity: R^T*a_world - w x v_local
      const vector3_t root_lin_accel_local = root_rotation.transpose() * root_lin_accel_world
        - root_ang_vel_local.cross(root_lin_vel_local);
      robot_model_.updateDynamics(state.getPosition() - root_to_imu, root_quat,
        root_lin_vel_local, root_ang_vel_local, root_lin_accel_local,
        root_ang_accel_local, qJ, dqJ, lpf_ddqJ_.getEstimate());
    }
    else
    {
      robot_model_.updateLegDynamics(qJ, dqJ, root_quat);
    }
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LeggedStateEstimator::setContactInputs(const std::vector<std::pair<int, bool>>& contacts)
  {
    // Contacts that are not given keep their states (as in the filter)
    for(const auto& [contact_id, in_contact]: contacts)
    {
      if(contact_id >= 0 && contact_id < robot_model_.numContacts())
      {
        contact_inputs_[contact_id] = in_contact;
      }
    }
    inekf_.setContacts(contacts);
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LeggedStateEstimator::anticipateLiftoff(const scalar_t dt)
  {
    const InEKFState& state = inekf_.getState();
    const matrix3_t& imu_rotation = state.getRotation();
    const vector3_t imu_gyro_local = imu_raw_.template head<3>() - state.getGyroscopeBias();
    const matrix3_t imu_rotation_transposed = robot_model_.getImuRotation().transpose();
    const scalar_t threshold = settings_.liftoff_velocity_threshold;

    std::vector<std::pair<int, bool>> contacts;
    contacts.reserve(robot_model_.numContacts());

    for(int  i = 0;  i < robot_model_.numContacts(); ++i)
    {
      // Kinematics is computed with identity root, contact position relative to the IMU in the IMU frame
      const vector3_t contact_in_imu = imu_rotation_transposed
        * (robot_model_.getContactPosition(i) - robot_model_.getImuPosition());

      // Velocity of the end effector in the world frame: IMU velocity, base rotation and joint motion
      const bool velocity_valid = previous_contact_positions_valid_[i] && dt > 0.0;
      scalar_t normal_velocity = 0.0;
      if(velocity_valid)
      {
        const vector3_t velocity = state.getVelocity() + imu_rotation * (imu_gyro_local.cross(contact_in_imu)
          + (contact_in_imu - previous_contact_positions_in_imu_[i]) / dt);
        const vector3_t ground_normal = ground_normals_.empty() ? vector3_t::UnitZ() : ground_normals_[i];
        normal_velocity = velocity.dot(ground_normal);
      }
      previous_contact_positions_in_imu_[i] = contact_in_imu;
      previous_contact_positions_valid_[i] = true;
      contact_normal_velocities_[i] = std::max(normal_velocity, 0.0);

      // Detection is kept until the input contact state is reset (next touchdown)
      if(!contact_inputs_[i])
      {
        liftoff_detected_[i] = false;
        liftoff_samples_above_[i] = 0;
      }
      else if(threshold > 0.0)
      {
        liftoff_samples_above_[i] = (velocity_valid && normal_velocity > threshold) ? liftoff_samples_above_[i] + 1 : 0;
        if(liftoff_samples_above_[i] >= settings_.liftoff_samples)
        {
          liftoff_detected_[i] = true;
        }
      }

      contacts.emplace_back(i, contact_inputs_[i] && !liftoff_detected_[i]);
    }

    inekf_.setContacts(contacts);
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LeggedStateEstimator::updateRollingOffsets(const scalar_t dt)
  {
    const InEKFState& state = inekf_.getState();
    const matrix3_t& imu_rotation = state.getRotation();
    const vector3_t imu_gyro_local = imu_raw_.template head<3>() - state.getGyroscopeBias();
    const matrix3_t imu_rotation_transposed = robot_model_.getImuRotation().transpose();
    const auto& contacts = inekf_.getContacts();

    for(int  i = 0;  i < robot_model_.numContacts(); ++i)
    {
      const scalar_t radius = contact_sphere_radiuses_[i];
      if(radius == 0.0) continue;

      const auto contact = contacts.find(i);
      const bool in_contact = contact != contacts.end() && contact->second;

      // Kinematics is computed with identity root, rotation of end effector relative to IMU
      const matrix3_t contact_rotation_in_imu = imu_rotation_transposed * robot_model_.getContactRotation(i);

      if(in_contact && previous_rolling_contacts_[i])
      {
        // Rotation of the end effector in the world frame since previous correction: base rotation measured by
        // gyroscope and joint motion. Estimated orientation is not used, its corrections are not rolling
        const Eigen::AngleAxisd joint_rotation(contact_rotation_in_imu * previous_contact_rotations_[i].transpose());
        const vector3_t rotation = imu_rotation * (joint_rotation.angle() * joint_rotation.axis() + imu_gyro_local * dt);

        // Rolling without slipping: point in contact does not move, sphere center moves by rotation x (r * n).
        // Rotation about the ground normal does not move it
        const vector3_t ground_normal = ground_normals_.empty() ? vector3_t::UnitZ() : ground_normals_[i];
        rolling_offsets_[i] += rotation.cross(radius * ground_normal);
      }
      else
      {
        // New contact point is the sphere center at touchdown
        rolling_offsets_[i].setZero();
      }

      previous_rolling_contacts_[i] = in_contact;
      previous_contact_rotations_[i] = contact_rotation_in_imu;
    }
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LeggedStateEstimator::correctKinematics(const scalar_t dt)
  {
    anticipateLiftoff(dt);
    updateRollingOffsets(dt);

    // Contact positions must be expressed in the IMU frame (frame of the InEKF state). Contact point of rolling
    // spherical end effector is the sphere center at touchdown (it does not move while the sphere rolls)
    const matrix3_t imu_rotation_transposed = robot_model_.getImuRotation().transpose();
    const matrix3_t state_rotation_transposed = inekf_.getState().getRotation().transpose();
    const scalar_t contact_position_cov = settings_.contact_position_noise * settings_.contact_position_noise;
    for(int  i = 0;  i < robot_model_.numContacts(); ++i)
    {
      leg_kinematics_[i].setContactPosition(imu_rotation_transposed
        * (robot_model_.getContactPosition(i) - robot_model_.getImuPosition())
        - state_rotation_transposed * rolling_offsets_[i]);

      scalar_t contact_cov = contact_position_cov;

      // Soft liftoff anticipation, end effector moving away from the ground is trusted less
      if(settings_.liftoff_noise_velocity > 0.0)
      {
        const scalar_t velocity_ratio = contact_normal_velocities_[i] / settings_.liftoff_noise_velocity;
        contact_cov *= 1.0 + velocity_ratio * velocity_ratio;
      }

      if(contact_estimator_ptr_)
      {
        contact_cov += contact_estimator_ptr_->getContactForceCovariance()[i];
      }

      leg_kinematics_[i].setContactPositionCovariance(
        contact_cov*matrix3_t::Identity());
    }

    // Process kinematics measurements in InEKF
    inekf_.CorrectKinematics(leg_kinematics_);
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LeggedStateEstimator::restoreEstimates()
  {
    // Restore estimates, InEKF estimates the IMU state which is converted to the base frame
    const InEKFState& state = inekf_.getState();
    const pinocchio::SE3& imu_in_base = robot_model_.getImuPlacementInBase();
    imu_gyro_bias_estimate_ = state.getGyroscopeBias();
    imu_lin_acc_bias_estimate_ = state.getAccelerometerBias();
    const vector3_t imu_ang_vel_local = imu_raw_.template head<3>() - imu_gyro_bias_estimate_;

    base_rot_estimate_.noalias() = state.getRotation() * imu_in_base.rotation().transpose();
    base_quat_estimate_ = Eigen::Quaterniond(base_rot_estimate_).coeffs();
    const vector3_t base_to_imu = base_rot_estimate_ * imu_in_base.translation();
    base_pos_estimate_ = state.getPosition() - base_to_imu;
    base_ang_vel_local_estimate_.noalias() = imu_in_base.rotation() * imu_ang_vel_local;
    base_ang_vel_world_estimate_.noalias() = base_rot_estimate_ * base_ang_vel_local_estimate_;
    base_lin_vel_world_estimate_ = state.getVelocity() - base_ang_vel_world_estimate_.cross(base_to_imu);
    base_lin_vel_local_estimate_.noalias() = base_rot_estimate_.transpose() * base_lin_vel_world_estimate_;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void LeggedStateEstimator::setGroundNormals(const std::vector<vector3_t>& ground_normals)
  {
    if(!ground_normals.empty() && ground_normals.size() != robot_model_.numContacts())
    {
      throw std::invalid_argument(
        "[LeggedStateEstimator] invalid argment: ground_normals.size() must be 0 (flat ground) or "
        + std::to_string(robot_model_.numContacts()));
    }

    std::vector<vector3_t> normalized_ground_normals;
    for(int  i = 0;  i < ground_normals.size(); ++i)
    {
      const scalar_t norm = ground_normals[i].norm();
      if(!(norm > SCALAR_EPSILON))
      {
        throw std::invalid_argument(
          "[LeggedStateEstimator] invalid argment: ground normal " + std::to_string(i) + " must be non-zero");
      }
      normalized_ground_normals.push_back(ground_normals[i] / norm);
    }
    ground_normals_ = std::move(normalized_ground_normals);

    if(contact_estimator_ptr_)
    {
      std::vector<vector3_t> contact_normals(robot_model_.numContacts());
      for(int  i = 0;  i < robot_model_.numContacts(); ++i)
      {
        // Ground normals are normalized above, no ground normals means flat ground
        const vector3_t normal = [&](){
        if(ground_normals_.size() == 0)
        {
          return vector3_t(0.0, 0.0, 1.0);
        }
        else
        {
          return ground_normals_[i];
        }}();
        contact_normals[i] = normal;
      }
      contact_estimator_ptr_->setContactSurfaceNormal(contact_normals);
    }
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  const std::vector<vector3_t>& LeggedStateEstimator::getGroundNormals() const
  {
    return ground_normals_;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  const std::map<int, bool>& LeggedStateEstimator::getContactStates() const
  {
    return inekf_.getContacts();
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  vector3_t LeggedStateEstimator::getContactPositionEstimate(const int contact) const
  {
    if(contact < 0 || contact >= robot_model_.numContacts())
    {
      throw std::invalid_argument(
        "[LeggedStateEstimator] invalid argment: contact index must be in [0, " 
        + std::to_string(robot_model_.numContacts()) + ")");
    }

    // Kinematics is computed with a root that is not the estimated one, contact position relative to the
    // IMU in the IMU frame does not depend on it (the same as in kinematic corrections)
    const matrix3_t imu_rotation_transposed = robot_model_.getImuRotation().transpose();
    const vector3_t contact_in_imu = imu_rotation_transposed
      * (robot_model_.getContactPosition(contact) - robot_model_.getImuPosition());

    const InEKFState& state = inekf_.getState();
    return state.getPosition() + state.getRotation() * contact_in_imu;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  const vector3_t& LeggedStateEstimator::getBasePositionEstimate() const
  {
    return base_pos_estimate_;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  const matrix3_t& LeggedStateEstimator::getBaseRotationEstimate() const 
  {
    return base_rot_estimate_;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  const vector4_t& LeggedStateEstimator::getBaseQuaternionEstimate() const 
  {
    return base_quat_estimate_;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  const vector3_t& LeggedStateEstimator::getBaseLinearVelocityEstimateWorld() const 
  {
    return base_lin_vel_world_estimate_;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  const vector3_t LeggedStateEstimator::getBaseLinearVelocityEstimateLocal() const 
  {
    return base_lin_vel_local_estimate_;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  const vector3_t& LeggedStateEstimator::getBaseAngularVelocityEstimateWorld() const 
  {
    return base_ang_vel_world_estimate_;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  const vector3_t& LeggedStateEstimator::getBaseAngularVelocityEstimateLocal() const 
  {
    return base_ang_vel_local_estimate_;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  const vector3_t& LeggedStateEstimator::getIMUGyroBiasEstimate() const 
  {
    return imu_gyro_bias_estimate_;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  const vector3_t& LeggedStateEstimator::getIMULinearAccelerationBiasEstimate() const 
  {
    return imu_lin_acc_bias_estimate_;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  const vector_t& LeggedStateEstimator::getJointVelocityEstimate() const 
  {
    return lpf_dqJ_.getEstimate();
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  const vector_t& LeggedStateEstimator::getJointAccelerationEstimate() const 
  {
    return lpf_ddqJ_.getEstimate();
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  const vector_t& LeggedStateEstimator::getJointTorqueEstimate() const 
  {
    return lpf_tauJ_.getEstimate();
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  const ContactEstimator& LeggedStateEstimator::getContactEstimator() const
  {
    if(!contact_estimator_ptr_)
    {
      throw std::logic_error(
        "[LeggedStateEstimator] contact estimator is not used, use_contact_estimator is set to false");
    }
    return *contact_estimator_ptr_;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  const LeggedStateEstimatorSettings& LeggedStateEstimator::getSettings() const 
  {
    return settings_;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  const RobotModel& LeggedStateEstimator::getRobotModel() const 
  {
    return robot_model_;
  }
} // namespace legged_state_estimator
