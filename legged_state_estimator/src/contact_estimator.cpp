#include <legged_state_estimator/contact_estimator.hpp>

#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

namespace legged_state_estimator 
{
  using namespace ocs2;

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  ContactEstimator::ContactEstimator(const RobotModel& robot_model,
    const ContactEstimatorSettings& settings): settings_(settings),
      contact_force_estimate_(robot_model.numContacts(), vector3_t::Zero()),
      contact_force_estimate_prev_(robot_model.numContacts(), vector3_t::Zero()),
      contact_surface_normal_(robot_model.numContacts(), vector3_t::Zero()),
      normal_contact_force_estimate_(robot_model.numContacts(), 0),
      normal_contact_force_estimate_prev_(robot_model.numContacts(), 0),
      contact_probability_(robot_model.numContacts(), 0),
      contact_force_covariance_(robot_model.numContacts(), 0),
      contact_state_(),
      contact_joint_indices_(robot_model.numContacts()),
      num_contacts_(robot_model.numContacts())
  {
    if(settings.beta0.size() != num_contacts_)
    {
      throw std::invalid_argument(
        "[ContactEstimator] invalid argment: settings.beta0.size() is " + std::to_string(settings.beta0.size())
        + ", but must be equal to number of contacts: " + std::to_string(num_contacts_));
    }

    if(settings.beta1.size() != num_contacts_)
    {
      throw std::invalid_argument(
        "[ContactEstimator] invalid argment: settings.beta1.size() is " + std::to_string(settings.beta1.size())
        + ", but must be equal to number of contacts: " + std::to_string(num_contacts_));
    }

    // Force of contact i is estimated from the torques of the joints of its leg, found in the model
    // (joints between the base and the contact frame), so the order of contact frames is arbitrary
    const std::vector<std::string> joint_names = robot_model.getJointNames();
    const auto joint_name = [&](int joint_index)
    {
      return joint_index < static_cast<int>(joint_names.size()) ? joint_names[joint_index]
        : std::to_string(joint_index);
    };

    // Contact moved by each joint, -1: none
    std::vector<int> joint_contacts(robot_model.nJ(), -1);
    for(int  i = 0;  i < num_contacts_; ++i)
    {
      const std::vector<int> velocity_indices = robot_model.getContactJointVelocityIndices(i);
      if(velocity_indices.size() != 3)
      {
        std::string leg_joints;
        for(const int index : velocity_indices)
        {
          leg_joints += " " + joint_name(index - 6);
        }
        throw std::invalid_argument(
          "[ContactEstimator] invalid robot model: contact " + std::to_string(i)
          + " must be moved by exactly 3 joints (3 DoF leg), but is moved by "
          + std::to_string(velocity_indices.size()) + " joints:" + leg_joints);
      }

      for(size_t k = 0; k < 3; ++k)
      {
        // Joint vectors (qJ, dqJ, tauJ) do not contain the floating base joint
        const int joint_index = velocity_indices[k] - 6;
        if(joint_contacts[joint_index] >= 0)
        {
          throw std::invalid_argument(
            "[ContactEstimator] invalid robot model: contacts " + std::to_string(joint_contacts[joint_index])
            + " and " + std::to_string(i) + " are moved by the same joint " + joint_name(joint_index)
            + ", contact forces of one leg cannot be estimated from its joint torques");
        }
        joint_contacts[joint_index] = i;
        contact_joint_indices_[i][k] = joint_index;
      }
    }

    if(settings.contact_probability_threshold <= 0) 
    {
      throw std::invalid_argument(
        "[ContactEstimator] invalid argment: settings.contact_probability_threshold must be positive");
    }

    if(settings.contact_probability_threshold >= 1.0) 
    {
      throw std::invalid_argument(
        "[ContactEstimator] invalid argment: settings.contact_probability_threshold must be less than 1.0");
    }

    for(auto& e : contact_surface_normal_) 
    {
      e << 0, 0, 1;
    }

    contact_state_.clear();

    for(int  i = 0;  i < num_contacts_; ++i) 
    {
      contact_state_.push_back(std::pair<int, bool>(i, false));
    }
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  ContactEstimator::ContactEstimator(): settings_(), contact_force_estimate_(), 
    contact_force_estimate_prev_(), contact_surface_normal_(), 
    normal_contact_force_estimate_(), normal_contact_force_estimate_prev_(), 
    contact_probability_(), contact_force_covariance_(), contact_state_(),
    contact_joint_indices_(), num_contacts_(0) { }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void ContactEstimator::reset() 
  {
    // Same state as after construction (contact surface normals are kept)
    for(int  i = 0;  i < num_contacts_; ++i) 
    {
      contact_force_estimate_[i].setZero();
      contact_force_estimate_prev_[i].setZero();
      normal_contact_force_estimate_[i] = 0;
      normal_contact_force_estimate_prev_[i] = 0;
      contact_probability_[i] = 0;
      contact_force_covariance_[i] = 0;
      contact_state_[i].second = false;
    }
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void ContactEstimator::update(const RobotModel& robot_model, 
      const vector_t& tauJ) 
  {
    const auto joint_inverse_dynamics = robot_model.getJointInverseDynamics();
    for(int  i = 0;  i < num_contacts_; ++i)
    {
      // Jacobian and torques of the leg of the contact (its joints from the robot model)
      const auto joint_contact_jacobian = robot_model.getJointContactJacobian(i);
      matrix3_t leg_jacobian;
      vector3_t leg_torque;
      for(int k = 0; k < 3; ++k)
      {
        const int joint_index = contact_joint_indices_[i][k];
        leg_jacobian.col(k) = joint_contact_jacobian.col(joint_index);
        leg_torque(k) = tauJ(joint_index) - joint_inverse_dynamics(joint_index);
      }

      // Estimate contact force from robot dynamics
      const vector3_t contact_force = - leg_jacobian.transpose().inverse() * leg_torque;

      // Singular leg Jacobian (e.g. straight leg) gives non-finite force: leg is not in contact and
      // previous force is kept, otherwise the next covariance would be non-finite and break the filter
      if(!contact_force.allFinite())
      {
        contact_probability_[i] = 0;
        contact_force_covariance_[i] = INVALID_CONTACT_FORCE_COVARIANCE;
        continue;
      }

      contact_force_estimate_[i] = contact_force;
      normal_contact_force_estimate_[i] = contact_force_estimate_[i].dot(contact_surface_normal_[i]);

      // Contact probability via logistic regression
      contact_probability_[i] = 
        1.0 / (1.0 + std::exp(- settings_.beta1[i] * normal_contact_force_estimate_[i] 
        - settings_.beta0[i]));

      if(std::isnan(contact_probability_[i]) || std::isinf(contact_probability_[i])) 
      {
        contact_probability_[i] = 0;
      }

      // Contact covariance
      const scalar_t df = normal_contact_force_estimate_[i] - normal_contact_force_estimate_prev_[i];
      contact_force_covariance_[i] = settings_.contact_force_covariance_alpha * df * df;
      contact_force_estimate_prev_[i] = contact_force_estimate_[i];
      normal_contact_force_estimate_prev_[i] = normal_contact_force_estimate_[i];
    }

    // Deterministic contact state
    contact_state_.clear();
    for(int  i = 0;  i < num_contacts_; ++i) 
    {
      contact_state_.push_back(std::pair<int, bool>(i, 
        (contact_probability_[i] >= settings_.contact_probability_threshold)));
    }
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void ContactEstimator::setParameters(const ContactEstimatorSettings& settings) 
  {
    settings_ = settings;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  const std::vector<std::pair<int, bool>>& ContactEstimator::getContactState() const 
  {
    return contact_state_;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  const std::vector<scalar_t>& ContactEstimator::getContactProbability() const 
  {
    return contact_probability_;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  const std::vector<scalar_t>& ContactEstimator::getContactForceCovariance() const 
  {
    return contact_force_covariance_;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  const std::vector<vector3_t>& ContactEstimator::getContactForceEstimate() const 
  {
    return contact_force_estimate_;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  const std::vector<scalar_t>& ContactEstimator::getNormalContactForceEstimate() const 
  {
    return normal_contact_force_estimate_;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  const std::vector<vector3_t>& ContactEstimator::getContactSurfaceNormal() const 
  {
    return contact_surface_normal_;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void ContactEstimator::setContactSurfaceNormal(
    const std::vector<vector3_t>& contact_surface_normal) 
  {
    assert(contact_surface_normal_.size() == contact_surface_normal.size());
    contact_surface_normal_ = contact_surface_normal;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  void ContactEstimator::disp(std::ostream& os) const 
  {
    os << "Contact estimation:" << std::endl;
    if(num_contacts_ == 0)
    {
      os << "  no contacts" << std::flush;
      return;
    }
    os << "  contact state: [";
    for(int  i = 0;  i < num_contacts_-1; ++i) 
    {
      os << std::boolalpha << getContactState()[i].second << ", ";
    }
    os << std::boolalpha << getContactState()[num_contacts_-1].second << "]" << std::endl;
    /////////////////////////////////////////
    os << "  contact probability: [";
    for(int  i = 0;  i < num_contacts_-1; ++i) 
    {
      os << getContactProbability()[i] << ", ";
    }
    os << getContactProbability()[num_contacts_-1] << "]" << std::endl;
    /////////////////////////////////////////
    os << "  contact force covariance: [";
    for(int  i = 0;  i < num_contacts_-1; ++i) 
    {
      os << getContactForceCovariance()[i] << ", ";
    }
    os << getContactForceCovariance()[num_contacts_-1] << "]" << std::endl;
    /////////////////////////////////////////
    os << "  contact force estimate: [";
    for(int  i = 0;  i < num_contacts_-1; ++i) 
    {
      os << "[" << getContactForceEstimate()[i].transpose() << "], ";
    }
    os << "[" << getContactForceEstimate()[num_contacts_-1].transpose() << "]]" << std::endl;
    /////////////////////////////////////////
    os << "  normal contact force estimate: [";
    for(int  i = 0;  i < num_contacts_-1; ++i) 
    {
      os << getNormalContactForceEstimate()[i] << ", ";
    }
    os << getNormalContactForceEstimate()[num_contacts_-1] << "]" << std::endl;
    /////////////////////////////////////////
    os << "  assumed contact surface normal: [";
    for(int  i = 0;  i < num_contacts_-1; ++i) 
    {
      os << "[" << getContactSurfaceNormal()[i].transpose() << "], ";
    }
    os << "[" << getContactSurfaceNormal()[num_contacts_-1].transpose() << "]]" << std::flush;
  }

  /******************************************************************************************************/
  /******************************************************************************************************/
  /******************************************************************************************************/
  std::ostream& operator<<(std::ostream& os, const ContactEstimator& e) 
  {
    e.disp(os);
    return os;
  }
} // namespace legged_state_estimator
