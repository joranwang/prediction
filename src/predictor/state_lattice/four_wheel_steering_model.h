// Copyright 2023, TK Inc. All rights reserved

#ifndef TK_PLANNING_PLANNER_PATH_STATE_LATTICE_FOUR_WHEEL_STEERING_MODEL_H
#define TK_PLANNING_PLANNER_PATH_STATE_LATTICE_FOUR_WHEEL_STEERING_MODEL_H

#include <TK/common/common.h>
#include <eigen3/Eigen/Eigen>

namespace TK {
namespace prediction {
namespace predict {

class FourWheelSteeringModel {
 public:
  /**
   * @brief constructor
   */
  FourWheelSteeringModel(const double& wheel_base, const double& interval)
      : wheel_base_(wheel_base),
        point_interval_(interval),
        state_x_(0.0),
        state_y_(0.0),
        state_yaw_(0.0),
        state_slip_angle_(0.0){};

  /**
   * @brief deconstructor
   */
  ~FourWheelSteeringModel() = default;

  /**
   * @brief calculate final state
   */
  tpnc::port::PathPoint CalculateFinalState(
      const double& arc_length, const double& front_steering_angle_initial,
      const double& front_steering_angle_terminal,
      const double& rear_steering_angle_initial,
      const double& rear_steering_angle_terminal, const double& initial_kappa,
      const double& initial_beta, const double& velocity);

  /**
   * @brief calculate path with steering angle sequence
   */
  tpnc::port::Path CalculatePathWithSteering(
      const double& arc_length, const double& front_steering_angle_initial,
      const double& front_steering_angle_terminal,
      const double& rear_steering_angle_initial,
      const double& rear_steering_angle_terminal, const double& initial_kappa,
      const double& initial_beta, const double& velocity, const double& init_s,
      const double& direction);

 protected:
  void SingleStepUpdate(const double& front_steering_angle,
                        const double& rear_steering_angle, const double& dt,
                        const double& velocity);
  void SingleStepUpdatePhi(const double& phi, const double& beta,
                           const double& dt, const double& velocity);

  void SingleStepUpdatePhiConstraint(const double& phi_input,
                                     const double& beta_input, const double& dt,
                                     const double& velocity);

  void StateReset();

 private:
  double wheel_base_;

  double point_interval_;

  double direction_;

  double state_x_;

  double state_y_;

  double state_yaw_;

  double state_arc_length_;

  double state_slip_angle_;

  double state_yaw_rate_;

  double last_f_, last_r_;
};
}  // namespace predict
}  // namespace prediction
}  // namespace TK

#endif  // TK_PLANNING_PLANNER_PATH_STATE_LATTICE_FOUR_WHEEL_STEERING_MODEL_H
