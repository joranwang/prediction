// Copyright 2023, TK Inc. All rights reserved

#include "four_wheel_steering_model.h"
#include <math.h>
#include "../../util/util.h"

namespace TK {
namespace prediction {
namespace predict {

void FourWheelSteeringModel::SingleStepUpdate(
    const double& front_steering_angle, const double& rear_steering_angle,
    const double& dt, const double& velocity) {
  state_slip_angle_ =
      atan(tan(front_steering_angle) / 2 + tan(rear_steering_angle) / 2);
  state_x_ = state_x_ + velocity * cos(state_yaw_ - state_slip_angle_) * dt;
  state_y_ = state_y_ + velocity * sin(state_yaw_ - state_slip_angle_) * dt;
  state_arc_length_ = state_arc_length_ + velocity * dt;
  state_yaw_ = tpnc::util::NormalizeAngle(
      state_yaw_ + velocity *
                       (tan(front_steering_angle) - tan(rear_steering_angle)) *
                       dt / wheel_base_);
  state_yaw_rate_ = velocity *
                    (tan(front_steering_angle) - tan(rear_steering_angle)) *
                    dt / wheel_base_;
}

void FourWheelSteeringModel::SingleStepUpdatePhi(const double& phi_input,
                                                 const double& beta_input,
                                                 const double& dt,
                                                 const double& velocity) {
  double max_phi = (tan(0.45) - tan(-0.45)) / wheel_base_;
  double max_beta;
  double phi = phi_input;
  double beta = beta_input;
  phi = tutil::clamp(phi, -max_beta, max_phi);
  max_beta = 0.9;
  beta = tutil::clamp(beta, -max_beta, max_beta);
  state_x_ = state_x_ + velocity * cos(state_yaw_ - beta) * dt;
  state_y_ = state_y_ + velocity * sin(state_yaw_ - beta) * dt;
  state_yaw_ = tpnc::util::NormalizeAngle(state_yaw_ + velocity * phi * dt);
  state_yaw_rate_ = velocity * phi;
}

void FourWheelSteeringModel::SingleStepUpdatePhiConstraint(
    const double& phi_input, const double& beta_input, const double& dt,
    const double& velocity) {
  double max_phi = (tan(0.45) - tan(-0.45)) / wheel_base_;
  double max_beta;
  double phi = phi_input;
  double beta = beta_input;
  phi = tutil::clamp(phi, -max_phi, max_phi);
  max_beta = std::max(0.0, (1.0 - abs(phi) * wheel_base_) * 0.5);
  beta = tutil::clamp(beta, -max_beta, max_beta);
  double steer_rate = tutil::Deg2Rad(20.0) * dt;
  double steer_f =
      tutil::clamp((phi * wheel_base_ + beta * 2.0) * 0.5, -0.45, 0.45);
  double steer_r =
      tutil::clamp((-phi * wheel_base_ + beta * 2.0) * 0.5, -0.45, 0.45);
  steer_f = tutil::clamp(steer_f, last_f_ - steer_rate, last_f_ + steer_rate);
  steer_r = tutil::clamp(steer_r, last_r_ - steer_rate, last_r_ + steer_rate);
  last_f_ = steer_f;
  last_r_ = steer_r;
  state_slip_angle_ = atan(tan(steer_f) / 2 + tan(steer_r) / 2);
  state_x_ = state_x_ +
             direction_ * velocity * cos(state_yaw_ + state_slip_angle_) * dt;
  state_y_ = state_y_ +
             direction_ * velocity * sin(state_yaw_ + state_slip_angle_) * dt;
  state_arc_length_ = state_arc_length_ + velocity * dt;
  state_yaw_ = tpnc::util::NormalizeAngle(
      state_yaw_ + velocity * (tan(steer_f) - tan(steer_r)) * dt /
                       wheel_base_);  //(tan(steer_f) - tan(steer_r))
  state_yaw_rate_ = velocity * (tan(steer_f) - tan(steer_r)) / wheel_base_;
}

void FourWheelSteeringModel::StateReset() {
  state_x_ = 0.0;
  state_y_ = 0.0;
  state_yaw_ = 0.0;
  state_arc_length_ = 0.0;
  state_slip_angle_ = 0.0;
  last_f_ = 0.0;
  last_r_ = 0.0;
}

tpnc::port::PathPoint FourWheelSteeringModel::CalculateFinalState(
    const double& arc_length, const double& front_steering_angle_middle,
    const double& front_steering_angle_terminal,
    const double& rear_steering_angle_middle,
    const double& rear_steering_angle_terminal, const double& initial_kappa,
    const double& initial_beta, const double& velocity) {
  auto total_time = arc_length / velocity;
  auto number_of_points = static_cast<int>(arc_length / point_interval_);
  Eigen::VectorXd front_whee_vector = Eigen::VectorXd::Zero(3),
                  rear_wheel_vector = Eigen::VectorXd::Zero(3),
                  time_vector = Eigen::VectorXd::Zero(3);
  front_whee_vector << initial_kappa, front_steering_angle_middle,
      front_steering_angle_terminal;
  rear_wheel_vector << initial_beta, rear_steering_angle_middle,
      rear_steering_angle_terminal;
  time_vector << 0.0, total_time / 2, total_time;
  Eigen::VectorXd front_wheel_fit_result =
      tpnc::util::Polyfit(time_vector, front_whee_vector, 2);
  Eigen::VectorXd rear_wheel_fit_result =
      tpnc::util::Polyfit(time_vector, rear_wheel_vector, 2);
  StateReset();
  for (int i = 0; i < number_of_points; i++) {
    auto ti = i * total_time / number_of_points;
    auto i_front_wheel = tpnc::util::PolyValue(front_wheel_fit_result, ti);
    auto i_rear_wheel = tpnc::util::PolyValue(rear_wheel_fit_result, ti);
    SingleStepUpdatePhiConstraint(i_front_wheel, i_rear_wheel,
                                  total_time / number_of_points, velocity);
  }
  auto pt = tpnc::port::PathPoint(state_x_, state_y_, state_yaw_);
  ///// trick : use z as slip angel, trailer angel as yaw rate
  pt.set_z(state_slip_angle_);
  pt.set_trailer_theta(state_yaw_rate_ / velocity);
  return pt;
}

tpnc::port::Path FourWheelSteeringModel::CalculatePathWithSteering(
    const double& arc_length, const double& front_steering_angle_middle,
    const double& front_steering_angle_terminal,
    const double& rear_steering_angle_middle,
    const double& rear_steering_angle_terminal, const double& initial_kappa,
    const double& initial_beta, const double& velocity, const double& init_s,
    const double& direction) {
  tpnc::port::Path path;
  auto total_time = arc_length / velocity;
  auto number_of_points = static_cast<int>(arc_length / point_interval_);
  Eigen::VectorXd front_wheel_vector = Eigen::VectorXd::Zero(3),
                  rear_wheel_vector = Eigen::VectorXd::Zero(3),
                  time_vector = Eigen::VectorXd::Zero(3);
  front_wheel_vector << initial_kappa, front_steering_angle_middle,
      front_steering_angle_terminal;
  rear_wheel_vector << initial_beta, rear_steering_angle_middle,
      rear_steering_angle_terminal;
  time_vector << 0.0, total_time / 2, total_time;
  Eigen::VectorXd front_wheel_fit_result =
      tpnc::util::Polyfit(time_vector, front_wheel_vector, 2);
  Eigen::VectorXd rear_wheel_fit_result =
      tpnc::util::Polyfit(time_vector, rear_wheel_vector, 2);
  StateReset();
  last_f_ = (initial_kappa * wheel_base_ + initial_beta * 2.0) * 0.5;
  last_r_ = (-initial_kappa * wheel_base_ + initial_beta * 2.0) * 0.5;
  direction_ = direction;
  //  TK_LOG_WARN << "initial f:" << last_f_ << " r:" << last_r_;
  for (int i = 0; i < number_of_points; i++) {
    auto ti = i * total_time / number_of_points;
    auto i_front_wheel = tpnc::util::PolyValue(front_wheel_fit_result, ti);
    auto i_rear_wheel = tpnc::util::PolyValue(rear_wheel_fit_result, ti);
    SingleStepUpdatePhiConstraint(i_front_wheel, i_rear_wheel,
                                  total_time / number_of_points, velocity);
    auto pt = tpnc::port::PathPoint(state_x_, state_y_, state_yaw_);
    pt.set_z(state_slip_angle_);
    pt.set_trailer_theta(state_yaw_rate_ / velocity);
    pt.set_s(state_arc_length_ + init_s);
    pt.set_map_limit_speed(1.5);  // m/s
    pt.set_type(2);               // type:2 turn
    path.emplace_back(pt);
  }
  return path;
}

}  // namespace predict
}  // namespace prediction
}  // namespace TK