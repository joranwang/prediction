// Copyright 2023, TK Inc. All rights reserved

#include "model_base_optimal_trajectory.h"
#include "../../util/util.h"

namespace TK {
namespace prediction {
namespace predict {
bool ModelBaseOptimalTrajectory::ModelOptimalTrajectoryGenerate(
    const tpnc::port::PathPoint& target_point,
    const std::vector<double>& sample_interval, const double& initial_kappa,
    const double& initial_beta, const double& velocity,
    Eigen::VectorXd& parameter, const double& init_s, const double& direction,
    tpnc::port::Path& path) {
  //  TK_LOG_WARN << "target:" << target_point
  //                 << " initial_kappa:" << initial_kappa
  //                 << " velocity:" << velocity;
  for (int i = 0; i < max_iteration_; i++) {
    auto path_temp = four_wheel_steering_model_->CalculatePathWithSteering(
        parameter[0], parameter[1], parameter[2], parameter[3], parameter[4],
        initial_kappa, initial_beta, velocity, init_s, direction);
    //    TK_LOG_WARN << "target:" << target_point << " parameter: \n"
    //                   << parameter << " initial_kappa:" << initial_kappa
    //                   << " velocity:" << velocity;
    if (!path_temp.empty()) {
      auto cur_cost =
          CalculateSingleCost(target_point, path_temp.back(), weight_);

      if (cur_cost.squaredNorm() < convergence_cost_) {
        // TK_LOG_WARN << "squaredNorm:" << cur_cost.squaredNorm();
        path = path_temp;
        return true;
      }
      auto cost_matrix =
          CalculateCostMatrix(target_point, sample_interval, parameter,
                              initial_kappa, initial_beta, velocity);
      // TK_LOG_WARN << "cost_matrix: \n" << cost_matrix;
      /// TODO:: pseudo inverse may solve fail
      try {
        auto cost_matrix_inv = PseudoInverse(cost_matrix);
        auto delta_param = cost_matrix_inv * cur_cost;
        parameter += -learning_rate_ * delta_param;
        // TK_LOG_WARN << "\nparameter: \n" << parameter;
      } catch (error_t) {
        return false;
      }
    }
  }
  return false;
}

Eigen::VectorXd ModelBaseOptimalTrajectory::CalculateSingleCost(
    const tpnc::port::PathPoint& target_point,
    const tpnc::port::PathPoint& predict_point, const Weight& weight) {
  Eigen::VectorXd single_cost = Eigen::VectorXd::Zero(3);
  //  TK_LOG_WARN << "target_point:" << target_point
  //                 << " predict_point:" << predict_point;
  double dx = target_point.x() - predict_point.x();
  double dy = target_point.y() - predict_point.y();
  double dyaw =
      tpnc::util::NormalizeAngle(target_point.theta() - predict_point.theta());
  single_cost << weight.x_weight * dx, weight.y_weight * dy,
      weight.yaw_weight * dyaw;
  return single_cost;
}

Eigen::MatrixXd ModelBaseOptimalTrajectory::CalculateCostMatrix(
    const tpnc::port::PathPoint& target_point,
    const std::vector<double>& sample_interval,
    const Eigen::VectorXd& parameter, const double& initial_kappa,
    const double& initial_beta, const double& velocity) {
  assert(sample_interval.size() == 5);
  assert(parameter.size() == 5);
  /// arc cost
  tpnc::port::PathPoint point_with_arc_first =
      four_wheel_steering_model_->CalculateFinalState(
          parameter[0] - sample_interval[0], parameter[1], parameter[2],
          parameter[3], parameter[4], initial_kappa, initial_beta, velocity);
  auto cost_first =
      CalculateSingleCost(target_point, point_with_arc_first, weight_);
  tpnc::port::PathPoint point_with_arc_second =
      four_wheel_steering_model_->CalculateFinalState(
          parameter[0] + sample_interval[0], parameter[1], parameter[2],
          parameter[3], parameter[4], initial_kappa, initial_beta, velocity);
  auto cost_second =
      CalculateSingleCost(target_point, point_with_arc_second, weight_);
  auto cost_with_arc = (cost_second - cost_first) / (2 * sample_interval[0]);
  //  TK_LOG_WARN << "\ncost_with_arc:\n" << cost_with_arc;
  /// front wheel middle cost
  tpnc::port::PathPoint point_with_front_wheel_middle_first =
      four_wheel_steering_model_->CalculateFinalState(
          parameter[0], parameter[1] - sample_interval[1], parameter[2],
          parameter[3], parameter[4], initial_kappa, initial_beta, velocity);
  auto cost_third = CalculateSingleCost(
      target_point, point_with_front_wheel_middle_first, weight_);
  tpnc::port::PathPoint point_with_front_wheel_middle_second =
      four_wheel_steering_model_->CalculateFinalState(
          parameter[0], parameter[1] + sample_interval[1], parameter[2],
          parameter[3], parameter[4], initial_kappa, initial_beta, velocity);
  auto cost_fourth = CalculateSingleCost(
      target_point, point_with_front_wheel_middle_second, weight_);
  auto cost_with_front_wheel_middle =
      (cost_fourth - cost_third) / (2 * sample_interval[1]);
  //  TK_LOG_WARN << "\ncost_with_front_wheel_middle:\n"
  //                 << cost_with_front_wheel_middle;
  /// front wheel final cost
  tpnc::port::PathPoint point_with_front_wheel_final_first =
      four_wheel_steering_model_->CalculateFinalState(
          parameter[0], parameter[1], parameter[2] - sample_interval[2],
          parameter[3], parameter[4], initial_kappa, initial_beta, velocity);
  auto cost_fifth = CalculateSingleCost(
      target_point, point_with_front_wheel_final_first, weight_);
  tpnc::port::PathPoint point_with_front_wheel_final_second =
      four_wheel_steering_model_->CalculateFinalState(
          parameter[0], parameter[1], parameter[2] + sample_interval[2],
          parameter[3], parameter[4], initial_kappa, initial_beta, velocity);
  auto cost_sixth = CalculateSingleCost(
      target_point, point_with_front_wheel_final_second, weight_);
  auto cost_with_front_wheel_final =
      (cost_sixth - cost_fifth) / (2 * sample_interval[2]);
  //  TK_LOG_WARN << "\ncost_with_front_wheel_final:\n"
  //                 << cost_with_front_wheel_final;
  /// rear wheel middle cost
  tpnc::port::PathPoint point_with_rear_wheel_middle_first =
      four_wheel_steering_model_->CalculateFinalState(
          parameter[0], parameter[1], parameter[2],
          parameter[3] - sample_interval[3], parameter[4], initial_kappa,
          initial_beta, velocity);
  auto cost_seventh = CalculateSingleCost(
      target_point, point_with_rear_wheel_middle_first, weight_);
  tpnc::port::PathPoint point_with_rear_wheel_middle_second =
      four_wheel_steering_model_->CalculateFinalState(
          parameter[0], parameter[1], parameter[2],
          parameter[3] + sample_interval[3], parameter[4], initial_kappa,
          initial_beta, velocity);
  auto cost_eighth = CalculateSingleCost(
      target_point, point_with_rear_wheel_middle_second, weight_);
  auto cost_with_rear_wheel_middle =
      (cost_eighth - cost_seventh) / (2 * sample_interval[3]);
  //  TK_LOG_WARN << "\ncost_with_rear_wheel_middle:\n"
  //                 << cost_with_rear_wheel_middle;
  /// rear wheel final cost
  tpnc::port::PathPoint point_with_rear_wheel_final_first =
      four_wheel_steering_model_->CalculateFinalState(
          parameter[0], parameter[1], parameter[2], parameter[3],
          parameter[4] - sample_interval[4], initial_kappa, initial_beta,
          velocity);
  auto cost_ninth = CalculateSingleCost(
      target_point, point_with_rear_wheel_final_first, weight_);
  tpnc::port::PathPoint point_with_rear_wheel_final_second =
      four_wheel_steering_model_->CalculateFinalState(
          parameter[0], parameter[1], parameter[2], parameter[3],
          parameter[4] + sample_interval[4], initial_kappa, initial_beta,
          velocity);
  auto cost_tenth = CalculateSingleCost(
      target_point, point_with_rear_wheel_final_second, weight_);
  auto cost_with_rear_wheel_final =
      (cost_tenth - cost_ninth) / (2 * sample_interval[4]);
  //  TK_LOG_WARN << "\ncost_with_rear_wheel_final:\n"
  //                 << cost_with_rear_wheel_final;
  // Eigen::MatrixXd vector = Eigen::VectorXd ::Zero(15, 0);
  Eigen::MatrixXd whole_cost_matrix = Eigen::MatrixXd::Zero(3, 5);
  whole_cost_matrix << cost_with_arc, cost_with_front_wheel_middle,
      cost_with_front_wheel_final, cost_with_rear_wheel_middle,
      cost_with_rear_wheel_final;
  return whole_cost_matrix;
}
}  // namespace predict
}  // namespace prediction
}  // namespace TK