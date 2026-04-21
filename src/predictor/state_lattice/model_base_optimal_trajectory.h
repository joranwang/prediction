// Copyright 2023, TK Inc. All rights reserved

#ifndef TK_PLANNING_PLANNER_PATH_STATE_LATTICE_MODEL_BASE_OPTIMAL_TRAJECTORY_H
#define TK_PLANNING_PLANNER_PATH_STATE_LATTICE_MODEL_BASE_OPTIMAL_TRAJECTORY_H

#include "four_wheel_steering_model.h"
namespace TK {
namespace prediction {
namespace predict {

typedef struct Weight {
  double x_weight;
  double y_weight;
  double yaw_weight;
} Weight;

class ModelBaseOptimalTrajectory {
 public:
  ModelBaseOptimalTrajectory(const double& wheel_base,
                             const double& interval_dis,
                             const double& convergence_cost,
                             const int& max_iteration,
                             const double& learning_ratio, const Weight& weight)
      : convergence_cost_(convergence_cost),
        learning_rate_(learning_ratio),
        max_iteration_(max_iteration),
        weight_(weight) {
    four_wheel_steering_model_ =
        std::make_shared<FourWheelSteeringModel>(wheel_base, interval_dis);
  }
  ~ModelBaseOptimalTrajectory() = default;

  bool ModelOptimalTrajectoryGenerate(
      const tpnc::port::PathPoint& target_point,
      const std::vector<double>& sample_interval, const double& initial_kappa,
      const double& initial_beta, const double& velocity,
      Eigen::VectorXd& parameter, const double& init_s, const double& direction,
      tpnc::port::Path& path);

 protected:
  template <typename _Matrix_Type_>
  _Matrix_Type_ PseudoInverse(const _Matrix_Type_& a, double epsilon = 1e-3) {
    Eigen::JacobiSVD<_Matrix_Type_> svd(
        a, Eigen::ComputeThinU | Eigen::ComputeThinV);

    double tolerance = epsilon * std::max(a.cols(), a.rows()) *
                       svd.singularValues().array().abs()(0);
    return svd.matrixV() *
           (svd.singularValues().array().abs() > tolerance)
               .select(svd.singularValues().array().inverse(), 0)
               .matrix()
               .asDiagonal() *
           svd.matrixU().adjoint();
  }

  Eigen::MatrixXd CalculateCostMatrix(
      const tpnc::port::PathPoint& target_point,
      const std::vector<double>& sample_interval,
      const Eigen::VectorXd& parameter, const double& initial_kappa,
      const double& initial_beta, const double& velocity);

  Eigen::VectorXd CalculateSingleCost(
      const tpnc::port::PathPoint& target_point,
      const tpnc::port::PathPoint& predict_point, const Weight& weight);

 private:
  std::shared_ptr<FourWheelSteeringModel> four_wheel_steering_model_;

  double convergence_cost_;

  int max_iteration_;

  double learning_rate_;

  Weight weight_;
};

}  // namespace predict
}  // namespace prediction
}  // namespace TK

#endif  // TK_PLANNING_PLANNER_PATH_STATE_LATTICE_MODEL_BASE_OPTIMAL_TRAJECTORY_H
