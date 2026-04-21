// Copyright 2021, TK Inc. All rights reserved

#ifndef TK_PREDICTION_PREDICTOR_STATE_LATTICE_PREDICTOR_H_
#define TK_PREDICTION_PREDICTOR_STATE_LATTICE_PREDICTOR_H_

#include "../data/frame.h"
#include "../param/state_lattice_param.h"
#include "predictor.h"
#include "state_lattice/model_base_optimal_trajectory.h"

namespace TK {
namespace prediction {
namespace predict {

class StateLatticePredictor : public Predictor {
 public:
  /**
   * @brief Constructor
   */
  StateLatticePredictor() = default;

  void Init() override;
  /**
   * @brief Make prediction
   * @param Obstacle pointer
   * @param Obstacles container
   * @return If predicted successfully
   */
  tpnc::Status Predict(const data::Frame& frame,
                       data::PredictionObstacle& obstacle) override final;

 private:
  Eigen::VectorXd FindNearestCalibrateValue(
      const tport::PathPoint& target_point);

 private:
  tport::Path CalculatePathWithSteering(
      const double& arc_length, const double& front_steering_angle_initial,
      const double& front_steering_angle_terminal,
      const double& rear_steering_angle_initial,
      const double& rear_steering_angle_terminal, const double& initial_kappa,
      const double& velocity, const double& init_s);

  void SingleStepUpdate(const double& front_steering_angle, const double& dt,
                        const double& velocity);

  void StateReset();

  void GetTargetPoint(const data::Section& selected_successor,
                      const tport::Point2D& obj_xy_center,
                      tport::PathPoint& target_point);

  void GenerateStraightTraj(data::PredictionObstacle& obstacle);

 private:
  std::shared_ptr<ModelBaseOptimalTrajectory> model_base_optimal_trajectory_ =
      nullptr;

  double wheel_base_ = 4.0;

  double point_interval_ = 0.4;

  double state_x_ = 0.0;

  double state_y_ = 0.0;

  double state_yaw_ = 0.0;

  double state_arc_length_;

  double lateral_sample_interval_;

  double lateral_sample_total_dis_;

  double single_phase_arc_length_;

  size_t path_size_ = 50;

  std::vector<double> iteration_interval_;

  std::vector<CalibrateValue> look_up_table_;
};

}  // namespace predict
}  // namespace prediction
}  // namespace TK

#endif  // TK_PREDICTION_PREDICTOR_STATE_LATTICE_PREDICTOR_H_
