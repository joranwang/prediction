//
// Created by rhine on 2023/8/15.
//

#ifndef TK_PREDICTION_JUNCTION_PREDICTOR_H
#define TK_PREDICTION_JUNCTION_PREDICTOR_H

#include "../data/frame.h"
#include "../param/state_lattice_param.h"
#include "b_spline.h"
#include "predictor.h"
#include "state_lattice/model_base_optimal_trajectory.h"

namespace TK {
namespace prediction {
namespace predict {

class JunctionPredictor : public Predictor {
 public:
  /**
   * @brief Constructor
   */
  JunctionPredictor() = default;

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

  tport::Path GetReferenceLine(const tport::PathPoint& start_point,
                               const tpnc::port::Path& target_line);

  double TwoPointDis(const tport::PathPoint& a, const tport::PathPoint& b);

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
  bool check_ = false;
  int check_count_ = 0;
  tport::Path reference_line_;
};

}  // namespace predict
}  // namespace prediction
}  // namespace TK

#endif  // TK_PREDICTION_JUNCTION_PREDICTOR_H
