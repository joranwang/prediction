//
// Created by rhine on 2023/8/11.
//

#ifndef TK_PREDICTION_EKF_JUNCTION_EVALUATOR_H
#define TK_PREDICTION_EKF_JUNCTION_EVALUATOR_H

#include <unordered_map>
#include "../predictor/b_spline.h"
#include "KalmanFilter.h"
#include "evaluator.h"

namespace TK {
namespace prediction {
namespace evaluate {

class EKFJunctionEvaluator : public Evaluator {
 public:
  /**
   *@brief Constructor
   */
  EKFJunctionEvaluator() = default;

  /**
   * @brief Evaluate an obstacle
   * @param Obstacle pointer
   * @param Obstacles container
   */
  tpnc::Status CruiseEvaluate(
      const data::Frame& frame,
      data::PredictionObstacle& obstacle) override final;

  tpnc::Status JunctionEvaluate(
      const data::Frame& frame,
      data::PredictionObstacle& obstacle) override final;

  void Reset() override;

 private:
  void SolveVectorFeature(const tport::VehicleStatus& vehicle_info,
                          const data::PredictionObstacle& obstacle,
                          const data::Sections& optional_sucs,
                          std::vector<std::vector<double>>& vec_scores);

  void SolveHeadingAverage(const tport::VehicleStatus& vehicle_info,
                           const data::PredictionObstacle& obstacle,
                           const data::Sections& optional_sucs,
                           std::vector<std::vector<double>>& vec_scores);

  void SolveHeadingFitLine(const tport::VehicleStatus& vehicle_info,
                           const data::PredictionObstacle& obstacle,
                           const data::Sections& optional_sucs,
                           std::vector<std::vector<double>>& vec_scores);
  void SolveEKFPredict(const tport::VehicleStatus& vehicle_info,
                       data::PredictionObstacle& obstacle,
                       const data::Sections& optional_sucs,
                       std::vector<std::vector<double>>& vec_scores,
                       tport::Trajectory& predict_pts,
                       std::vector<Eigen::VectorXd>& x_state_vec);

  void SelectSection(const tport::VehicleStatus& vehicle_info,
                     data::PredictionObstacle& obstacle,
                     data::Sections& optional_sucs,
                     std::vector<Eigen::VectorXd>& obstacle_state_vec,
                     tport::Trajectory& predict_pts);

  void NormalizationFeature(std::vector<std::vector<double>>& vec_scores);

  void SolveFinalScores(const std::vector<std::vector<double>>& vec_scores,
                        data::Sections& optional_sucs);

  void FilterSuccessorsByPredecessor(
      const data::Sections& junction_predecessors,
      const data::PredictionObstacle& obstacle, data::Sections& optional_sucs);

  tport::Path GetReferenceLine(const tport::PathPoint& start_point,
                               const tpnc::port::Path& target_line);

  std::vector<ObstacleW> obstacles_w_;
};

}  // namespace evaluate
}  // namespace prediction
}  // namespace TK

#endif  // TK_PREDICTION_EKF_JUNCTION_EVALUATOR_H
