//
// Created by zijia on 2021/10/29.
//

#ifndef TK_PREDICTION_EVALUATOR_COST_EVALUATOR_H_
#define TK_PREDICTION_EVALUATOR_COST_EVALUATOR_H_

#include <unordered_map>
#include "KalmanFilter.h"
#include "evaluator.h"

namespace TK {
namespace prediction {
namespace evaluate {

class CostEvaluator : public Evaluator {
 public:
  /**
   *@brief Constructor
   */
  CostEvaluator() = default;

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

  tpnc::Status OutOfMapEvaluate(
      const data::Frame& frame,
      data::PredictionObstacle& obstacle) override final;

  void Update() override;

  void Reset() override;

 private:
  int ComputeProbability(const data::PredictionObstacle& obstacle);

  tpnc::Status ComputeJunctionLane(data::PredictionObstacle& obstacle);

  std::vector<std::pair<int, double>> FrontLateralDistanceCost(
      const data::PredictionObstacle& obstacle);

  int FindMaxProbIntent(
      const std::vector<std::pair<int, double>>& intent_probability);

  bool CheckHistory(const data::PredictionObstacle& obstacle);

  void ScoreCost(const data::PredictionObstacle& obstacle, int idx,
                 std::pair<int, double>& straight_result,
                 std::pair<int, double>& turn_left_result,
                 std::pair<int, double>& turn_right_result);

  void FitLineCost(const data::PredictionObstacle& obstacle, int idx,
                   std::pair<int, double>& straight_result,
                   std::pair<int, double>& turn_left_result,
                   std::pair<int, double>& turn_right_result);

  unsigned int IntentSmoother(data::PredictionObstacle& obstacle,
                              unsigned int raw_intent, unsigned int min_length);

  void SolveEKFPredict(const tport::VehicleStatus& vehicle_info,
                       data::PredictionObstacle& obstacle,
                       const data::Sections& optional_sucs,
                       std::vector<std::vector<double>>& vec_scores,
                       tport::Trajectory& predict_pts,
                       std::vector<Eigen::VectorXd>& x_state_vec);

  // last n frame's predicted_intent
  std::unordered_map<unsigned int, std::deque<unsigned int>> intent_list_;

  std::vector<ObstacleW> obstacles_w_;
};

}  // namespace evaluate
}  // namespace prediction
}  // namespace TK

#endif  // TK_PREDICTION_EVALUATOR_COST_EVALUATOR_H_
