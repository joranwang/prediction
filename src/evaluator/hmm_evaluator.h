////
//// Created by zijia on 2022/2/14.
////
//
//#ifndef XPREDICT_HMM_EVALUATOR_H
//#define XPREDICT_HMM_EVALUATOR_H
//
//#include <eigen3/Eigen/Core>
//#include "cost_evaluator.h"
//#include "maneuver_evaluator.h"
//
// namespace TK {
// namespace predict {
//
// typedef data::PerceptionObstacle::Intent Intent;
//
// class HMMEvaluator : public Evaluator {
// public:
//  /**
//  *@brief Constructor
//  */
//  HMMEvaluator() = default;
//
//  /**
//  * @brief Evaluate an obstacle
//  * @param Obstacle pointer
//  * @param Obstacles container
//  */
//  bool Evaluate(data::PerceptionObstacle& obstacle) override final;
//
// private:
//  void GetHMMParamter();
//  bool ObservationIdentify(data::PerceptionObstacle& obstacle);
//  std::array<int, 3> ForwardAlgorithm(const std::vector<int>& observation);
//  std::map<Intent, double> GetPredictProbability(
//      std::array<int, 3> forward_compute_result);
//
// private:
//  std::vector<Intent> cost_observation_;
//  Eigen::VectorXd initial_state_;
//  Eigen::MatrixXd transition_;
//  Eigen::MatrixXd observation_;
//};
//}
//}
//
//#endif  // XPREDICT_HMM_EVALUATOR_H
