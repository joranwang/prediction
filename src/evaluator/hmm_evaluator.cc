////
//// Created by zijia on 2022/2/14.
////
//
//#include "hmm_evaluator.h"
//#include "data/config.h"
//#include "util/singleton.h"
//
// namespace TK {
// namespace predict {
// REGISTER_EVAlUATOR(Evaluator, HMM);
//
// bool HMMEvaluator::Evaluate(data::PerceptionObstacle& obstacle) {
//  // 1.确定观测量  Intent { STRAIGHT = 0, TURNLEFT = 1, TURNRIGHT = 2 }
//  if (!ObservationIdentify(obstacle)) {
//    return false;
//  }
//  // 2.预测
//  // 2.1 确定参数
//  GetHMMParamter();
//  // 2.2 前向算法
//  std::vector<int> observation;
//  for (auto obs : cost_observation_) {
//    observation.emplace_back(static_cast<int>(obs));
//  }
//  std::array<int, 3> forward_compute_result = ForwardAlgorithm(observation);
//  // 2.3 确定预测值
//  std::map<Intent, double> predict_probability =
//      GetPredictProbability(forward_compute_result);
//  Intent predict_result = Intent::STRAIGHT;
//  double highest_predict_probability = DBL_MIN;
//  for (auto i = 0; i < predict_probability.size(); ++i) {
//    auto it = predict_probability.find(static_cast<Intent>(i));
//    if (it->second > highest_predict_probability) {
//      highest_predict_probability = it->second;
//      predict_result = it->first;
//    }
//  }
//  obstacle.intent_valid = true;
//  obstacle.intent = predict_result;
//  return true;
//}
// void HMMEvaluator::GetHMMParamter() {
//  initial_state_ = Eigen::VectorXd::Ones(3);
//  transition_ = Eigen::MatrixXd::Ones(3, 3);
//  observation_ = Eigen::MatrixXd::Ones(3, 3);
//
//  for (auto i = 0; i < 3; ++i) {
//    initial_state_(i) = 0.1;
//    if (static_cast<int>(cost_observation_.front()) == i) {
//      initial_state_(i) = 0.8;
//    }
//  }
//
//  transition_(0, 0) = 0.4;
//  transition_(0, 1) = 0.3;
//  transition_(0, 2) = 0.3;
//
//  transition_(1, 0) = 0.3;
//  transition_(1, 1) = 0.6;
//  transition_(1, 2) = 0.1;
//
//  transition_(2, 0) = 0.3;
//  transition_(2, 1) = 0.1;
//  transition_(2, 2) = 0.6;
//
//  observation_(0, 0) = 0.7;
//  observation_(0, 1) = 0.15;
//  observation_(0, 2) = 0.15;
//
//  observation_(1, 0) = 0.3;
//  observation_(1, 1) = 0.6;
//  observation_(1, 2) = 0.1;
//
//  observation_(2, 0) = 0.3;
//  observation_(2, 1) = 0.1;
//  observation_(2, 2) = 0.6;
//}
// bool HMMEvaluator::ObservationIdentify(data::PerceptionObstacle& obstacle) {
//  auto config = util::Singleton<data::PredictionParam>::GetInstance();
//  CostEvaluator cost_evaluator;
//  if (!cost_evaluator.Evaluate(obstacle)) {
//    return false;
//  }
//  obstacle.intent_valid = false;
//  cost_observation_.emplace_back(obstacle.intent);
//  LOG(INFO) << "cost_observation_.size:" << cost_observation_.size();
//  if (cost_observation_.size() < config->min_history_size_to_predict()) {
//    return false;
//  }
//  if (cost_observation_.size() >= config->observation_size()) {
//    cost_observation_.erase(cost_observation_.begin());
//  }
//  return true;
//}
//
// std::array<int, 3> HMMEvaluator::ForwardAlgorithm(
//    const std::vector<int>& observation) {
//  std::array<int, 3> alapha = {1, 0, 0};
//  alapha[0] = initial_state_(0) * observation_(0, observation.front());
//  alapha[1] = initial_state_(1) * observation_(1, observation.front());
//  alapha[2] = initial_state_(2) * observation_(2, observation.front());
//  for (size_t index = 1; index < observation.size(); ++index) {
//    for (int it = 0; it < 3; ++it) {
//      alapha[it] =
//          observation_(it, observation[index]) * transition_(0, it) *
//              alapha[0] +
//          observation_(it, observation[index]) * transition_(1, it) *
//              alapha[1] +
//          observation_(it, observation[index]) * transition_(2, it) *
//          alapha[2];
//    }
//  }
//  return alapha;
//}
//
// std::map<Intent, double> HMMEvaluator::GetPredictProbability(
//    std::array<int, 3> forward_compute_result) {
//  std::map<Intent, double> predict_probability;
//  for (int temp = 0; temp < 3; ++temp) {
//    predict_probability[static_cast<Intent>(temp)] = 0;
//    for (int it = 0; it < 3; ++it) {
//      predict_probability[static_cast<Intent>(temp)] +=
//          transition_(it, temp) * forward_compute_result[it];
//    }
//  }
//  return predict_probability;
//}
//}
//}