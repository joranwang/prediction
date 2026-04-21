//
// Created by zijia on 2021/10/29.
//

#include "cost_evaluator.h"

namespace TK {
namespace prediction {
namespace evaluate {

REGISTER(TK::prediction::evaluate, Evaluator, Cost);

namespace {
unsigned int MostCommon(std::deque<unsigned int>& window) {
  int max = 0;
  int most_common = -1;
  std::map<int, int> m;
  for (auto vi = window.begin(); vi != window.end(); vi++) {
    m[*vi]++;
    if (m[*vi] > max) {
      max = m[*vi];
      most_common = *vi;
    }
  }
  return most_common;
}

}  // namespace

unsigned int CostEvaluator::IntentSmoother(data::PredictionObstacle& obstacle,
                                           unsigned int raw_intent,
                                           unsigned int min_length) {
  // TODO: why can't update cruise_features
  const unsigned int SMOOTHING_WINDOW = 5;
  unsigned int smoothing_intent = raw_intent;
  // TODO: find is unnecessary here?!
  if (intent_list_.find(obstacle.id()) != intent_list_.end()) {
    // 清除与历史obj相似的id
    if (obstacle.cruise_features().size() == min_length) {
      intent_list_[obstacle.id()].clear();
    }
  }
  intent_list_[obstacle.id()].push_back(raw_intent);
  while (intent_list_[obstacle.id()].size() > SMOOTHING_WINDOW)
    intent_list_[obstacle.id()].pop_front();
  // TODO: most common != raw_intent
  if (!intent_list_[obstacle.id()].empty()) {
    auto common_intent = MostCommon(intent_list_[obstacle.id()]);
    if (raw_intent != common_intent) {
      smoothing_intent = common_intent;
    }
  }
  //  TK_LOG_INFO << "[DEB] id, r, s, l: " << obstacle.id() << ", " <<
  //  raw_intent
  //            << ", " << smoothing_intent << ", "
  //            << obstacle.cruise_features().back().l();
  return smoothing_intent;
}

tpnc::Status CostEvaluator::CruiseEvaluate(const data::Frame& frame,
                                           data::PredictionObstacle& obstacle) {
  auto config = tpnc::Singleton<PredictionParam>::GetInstance();
  if (obstacle.cruise_features().size() <
      config->evaluator_param().min_history_size_to_predict()) {
    TK_LOG_WARN << "obstacle.history_feature.size():"
                   << obstacle.cruise_features().size();
    obstacle.set_intent_valid(false);
    return tpnc::Status::OK();
  }
  const auto& map_lanes = frame.cur_section().lanes();
  data::Lane cur_lane;
  map_lanes.FindLaneFromId(cur_lane, map_lanes.cur_lane_id());
  if (std::abs(
          std::atan2(obstacle.xy_velocity().y(), obstacle.xy_velocity().x()) -
          cur_lane.back().theta()) >= 3.1415926 / 2) {
    TK_LOG_WARN << "obstacle is back up!";
    obstacle.set_intent_valid(false);
    return tpnc::Status::OK();
  }
  unsigned int predict_intent = ComputeProbability(obstacle);
  predict_intent =
      IntentSmoother(obstacle, predict_intent,
                     config->evaluator_param().min_history_size_to_predict());
  obstacle.set_intent_valid(true);
  obstacle.set_intent(predict_intent);
  TK_LOG_WARN << obstacle.id() << " finish cost evaluator";
  return tpnc::Status::OK();
}

tpnc::Status CostEvaluator::JunctionEvaluate(
    const data::Frame& frame, data::PredictionObstacle& obstacle) {
  auto config = tpnc::Singleton<PredictionParam>::GetInstance();
  obstacle.set_intent_valid(true);
  return tpnc::Status::OK();
  if (obstacle.junction_features().size() <
      config->evaluator_param().min_history_size_to_predict()) {
    obstacle.set_intent_valid(false);
    return tpnc::Status::OK();
  }
  return ComputeJunctionLane(obstacle);
}

tpnc::Status CostEvaluator::OutOfMapEvaluate(
    const data::Frame& frame, data::PredictionObstacle& obstacle) {
  obstacle.set_intent(0);
  if (obstacle.cruise_features().empty()) {
    TK_LOG_ERROR << "cruise_features empty !";
    obstacle.set_intent_valid(false);
    auto it = std::find_if(obstacles_w_.begin(), obstacles_w_.end(),
                           [obstacle](const ObstacleW& temp) {
                             return temp.id() == obstacle.id();
                           });
    if (it != obstacles_w_.end())
      obstacles_w_.erase(it);
    return tpnc::Status::OK();
  }
  if (std::sqrt(std::pow(obstacle.xy_velocity().x(), 2) +
                std::pow(obstacle.xy_velocity().y(), 2)) < 0.5) {
    obstacle.set_intent_valid(false);
    auto it = std::find_if(obstacles_w_.begin(), obstacles_w_.end(),
                           [obstacle](const ObstacleW& temp) {
                             return temp.id() == obstacle.id();
                           });
    if (it != obstacles_w_.end())
      obstacles_w_.erase(it);
    return tpnc::Status::OK();
  }
  auto config = tpnc::Singleton<PredictionParam>::GetInstance();
  TK_LOG_WARN << " Begin, id: " << obstacle.id()
                 << " size:" << obstacle.cruise_features().size();
  auto optional_sucs = frame.junction_successors();
  double delta_s = 0.0;
  if (obstacle.cruise_features().size() > 5)
    delta_s = util::TwoPointDis(obstacle.cruise_features().back().xy_center(),
                                obstacle.cruise_features().front().xy_center());
  if (obstacle.cruise_features().size() <
          config->evaluator_param().min_history_size_to_predict() + 30 ||
      delta_s < 3.0) {
    TK_LOG_WARN << obstacle.id() << "' history memory is too small:"
                   << obstacle.cruise_features().size()
                   << " delta_s:" << delta_s;
    obstacle.set_intent_valid(false);
    auto it = std::find_if(obstacles_w_.begin(), obstacles_w_.end(),
                           [obstacle](const ObstacleW& temp) {
                             return temp.id() == obstacle.id();
                           });
    if (it != obstacles_w_.end())
      obstacles_w_.erase(it);
    for (int i = 0; i <= config->predictor_param().total_predict_time() * 10;
         ++i) {
      tport::TrajectoryPoint pt;
      double theta =
          atan2(obstacle.xy_velocity().y(), obstacle.xy_velocity().x());
      pt.set_x(obstacle.xy_center().x() +
               cos(theta) * obstacle.cruise_features().back().speed() * i *
                   0.1);
      pt.set_y(obstacle.xy_center().y() +
               sin(theta) * obstacle.cruise_features().back().speed() * i *
                   0.1);
      obstacle.mutable_trajectory()->emplace_back(pt);
    }
    obstacle.set_predict_traj_valid(true);
    return tpnc::Status::OK();
  }
  std::vector<std::vector<double>> vec_scores;
  vec_scores.resize(optional_sucs.size());

  // EKF
  tport::Trajectory predict_pts;
  std::vector<Eigen::VectorXd> obstacle_state_vec;
  SolveEKFPredict(frame.vehicle(), obstacle, optional_sucs, vec_scores,
                  predict_pts, obstacle_state_vec);
  // test
  for (auto pt : predict_pts) obstacle.mutable_trajectory()->emplace_back(pt);
  //  for (int i = 0; i <= 40; ++i) {
  //    tport::TrajectoryPoint pt;
  //    double theta =
  //        atan2(obstacle.xy_velocity().y(), obstacle.xy_velocity().x());
  //    pt.set_x(obstacle.xy_center().x() +
  //             cos(theta) * obstacle.cruise_features().back().speed() * i *
  //             0.1);
  //    pt.set_y(obstacle.xy_center().y() +
  //             sin(theta) * obstacle.cruise_features().back().speed() * i *
  //             0.1);
  //    obstacle.mutable_trajectory()->emplace_back(pt);
  //  }
  obstacle.set_predict_traj_valid(true);
  obstacle.set_intent_valid(true);
  obstacle.set_optional_successors(optional_sucs);
  return tpnc::Status::OK();
}

tpnc::Status CostEvaluator::ComputeJunctionLane(
    data::PredictionObstacle& obstacle) {
  // todo: 把这部分抽象成一个独立的Evaluator: MapLineEvaluator
  //找出obstacle中history_feature中最多出现的match_lane的id
  std::vector<data::Lane> history_match_lane;
  for (const auto& feature : obstacle.junction_features()) {
    if (feature.match_lane().empty()) {
      continue;
    }
    history_match_lane.emplace_back(feature.match_lane());
  }
  if (history_match_lane.empty()) {
    obstacle.set_intent_valid(false);
    return tpnc::Status::OK();
  }
  std::sort(history_match_lane.begin(), history_match_lane.end(),
            [](const data::Lane& lane1, const data::Lane& lane2) {
              return lane1.id() < lane2.id();
            });
  int total_num = 0;
  std::vector<std::pair<data::Lane, int>> match_lane_num;
  for (auto i = 0; i < history_match_lane.size(); ++i) {
    total_num++;
    if (i < history_match_lane.size() - 1) {
      if (history_match_lane[i].id() != history_match_lane[i + 1].id()) {
        match_lane_num.emplace_back(
            std::make_pair(history_match_lane[i], total_num));
        total_num = 0;
      }
    } else {
      match_lane_num.emplace_back(
          std::make_pair(history_match_lane[i], total_num));
    }
  }
  std::sort(match_lane_num.begin(), match_lane_num.end(),
            [](const std::pair<data::Lane, int>& lane1,
               const std::pair<data::Lane, int>& lane2) {
              return lane1.second > lane2.second;
            });
  //然后把obstacle里的map_lane清空,只放入最多出现的这个match_lane,有可能是最多出现数量相等的多个match_lane
  obstacle.mutable_junction_features()->back().set_match_lane(
      match_lane_num.front().first);
  obstacle.set_intent(match_lane_num.front().first.type());
  obstacle.set_intent_valid(true);
  // todo:改成多intent模式
  return tpnc::Status::OK();
}

int CostEvaluator::ComputeProbability(
    const data::PredictionObstacle& obstacle) {
  //返回概率最高的意图
  std::vector<std::pair<int, double>> intent_probability =
      FrontLateralDistanceCost(obstacle);
  return FindMaxProbIntent(intent_probability);
}

std::vector<std::pair<int, double>> CostEvaluator::FrontLateralDistanceCost(
    const data::PredictionObstacle& obstacle) {
  auto config =
      tpnc::Singleton<PredictionParam>::GetInstance()->evaluator_param();
  std::vector<std::pair<int, double>> predict_intents;
  std::pair<int, double> straight_result{0, 0.1};
  std::pair<int, double> turn_left_result{1, 0.0};
  std::pair<int, double> turn_right_result{2, 0.0};
  int index = 0;
  //选取obstacle_features()里面有效的feature
  if (obstacle.cruise_features().front().match_lane().id() !=
      obstacle.cruise_features().back().match_lane().id()) {
    data::Lane match_lane = obstacle.cruise_features().back().match_lane();
    for (int i = obstacle.cruise_features().size() - 2; i >= 0;) {
      if (obstacle.cruise_features().at(i).match_lane().id() ==
          match_lane.id()) {
        --i;
      } else if (tutil::TwoPointsDistance(
                     obstacle.cruise_features().at(i).match_lane().back(),
                     match_lane.front()) < 1) {
        match_lane = obstacle.cruise_features().at(i).match_lane();
        --i;
      } else {
        index = i + 1;
        break;
      }
    }
  }
  //先判断最近的特征,然后再判断历史
  bool check_history = (int(obstacle.cruise_features().size()) - 1 - index) >
                           config.min_history_size_to_predict() &&
                       CheckHistory(obstacle);
  if (check_history) {
    //    ScoreCost(obstacle, index, straight_result, turn_left_result,
    //              turn_right_result);
    FitLineCost(obstacle, index, straight_result, turn_left_result,
                turn_right_result);
  }
  // TODO: intent discontinuous
  predict_intents.emplace_back(straight_result);
  predict_intents.emplace_back(turn_left_result);
  predict_intents.emplace_back(turn_right_result);
  return predict_intents;
}

void CostEvaluator::ScoreCost(const data::PredictionObstacle& obstacle,
                              int index,
                              std::pair<int, double>& straight_result,
                              std::pair<int, double>& turn_left_result,
                              std::pair<int, double>& turn_right_result) {
  auto config =
      tpnc::Singleton<PredictionParam>::GetInstance()->evaluator_param();
  for (int i = obstacle.cruise_features().size() - 1; i > index; --i) {
    double del = obstacle.cruise_features().at(i).l() -
                 obstacle.cruise_features().at(i - 1).l();

    if (del < 0 &&
        obstacle.cruise_features().at(i).l() < -config.lanechange_threshold()) {
      turn_right_result.second += 1;
      continue;
    }
    if (del > 0 &&
        obstacle.cruise_features().at(i).l() > config.lanechange_threshold()) {
      turn_left_result.second += 1;
      continue;
    }
    straight_result.second += 1;
  }
}

void CostEvaluator::FitLineCost(const data::PredictionObstacle& obstacle,
                                int index,
                                std::pair<int, double>& straight_result,
                                std::pair<int, double>& turn_left_result,
                                std::pair<int, double>& turn_right_result) {
  auto config = tpnc::Singleton<PredictionParam>::GetInstance();
  std::vector<double> selected_feature;
  for (int i = index; i < obstacle.cruise_features().size(); ++i) {
    if (std::abs(obstacle.cruise_features().at(i).l()) >=
        config->evaluator_param().lanechange_threshold()) {
      selected_feature.emplace_back(obstacle.cruise_features().at(i).l());
    }
  }
  if (selected_feature.size() <
      config->container_param().cruise_object_history_memory_size() / 3) {
    return;
  }
  // double sum_x2 = 0.0;
  // double sum_x = 0.0;
  // double sum_y = 0.0;
  // double sum_xy = 0.0;
  // int n = selected_feature.size();
  // for (auto i = 0; i < selected_feature.size(); ++i) {
  //   sum_x += i;
  //   sum_x2 += i * i;
  //   sum_y += selected_feature.at(i);
  //   sum_xy += i * selected_feature.at(i);
  // }
  // double b = (sum_x2 * sum_y - sum_x * sum_xy) / (n * sum_x2 - sum_x *
  // sum_x);
  // double k = (n * sum_xy - sum_x * sum_y) / (n * sum_x2 - sum_x * sum_x);
  // double ave_y = sum_y / n;
  // LOG(WARNING) << "k: " << k << ", b: " << b << ", ave_y: " << ave_y;
  // LOG(INFO) << "k_old: " << k << " b_old: " << b;
  std::pair<double, double> coef = util::LineFit(selected_feature);
  // if (obstacle.id() == 1)
  // LOG(INFO) << "[DEB] ok: " << k << " ob: " << b << " nk: " << coef.first <<
  // " nb: " << coef.second;

  const double k = coef.first;
  const double b = coef.second;
  //  TK_LOG_WARN << "[DEB]: i, k, b: " << obstacle.id() << ", " << k << ", "
  //  << b;
  // TODO: which condition
  if (std::abs(k) < 0.0095 && (!intent_list_[obstacle.id()].empty() &&
                               intent_list_[obstacle.id()].back() == 0)) {
    // if (std::abs(k) < 0.0095) {
    // LOG(INFO) << "[DEB] empty: " << intent_list_[obstacle.id()].empty();
    // LOG(INFO) << "[DEB] histo: " << intent_list_[obstacle.id()].back();
    return;
  }
  if (k * b < 0) {
    return;
  }
  if (k > 0) {
    turn_left_result.second += 1;
  } else if (k < 0) {
    turn_right_result.second += 1;
    //    TK_LOG_WARN << "[DEB]: lat: " <<
    //    obstacle.cruise_features().back().l();
  }
}

int CostEvaluator::FindMaxProbIntent(
    const std::vector<std::pair<int, double>>& intent_probability) {
  size_t max_index = 0;
  for (size_t i = 1; i < intent_probability.size(); ++i) {
    if (intent_probability.at(i).second >
        intent_probability.at(max_index).second) {
      max_index = i;
    }
  }
  return static_cast<int>(intent_probability.at(max_index).first);
}

bool CostEvaluator::CheckHistory(const data::PredictionObstacle& obstacle) {
  auto config =
      tpnc::Singleton<PredictionParam>::GetInstance()->evaluator_param();
  // TODO: check
  //  TK_LOG_WARN << "obj_id: " << obstacle.id() << ", ("
  //               << obstacle.cruise_features().back().l() << " - "
  //               << config.lanechange_threshold() << ") * "
  //               << obstacle.cruise_features().back().dl() << " / "
  //               << obstacle.cruise_features().back().ds();
  if (std::abs(obstacle.cruise_features().back().l()) <=
      config.lanechange_threshold()) {
    return false;
  }
  //  if ((obstacle.cruise_features().back().l() -
  //       config.lanechange_threshold()) *
  //          (obstacle.cruise_features().back().dl() /
  //           obstacle.cruise_features().back().ds()) <
  //      0) {
  //  }
  return true;
}

void CostEvaluator::SolveEKFPredict(
    const tport::VehicleStatus& vehicle_info,
    data::PredictionObstacle& obstacle, const data::Sections& optional_sucs,
    std::vector<std::vector<double>>& vec_scores,
    tport::Trajectory& predict_pts, std::vector<Eigen::VectorXd>& x_state_vec) {
  auto config = tpnc::Singleton<PredictionParam>::GetInstance();
  //
  double v, heading, w, dt;
  std::deque<double> w_filter_window_;

  Eigen::MatrixXd A;
  A.setIdentity(5, 5);
  Eigen::MatrixXd H;
  H.setZero(4, 5);
  Eigen::MatrixXd Q;
  Q.setZero(5, 5);
  Eigen::MatrixXd R;
  R.setIdentity(4, 4);
  Eigen::MatrixXd P0;
  P0.setZero(5, 5);
  // P0
  P0(0, 0) = 0.0;
  P0(1, 1) = 0.0;
  P0(2, 2) = 0.0;
  P0(3, 3) = 0.0;
  P0(4, 4) = 0.0;
  // Q
  Q(0, 0) = 0.8;
  Q(1, 1) = 0.8;
  Q(2, 2) = 0.5;
  Q(3, 3) = 5.0;
  Q(4, 4) = 3.0;

  // R
  // R *= temp;
  R(0, 0) = 1.5;
  R(1, 1) = 1.5;
  R(2, 2) = 0.5;
  R(3, 3) = 3.0;
  // R(4, 4) = 0.05;

  // H
  H(0, 0) = 1;
  H(1, 1) = 1;
  H(2, 2) = 1;
  H(3, 3) = 1;

  auto it = std::find_if(
      obstacles_w_.begin(), obstacles_w_.end(),
      [obstacle](const ObstacleW& temp) { return temp.id() == obstacle.id(); });
  Eigen::VectorXd object_state(5);
  double temp_w;
  if (it != obstacles_w_.end()) {
    it->CalKalmanFilter(obstacle.cruise_features(), object_state, temp_w);
    v = object_state[2];
    double max_w = std::abs(std::tan(0.52) / 5.0 * v);
    w = object_state[4];
    w = tutil::clamp(w, -max_w, max_w);
    if (it->w_vec().size() >= 76) {
      it->mutable_w_vec()->erase(it->mutable_w_vec()->begin());
      it->mutable_obstacle_w_vec()->erase(
          it->mutable_obstacle_w_vec()->begin());
      it->mutable_x_state()->erase(it->mutable_x_state()->begin());
    }
    it->mutable_w_vec()->emplace_back(w);
    it->mutable_obstacle_w_vec()->emplace_back(temp_w);
    it->mutable_x_state()->emplace_back(object_state);
    it->set_life_count(std::min(it->life_count() + 1, 30));
    x_state_vec = *it->mutable_x_state();
    //    TK_LOG_INFO << "id:" << it->id() << " w_vec:" << it->w_vec()
    //                   << " max_w:" << max_w;
    //    int i = it->w_vec().size();
    //    for (auto data : *it->mutable_x_state()) {
    //      TK_LOG_INFO
    //          << data[0] << " " << data[1] << " " << data[2] << " " << data[3]
    //          << " " << data[4] << " "
    //          << (obstacle.junction_features().end() - i)->xy_center().x() <<
    //          " "
    //          << (obstacle.junction_features().end() - i)->xy_center().y() <<
    //          " "
    //          << (obstacle.junction_features().end() - i)->speed() << " "
    //          << atan2((obstacle.junction_features().end() -
    //          i)->xy_velocity().y(),
    //                   (obstacle.junction_features().end() -
    //                   i)->xy_velocity().x())
    //          << " " << *(it->mutable_obstacle_w_vec()->end() - i);
    //      i--;
    //    }
  } else {
    ObstacleW obstacle_w(obstacle.id(), A, H, P0, Q, R, dt);
    obstacle_w.InitKalmanFilter(obstacle.cruise_features(), object_state,
                                temp_w);
    v = object_state[2];
    double max_w = std::abs(std::tan(0.52) / 5.0 * v);
    w = object_state[4];
    w = tutil::clamp(w, -max_w, max_w);
    obstacle_w.mutable_w_vec()->emplace_back(w);
    obstacle_w.mutable_obstacle_w_vec()->emplace_back(temp_w);
    obstacle_w.mutable_x_state()->emplace_back(object_state);
    obstacle_w.set_life_count(30);
    obstacles_w_.emplace_back(obstacle_w);
  }

  //  for (auto pt : obstacle.junction_features()) {
  //    TK_LOG_INFO << pt.xy_center().x() << " " << pt.xy_center().y() << " "
  //                   << pt.speed() << " "
  //                   << atan2(pt.xy_velocity().y(), pt.xy_velocity().x());
  //  }

  // predict
  if (x_state_vec.size() >= 20) {
    std::deque<double> w_window;
    for (int i = 1; i < 5; i++) {
      w_window.emplace_back(x_state_vec[x_state_vec.size() - i][4]);
    }
    w = std::accumulate(w_window.begin(), w_window.end(), 0.0) /
        w_window.size();
  } else {
    w = 0.0;
  }

  dt = 0.1;
  heading = tutil::NormalizeAngle(object_state[3]);
  double predict_x = obstacle.cruise_features().back().xy_center().x();
  double predict_y = obstacle.cruise_features().back().xy_center().y();
  double predict_heading = heading;
  for (int i = 0; i < config->predictor_param().total_predict_time() * 10;
       i++) {
    if (i > 30) {
      w *= 0.5;
    } else if (i > 50) {
      w = 0.0;
    }
    predict_x = predict_x + cos(predict_heading + w * dt) * v * dt;
    predict_y = predict_y + sin(predict_heading + w * dt) * v * dt;
    predict_heading = tutil::NormalizeAngle(predict_heading + w * dt);
    tport::TrajectoryPoint temp_pt(predict_x, predict_y, predict_heading);
    temp_pt.set_utm_x(predict_x);
    temp_pt.set_utm_y(predict_y);
    temp_pt.set_utm_theta(predict_heading);
    tutil::TransformUtm::TransformUtmToVehicleCoord(
        vehicle_info.head_utm_x(), vehicle_info.head_utm_y(),
        vehicle_info.head_utm_yaw(), temp_pt);
    temp_pt.set_v(v);
    temp_pt.set_s((i + 1) * v * dt);
    predict_pts.emplace_back(temp_pt);
    //    TK_LOG_ERROR << object_state[0] << " " << object_state[1] << " "
    //                    << object_state[2] << " " << object_state[3] << " "
    //                    << object_state[4];
  }
}

void CostEvaluator::Update() {
  for (auto it = obstacles_w_.begin(); it != obstacles_w_.end();) {
    it->set_life_count(it->life_count() > 0 ? it->life_count() - 1
                                            : it->life_count());
    //    TK_LOG_WARN << "object_id:" << it->id()
    //                   << " history_size:" << it->w_vec().size()
    //                   << " life:" << it->life_count();
    if (it->life_count() == 0) {
      it = obstacles_w_.erase(it);
    } else {
      ++it;
    }
  }
}

void CostEvaluator::Reset() {
  intent_list_.clear();
  obstacles_w_.clear();
}

}  // namespace evaluate
}  // namespace prediction
}  // namespace TK