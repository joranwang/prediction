//
// Created by rhine on 2023/8/11.
//

#include "ekf_junction_evaluator.h"

namespace TK {
namespace prediction {
namespace evaluate {

REGISTER(TK::prediction::evaluate, Evaluator, EKFJunction);

tpnc::Status EKFJunctionEvaluator::CruiseEvaluate(
    const data::Frame& frame, data::PredictionObstacle& obstacle) {
  TK_LOG_INFO << "lane follow.";
  obstacles_w_.clear();
  return tpnc::Status::OK();
}

tpnc::Status EKFJunctionEvaluator::JunctionEvaluate(
    const data::Frame& frame, data::PredictionObstacle& obstacle) {
  obstacle.set_intent(0);
  if (obstacle.junction_features().empty()) {
    TK_LOG_ERROR << "junction_features empty !";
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
  TK_LOG_WARN << " Begin to solve obj: " << obstacle.id();
  auto optional_sucs = frame.junction_successors();
  if (obstacle.junction_features().back().junction_predecessor_id() != -1) {
    TK_LOG_WARN << obstacle.id() << " is in predecessor now";
    data::Section junction_predecessor;
    if (!frame.junction_predecessors().FindSectionFromId(
            junction_predecessor,
            obstacle.junction_features().back().junction_predecessor_id())) {
      obstacle.set_intent_valid(false);
      auto it = std::find_if(obstacles_w_.begin(), obstacles_w_.end(),
                             [obstacle](const ObstacleW& temp) {
                               return temp.id() == obstacle.id();
                             });
      if (it != obstacles_w_.end())
        obstacles_w_.erase(it);
      return tpnc::Status::OK();
      TK_LOG_ERROR << "cannot find this section";
    }
  }
  double delta_s = 0.0;
  if (obstacle.junction_features().size() > 5)
    delta_s =
        util::TwoPointDis(obstacle.junction_features().back().xy_center(),
                          obstacle.junction_features().front().xy_center());
  if (obstacle.junction_features().size() <
          config->evaluator_param().min_history_size_to_predict() + 30 ||
      delta_s < 3.0) {
    TK_LOG_WARN << obstacle.id() << "' history memory is too small:"
                   << obstacle.junction_features().size()
                   << " delta_s:" << delta_s;
    obstacle.set_intent_valid(false);
    auto it = std::find_if(obstacles_w_.begin(), obstacles_w_.end(),
                           [obstacle](const ObstacleW& temp) {
                             return temp.id() == obstacle.id();
                           });
    if (it != obstacles_w_.end())
      obstacles_w_.erase(it);
    for (int i = 0; i <= 80; ++i) {
      tport::TrajectoryPoint pt;
      double theta =
          atan2(obstacle.xy_velocity().y(), obstacle.xy_velocity().x());
      pt.set_x(obstacle.xy_center().x() +
               cos(theta) * obstacle.junction_features().back().speed() * i *
                   0.1);
      pt.set_y(obstacle.xy_center().y() +
               sin(theta) * obstacle.junction_features().back().speed() * i *
                   0.1);
      obstacle.mutable_trajectory()->emplace_back(pt);
    }
    obstacle.set_predict_traj_valid(true);
    return tpnc::Status::OK();
  }
  TK_LOG_INFO << "check:" << obstacle.junction_features().size()
                 << " config:"
                 << config->evaluator_param().min_history_size_to_predict();
  if (frame.junction_successors().empty() ||
      frame.junction_predecessors().empty()) {
    obstacle.set_intent_valid(false);
    auto it = std::find_if(obstacles_w_.begin(), obstacles_w_.end(),
                           [obstacle](const ObstacleW& temp) {
                             return temp.id() == obstacle.id();
                           });
    if (it != obstacles_w_.end())
      obstacles_w_.erase(it);
    return tpnc::Status::OK();
  }
  //如果有前继，根据前继排除掉一个后继
  if (obstacle.junction_features().front().junction_predecessor_id() != -1) {
    FilterSuccessorsByPredecessor(frame.junction_predecessors(), obstacle,
                                  optional_sucs);
  } else {
    TK_LOG_INFO << "none predecessor:" << obstacle.id();
  }
  std::vector<std::vector<double>> vec_scores;
  vec_scores.resize(optional_sucs.size());

  // EKF
  tport::Trajectory predict_pts;
  std::vector<Eigen::VectorXd> obstacle_state_vec;
  SolveEKFPredict(frame.vehicle(), obstacle, optional_sucs, vec_scores,
                  predict_pts, obstacle_state_vec);
  if (obstacle_state_vec.size() >= 3) {
    TK_LOG_INFO << "selecting lanes." << predict_pts.size();
    SelectSection(frame.vehicle(), obstacle, optional_sucs, obstacle_state_vec,
                  predict_pts);
  }
  TK_LOG_INFO << "selected lanes." << predict_pts.size();
  // test
  for (auto pt : predict_pts) obstacle.mutable_trajectory()->emplace_back(pt);
  //  for (int i = 0; i <= 50; ++i) {
  //    tport::TrajectoryPoint pt;
  //    double theta =
  //        atan2(obstacle.xy_velocity().y(), obstacle.xy_velocity().x());
  //    pt.set_x(obstacle.xy_center().x() +
  //             cos(theta) * obstacle.junction_features().back().speed() * i *
  //                 0.1);
  //    pt.set_y(obstacle.xy_center().y() +
  //             sin(theta) * obstacle.junction_features().back().speed() * i *
  //                 0.1);
  //    obstacle.mutable_trajectory()->emplace_back(pt);
  //  }
  obstacle.set_predict_traj_valid(true);

  // 首尾向量判断
  SolveVectorFeature(frame.vehicle(), obstacle, optional_sucs, vec_scores);
  // heading平均值判断
  SolveHeadingAverage(frame.vehicle(), obstacle, optional_sucs, vec_scores);
  // heading拟合线斜率判断
  SolveHeadingFitLine(frame.vehicle(), obstacle, optional_sucs, vec_scores);
  // 特征值归一化
  auto before_scores = vec_scores;
  NormalizationFeature(vec_scores);
  for (auto i = 0; i < vec_scores.size(); ++i) {
    TK_LOG_WARN
        << "sec.id: " << optional_sucs.at(i).id() << ", final_score: "
        << (-vec_scores.at(i).at(0) * config->evaluator_param()
                                          .map_topo_junction_evaluator_param()
                                          .vector_coeff() -
            vec_scores.at(i).at(1) * config->evaluator_param()
                                         .map_topo_junction_evaluator_param()
                                         .heading_ave_coeff() +
            vec_scores.at(i).at(2) * config->evaluator_param()
                                         .map_topo_junction_evaluator_param()
                                         .heading_fit_line_coeff())
        << ", score[0]: " << -vec_scores.at(i).at(0) << " ("
        << before_scores.at(i).at(0) << " )"
        << ", score[1]: " << -vec_scores.at(i).at(1) << " ("
        << before_scores.at(i).at(1) << " )"
        << ", score[2]: " << vec_scores.at(i).at(2) << " ("
        << before_scores.at(i).at(2) << " )";
  }
  TK_LOG_WARN << "---------------";
  // 计算加权score
  SolveFinalScores(vec_scores, optional_sucs);
  for (auto it : optional_sucs) TK_LOG_INFO << it.id();

  obstacle.set_intent_valid(true);
  obstacle.set_optional_successors(optional_sucs);

  return tpnc::Status::OK();
}

void EKFJunctionEvaluator::FilterSuccessorsByPredecessor(
    const data::Sections& junction_predecessors,
    const data::PredictionObstacle& obstacle, data::Sections& optional_sucs) {
  data::Section junction_predecessor;
  if (!junction_predecessors.FindSectionFromId(
          junction_predecessor,
          obstacle.junction_features().front().junction_predecessor_id())) {
    return;
  }

  for (auto it = optional_sucs.begin(); it != optional_sucs.end();) {
    auto delta_theta =
        std::abs(it->lanes().front().front().theta() -
                 junction_predecessor.lanes().front().back().theta());
    if (delta_theta > 3.0 && delta_theta < 3.3) {
      it = optional_sucs.erase(it);
    } else {
      ++it;
    }
  }
}

void EKFJunctionEvaluator::SolveVectorFeature(
    const tport::VehicleStatus& vehicle_info,
    const data::PredictionObstacle& obstacle,
    const data::Sections& optional_sucs,
    std::vector<std::vector<double>>& vec_scores) {
  auto xy_front = (obstacle.junction_features().end() -
                   std::min((int)obstacle.junction_features().size(), 50))
                      ->xy_center();

  auto xy_back = obstacle.junction_features().back().xy_center();

  tutil::TransformUtm::TransformUtmToVehicleCoord2D(
      vehicle_info.head_utm_x(), vehicle_info.head_utm_y(),
      vehicle_info.head_utm_yaw(), xy_front);

  tutil::TransformUtm::TransformUtmToVehicleCoord2D(
      vehicle_info.head_utm_x(), vehicle_info.head_utm_y(),
      vehicle_info.head_utm_yaw(), xy_back);

  auto vec_theta =
      std::atan2(xy_back.y() - xy_front.y(), xy_back.x() - xy_front.x());

  for (auto i = 0; i < optional_sucs.size(); ++i) {
    auto vec_delta = std::abs(
        optional_sucs.at(i).lanes().front().front().theta() - vec_theta);
    if (vec_delta > M_PI) {
      vec_delta = std::abs(M_PI * 2 - vec_delta);
    }
    vec_scores.at(i).emplace_back(vec_delta);
  }
}

void EKFJunctionEvaluator::SolveHeadingAverage(
    const tport::VehicleStatus& vehicle_info,
    const data::PredictionObstacle& obstacle,
    const data::Sections& optional_sucs,
    std::vector<std::vector<double>>& vec_scores) {
  double heading_ave = 0.0;
  for (const auto& feature : obstacle.junction_features()) {
    auto xy_v = feature.xy_velocity();
    util::Coordinate::TransformVelocityUtmToVehicleCoord2D(
        vehicle_info.head_utm_yaw(), xy_v);
    auto heading = std::atan2(xy_v.y(), xy_v.x());
    heading_ave += heading;
  }
  heading_ave /= obstacle.junction_features().size();
  for (auto i = 0; i < optional_sucs.size(); ++i) {
    auto heading_delta = std::abs(
        heading_ave - optional_sucs.at(i).lanes().front().front().theta());
    if (heading_delta > M_PI) {
      heading_delta = std::abs(M_PI * 2 - heading_delta);
    }
    vec_scores.at(i).emplace_back(heading_delta);
  }
}

void EKFJunctionEvaluator::SolveHeadingFitLine(
    const tport::VehicleStatus& vehicle_info,
    const data::PredictionObstacle& obstacle,
    const data::Sections& optional_sucs,
    std::vector<std::vector<double>>& vec_scores) {
  auto config = tpnc::Singleton<PredictionParam>::GetInstance();
  for (auto i = 0; i < optional_sucs.size(); ++i) {
    std::vector<double> heading_diffs;
    auto base_point = optional_sucs.at(i).lanes().front().front();
    auto f_v = obstacle.junction_features().front().xy_velocity();
    util::Coordinate::TransformVelocityUtmToVehicleCoord2D(
        vehicle_info.head_utm_yaw(), f_v);
    auto b_v = obstacle.junction_features().back().xy_velocity();
    util::Coordinate::TransformVelocityUtmToVehicleCoord2D(
        vehicle_info.head_utm_yaw(), b_v);
    if ((std::atan2(f_v.y(), f_v.x()) - base_point.theta()) *
            (std::atan2(b_v.y(), b_v.x()) - base_point.theta()) <
        0) {
      vec_scores.at(i).emplace_back(0);
      continue;
    }
    for (const auto& feature : obstacle.junction_features()) {
      auto xy_v = feature.xy_velocity();
      util::Coordinate::TransformVelocityUtmToVehicleCoord2D(
          vehicle_info.head_utm_yaw(), xy_v);
      auto heading = std::atan2(xy_v.y(), xy_v.x());
      auto heading_diff = std::abs(heading - base_point.theta());
      if (heading_diff > M_PI) {
        heading_diff = std::abs(M_PI * 2 - heading_diff);
      }
      heading_diffs.emplace_back(heading_diff);
    }

    auto coef = util::LineFit(heading_diffs);
    coef.first *= 150;
    //    LOG(WARNING) << "option_suc_id: " << optional_sucs.at(i).id()
    //                 << ", base_theta: " << base_point.theta() * 180
    //                 / M_PI
    //                 << ", coef: " << coef.first;
    if (std::abs(coef.first) <
        config->evaluator_param().turn_theta_threshold()) {
      vec_scores.at(i).emplace_back(0);
    } else if (coef.first > 0) {
      vec_scores.at(i).emplace_back(-1);
    } else {
      vec_scores.at(i).emplace_back(1);
    }
  }
}

void EKFJunctionEvaluator::NormalizationFeature(
    std::vector<std::vector<double>>& vec_scores) {
  std::vector<double> first_features;
  std::vector<double> second_features;
  for (auto value : vec_scores) {
    first_features.emplace_back(value.at(0));
    second_features.emplace_back(value.at(1));
  }
  util::Normalization(first_features);
  util::Normalization(second_features);

  for (auto i = 0; i < vec_scores.size(); ++i) {
    vec_scores.at(i).at(0) = first_features.at(i);
    vec_scores.at(i).at(1) = second_features.at(i);
  }
}

void EKFJunctionEvaluator::SolveFinalScores(
    const std::vector<std::vector<double>>& vec_scores,
    data::Sections& optional_sucs) {
  auto config = tpnc::Singleton<PredictionParam>::GetInstance()
                    ->evaluator_param()
                    .map_topo_junction_evaluator_param();
  std::vector<double> vec_final_score;
  vec_final_score.resize(vec_scores.size());
  for (auto i = 0; i < vec_final_score.size(); ++i) {
    auto scores = vec_scores.at(i);
    vec_final_score.at(i) = (-scores.at(0) * config.vector_coeff() -
                             scores.at(1) * config.heading_ave_coeff() +
                             scores.at(2) * config.heading_fit_line_coeff());
  }
  //  for (auto i = 0; i < vec_scores.size(); ++i) {
  //    LOG(WARNING) << "sec.id: " << optional_sucs.at(i).id()
  //                 << ", final_score: " << vec_final_score.at(i);
  //  }
  std::sort(
      optional_sucs.begin(), optional_sucs.end(),
      [optional_sucs, vec_final_score](const data::Section& sec1,
                                       const data::Section& sec2) {
        auto it_1 = std::find_if(
            optional_sucs.begin(), optional_sucs.end(),
            [sec1](const data::Section& sec) { return sec1.id() == sec.id(); });
        auto it_2 = std::find_if(
            optional_sucs.begin(), optional_sucs.end(),
            [sec2](const data::Section& sec) { return sec2.id() == sec.id(); });
        return vec_final_score.at(it_1 - optional_sucs.begin()) >
               vec_final_score.at(it_2 - optional_sucs.begin());
      });
}

void EKFJunctionEvaluator::SolveEKFPredict(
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
  Q(4, 4) = 6.0;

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
  // H(4, 4) = 0;

  //  KalmanFilter kalman(A, H, P0, Q, R, dt);
  //  auto object = obstacle.junction_features()[4];
  //  Eigen::VectorXd object_state(5);
  //  data::JunctionFeatures object_state_vec;
  //  Eigen::VectorXd x_state(5);
  //  for (auto iterator = obstacle.junction_features().begin() + 20;
  //       iterator < obstacle.junction_features().end(); iterator += 3) {
  //    auto xy_v = iterator->xy_velocity();
  //    auto xy_v0 = (iterator - 9)->xy_velocity();
  //    dt = 0.12;
  //    heading = std::atan2(xy_v.y(), xy_v.x());
  //    v = iterator->speed();
  //    double max_w = std::abs(std::tan(0.52) / 5.0 * v);
  //    w = tutil::clamp((heading - std::atan2(xy_v0.y(), xy_v0.x())) / 0.4,
  //    -max_w,
  //                     max_w);
  //    if (!kalman.getInitialized()) {
  //      x_state << iterator->xy_center().x(), iterator->xy_center().y(), v,
  //          heading, w;
  //      kalman.init(x_state);
  //      object_state = x_state;
  //    }
  //
  //    // A
  //    A.setIdentity(5, 5);
  //    A(0, 2) = cos(heading) * v * dt;
  //    // A(0, 3) = -sin(heading) * v * dt;
  //    A(1, 2) = sin(heading) * v * dt;
  //    // A(1, 3) = cos(heading) * v * dt;
  //    A(3, 4) = dt;
  //    // A(3, 4) = 0.0;
  //
  //    Eigen::VectorXd z(4);
  //    z << iterator->xy_center().x(), iterator->xy_center().y(), v, heading;
  //    //    if (iterator == obstacle.junction_features().begin() + 10)
  //    //      TK_LOG_WARN << "kalman_state:\n"
  //    //                     << object_state << "\nA:\n"
  //    //                     << A << "\nP:\n"
  //    //                     << kalman.getP() << " \nw:" << w;
  //    kalman.setStateTransitionMatrix(A);
  //    kalman.predict(dt);
  //    kalman.update(z);
  //    object_state = kalman.getState();
  //    data::JunctionFeature temp;
  //    tport::Point2D temp_pt(object_state[0], object_state[1]);
  //    temp.set_xy_center(temp_pt);
  //    temp.set_speed(object_state[1]);
  //    temp_pt.set_x(object_state[3]);
  //    temp_pt.set_y(object_state[4]);
  //    temp.set_xy_velocity(temp_pt);
  //    object_state_vec.emplace_back(temp);
  //    //    TK_LOG_INFO << object_state[0] << " " << object_state[1] << " "
  //    //                   << object_state[2] << " " << object_state[3] << " "
  //    //                   << object_state[4] << " " <<
  //    iterator->xy_center().x()
  //    //                   << " "
  //    //                   << iterator->xy_center().y() << " " <<
  //    //                   iterator->speed()
  //    //                   << " "
  //    //                   << atan2(iterator->xy_velocity().y(),
  //    //                            iterator->xy_velocity().x())
  //    //                   << " " << w;
  //    object_state[4] = tutil::clamp(object_state[4], -max_w, max_w);
  //    w = object_state[4];
  //    w = tutil::MeanFilter(object_state[4], 1, w_filter_window_);
  //    // TK_LOG_INFO << object_state[4];
  //  }
  auto it = std::find_if(
      obstacles_w_.begin(), obstacles_w_.end(),
      [obstacle](const ObstacleW& temp) { return temp.id() == obstacle.id(); });
  Eigen::VectorXd object_state(5);
  double temp_w;
  if (it != obstacles_w_.end()) {
    it->CalKalmanFilter(obstacle.junction_features(), object_state, temp_w);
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
    it->set_life_count(std::min(it->life_count() + 1, 10));
    x_state_vec = *it->mutable_x_state();
    TK_LOG_INFO << "id:" << it->id() << " w_vec:" << it->w_vec()
                   << " max_w:" << max_w;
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
    obstacle_w.InitKalmanFilter(obstacle.junction_features(), object_state,
                                temp_w);
    v = object_state[2];
    double max_w = std::abs(std::tan(0.52) / 5.0 * v);
    w = object_state[4];
    w = tutil::clamp(w, -max_w, max_w);
    obstacle_w.mutable_w_vec()->emplace_back(w);
    obstacle_w.mutable_obstacle_w_vec()->emplace_back(temp_w);
    obstacle_w.mutable_x_state()->emplace_back(object_state);
    obstacle_w.set_life_count(10);
    obstacles_w_.emplace_back(obstacle_w);
  }

  //  TK_LOG_WARN << "object_id:" << obstacle.id();
  //  for (auto pt : obstacle.junction_features()) {
  //    TK_LOG_INFO << pt.xy_center().x() << " " << pt.xy_center().y() <<
  //    " "
  //                   << pt.speed() << " "
  //                   << atan2(pt.xy_velocity().y(), pt.xy_velocity().x());
  //  }

  // predict
  dt = 0.1;
  heading = tutil::NormalizeAngle(object_state[3]);
  double predict_x = obstacle.junction_features().back().xy_center().x();
  double predict_y = obstacle.junction_features().back().xy_center().y();
  double predict_heading = heading;
  for (int i = 0; i < 80; i++) {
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
    predict_pts.emplace_back(temp_pt);
    //    TK_LOG_ERROR << object_state[0] << " " << object_state[1] << " "
    //                    << object_state[2] << " " << object_state[3] << " "
    //                    << object_state[4];
  }
  for (auto it = obstacles_w_.begin(); it != obstacles_w_.end();) {
    it->set_life_count(it->life_count() > 0 ? it->life_count() - 1
                                            : it->life_count());
    if (it->life_count() == 0) {
      it = obstacles_w_.erase(it);
    } else {
      ++it;
    }
  }
}

void EKFJunctionEvaluator::SelectSection(
    const tport::VehicleStatus& vehicle_info,
    data::PredictionObstacle& obstacle, data::Sections& optional_sucs,
    std::vector<Eigen::VectorXd>& obstacle_state_vec,
    tport::Trajectory& predict_pts) {
  data::Section selected_section;
  double heading = obstacle_state_vec.back()[3];
  std::string selected_lane_id = "empty";
  enum { STRAIGHT = 0, TURN_LEFT = -1, TURN_RIGHT = 1 };
  int direction = STRAIGHT;
  double sum = 0.0;
  auto it = obstacle_state_vec.size() > 20 ? obstacle_state_vec.end() - 20
                                           : obstacle_state_vec.begin();
  for (; it != obstacle_state_vec.end(); it++) {
    sum += (*it)[4];
  }
  double w_mean = sum / obstacle_state_vec.size();
  obstacle.set_w(w_mean);
  if (w_mean > 0.025) {
    direction = TURN_LEFT;
  } else if (w_mean < -0.03) {
    direction = TURN_RIGHT;
  } else {
    direction = STRAIGHT;
  }
  TK_LOG_INFO << "optional_size:" << optional_sucs.size()
                 << " direction:" << direction << " w_mean:" << w_mean
                 << " kalman_heading:" << heading << " obstacle_heading:"
                 << atan2(
                        obstacle.junction_features().back().xy_velocity().y(),
                        obstacle.junction_features().back().xy_velocity().x());

  // check kappa
  int size = obstacle.junction_features().size();
  vector<tport::Point2D> sample_pts;
  double dk_sum = 0.0;
  for (int i = 0; i <= 4; i++) {
    int idx = std::min(int(i * 0.25), size - 1);
    tport::Point2D temp_pt = obstacle.junction_features()[idx].xy_center();
    sample_pts.emplace_back(temp_pt);
    if (sample_pts.size() <= 4 && sample_pts.size() >= 2) {
      auto pt0 = obstacle.junction_features()[(i - 1) * 0.25 * size];
      auto pt1 = obstacle.junction_features()[(i)*0.25 * size];
      auto pt2 = obstacle.junction_features()[(i + 1) * 0.25 * size - 1];
      double dx1, dy1, dx2, dy2;
      dx1 = pt1.xy_center().x() - pt0.xy_center().x();
      dy1 = pt1.xy_center().y() - pt0.xy_center().y();
      dx2 = pt2.xy_center().x() - pt1.xy_center().x();
      dy2 = pt2.xy_center().y() - pt1.xy_center().y();
      if (sample_pts.size() == 2) {
        TK_LOG_WARN << "k" << 1 << ":" << std::atan2(dy1, dx1)
                       << " d:" << dx1 << ", " << dy1;
      }
      TK_LOG_WARN << "k" << i + 1 << ":" << std::atan2(dy2, dx2)
                     << " d:" << dx2 << ", " << dy2;
      dk_sum += std::atan2(dy2, dx2) - std::atan2(dy1, dx1);
    }
  }
  TK_LOG_WARN << "dk_sum:" << dk_sum;
  if (std::fabs(dk_sum) < 0.3) {
    direction = STRAIGHT;
  }
  double min_delta = DBL_MAX;
  for (auto it = optional_sucs.begin(); it != optional_sucs.end(); it++) {
    auto delta =
        60.0 *
        std::abs(tutil::NormalizeAngle(it->lanes().front().front().utm_theta() -
                                       predict_pts.back().utm_theta()) +
                 tutil::TwoPointsDistance(predict_pts.back(),
                                          it->lanes().front().front()));
    TK_LOG_INFO << "id:" << it->id() << " delta:" << delta
                   << "\nlane_x:" << it->lanes().front().front().utm_x()
                   << " lane_y:" << it->lanes().front().front().utm_y()
                   << " lane_theta:" << it->lanes().front().front().utm_theta()
                   << "\npredict_x:" << predict_pts.back().utm_x()
                   << " predict_y:" << predict_pts.back().utm_y()
                   << " predict_theta:" << predict_pts.back().utm_theta()
                   << " direction:" << direction;
    if (direction == STRAIGHT) {
      selected_section =
          std::abs(tutil::NormalizeAngle(
              it->lanes().front().front().utm_theta() - heading)) < 0.3
              ? *it
              : selected_section;
    } else if (direction == TURN_LEFT) {
      if (delta < min_delta) {
        selected_section = *it;
        min_delta = delta;
      }
    } else if (direction == TURN_RIGHT) {
      if (delta < min_delta) {
        selected_section = *it;
        min_delta = delta;
      }
    }
  }
  TK_LOG_INFO << "selected_section:" << selected_section.id()
                 << " size:" << selected_section.lanes().size();
  double pose_diff = DBL_MAX;
  for (auto lane : selected_section.lanes()) {
    tport::TrajectoryPoint temp_pt(lane.front().utm_x(), lane.front().utm_y(),
                                   0.0);
    tutil::TransformUtm::TransformUtmToVehicleCoord(
        obstacle.junction_features().back().xy_center().x(),
        obstacle.junction_features().back().xy_center().y(), heading, temp_pt);
    double temp_pose_diff =
        tutil::TwoPointsDistance(lane.back(), predict_pts[0]);
    if (direction == STRAIGHT) {
      if (std::abs(temp_pt.y()) < pose_diff) {
        obstacle.mutable_optional_lanes()->clear();
        pose_diff = std::abs(temp_pt.y());
        selected_lane_id = lane.id();
        obstacle.mutable_optional_lanes()->emplace_back(lane);
      }
    } else if (direction == TURN_LEFT) {
      if (temp_pose_diff < pose_diff) {
        obstacle.mutable_optional_lanes()->clear();
        pose_diff = temp_pose_diff;
        selected_lane_id = lane.id();
        obstacle.mutable_optional_lanes()->emplace_back(lane);
      }
    } else if (direction == TURN_RIGHT) {
      if (temp_pose_diff < pose_diff) {
        obstacle.mutable_optional_lanes()->clear();
        pose_diff = temp_pose_diff;
        selected_lane_id = lane.id();
        obstacle.mutable_optional_lanes()->emplace_back(lane);
      }
    }
    TK_LOG_WARN << "lane_id:" << lane.id() << " pose_diff:" << pose_diff
                   << " lane_first_pt:" << temp_pt;
  }
  TK_LOG_WARN << "selected_lane_id:" << selected_lane_id
                 << " size:" << obstacle.optional_lanes().size();
  if (direction == STRAIGHT && !obstacle.optional_lanes().empty()) {
    tport::PathPoint start_point(
        obstacle.xy_center().x(), obstacle.xy_center().y(),
        std::atan2(obstacle.xy_velocity().y(), obstacle.xy_velocity().x()));
    predict_pts.clear();
    auto reference_line =
        GetReferenceLine(start_point, obstacle.optional_lanes().front());
    for (auto pt : reference_line) {
      predict_pts.emplace_back(pt);
    }
    TK_LOG_INFO << "ref:" << reference_line.front();
  }
  //  tport::Path traj_obj;
  //  tport::PathPoint
  //  last_pt(obstacle.junction_features().front().xy_center());
  //
  //    for (int it = 1; it < obstacle.junction_features().size() - 1; it++) {
  //      tport::PathPoint
  //      temp_pt(obstacle.junction_features()[it].xy_center());
  //      temp_pt.set_s(last_pt.s() + TwoPointDis(last_pt, temp_pt));
  //      // temp_pt.set_kappa(util::ComputeCurvature(last_pt.x(),
  //      // last_pt.y(),temp_pt.x(), temp_pt.y()));
  //      last_pt = temp_pt;
  //      // TK_LOG_INFO << "dis:" << temp_pt.s() << " kappa:" <<
  //      temp_pt.kappa();
  //      traj_obj.emplace_back(obstacle.junction_features()[it].xy_center());
  //    }
  //  for (auto pt : traj_obj) {
  //    tutil::PathPoint temp_pt(pt.x(), pt.y(), 0.0);
  //    tutil::TransformUtm::TransformUtmToVehicleCoord(
  //        vehicle_info.head_utm_x(), vehicle_info.head_utm_y(),
  //        vehicle_info.head_utm_yaw(), temp_pt);
  //    predict_pts.emplace_back(temp_pt);
  //  }
}

tport::Path EKFJunctionEvaluator::GetReferenceLine(
    const tport::PathPoint& start_point, const tpnc::port::Path& target_line) {
  tpnc::port::Path reference_line;
  reference_line.clear();
  // find intersection
  auto target_point = target_line.front();
  tport::PathPoint arc_start_pt;
  tport::PathPoint arc_end_pt;
  tport::PathPoint path_pt(start_point.x(), start_point.y(),
                           start_point.theta());
  double b1, b2, k1, k2, x, y;
  k1 = tan(start_point.theta());
  k2 = tan(target_point.theta());
  b1 = start_point.y() - k1 * start_point.x();
  b2 = target_point.y() - k2 * target_point.x();
  x = (b2 - b1) / (k1 - k2);
  y = k1 * x + b1;
  tport::PathPoint intersection(x, y, 0.0);
  if (std::fabs(start_point.theta() - target_point.theta()) < 0.1) {
    intersection.set_x((start_point.x() + target_point.x()) * 0.5);
    intersection.set_y((start_point.y() + target_point.y()) * 0.5);
  } else {
    TK_LOG_WARN << "start_theta:" << start_point.theta()
                   << " target_theta:" << target_point.theta();
  }
  TK_LOG_INFO << "\nintersection: " << x << "," << y
                 << "\nstart:" << start_point << "\nend:  " << target_point;
  double dis_start, dis_target;
  double kappa;
  double long_direction, turn_direction;
  double ds = 0.5;

  dis_start = util::TwoPointDis(start_point, intersection);
  dis_target = util::TwoPointDis(intersection, target_point);
  double interval = ds / (dis_target + dis_start);
  auto s = 8.0;
  auto trans_target = target_point;
  util::TransformOnBasePoint(start_point.x(), start_point.y(),
                             start_point.theta(), trans_target);
  double k = trans_target.y() >= 0.0 ? 1.0 : -1.0;

  double start_theta = std::atan2(intersection.y() - start_point.y(),
                                  intersection.x() - start_point.x());
  double target_theta = std::atan2(-intersection.y() + target_point.y(),
                                   -intersection.x() + target_point.x());
  TK_LOG_WARN << "\nstart_theta:" << start_theta
                 << " start_pt.theta:" << start_point.theta()
                 << "\ntarget_theta:" << target_theta
                 << " target_pt.theta:" << target_point.theta();
  bool flag = false;
  if (std::fabs(start_theta - start_point.theta()) > 0.1 ||
      std::fabs(target_theta - target_point.theta()) > 0.1 ||
      dis_start > 30.0) {
    flag = false;
    arc_start_pt.set_x(start_point.x() +
                       s * cos(tutil::NormalizeAngle(start_point.theta())));
    arc_start_pt.set_y(start_point.y() +
                       s * sin(tutil::NormalizeAngle(start_point.theta())));

    arc_end_pt.set_x(target_point.x() +
                     -s * cos(tutil::NormalizeAngle(target_point.theta())));
    arc_end_pt.set_y(target_point.y() +
                     -s * sin(tutil::NormalizeAngle(target_point.theta())));

  } else {
    flag = true;
  }
  std::vector<Eigen::Vector2d> Ps;
  if (flag) {
    Ps.emplace_back(Eigen::Vector2d(start_point.x(), start_point.y()));
    Ps.emplace_back(Eigen::Vector2d(intersection.x(), intersection.y()));
    Ps.emplace_back(Eigen::Vector2d(target_point.x(), target_point.y()));
  } else {
    Ps.emplace_back(Eigen::Vector2d(start_point.x(), start_point.y()));
    Ps.emplace_back(Eigen::Vector2d(arc_start_pt.x(), arc_start_pt.y()));
    Ps.emplace_back(Eigen::Vector2d(arc_end_pt.x(), arc_end_pt.y()));
    Ps.emplace_back(Eigen::Vector2d(target_point.x(), target_point.y()));
  }
  int n = Ps.size() - 1;  //控制点个数-1
  int bk = 3;             // k阶、k-1次B样条
  Eigen::Vector2d p_u(0, 0);
  std::vector<double> bik_u(n + 1);
  std::vector<double> node_vector = u_quasi_uniform(n, bk);
  for (double u = 0; u < 1; u += interval * 2) {
    for (int i = 0; i < n + 1; i++) {
      bik_u[i] = baseFunction(i, bk, u, node_vector);
    }
    for (int i = 0; i < Ps.size(); i++) {
      p_u = p_u + Ps[i] * bik_u[i];
      // cout<<p_u<<","<<endl;
    }
    tport::PathPoint b_spline_pt;
    b_spline_pt.set_x(p_u[0]);
    b_spline_pt.set_y(p_u[1]);
    p_u = Eigen::Vector2d(0, 0);
    reference_line.emplace_back(b_spline_pt);
  }

  return reference_line;
}

void EKFJunctionEvaluator::Reset() { obstacles_w_.clear(); }

}  // namespace evaluate
}  // namespace prediction
}  // namespace TK