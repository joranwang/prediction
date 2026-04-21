//
// Created by zijia on 2021/10/29.
//

#include "map_topological_junction_evaluator.h"

namespace TK {
namespace prediction {
namespace evaluate {

REGISTER(TK::prediction::evaluate, Evaluator, MapTopoJunction);

tpnc::Status MapTopoJunctionEvaluator::CruiseEvaluate(
    const data::Frame& frame, data::PredictionObstacle& obstacle) {
  return tpnc::Status::OK();
}

tpnc::Status MapTopoJunctionEvaluator::JunctionEvaluate(
    const data::Frame& frame, data::PredictionObstacle& obstacle) {
  obstacle.set_intent(0);
  if (obstacle.junction_features().empty()) {
    TK_LOG_ERROR << "junction_features empty !";
    obstacle.set_intent_valid(false);
    return tpnc::Status::OK();
  }
  if (std::sqrt(std::pow(obstacle.xy_velocity().x(), 2) +
                std::pow(obstacle.xy_velocity().y(), 2)) < 0.5) {
    obstacle.set_intent_valid(false);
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
      return tpnc::Status::OK();
      ;
    }
    optional_sucs.clear();
    for (const auto& sec : frame.junction_successors()) {
      auto delta_theta =
          std::abs(sec.lanes().front().front().theta() -
                   junction_predecessor.lanes().front().back().theta());
      if (delta_theta < 0.4) {
        optional_sucs.emplace_back(sec);
        obstacle.set_optional_successors(optional_sucs);
        obstacle.set_intent_valid(true);
        TK_LOG_WARN << "predecessor is " << sec.id();
        break;
      }
    }
    return tpnc::Status::OK();
  }
  if (obstacle.junction_features().size() <
      config->evaluator_param()
          .map_topo_junction_evaluator_param()
          .min_history_size_to_predict()) {
    TK_LOG_WARN << obstacle.id() << "' history memory is too small";
    obstacle.set_intent_valid(false);
    return tpnc::Status::OK();
  }

  if (frame.junction_successors().empty() ||
      frame.junction_predecessors().empty()) {
    obstacle.set_intent_valid(false);
    return tpnc::Status::OK();
  }
  //如果有前继，根据前继排除掉一个后继
  if (obstacle.junction_features().front().junction_predecessor_id() != -1) {
    FilterSuccessorsByPredecessor(frame.junction_predecessors(), obstacle,
                                  optional_sucs);
  }
  std::vector<std::vector<double>> vec_scores;
  vec_scores.resize(optional_sucs.size());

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

  obstacle.set_intent_valid(true);
  obstacle.set_optional_successors(optional_sucs);

  return tpnc::Status::OK();
}

void MapTopoJunctionEvaluator::FilterSuccessorsByPredecessor(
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
    if (delta_theta > 3.1 && delta_theta < 3.2) {
      it = optional_sucs.erase(it);
    } else {
      ++it;
    }
  }
}

void MapTopoJunctionEvaluator::SolveVectorFeature(
    const tport::VehicleStatus& vehicle_info,
    const data::PredictionObstacle& obstacle,
    const data::Sections& optional_sucs,
    std::vector<std::vector<double>>& vec_scores) {
  auto xy_front = obstacle.junction_features().front().xy_center();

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
    if (vec_delta > 3.1415926) {
      vec_delta = std::abs(3.1415926 * 2 - vec_delta);
    }
    vec_scores.at(i).emplace_back(vec_delta);
  }
}

void MapTopoJunctionEvaluator::SolveHeadingAverage(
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
    if (heading_delta > 3.1415926) {
      heading_delta = std::abs(3.1415926 * 2 - heading_delta);
    }
    vec_scores.at(i).emplace_back(heading_delta);
  }
}

void MapTopoJunctionEvaluator::SolveHeadingFitLine(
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
      if (heading_diff > 3.1415926) {
        heading_diff = std::abs(3.1415926 * 2 - heading_diff);
      }
      heading_diffs.emplace_back(heading_diff);
    }

    auto coef = util::LineFit(heading_diffs);
    coef.first *= 150;
    //    LOG(WARNING) << "option_suc_id: " << optional_sucs.at(i).id()
    //                 << ", base_theta: " << base_point.theta() * 180
    //                 / 3.1415926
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

void MapTopoJunctionEvaluator::NormalizationFeature(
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

void MapTopoJunctionEvaluator::SolveFinalScores(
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

void MapTopoJunctionEvaluator::Reset() {}

}  // namespace evaluate
}  // namespace prediction
}  // namespace TK