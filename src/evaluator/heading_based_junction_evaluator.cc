//
// Created by zijia on 2021/10/29.
//

#include "heading_based_junction_evaluator.h"

namespace TK {
namespace prediction {
namespace evaluate {

REGISTER(TK::prediction::evaluate, Evaluator, HeadingJunction);

tpnc::Status HeadingJunctionEvaluator::CruiseEvaluate(
    const data::Frame& frame, data::PredictionObstacle& obstacle) {
  return tpnc::Status::OK();
}

tpnc::Status HeadingJunctionEvaluator::JunctionEvaluate(
    const data::Frame& frame, data::PredictionObstacle& obstacle) {
  obstacle.set_intent(0);
  if (obstacle.junction_features().empty()) {
    return tpnc::Status::OK();
  }
  auto config = tpnc::Singleton<PredictionParam>::GetInstance();
  // 确定基准点
  data::Lane junction_lane;
  if (!CompleteJunctionLane(frame, junction_lane)) {
    return tpnc::Status(tpnc::ErrorCode::PREDICTION_INTENT_IDENTITY_FAILED,
                        "get junction lane failed");
  }
  const auto& base_point = junction_lane.back();
  // 整理历史数据中Heading的变化趋势
  std::vector<double> heading_diffs_p;
  std::vector<double> heading_diffs_n;
  for (const auto& feature : obstacle.junction_features()) {
    auto xy_v = feature.xy_velocity();
    util::Coordinate::TransformVelocityUtmToVehicleCoord2D(
        frame.vehicle().head_utm_yaw(), xy_v);
    auto heading = std::atan2(xy_v.y(), xy_v.x());
    auto heading_diff = heading - base_point.theta();
    if (heading_diff >= 0) {
      heading_diffs_p.emplace_back(heading_diff);
    } else {
      heading_diffs_n.emplace_back(heading_diff);
    }
  }

  const std::vector<double>& heading_diffs =
      heading_diffs_p.size() >= heading_diffs_n.size() ? heading_diffs_p
                                                       : heading_diffs_n;
  if (heading_diffs.size() <
      config->container_param().junction_object_history_memory_size() / 3) {
    return tpnc::Status::OK();
  }

  auto coef = util::LineFit(heading_diffs);
  //  for (auto diff : heading_diffs) {
  //    LOG(WARNING) << "diff: " << diff;
  //  }
  coef.first *= config->evaluator_param().theta_enlarge_times();
  TK_LOG_WARN << "coef.first: " << coef.first << ", turn_theta_threshold: "
                 << config->evaluator_param().turn_theta_threshold();
  if (std::abs(coef.first) < config->evaluator_param().turn_theta_threshold()) {
    return tpnc::Status::OK();
  }
  // 根据趋势判断意图
  if (coef.first > 0) {
    obstacle.set_intent(1);
    TK_LOG_WARN << "intent: " << 1;
  } else {
    obstacle.set_intent(2);
    TK_LOG_WARN << "intent: " << 2;
  }

  return tpnc::Status::OK();
}

bool HeadingJunctionEvaluator::CompleteJunctionLane(const data::Frame& frame,
                                                    data::Lane& junction_lane) {
  int junction_section_idx;
  if (!GetJunctionLane(frame, junction_lane, junction_section_idx)) {
    return false;
  }
  auto cur_type =
      frame.sections().at(junction_section_idx).lanes().front().type();
  auto IsNextSectionJunction = [](int cur_type, int type) {
    return cur_type == type;
  };

  for (auto sec_idx = junction_section_idx + 1;
       sec_idx < frame.sections().size(); ++sec_idx) {
    bool next_sec_junction = false;
    for (const auto& lane : frame.sections().at(sec_idx).lanes()) {
      if (IsNextSectionJunction(cur_type, lane.type())) {
        if (tutil::TwoPointsDistance(lane.front(), junction_lane.back()) < 1) {
          next_sec_junction = true;
          junction_lane.insert(junction_lane.end(), lane.begin() + 1,
                               lane.end());
        }
      }
    }
    if (!next_sec_junction) {
      break;
    }
  }
  return true;
}

bool HeadingJunctionEvaluator::GetJunctionLane(const data::Frame& frame,
                                               data::Lane& junction_lane,
                                               int& junction_section_idx) {
  auto config = tpnc::Singleton<PredictionParam>::GetInstance();
  for (int idx = frame.sections().current_section_idx();
       idx < frame.sections().size(); ++idx) {
    for (const auto& lane : frame.sections().at(idx).lanes()) {
      if (static_cast<data::Lane::PortRegionType>(lane.type()) ==
              data::Lane::PortRegionType::CROSS ||
          static_cast<data::Lane::PortRegionType>(lane.type()) ==
              data::Lane::PortRegionType::YARD_CROSS ||
          static_cast<data::Lane::PortRegionType>(lane.type()) ==
              data::Lane::PortRegionType::CONNECTION) {
        if (lane.id() ==
            frame.sections().at(idx).lanes().target_point_lane_id()) {
          junction_lane = lane;
          junction_section_idx = idx;
          return true;
        }
      }
    }
  }
  return false;
}

void HeadingJunctionEvaluator::Reset() {}

}  // namespace evaluate
}  // namespace prediction
}  // namespace TK