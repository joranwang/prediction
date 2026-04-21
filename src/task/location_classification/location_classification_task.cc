// Copyright 2024, TK Inc. All right reserved.

#include "location_classification_task.h"
#include <jian/spdlog/fmt/bundled/chrono.h>
#include <limits>
#include "port/lane_type.h"
#include "port/obstacle.h"
#include "TK/common/port/base_point.h"
#include "TK/common/util/coordinate/transformfrenet.h"
#include "util/key.h"

namespace TK {
namespace prediction {
namespace task {

REGISTER(TK::prediction::task, Task, LocationClassification);

LocationClassificationTask::LocationClassificationTask()
    : Task("intent prediction task") {}

tpnc::Status LocationClassificationTask::Execute(
    const std::shared_ptr<port::Frame>& frame) {
  for (auto& obs : obstacles()) {
    std::string last_lane_id =
        obs.infos().empty() ? "" : obs.infos().back().lane_id();
    auto last_ref_line = frame->GetReferenceLineById(last_lane_id);
    double min_l = std::numeric_limits<double>::max();
    double last_l = std::numeric_limits<double>::max();
    std::string last_id = "";
    std::string lane_id = "";
    for (auto& ref_line : frame->reference_lines()) {
      auto sl =
          tutil::TransformFrenet::TransformToFrenet(ref_line, obs.xy_center());
      if (sl.s() > ref_line.front().s() && sl.s() < ref_line.back().s()) {
        double hysteresis_l = last_ref_line == &ref_line ? 0.5 : 0.0;
        if (std::abs(sl.l()) - hysteresis_l < min_l) {
          min_l = std::abs(sl.l()) - hysteresis_l;
          if (min_l < util::kHighwayLaneHalfWidth + 0.1) {
            lane_id = ref_line.GetInfoByS(sl.s())->lane_id;
          }
        }
      }
    }
    // 发生变道，清楚info记录
    if (lane_id != "" &&
        last_ref_line != frame->GetReferenceLineById(lane_id)) {
      obs.mutable_infos()->clear();
    }
    obs.AddInfo();
    auto& info = obs.mutable_infos()->back();
    if (lane_id != "") {
      auto& ref_line = *frame->GetReferenceLineById(lane_id);
      auto sl_dt = tutil::TransformFrenet::TransformToFrenetdt(
          ref_line, obs.xy_center(), obs.xy_velocity());
      info.set_sl_p(sl_dt.first);
      info.set_sl_v(sl_dt.second);
      info.set_lane_id(lane_id);
      info.SetSlBoundary(ref_line, obs.xy_contour());
    }
    if (obs.IsStaticObstacle()) {
      obs.set_is_static(true);
      obs.set_ignore(true);
    }
    // 行人不预测，感知改了障碍物类型
    if (static_cast<port::Obstacle::Type>(obs.type()) ==
        port::Obstacle::Type::PEDESTRIAN) {
      obs.set_ignore(true);
    }
    // 对地图外以及应急车道车辆不预测
    auto* lane = frame->GetInfoById(lane_id);
    if (lane == nullptr ||
        (lane->type == port::HighwayRegionType::EMERGENCY &&
         obs.velocity() < config_.emergency_lane_ignore_speed_threshold())) {
      obs.set_ignore(true);
    }
  }
  return tpnc::Status::OK();
}

}  // namespace task
}  // namespace prediction
}  // namespace TK
