// Copyright 2023, TK Inc. All rights reserved

#include "frame.h"

#include <unordered_map>

#include "../log.h"
#include "reference_line.h"
#include "TK/common/port/plan_point.h"
namespace TK {
namespace prediction {
namespace port {

bool Frame::Init() {
  vehicle_point_ = tport::PathPoint(
      vehicle_.head_utm_x(), vehicle_.head_utm_y(), vehicle_.head_utm_yaw());
  for (int i = reference_lines_.size() - 1; i >= 0; --i) {
    if (!reference_lines_[i].Init(vehicle_point_)) {
      reference_lines_.erase(reference_lines_.begin() + i);
    }
  }
  if (reference_lines_.size() == 0) {
    TK_LOG_ERROR << "reference_lines_.size == 0";
    return false;
  }
  // set obstacle.in_emergency_lane

  RebuildInternalLinks();

  double min_dis = std::numeric_limits<double>::max();
  for (auto& reference_line : reference_lines_) {
    if (reference_line.self_sl().s() < reference_line.front().s()) {
      continue;
    }
    if (min_dis > std::abs(reference_line.self_sl().l())) {
      current_reference_line_ = &reference_line;
      min_dis = std::abs(reference_line.self_sl().l());
    }
  }

  return true;
}

bool Frame::RebuildInternalLinks() {
  auto copy_id2range_idx = lane_id2range_idx_;
  std::unordered_set<int> range_idx_set;
  Id2Idx id2line_idx;
  lane_id2range_idx_.clear();
  for (int i = 0; i < reference_lines_.size(); ++i) {
    reference_lines_[i].mutable_lane_id2info_idx()->clear();
    for (int j = 0; j < reference_lines_[i].infos().size(); ++j) {
      auto& info = reference_lines_[i].infos()[j];
      id2line_idx[info.lane_id] = i;
      reference_lines_[i].mutable_lane_id2info_idx()->emplace(info.lane_id, j);
      lane_id2range_idx_.emplace(info.lane_id, -1);
      range_idx_set.insert(copy_id2range_idx[info.lane_id]);
    }
  }
  for (auto& reference_line : reference_lines_) {
    for (auto& info : *reference_line.mutable_infos()) {
      if (!id2line_idx.count(info.r_lane_id)) {
        info.r_lane_id = "";
      }
      if (!id2line_idx.count(info.l_lane_id)) {
        info.l_lane_id = "";
      }
    }
  }
  for (int i = ranges_.size() - 1; i >= 0; --i) {
    if (!range_idx_set.count(i)) {
      ranges_.erase(ranges_.begin() + i);
    }
  }
  for (int i = ranges_.size() - 1; i >= 0; --i) {
    auto copy_id2line_idx = ranges_[i].lane_id2line_idx();
    ranges_[i].mutable_lane_id2line_idx()->clear();
    for (auto& ii : copy_id2line_idx) {
      auto it = lane_id2range_idx_.find(ii.first);
      if (it != lane_id2range_idx_.end()) {
        lane_id2range_idx_[ii.first] = i;
        ranges_[i].mutable_lane_id2line_idx()->emplace(ii.first,
                                                       id2line_idx[ii.first]);
      }
    }
  }

  return true;
}

Frame::Range* Frame::GetRangeById(const std::string& id) {
  auto it = lane_id2range_idx().find(id);
  if (lane_id2range_idx().end() == it) {
    return nullptr;
  }
  return &ranges_[it->second];
}
ReferenceLine* Frame::GetReferenceLineById(const std::string& id) {
  auto range = GetRangeById(id);
  if (range == nullptr) {
    return nullptr;
  }
  auto it = range->lane_id2line_idx().find(id);
  if (it == range->lane_id2line_idx().end()) {
    return nullptr;
  }
  return &reference_lines_[it->second];
}
ReferenceLine::Info* Frame::GetInfoById(const std::string& id) {
  auto reference_line = GetReferenceLineById(id);
  if (reference_line == nullptr) {
    return nullptr;
  }
  auto it = reference_line->lane_id2info_idx().find(id);
  if (it == reference_line->lane_id2info_idx().end()) {
    return nullptr;
  }
  return &reference_line->mutable_infos()->at(it->second);
}

void Frame::ResetLastPointer() {
  for (auto& reference_line : reference_lines_) {
    reference_line.ResetLastPointer();
  }
}
void Frame::AddRunTime(double t) {
  run_time_list_.push_back(t);
  run_time_ += t;
}

port::Obstacle::Intent Frame::CheckIntentVaild(const std::string& lane_id,
                                               port::Obstacle::Intent intent) {
  auto info = this->GetInfoById(lane_id);
  if (info == nullptr) {
    return port::Obstacle::Intent::STRAIGHT;
  }
  if (intent == port::Obstacle::Intent::LEFT) {
    auto l_info = GetInfoById(info->l_lane_id);
    if (l_info == nullptr || l_info->IsProhibitedLane()) {
      return port::Obstacle::Intent::STRAIGHT;
    }
    // else if (info->IsAuxiliaryLane() &&
    //            frame->GetInfoById(info->l_lane_id)->type ==
    //                port::HighwayRegionType::INLANE) {
    // cur_info.set_intent(port::ObstacleInfo::Intent::MERGE);
    // }
  } else if (intent == port::Obstacle::Intent::RIGHT) {
    auto r_info = GetInfoById(info->r_lane_id);
    if (r_info == nullptr || r_info->IsProhibitedLane()) {
      return port::Obstacle::Intent::STRAIGHT;
    }
    // else if (cur_lane.type == port::HighwayRegionType::INLANE &&
    //            frame->GetInfoById(cur_lane.r_lane_id)->IsAuxiliaryLane()) {
    // cur_info.set_intent(port::ObstacleInfo::Intent::TO_AUX);
    // }
  }
  return intent;
}

}  // namespace port
}  // namespace prediction
}  // namespace TK
