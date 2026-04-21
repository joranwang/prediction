// Copyright 2023, TK Inc. All rights reserved

#include "reference_line.h"

#include <jian/spdlog/fmt/bundled/core.h>

#include "../util/key.h"
#include "TK/common/port/base_point.h"
#include "TK/common/port/plan_point.h"

namespace TK {
namespace prediction {
namespace port {

bool ReferenceLine::Init(const tport::PathPoint& vehicle) {
  self_sl_ = tutil::TransformFrenet::TransformToFrenet(*this, vehicle);
  const int begin_idx = std::distance(
      this->begin(),
      std::lower_bound(this->begin(), this->end(),
                       -util::sys_config_.ref_line_back_length(),
                       [this](const tport::PathPoint& p, double s) {
                         return p.s() < this->self_sl_.s() + s;
                       }));
  const int end_idx = std::distance(
      this->begin(),
      std::lower_bound(this->begin(), this->end(),
                       util::sys_config_.ref_line_front_length(),
                       [this](const tport::PathPoint& p, double s) {
                         return p.s() <= this->self_sl_.s() + s;
                       }));
  auto erase = [begin_idx, end_idx](auto& vec) {
    if (end_idx < vec.size()) {
      vec.erase(vec.begin() + end_idx, vec.end());
    }
    if (begin_idx <= vec.size()) {
      vec.erase(vec.begin(), vec.begin() + begin_idx);
    }
  };
  erase(*this);
  if (this->size() < 2) {
    return false;
  }

  // tutil::TransformUtm::Utm2Vehicle(vehicle, origin_reference_line_);
  // tutil::TransformUtm::Utm2Vehicle2D(vehicle, lane_boundaries_.first);
  // tutil::TransformUtm::Utm2Vehicle2D(vehicle, lane_boundaries_.second);
  // tutil::TransformUtm::Utm2Vehicle2D(vehicle, road_boundaries_.first);
  // tutil::TransformUtm::Utm2Vehicle2D(vehicle, road_boundaries_.second);
  // tutil::TransformUtm::Utm2Vehicle2D(vehicle, center_boundaries_.first);
  // tutil::TransformUtm::Utm2Vehicle2D(vehicle, center_boundaries_.second);

  // erase(sl_lane_boundaries_.first);
  // erase(sl_lane_boundaries_.second);
  // erase(sl_road_boundaries_.first);
  // erase(sl_road_boundaries_.second);
  // erase(sl_center_boundaries_.first);
  // erase(sl_center_boundaries_.second);
  erase(lane_boundaries_.first);
  erase(lane_boundaries_.second);
  erase(road_boundaries_.first);
  erase(road_boundaries_.second);
  erase(center_boundaries_.first);
  erase(center_boundaries_.second);
  for (int i = infos_.size() - 1; i >= 0; --i) {
    if (infos_[i].begin_idx >= end_idx) {
      infos_.pop_back();
      continue;
    }
    infos_[i].end_idx = std::min(infos_[i].end_idx, end_idx);
    infos_[i].end_idx -= begin_idx;
    infos_[i].begin_idx -= begin_idx;
    infos_[i].begin_idx = std::max(0, infos_[i].begin_idx);
    if (infos_[i].end_idx < 0) {
      infos_.erase(infos_.begin(), infos_.begin() + i);
      break;
    }
  }
  if (util::last_frame_ != nullptr) {
    for (auto& info : infos_) {
      auto* last_reference_line =
          util::last_frame_->GetReferenceLineById(info.lane_id);
      if (last_reference_line) {
        last_reference_line_ = last_reference_line;
        continue;
      }
    }
  }
  for (auto& info : infos_) {
    id_ += "-" + info.lane_id + "-";
  }
  return true;
}

const ReferenceLine::Info* ReferenceLine::GetInfoByS(double s) const {
  if (infos_.empty() || infos_.front().begin_idx < 0) {
    return nullptr;
  }
  if (this->at(infos_.front().begin_idx).s() >= s) {
    return &infos_.front();
  }
  auto it = std::lower_bound(infos_.begin(), infos_.end(), s,
                             [this](const auto& info, double s) {
                               return this->at(info.begin_idx).s() < s;
                             });
  if (it == infos_.begin()) {
    return &infos_.front();
  }
  return &*(--it);
}

tport::PathPoint ReferenceLine::EvaluateByS(double s) const {
  if (this->size() == 1) {
    return this->back();
  }
  auto it = std::lower_bound(
      this->begin(), this->end(), s,
      [](const auto& tp, const auto path_s) { return tp.s() < path_s; });
  auto it_upper = it;
  auto it_lower = it;
  if (it_upper == this->end()) {
    --it_upper;
    it_lower = it_upper - 1;
  } else if (it_lower == this->begin()) {
    it_upper = it_lower + 1;
  } else {
    it_lower = it_upper - 1;
  }
  double weight = (s - it_lower->s()) / (it_upper->s() - it_lower->s());

  auto p = tutil::Lerp(*it_lower, *it_upper, weight);
  p.set_theta(tutil::NormalizeAngle(
      it_lower->theta() +
      tutil::Lerp(0.0,
                  tutil::NormalizeAngle(it_upper->theta() - it_lower->theta()),
                  weight)));
  if (it == this->end() || it == this->begin()) {
    p.set_kappa(0.0);
    p.set_dkappa(0.0);
    p.set_theta(std::atan2(it_upper->y() - it_lower->y(),
                           it_upper->x() - it_lower->x()));
  }
  return p;
}

void ReferenceLine::ResetLastPointer() { last_reference_line_ = nullptr; }

}  // namespace port
}  // namespace prediction
}  // namespace TK
