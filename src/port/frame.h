// Copyright 2023, TK Inc. All rights reserved

#pragma once

#include "macro.h"
#include "obstacle.h"
#include "reference_line.h"
#include "TK/common/port/plan_point.h"

namespace TK {
namespace prediction {
namespace port {

class Frame {
 public:
  using Id2Idx = std::unordered_map<std::string, int>;
  class Range : public std::vector<tport::Point2D> {  // lateral info
   public:
    using Id2Idx = std::unordered_map<std::string, int>;
    Range() = default;
    Range(const std::vector<tport::Point2D>& r)
        : std::vector<tport::Point2D>(r) {}
    MEMBER_BASIC_TYPE(std::string, section_id, "");
    MEMBER_BASIC_TYPE(std::string, target_lane_id, "");
    MEMBER_COMPLEX_TYPE(Id2Idx, lane_id2line_idx);
    void Init(const tport::VehiclePose vehicle) {
      tutil::TransformUtm::Utm2Vehicle2D(vehicle, *this);
    }
    bool InRange(const tutil::Point& point) const {  // Author: yushuangjiang
      // 环绕数法
      int wn = 0;
      // 当前边的起点在点的下方且终点在点的上方并且如果点在边的左侧，环绕数加1。
      // 当前边的起点在点的上方且终点在点的下方并且如果点在边的右侧，环绕数减1。
      for (int i = 0; i < this->size(); ++i) {
        auto next = (i + 1) % this->size();
        if (this->at(i).x() <= point.x()) {
          if (this->at(next).x() > point.x() &&
              !tutil::PointRightofLine(this->at(i), this->at(next), point)) {
            ++wn;
          }
        } else {
          if (this->at(next).x() <= point.x() &&
              tutil::PointRightofLine(this->at(i), this->at(next), point)) {
            --wn;
          }
        }
      }
      return wn != 0;
    }
  };
  Frame() = default;

  bool Init();
  Range* GetRangeById(const std::string& id);
  ReferenceLine* GetReferenceLineById(const std::string& id);
  ReferenceLine::Info* GetInfoById(const std::string& id);

  void ResetLastPointer();
  void AddRunTime(double t);
  port::Obstacle::Intent CheckIntentVaild(const std::string& lane_id,
                                          port::Obstacle::Intent intent);

 public:
  MEMBER_BASIC_TYPE(uint64_t, fusion_objects_stamp, 0);

 private:
  bool RebuildInternalLinks();

 private:
  // the reference line info that the vehicle finally choose to drive on
  MEMBER_BASIC_TYPE(double, run_time, 0.0);
  MEMBER_COMPLEX_TYPE(std::vector<double>, run_time_list);
  MEMBER_COMPLEX_TYPE(std::vector<ReferenceLine>, reference_lines);
  MEMBER_COMPLEX_TYPE(tport::VehicleStatus, vehicle);
  MEMBER_COMPLEX_TYPE(tport::PathPoint, vehicle_point);
  MEMBER_COMPLEX_TYPE(Id2Obstacle, obstacles);
  MEMBER_COMPLEX_TYPE(std::vector<Range>, ranges);
  MEMBER_COMPLEX_TYPE(Id2Idx, lane_id2range_idx);
  MEMBER_COMPLEX_TYPE(port::ObstaclesInfos, predicted_obstacles);
  MEMBER_COMPLEX_TYPE(port::ObstaclesInfos, utm_predicted_obstacles);

  MEMBER_PTR_TYPE(ReferenceLine*, current_reference_line, nullptr);
};

}  // namespace port
}  // namespace prediction
}  // namespace TK
