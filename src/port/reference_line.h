// Copyright 2024, TK Inc. All rights reserved

#pragma once

#include <string>
#include <vector>

#include "lane_type.h"
#include "macro.h"

namespace TK {
namespace prediction {

namespace port {

class ReferenceLine : public tport::Path {
 public:
  struct Info {
    Info() = delete;
    Info(int bi, int ei, double s, bool it, bool id, std::string lid,
         std::string sid, HighwayRegionType t, TurnType tt, BoundaryType lt,
         BoundaryType rt, BoundaryColor lc, BoundaryColor rc, std::string ls,
         std::string rs)
        : begin_idx(bi),
          end_idx(ei),
          speed_limit(s),
          is_target(it),
          is_drivable(id),
          lane_id(lid),
          section_id(sid),
          type(t),
          turn_type(tt),
          l_boundary_type(lt),
          r_boundary_type(rt),
          l_boundary_color(lc),
          r_boundary_color(rc),
          l_lane_id(ls),
          r_lane_id(rs){};
    bool IsAuxiliaryLane() const {
      return type == port::HighwayRegionType::RAMP_TO_RAMP ||
             type == port::HighwayRegionType::RAMP_TO_TOLL ||
             type == port::HighwayRegionType::RAMP_TO_SERVICE ||
             type == port::HighwayRegionType::TOLL_TO_RAMP ||
             type == port::HighwayRegionType::SERVICE_TO_RAMP;
    }
    bool IsExport(const tport::Boundaries& boundaries) const {
      return type == port::HighwayRegionType::RAMP_TO_TOLL ||
             type == port::HighwayRegionType::RAMP_TO_SERVICE ||
             (type == port::HighwayRegionType::RAMP_TO_RAMP &&
              tutil::TwoPointsDistance(boundaries.first.front(),
                                       boundaries.second.front()) < 1.0);
      // 出口处的边界起始点总是参考线边界的起始点，因此可以直接用front
    }
    bool IsEntrance(const tport::Boundaries& boundaries) const {
      return type == port::HighwayRegionType::TOLL_TO_RAMP ||
             type == port::HighwayRegionType::SERVICE_TO_RAMP ||
             (type == port::HighwayRegionType::RAMP_TO_RAMP &&
              tutil::TwoPointsDistance(boundaries.first.front(),
                                       boundaries.second.front()) > 1.0);
    }
    bool IsProhibitedLane() const {
      return type == port::HighwayRegionType::BRANCH ||
             type == port::HighwayRegionType::EMERGENCY;
    }

    int begin_idx = -1;
    int end_idx = -1;
    double speed_limit = 0.0;
    bool is_target = false;
    bool is_drivable = true;
    std::string lane_id = "";
    std::string section_id = "";
    HighwayRegionType type = HighwayRegionType::INLANE;
    TurnType turn_type = TurnType::KEEP;
    BoundaryType l_boundary_type = BoundaryType::UNKNOWN;
    BoundaryType r_boundary_type = BoundaryType::UNKNOWN;
    BoundaryColor l_boundary_color = BoundaryColor::UNKNOWN;
    BoundaryColor r_boundary_color = BoundaryColor::UNKNOWN;
    std::string l_lane_id = "";
    std::string r_lane_id = "";
  };

  ReferenceLine() = default;

  ReferenceLine(const tport::Path& path) : tport::Path(path) {}
  bool Init(const tport::PathPoint& vehicle);
  const Info* GetInfoByS(double s) const;

  tport::PathPoint EvaluateByS(double s) const;
  void ResetLastPointer();

 private:
  using Id2Idx = std::unordered_map<std::string, int>;

  MEMBER_BASIC_TYPE(std::string, id, "");

  MEMBER_COMPLEX_TYPE(std::vector<Info>, infos);
  MEMBER_COMPLEX_TYPE(tport::Path, origin_reference_line);
  MEMBER_COMPLEX_TYPE(tport::SLPoint, self_sl);
  MEMBER_COMPLEX_TYPE(tport::Boundaries, lane_boundaries);
  MEMBER_COMPLEX_TYPE(tport::Boundaries, road_boundaries);
  MEMBER_COMPLEX_TYPE(tport::Boundaries, center_boundaries);
  MEMBER_COMPLEX_TYPE(tport::Boundaries, interact_boundaries);
  MEMBER_COMPLEX_TYPE(Id2Idx, lane_id2info_idx);

  MEMBER_PTR_TYPE(ReferenceLine*, last_reference_line, nullptr);
};

}  // namespace port
}  // namespace prediction
}  // namespace TK
