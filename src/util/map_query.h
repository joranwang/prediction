#pragma once

#include "../data/section.h"
#include "../port/frame.h"
#include <vector>
#include <cmath>
#include <limits>

namespace TK {
namespace prediction {
namespace util {

struct LaneMatchResult {
  bool valid = false;
  std::string lane_id = "";
  int section_id = -1;
  int nearest_point_idx = -1;
  double lateral_distance =
      std::numeric_limits<double>::max();
  double lane_heading = 0.0;
  double lane_curvature = 0.0;
  double speed_limit = 0.0;
  int lane_type = 0;
  int turn_type = 0;
  double proj_x = 0.0;
  double proj_y = 0.0;
  double proj_t = 0.0;
};

struct LanePointInfo {
  bool valid = false;
  double x = 0.0;
  double y = 0.0;
  double heading = 0.0;
  double curvature = 0.0;
  double s = 0.0;
  double lane_width = 0.0;
  double speed_limit = 0.0;
  int lane_type = 0;
};

class MapQuery {
 public:
  MapQuery() = default;

  void SetMapData(
      const data::Sections* sections,
      const data::Sections* complete_sections);

  bool IsMapDataValid() const;

  LaneMatchResult FindNearestLane(
      double utm_x, double utm_y,
      double max_dist = 15.0) const;

  LaneMatchResult FindNearestLaneInSections(
      const data::Sections& sections,
      double utm_x, double utm_y,
      double max_dist = 15.0) const;

  double GetLaneHeadingAtPoint(
      double utm_x, double utm_y) const;

  LanePointInfo GetNearestPointOnLane(
      const data::Lane& lane,
      double utm_x, double utm_y) const;

  LanePointInfo GetPointAlongLaneByTopology(
      const data::Lane& start_lane,
      int start_idx,
      int start_section_id,
      double distance) const;

  std::vector<double> GetLaneHeadingsAlongTrajectory(
      const std::vector<std::pair<double, double>>&
          trajectory_utm) const;

  void SampleAlongLane(
      const LaneMatchResult& start_match,
      const data::Lane& start_lane,
      double sample_dist,
      double total_dist,
      std::vector<std::pair<double, double>>& points,
      std::vector<double>& headings) const;

  double ComputeAverageCurvature(
      const data::Lane& lane,
      int idx1, int idx2) const;

  bool IsPointOnLane(
      const data::Lane& lane,
      double utm_x, double utm_y,
      double threshold = 3.0) const;

 private:
  double PointToSegmentDist(
      double px, double py,
      double ax, double ay,
      double bx, double by,
      double& out_proj_x,
      double& out_proj_y,
      double& out_t) const;

  double HeadingFromTwoPoints(
      double x1, double y1,
      double x2, double y2) const;

  double ComputeHeadingAtIndex(
      const data::Lane& lane, int idx) const;

  double ComputeCurvatureAtIndex(
      const data::Lane& lane, int idx) const;

  LanePointInfo InterpolateOnLane(
      const data::Lane& lane,
      int idx, double t) const;

  const data::Sections* sections_ = nullptr;
  const data::Sections* complete_sections_ = nullptr;
};

}  // namespace util
}  // namespace prediction
}  // namespace TK