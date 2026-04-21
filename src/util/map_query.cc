#include "map_query.h"
#include <cmath>
#include <limits>
#include <algorithm>

namespace TK {
namespace prediction {
namespace util {

// ==================== 基础工具函数 ====================

static double NormalizeAngle(double angle) {
  while (angle > M_PI) angle -= 2.0 * M_PI;
  while (angle < -M_PI) angle += 2.0 * M_PI;
  return angle;
}

void MapQuery::SetMapData(
    const data::Sections* sections,
    const data::Sections* complete_sections) {
  sections_ = sections;
  complete_sections_ = complete_sections;
}

bool MapQuery::IsMapDataValid() const {
  return sections_ != nullptr &&
         complete_sections_ != nullptr;
}

double MapQuery::PointToSegmentDist(
    double px, double py,
    double ax, double ay,
    double bx, double by,
    double& out_proj_x,
    double& out_proj_y,
    double& out_t) const {

  double abx = bx - ax, aby = by - ay;
  double apx = px - ax, apy = py - ay;
  double ab_sq = abx * abx + aby * aby;

  if (ab_sq < 1e-12) {
    out_t = 0.0;
    out_proj_x = ax;
    out_proj_y = ay;
    return std::sqrt(apx * apx + apy * apy);
  }

  out_t = (apx * abx + apy * aby) / ab_sq;
  out_t = std::max(0.0, std::min(1.0, out_t));

  out_proj_x = ax + out_t * abx;
  out_proj_y = ay + out_t * aby;

  double dx = px - out_proj_x;
  double dy = py - out_proj_y;
  return std::sqrt(dx * dx + dy * dy);
}

double MapQuery::HeadingFromTwoPoints(
    double x1, double y1,
    double x2, double y2) const {
  return std::atan2(y2 - y1, x2 - x1);
}

double MapQuery::ComputeHeadingAtIndex(
    const data::Lane& lane, int idx) const {

  if (lane.size() < 2) return 0.0;

  if (idx >= 0 &&
      idx < static_cast<int>(lane.size()) &&
      std::abs(lane[idx].theta()) > 1e-6) {
    return lane[idx].theta();
  }

  int i0 = idx;
  int i1 = idx + 1;
  if (i1 >= static_cast<int>(lane.size())) {
    i0 = static_cast<int>(lane.size()) - 2;
    i1 = static_cast<int>(lane.size()) - 1;
  }
  if (i0 < 0) i0 = 0;

  return HeadingFromTwoPoints(
      lane[i0].x(), lane[i0].y(),
      lane[i1].x(), lane[i1].y());
}

double MapQuery::ComputeCurvatureAtIndex(
    const data::Lane& lane, int idx) const {

  if (lane.size() < 3) return 0.0;

  int i0 = std::max(0, idx - 1);
  int i2 = std::min(
      static_cast<int>(lane.size()) - 1, idx + 1);

  if (i0 == idx || idx == i2) return 0.0;

  double x0 = lane[i0].x(), y0 = lane[i0].y();
  double x1 = lane[idx].x(), y1 = lane[idx].y();
  double x2 = lane[i2].x(), y2 = lane[i2].y();

  double dx1 = x1 - x0, dy1 = y1 - y0;
  double dx2 = x2 - x1, dy2 = y2 - y1;

  double cross = dx1 * dy2 - dy1 * dx2;
  double d1 = std::sqrt(dx1 * dx1 + dy1 * dy1);
  double d2 = std::sqrt(dx2 * dx2 + dy2 * dy2);
  double d3 = std::sqrt(
      (x2 - x0) * (x2 - x0) +
      (y2 - y0) * (y2 - y0));

  if (d1 < 0.01 || d2 < 0.01 || d3 < 0.01)
    return 0.0;

  return 2.0 * cross / (d1 * d2 * d3);
}

LanePointInfo MapQuery::InterpolateOnLane(
    const data::Lane& lane, int idx,
    double t) const {

  LanePointInfo info;
  if (idx < 0 ||
      idx >= static_cast<int>(lane.size()) - 1) {
    return info;
  }

  const auto& p0 = lane[idx];
  const auto& p1 = lane[idx + 1];

  info.x = p0.x() * (1.0 - t) + p1.x() * t;
  info.y = p0.y() * (1.0 - t) + p1.y() * t;

  double h0 = ComputeHeadingAtIndex(lane, idx);
  double h1 = ComputeHeadingAtIndex(lane, idx + 1);
  info.heading = NormalizeAngle(
      h0 + t * NormalizeAngle(h1 - h0));

  info.curvature = ComputeCurvatureAtIndex(lane, idx);
  info.speed_limit = lane.speed_limit();
  info.lane_type = lane.type();
  info.valid = true;

  return info;
}

// ==================== 主要接口 ====================

LaneMatchResult MapQuery::FindNearestLane(
    double utm_x, double utm_y,
    double max_dist) const {

  if (!IsMapDataValid()) return LaneMatchResult{};
  return FindNearestLaneInSections(
      *sections_, utm_x, utm_y, max_dist);
}

LaneMatchResult MapQuery::FindNearestLaneInSections(
    const data::Sections& sections,
    double utm_x, double utm_y,
    double max_dist) const {

  LaneMatchResult best;
  best.lateral_distance = max_dist;

  for (const auto& section : sections) {
    for (const auto& lane : section.lanes()) {
      if (lane.size() < 2) continue;

      for (int i = 0;
           i < static_cast<int>(lane.size()) - 1;
           ++i) {
        double px, py, t;
        double dist = PointToSegmentDist(
            utm_x, utm_y,
            lane[i].x(), lane[i].y(),
            lane[i + 1].x(), lane[i + 1].y(),
            px, py, t);

        if (dist < best.lateral_distance) {
          best.lateral_distance = dist;
          best.lane_id = lane.id();
          best.section_id = section.id();
          best.nearest_point_idx = i;
          best.proj_x = px;
          best.proj_y = py;
          best.proj_t = t;
          best.speed_limit = lane.speed_limit();
          best.lane_type = lane.type();
          best.turn_type = lane.turn_type();
          best.valid = true;

          double h0 =
              ComputeHeadingAtIndex(lane, i);
          double h1 =
              ComputeHeadingAtIndex(lane, i + 1);
          best.lane_heading = NormalizeAngle(
              h0 + t * NormalizeAngle(h1 - h0));

          best.lane_curvature =
              ComputeCurvatureAtIndex(lane, i);
        }
      }
    }
  }

  return best;
}

double MapQuery::GetLaneHeadingAtPoint(
    double utm_x, double utm_y) const {

  LaneMatchResult match =
      FindNearestLane(utm_x, utm_y);
  return match.valid ? match.lane_heading : 0.0;
}

LanePointInfo MapQuery::GetNearestPointOnLane(
    const data::Lane& lane,
    double utm_x, double utm_y) const {

  LanePointInfo info;
  if (lane.size() < 2) return info;

  double min_dist =
      std::numeric_limits<double>::max();
  int best_idx = 0;
  double best_t = 0.0;

  for (int i = 0;
       i < static_cast<int>(lane.size()) - 1;
       ++i) {
    double px, py, t;
    double dist = PointToSegmentDist(
        utm_x, utm_y,
        lane[i].x(), lane[i].y(),
        lane[i + 1].x(), lane[i + 1].y(),
        px, py, t);

    if (dist < min_dist) {
      min_dist = dist;
      best_idx = i;
      best_t = t;
    }
  }

  return InterpolateOnLane(lane, best_idx, best_t);
}

std::vector<double>
MapQuery::GetLaneHeadingsAlongTrajectory(
    const std::vector<std::pair<double, double>>&
        trajectory_utm) const {

  std::vector<double> headings;
  headings.reserve(trajectory_utm.size());

  for (const auto& pt : trajectory_utm) {
    double h = GetLaneHeadingAtPoint(
        pt.first, pt.second);
    headings.push_back(h);
  }

  return headings;
}

LanePointInfo MapQuery::GetPointAlongLaneByTopology(
    const data::Lane& start_lane,
    int start_idx,
    int start_section_id,
    double distance) const {

  LanePointInfo result;

  if (!IsMapDataValid()) return result;
  if (start_lane.size() < 2 || start_idx < 0)
    return result;

  double accumulated = 0.0;
  data::Lane cur_lane = start_lane;
  int cur_idx = start_idx;
  int cur_sec_id = start_section_id;

  while (accumulated < distance) {
    while (cur_idx <
           static_cast<int>(cur_lane.size()) - 1) {

      double dx = cur_lane[cur_idx + 1].x() -
                  cur_lane[cur_idx].x();
      double dy = cur_lane[cur_idx + 1].y() -
                  cur_lane[cur_idx].y();
      double seg = std::sqrt(dx * dx + dy * dy);

      if (accumulated + seg >= distance) {
        double remain = distance - accumulated;
        double t =
            (seg > 1e-6) ? remain / seg : 0.0;
        result =
            InterpolateOnLane(cur_lane, cur_idx, t);
        return result;
      }

      accumulated += seg;
      cur_idx++;
    }

    // 找后继车道
    bool found = false;

    // lane级别successor
    for (const auto& suc_id :
         cur_lane.successors()) {
      for (const auto& sec :
           *complete_sections_) {
        for (const auto& lane : sec.lanes()) {
          if (lane.id() ==
              std::to_string(suc_id)) {
            cur_lane = lane;
            cur_idx = 0;
            cur_sec_id = sec.id();
            found = true;
            break;
          }
        }
        if (found) break;
      }
      if (found) break;
    }

    // section级别successor
    if (!found) {
      for (const auto& sec :
           *complete_sections_) {
        if (sec.id() != cur_sec_id) continue;

        for (int suc_id : sec.successors()) {
          for (const auto& next_sec :
               *complete_sections_) {
            if (next_sec.id() != suc_id) continue;

            for (const auto& lane :
                 next_sec.lanes()) {
              if (lane.empty() ||
                  cur_lane.empty())
                continue;

              double d = std::sqrt(
                  std::pow(lane.front().x() -
                               cur_lane.back().x(),
                           2) +
                  std::pow(lane.front().y() -
                               cur_lane.back().y(),
                           2));

              if (d < 2.0) {
                cur_lane = lane;
                cur_idx = 0;
                cur_sec_id = suc_id;
                found = true;
                break;
              }
            }
            if (found) break;
          }
          if (found) break;
        }
        break;
      }
    }

    if (!found) break;
  }

  return result;
}

void MapQuery::SampleAlongLane(
    const LaneMatchResult& start_match,
    const data::Lane& start_lane,
    double sample_dist,
    double total_dist,
    std::vector<std::pair<double, double>>& points,
    std::vector<double>& headings) const {

  points.clear();
  headings.clear();

  if (!start_match.valid) return;
  if (sample_dist <= 0.0) return;

  double d = 0.0;
  while (d <= total_dist) {
    LanePointInfo info = GetPointAlongLaneByTopology(
        start_lane,
        start_match.nearest_point_idx,
        start_match.section_id,
        d);

    if (!info.valid) break;

    points.emplace_back(info.x, info.y);
    headings.push_back(info.heading);
    d += sample_dist;
  }
}

double MapQuery::ComputeAverageCurvature(
    const data::Lane& lane,
    int idx1, int idx2) const {

  if (lane.size() < 3 || idx1 >= idx2) return 0.0;

  idx1 = std::max(1, idx1);
  idx2 = std::min(
      static_cast<int>(lane.size()) - 2, idx2);

  if (idx1 >= idx2) return 0.0;

  double sum = 0.0;
  int count = 0;

  for (int i = idx1; i <= idx2; ++i) {
    double c = ComputeCurvatureAtIndex(lane, i);
    if (std::abs(c) < 10.0) {
      sum += c;
      count++;
    }
  }

  return count > 0 ? sum / count : 0.0;
}

bool MapQuery::IsPointOnLane(
    const data::Lane& lane,
    double utm_x, double utm_y,
    double threshold) const {

  if (lane.size() < 2) return false;

  for (int i = 0;
       i < static_cast<int>(lane.size()) - 1;
       ++i) {
    double px, py, t;
    double dist = PointToSegmentDist(
        utm_x, utm_y,
        lane[i].x(), lane[i].y(),
        lane[i + 1].x(), lane[i + 1].y(),
        px, py, t);

    if (dist <= threshold) return true;
  }

  return false;
}

}  // namespace util
}  // namespace prediction
}  // namespace TK