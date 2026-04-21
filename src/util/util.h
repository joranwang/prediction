// Copyright 2021, TK Inc. All rights reserved

#ifndef TK_PREDICTION_UTIL_UTIL_H_
#define TK_PREDICTION_UTIL_UTIL_H_

#include <TK/common/common.h>
#include "../config.h"
#include "../data/section.h"

namespace TK {
namespace prediction {
namespace util {

std::pair<double, double> LineFit(const std::vector<double>& values);

bool IsLaneTypeJunction(int lane_type);

bool IsLaneTypeJunctionWithYard(int lane_type);

// void FindAllJunctionSuccessorsBySection(const data::Sections&
// complete_sections,
//                                        const std::vector<int>& successor_ids,
//                                        data::Sections& successors);

// void FindAllJunctionPredecessorsBySection(
//    const data::Sections& complete_sections,
//    const std::vector<int>& successor_ids, data::Sections& predecessors);

bool CheckIntersectLanes(const data::Lane& lane1, const data::Lane& lane2);

// template <class T>
void Normalization(std::vector<double>& vec);

template <typename T>
void AntiTransformOnBasePoint(const double tf_x, const double tf_y,
                              const double theta, T& pt) {
  double x_offset = pt.x() * std::cos(theta) - pt.y() * std::sin(theta);
  double y_offset = pt.y() * std::cos(theta) + pt.x() * std::sin(theta);
  pt.set_x(tf_x + x_offset);
  pt.set_y(tf_y + y_offset);
  pt.set_theta(tutil::NormalizeAngle(pt.theta() + theta));
}

template <typename T>
void TransformOnBasePoint(const double tf_x, const double tf_y,
                          const double theta, T& pt) {
  double x_offset = pt.x() - tf_x, y_offset = pt.y() - tf_y;
  pt.set_x(x_offset * std::cos(theta) + y_offset * std::sin(theta));
  pt.set_y(y_offset * std::cos(theta) - x_offset * std::sin(theta));
  pt.set_theta(tutil::NormalizeAngle(pt.theta() - theta));
}

template <typename T>
void AntiTransformOnBasePoint2D(const double tf_x, const double tf_y,
                                const double theta, T& pt) {
  double x_offset = pt.x() * std::cos(theta) - pt.y() * std::sin(theta);
  double y_offset = pt.y() * std::cos(theta) + pt.x() * std::sin(theta);
  pt.set_x(tf_x + x_offset);
  pt.set_y(tf_y + y_offset);
}

template <typename T>
void TransformOnBasePoint2D(const double tf_x, const double tf_y,
                            const double theta, T& pt) {
  double x_offset = pt.x() - tf_x, y_offset = pt.y() - tf_y;
  pt.set_x(x_offset * std::cos(theta) + y_offset * std::sin(theta));
  pt.set_y(y_offset * std::cos(theta) - x_offset * std::sin(theta));
}

template <class T>
tutil::Point GetFarthestPointInDirection(const std::vector<T>& polygon,
                                         const tutil::Direction& direction) {
  int index = std::numeric_limits<int>::max();
  double max = std::numeric_limits<double>::lowest();
  for (int i = 0; i < polygon.size(); ++i) {
    // double project = polygon.at(i).Dot(direction);
    double project =
        polygon.at(i).x() * direction.x() + polygon.at(i).y() * direction.y();
    if (project > max) {
      max = project;
      index = i;
    }
  }
  return tutil::Point(polygon.at(index).x(), polygon.at(index).y());
}
template <class T1, class T2>
tutil::Point Support(const std::vector<T1>& polygon1,
                     const std::vector<T2>& polygon2,
                     const tutil::Direction& direction) {
  tutil::Point pt1 = GetFarthestPointInDirection<T1>(polygon1, direction);
  tutil::Point pt2 =
      GetFarthestPointInDirection<T2>(polygon2, direction.Negate());
  return {pt1.x() - pt2.x(), pt1.y() - pt2.y()};
}
inline tutil::Direction CrossProduct(const tutil::Direction& dir1,
                                     const tutil::Direction& dir2,
                                     const tutil::Direction& dir3) {
  double dir3ProjTodir1 = dir3.InnerProd(dir1);
  double dir3ProjTodir2 = dir3.InnerProd(dir2);
  return {dir3ProjTodir1 * dir2.x() - dir3ProjTodir2 * dir1.x(),
          dir3ProjTodir1 * dir2.y() - dir3ProjTodir2 * dir1.y()};
}
inline bool ContainOrign(tutil::Simplex& simplex, tutil::Direction& direction) {
  if (simplex.empty()) {
    return false;
  }
  // get the last point addad to the simple
  tutil::Point a = simplex.GetLastPoint();
  // compute AO (same thing as -A)
  tutil::Edge ao = a.Negate();
  if (simplex.size() == 3) {
    // triangle case
    tutil::Point b = simplex.at(1);
    tutil::Point c = simplex.at(0);
    // compute the edges
    tutil::Edge ab = b - a;
    tutil::Edge ac = c - a;
    // compute the normal vector/direction
    tutil::Direction abPrep = CrossProduct(ac, ab, ab);
    tutil::Direction acPrep = CrossProduct(ab, ac, ac);
    if (abPrep.InnerProd(ao) > 0.0) {
      simplex.RemovePoint(0);
      direction = abPrep;
      return false;
    } else {
      if (acPrep.InnerProd(ao) > 0.0) {
        simplex.RemovePoint(1);
        direction = acPrep;
        return false;
      } else {
        return true;
      }
    }
  } else {
    // line segment case
    tutil::Point b = simplex.front();
    // compute AB
    tutil::Edge ab = b - a;
    // get the perp to AB in the direction of the origin
    tutil::Direction abPrep = CrossProduct(ab, ao, ab);
    direction = (abPrep);
    return false;
  }
}
template <class T1, class T2>
bool GjkCheck(const std::vector<T1>& polygon1,
              const std::vector<T2>& polygon2) {
  assert(!polygon1.empty());
  assert(!polygon2.empty());
  tutil::Simplex simplex;
  tutil::Point center1(0.0, 0.0), center2(0.0, 0.0);
  for (int i = 0; i < polygon1.size(); ++i) {
    center1 += polygon1.at(i);
  }
  center1 *= (1.0 / polygon1.size());

  for (int i = 0; i < polygon2.size(); ++i) {
    center2 += polygon2.at(i);
  }
  center2 *= (1.0 / polygon2.size());

  // 选取初始方向
  tutil::Direction direction = {center1.x() - center2.x(),
                                center1.y() - center2.y()};
  // 得到第一个support点
  simplex.Add(Support(polygon1, polygon2, direction));
  // 如果该点在这个方向上, 无法跨越原点, 则无碰撞发生
  if (simplex.GetLastPoint().InnerProd(direction) < 0.0) {
    return false;
  }
  // 初始方向取反
  direction = direction.Negate();
  while (true) {
    // 找到后续support点
    simplex.Add(Support(polygon1, polygon2, direction));
    if (simplex.GetLastPoint().InnerProd(direction) < 0.0) {
      return false;
    } else {
      if (ContainOrign(simplex, direction)) {
        return true;
      }
    }
  }
}

template <typename T>
double TwoPointDis(const T& a, const T& b) {
  return std::sqrt((a.x() - b.x()) * (a.x() - b.x()) +
                   (a.y() - b.y()) * (a.y() - b.y()));
};

inline double StraightLineByTwoPoint(const double x1, const double y1,
                                     const double x2, const double y2,
                                     const double x) {
  return (y2 - y1) / (x2 - x1) * (x - x1) + y1;
}

}  // namespace util
}  // namespace prediction
}  // namespace TK

#endif  // TK_PREDICTION_UTIL_UTIL_H_
