// Copyright 2021, TK Inc. All rights reserved

#ifndef TK_PREDICTION_UTIL_COORDINATE_H_
#define TK_PREDICTION_UTIL_COORDINATE_H_

#include <cmath>

namespace TK {
namespace prediction {
namespace util {

class Coordinate {
 public:
  Coordinate() = delete;

  template <typename T>
  static void TransformVelocityUtmToVehicleCoord2D(const double theta, T& pt) {
    double x_offset = pt.x() * std::cos(theta) + pt.y() * std::sin(theta);
    double y_offset = pt.y() * std::cos(theta) - pt.x() * std::sin(theta);
    pt.set_x(x_offset);
    pt.set_y(y_offset);
  }

  template <typename T>
  static void TransformVelocityVehicleToUtmCoord2D(const double theta, T& pt) {
    double x_offset = pt.x() * std::cos(theta) - pt.y() * std::sin(theta);
    double y_offset = pt.y() * std::cos(theta) + pt.x() * std::sin(theta);
    pt.set_x(x_offset);
    pt.set_y(y_offset);
  }
};

}  // namespace util
}  // namespace prediction
}  // namespace TK

#endif  // TK_PREDICTION_UTIL_COORDINATE_H_
