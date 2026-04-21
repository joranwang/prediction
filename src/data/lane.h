// Copyright 2021, TK Inc. All rights reserved

#ifndef TK_PREDICTION_DATA_LANE_H_
#define TK_PREDICTION_DATA_LANE_H_

#include "../log.h"
#include <TK/common/common.h>

namespace TK {
namespace prediction {
namespace data {

using Path = tport::Path;

using BoundaryPoint = tport::BoundaryPoint;
using Boundary = tport::Boundary;

// first: left boundary, second: right boundary
using Boundaries = tport::Boundaries;

class Lane : public Path {
 public:
  enum class HighwayRegionType {
    UNKNOWN = 0,
    INLANE = 1,
    EMERGENCY = 2,
    RAMP_TO_TOLL = 3,
    TOLL_TO_RAMP = 4,
    RAMP_TO_SERVICE = 5,
    SERVICE_TO_RAMP = 6,
    RAMP_TO_RAMP = 7,
    SERVICE = 8,
    BRANCH = 9,
    TOLL = 11,
    TUNNEL = 12,
    UNDER_BRIDGE = 13,
    INVALID = 15,
    JUNCTION = 16
  };
  enum class PortRegionType {
    DRIVING = 0,
    SEASIDE = 1,  //岸桥
    YARD = 2,
    CROSS = 3,
    CONNECTION = 4,
    CONNECTION_STRAIGHT = 41,
    CONNECTION_DETOUR_U = 42,
    CONNECTION_DETOUR_Z = 43,
    LOCKZONE = 5,
    HATCHCOVER = 6,
    LATITUDE = 7,   //和岸桥平行为纬度
    LONGITUDE = 8,  //和引桥平行为经度
    EMERGENCY = 10,
    SEASIDE_BARRIER = 12,
    YARD_CHANGE = 21,
    YARD_WORK = 22,
    LOCKZONE_CONNECTION = 51,
    CHARGE = 9,
    X_RAY = 13,
    PB_ZONE = 14,
    PARKING = 15,
    BRIDGE = 16,
    YARD_CROSS = 31
  };
  // Getter for id component
  const std::string& id() const { return id_; }

  // Setter for id component
  void set_id(const std::string& id) { id_ = id; }

  // Getter for idx component
  int idx() const { return idx_; }

  // Setter for idx component
  void set_idx(const int idx) { idx_ = idx; }

  // Getter for type
  int type() const { return type_; }

  // Setter for type
  void set_type(const int type) { type_ = type; }

  // Getter for turn_type
  int turn_type() const { return turn_type_; }

  // Setter for turn_type
  void set_turn_type(const int turn_type) { turn_type_ = turn_type; }

  // Getter for l_boundary component
  const Boundary& l_boundary() const { return l_boundary_; }

  // Setter for l_boundary component
  void set_l_boundary(const Boundary& l_boundary) { l_boundary_ = l_boundary; }

  // Getter for r_boundary component
  const Boundary& r_boundary() const { return r_boundary_; }

  // Setter for r_boundary component
  void set_r_boundary(const Boundary& r_boundary) { r_boundary_ = r_boundary; }

  Boundary* mutable_l_boundary() { return &l_boundary_; }

  Boundary* mutable_r_boundary() { return &r_boundary_; }

  bool IsInLane();

  bool IsInLane(const tport::Point2D& pt);

 private:
  // lane id
  std::string id_ = "-1";
  // lane idx
  int idx_ = -1;
  // lane type
  int type_ = -1;
  // lane turn type
  int turn_type_ = -1;
  // left boundary
  Boundary l_boundary_;
  // right boundary
  Boundary r_boundary_;
};

}  // namespace data
}  // namespace prediction
}  // namespace TK

#endif  // TK_PREDICTION_DATA_LANE_H_
