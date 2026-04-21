// Copyright 2023, TK Inc. All rights reserved

#pragma once

#include <TK/common/common.h>
#include <list>
#include <unordered_set>

namespace TK {
namespace prediction {
namespace port {

class Obstacle : public tport::PredictionObstacle {
 public:
  Obstacle() = default;

  // https://TK.feishu.cn/wiki/wikcnY0QsMEsJdQdYVmy2lnHQIO?from=from_copylink
  enum class Type : std::uint8_t {
    UNKNOWN = 0,  ///< 未知; rule-based 方法结果​
    /********************************************************/
    VEHICLE = 1,     ///< 车​
    BICYCLE = 2,     ///< 自行车、摩托车​
    PEDESTRIAN = 3,  ///< 行人​
    BUS = 4,         ///< 大巴车​
    TRICYCLE = 5,    ///< 三轮车​
    CONE = 6,        ///< 锥桶​
    BARREL = 7,      ///< 桶​
    /********************************************************/
    ART = 10,               ///< ART (通用类型)​
    ART_NO_TRAILER = 11,    ///< 不带箱ART​
    ART_SEMI_TRAILER = 12,  ///< 带20吋箱ART​
    ART_FULL_TRAILER = 13,  ///< 带40吋箱ART​
    /********************************************************/
    TRUCK = 20,               ///< 卡车 (通用类型)​
    TRUCK_HEAD = 21,          ///< 卡车头​
    TRAILER = 22,             ///< 挂车​
    TRUCK_NO_TRAILER = 23,    ///< 不带箱挂车​
    TRUCK_SEMI_TRAILER = 24,  ///< 带20吋箱挂车​
    TRUCK_FULL_TRAILER = 25,  ///< 带40吋箱挂车​
    /********************************************************/
    ALIEN_VEHICLE = 30,         ///< 异形车 (通用类型)​
    FORKLIFT = 31,              ///< 叉车​
    ECCENTRIC_TK_HEAD = 32,  ///< 偏头车​
    MOBILE_CRANE = 33,          ///< 流机​
    CRANE_LEG = 34,             ///< 桥腿​
    /********************************************************/
    OTHERS = 40,  ///< 其他​
    /********************************************************/
    SIZE = 24,  ///< ObjectType 枚举类成员数量(不包含SIZE类型本身)
  };
  enum class Location {
    OUT_OF_MAP = 0,
    LANE = 1,
    EMERGENCY = 2,
    AUX_LANE = 3,
  };
  enum class Intent {
    STRAIGHT = 0,
    LEFT = 1,
    RIGHT = 2,
    MERGE = 3,
    TO_AUX = 4,
  };
  void Reset(tport::Point2D&& p, tport::Point2D&& v, tport::Point2D&& a);
  bool IsStaticObstacle();
  static void SetStaticVelocityThreshold(const double v);

 private:
  MEMBER_BASIC_TYPE(Intent, intent, Intent::STRAIGHT);
  MEMBER_BASIC_TYPE(bool, ignore, false);
  MEMBER_BASIC_TYPE(Location, location, Location::OUT_OF_MAP);
  MEMBER_BASIC_TYPE(double, acceleration, 0.0);
  MEMBER_COMPLEX_TYPE(tport::Point2D, xy_acceleration);
  static double static_velocity_threshold_;
};

using Id2Obstacle = std::unordered_map<int, Obstacle>;

class ObstacleInfo {
 public:
  ObstacleInfo() = default;
  ObstacleInfo(const Obstacle& obs);
  void SetSlBoundary(const tport::Path& path, const tport::Contour2D& contour);

 private:
  MEMBER_BASIC_TYPE(double, max_s, 0.0);
  MEMBER_BASIC_TYPE(double, min_s, 0.0);
  MEMBER_BASIC_TYPE(double, max_l, 0.0);
  MEMBER_BASIC_TYPE(double, min_l, 0.0);
  MEMBER_COMPLEX_TYPE(tport::SLPoint, sl_p);
  MEMBER_COMPLEX_TYPE(tport::SLPoint, sl_v);
  MEMBER_COMPLEX_TYPE(tport::Point2D, xy_velocity);
  MEMBER_COMPLEX_TYPE(tport::Point2D, xy_center);
  MEMBER_COMPLEX_TYPE(tport::Point2D, xy_acceleration);
  MEMBER_BASIC_TYPE(std::string, lane_id, "");
  MEMBER_BASIC_TYPE(std::string, tar_lane_id, "");
  MEMBER_BASIC_TYPE(Obstacle::Intent, intent, Obstacle::Intent::STRAIGHT);
  MEMBER_BASIC_TYPE(double, heading, 0.0);
  MEMBER_BASIC_TYPE(double, velocity, 0.0);
  MEMBER_BASIC_TYPE(double, acceleration, 0.0);
};

class ObstacleInfos : public Obstacle {
 public:
  ObstacleInfos() = delete;
  ObstacleInfos(const Obstacle& obs);
  void AddInfo();
  bool Update(const Obstacle* obs, const tport::VehiclePose& vehicle);
  void TransformToVehicleCoordinate(const tport::VehiclePose& vehicle);
  static void SetMaxLiveness(int ml);
  static void SetMaxRetainNum(int mrn);
  static void SetObstacleParam(int ml, int mrn);

 private:
  MEMBER_BASIC_TYPE(bool, disappeared, false);
  MEMBER_BASIC_TYPE(int, liveness, 0);
  MEMBER_COMPLEX_TYPE(std::list<ObstacleInfo>, infos);
  static int max_liveness_;
  static int max_retained_num_;
};

class ObstaclesInfos : public std::list<ObstacleInfos> {
 public:
  ObstaclesInfos() = default;
  void TransformToVehicleCoordinate(const tport::VehiclePose& vehicle);
  void Update(const Id2Obstacle& obstacles, const tport::VehiclePose& vehicle);
  std::unordered_set<int> id_set_{};
};

}  // namespace port
}  // namespace prediction
}  // namespace TK
