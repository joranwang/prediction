// Copyright 2021, TK Inc. All rights reserved

#ifndef TK_PREDICTION_DATA_PREDICTION_OBSTACLE_H_
#define TK_PREDICTION_DATA_PREDICTION_OBSTACLE_H_

#include "section.h"
#include "../util/map_query.h"

namespace TK {
namespace prediction {
namespace data {

class CruiseFeature {
 public:
  CruiseFeature() = default;

  // Getter for l component
  double l() const { return l_; }

  // Setter for l component
  void set_l(const double l) { l_ = l; }

  // Getter for s component
  double s() const { return s_; }

  // Setter for s component
  void set_s(const double s) { s_ = s; }

  // Getter for dl component
  double dl() const { return dl_; }

  // Setter for dl component
  void set_dl(const double dl) { dl_ = dl; }

  // Getter for ds component
  double ds() const { return ds_; }

  // Setter for ds component
  void set_ds(const double ds) { ds_ = ds; }

  // Getter for speed
  double speed() const { return speed_; }

  // Setter for speed
  void set_speed(const double speed) { speed_ = speed; }

  // Getter for speed
  int section_idx() const { return section_idx_; }

  // Setter for speed
  void set_section_idx(const int section_idx) { section_idx_ = section_idx; }

  // Getter for match lane
  const Lane& match_lane() const { return match_lane_; }

  // Setter for match lane
  void set_match_lane(const Lane& match_lane) { match_lane_ = match_lane; }

  // Getter for xy_center component
  const tport::Point2D& xy_center() const { return xy_center_; }

  // Setter for xy_center component
  void set_xy_center(const tport::Point2D& xy_center) {
    xy_center_ = xy_center;
  }

  // Getter for xy_velocity component
  const tport::Point2D& xy_velocity() const { return xy_velocity_; }

  // Setter for xy_velocity component
  void set_xy_velocity(const tport::Point2D& xy_velocity) {
    xy_velocity_ = xy_velocity;
  }

 private:
  double l_ = 0.0;

  double s_ = 0.0;

  double dl_ = 0.0;

  double ds_ = 0.0;

  double speed_ = 0.0;

  int section_idx_ = -1;

  Lane match_lane_;

  tport::Point2D xy_center_;

  tport::Point2D xy_velocity_;
};

using CruiseFeatures = std::vector<CruiseFeature>;

class JunctionFeature {
 public:
  JunctionFeature() = default;

  // Getter for xy_center component
  const tport::Point2D& xy_center() const { return xy_center_; }

  // Setter for xy_center component
  void set_xy_center(const tport::Point2D& xy_center) {
    xy_center_ = xy_center;
  }

  // Getter for xy_velocity component
  const tport::Point2D& xy_velocity() const { return xy_velocity_; }

  // Setter for xy_velocity component
  void set_xy_velocity(const tport::Point2D& xy_velocity) {
    xy_velocity_ = xy_velocity;
  }

  // Getter for speed
  double speed() const { return speed_; }

  // Setter for speed
  void set_speed(const double speed) { speed_ = speed; }

  // Getter for speed
  int section_idx() const { return section_idx_; }

  // Setter for speed
  void set_section_idx(const int section_idx) { section_idx_ = section_idx; }

  // Getter for match lane
  const Lane& match_lane() const { return match_lane_; }

  // Setter for match lane
  void set_match_lane(const Lane& match_lane) { match_lane_ = match_lane; }

  // Getter for junction_predecessor_id
  int junction_predecessor_id() const { return junction_predecessor_id_; }

  // Setter for junction_predecessor_id
  void set_junction_predecessor_id(int junction_predecessor_id) {
    junction_predecessor_id_ = junction_predecessor_id;
  }

 private:
  tport::Point2D xy_center_;

  tport::Point2D xy_velocity_;

  double speed_ = 0.0;

  int section_idx_ = -1;

  int junction_predecessor_id_ = -1;

  Lane match_lane_;
};

using JunctionFeatures = std::vector<JunctionFeature>;

struct ObstacleStateUtm {
  uint64_t timestamp = 0;
  double utm_x = 0.0;
  double utm_y = 0.0;
  double utm_vx = 0.0;
  double utm_vy = 0.0;
  double utm_yaw = 0.0;
  double speed = 0.0;
  double yaw_rate = 0.0;

  // 车道匹配信息
  double lane_heading = 0.0;
  double lane_curvature = 0.0;
  std::string matched_lane_id = "";
  int matched_section_id = -1;
  int matched_point_idx = -1;
  bool lane_matched = false;

  void UpdateVelocityFromSpeedYaw() {
    utm_vx = speed * std::cos(utm_yaw);
    utm_vy = speed * std::sin(utm_yaw);
  }
};

// 含协方差，仅用于EKF内部
struct ObstacleStateUtmFull : public ObstacleStateUtm {
  Eigen::MatrixXd covariance;

  ObstacleStateUtmFull() {
    covariance = Eigen::MatrixXd::Identity(5, 5) * 10.0;
  }

  // 从完整版提取轻量版
  ObstacleStateUtm ToLightweight() const {
    ObstacleStateUtm s;
    s.timestamp = timestamp;
    s.utm_x = utm_x;
    s.utm_y = utm_y;
    s.utm_vx = utm_vx;
    s.utm_vy = utm_vy;
    s.utm_yaw = utm_yaw;
    s.speed = speed;
    s.yaw_rate = yaw_rate;
    return s;
  }

  // 从轻量版初始化（保留当前协方差）
  void FromLightweight(const ObstacleStateUtm& s) {
    timestamp = s.timestamp;
    utm_x = s.utm_x;
    utm_y = s.utm_y;
    utm_vx = s.utm_vx;
    utm_vy = s.utm_vy;
    utm_yaw = s.utm_yaw;
    speed = s.speed;
    yaw_rate = s.yaw_rate;
  }
};

/* @brief 单个障碍物的跟踪信息 */
struct ObstacleTrackInfo {
  int obstacle_id = -1;
  
  // UTM历史状态
  // EKF内部使用完整版（含协方差）
  std::deque<ObstacleStateUtmFull> utm_history;
  ObstacleStateUtmFull filtered_state;
  
  // 原有特征
  std::deque<CruiseFeature> cruise_features;
  std::deque<JunctionFeature> junction_features;
  
  // 生命周期
  int lost_count = 0;
  int contain_count = 0;
  bool is_predict_obj = false;
  
  // 车体系数据
  tport::Point2D xy_center;
  tport::Point2D xy_velocity;
  
  // 配置引用（运行时从config获取）
  int max_history_size = 50;
  int max_lost_count = 10;
  int min_frames_to_predict = 5;
  size_t max_cruise_feature_size = 20;
  size_t max_junction_feature_size = 20;
  
  bool IsValid() const { return lost_count < max_lost_count; }
  bool HasEnoughHistory() const { 
    return static_cast<int>(utm_history.size()) >= min_frames_to_predict; 
  }
  
  void AddUtmState(const ObstacleStateUtmFull& state) {
    utm_history.push_back(state);
    while (static_cast<int>(utm_history.size()) > max_history_size) {
      utm_history.pop_front();
    }
  }
  
  void AddCruiseFeature(const CruiseFeature& feature) {
    cruise_features.push_back(feature);
    while (cruise_features.size() > max_cruise_feature_size) {
      cruise_features.pop_front();
    }
  }
  
  void AddJunctionFeature(const JunctionFeature& feature) {
    junction_features.push_back(feature);
    while (junction_features.size() > max_junction_feature_size) {
      junction_features.pop_front();
    }
  }
};

class PredictionObstacle {
 public:
  // Getter for predict_obj id
  int id() const { return id_; }

  // Setter for predict_obj id
  void set_id(const int id) { id_ = id; }

  // Getter for xy_center component
  const tport::Point2D& xy_center() const { return xy_center_; }

  // Setter for xy_center component
  void set_xy_center(const tport::Point2D& xy_center) {
    xy_center_ = xy_center;
  }

  // Getter for xy_velocity component
  const tport::Point2D& xy_velocity() const { return xy_velocity_; }

  // Setter for xy_velocity component
  void set_xy_velocity(const tport::Point2D& xy_velocity) {
    xy_velocity_ = xy_velocity;
  }

  // Getter for contain_count
  int contain_count() const { return contain_count_; }

  // Setter for contain_count
  void set_contain_count(const int contain_count) {
    contain_count_ = contain_count;
  }

  // Getter for intent_valid
  bool intent_valid() const { return intent_valid_; }

  // Setter for intent_valid
  void set_intent_valid(const bool intent_valid) {
    intent_valid_ = intent_valid;
  }
  // Getter for intent
  int intent() const { return intent_; }

  // Setter for intent
  void set_intent(const int intent) { intent_ = intent; }

  // Getter for intent_valid
  bool predict_traj_valid() const { return predict_traj_valid_; }

  // Setter for intent_valid
  void set_predict_traj_valid(const bool predict_traj_valid) {
    predict_traj_valid_ = predict_traj_valid;
  }
  // Getter for intent_valid
  bool is_predict_obj() const { return is_predict_obj_; }

  // Setter for intent_valid
  void set_is_predict_obj(const bool is_predict_obj) {
    is_predict_obj_ = is_predict_obj;
  }
  // Getter for cruise features
  const CruiseFeatures& cruise_features() const { return cruise_features_; }

  CruiseFeatures* mutable_cruise_features() { return &cruise_features_; }

  void set_cruise_features(const CruiseFeatures& obstacle_features) {
    cruise_features_ = obstacle_features;
  }
  // Getter for junction features
  const JunctionFeatures& junction_features() const {
    return junction_features_;
  }

  JunctionFeatures* mutable_junction_features() { return &junction_features_; }

  void set_junction_features(const JunctionFeatures& junction_features) {
    junction_features_ = junction_features;
  }

  // Getter for trajectory component
  const tport::Trajectory& trajectory() const { return predict_trajectory_; }

  tport::Trajectory* mutable_trajectory() { return &predict_trajectory_; }

  // Setter for trajectory component
  void set_trajectory(const tport::Trajectory& trajectory) {
    predict_trajectory_ = trajectory;
  }

  // Getter for optional_successors
  const data::Sections& optional_successors() const {
    return optional_successors_;
  }

  // Setter for optional_successors
  void set_optional_successors(const data::Sections& optional_successors) {
    optional_successors_ = optional_successors;
  }

  data::Sections* mutable_optional_successors() {
    return &optional_successors_;
  }

  // Getter for optional_lanes
  const data::Lanes& optional_lanes() const { return optional_lanes_; }

  // Setter for optional_lanes
  void set_optional_lanes(const data::Lanes& optional_lanes) {
    optional_lanes_ = optional_lanes;
  }

  data::Lanes* mutable_optional_lanes() { return &optional_lanes_; }

  // Getter for w
  bool w() const { return w_; }

  // Setter for w
  void set_w(const bool w) { w_ = w; }

  // 新增：UTM坐标系下的滤波状态
  const ObstacleStateUtm& filtered_utm_state() const {
    return filtered_utm_state_;
  }

  void set_filtered_utm_state(const ObstacleStateUtm& state) {
    filtered_utm_state_ = state;
    has_filtered_state_ = true;
  }

  bool has_filtered_state() const { return has_filtered_state_; }

  // 新增：是否有足够历史进行弯道预测
  bool has_enough_history() const { return has_enough_history_; }

  void set_has_enough_history(bool value) { has_enough_history_ = value; }

  // 地图匹配结果
  const util::LaneMatchResult& lane_match() const { return lane_match_; }
  void set_lane_match(const util::LaneMatchResult& match) { lane_match_ = match; }


 private:
  tport::Point2D xy_center_;

  tport::Point2D xy_velocity_;

  int id_ = -1;

  CruiseFeatures cruise_features_;

  JunctionFeatures junction_features_;

  data::Sections optional_successors_;

  data::Lanes optional_lanes_;

  bool is_predict_obj_ = false;

  int contain_count_ = -1;

  bool intent_valid_ = false;

  int intent_ = -1;  // predict_intent/0:straight, 1:left, 2:right

  bool predict_traj_valid_ = false;

  tport::Trajectory predict_trajectory_;

  double w_;
  
  ObstacleStateUtm filtered_utm_state_;
  bool has_filtered_state_ = false;
  bool has_enough_history_ = false; 

  util::LaneMatchResult lane_match_;

};

using PredictionObstacles = std::vector<PredictionObstacle>;

}  // namespace data
}  // namespace prediction
}  // namespace TK

#endif  // TK_PREDICTION_DATA_PREDICTION_OBSTACLE_H_
