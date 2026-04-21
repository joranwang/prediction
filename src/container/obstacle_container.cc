// Copyright 2021, TK Inc. All rights reserved

#include "obstacle_container.h"
#include "../util/coordinate.h"

namespace TK {
namespace prediction {
namespace contain {

REGISTER(TK::prediction::contain, Container, Obstacle);

ObstacleContainer::ObstacleContainer() {
  ekf_initialized_ = false;
  estimator_config_ = nullptr;
}

// ==================== 原有方法（完全不变） ====================

bool ObstacleContainer::SelectCruisePredictObj(
    const data::Lanes& cur_section_lanes, const tport::PredictionObstacle& obj,
    const data::Lane& ref_line, std::string& obj_lane_id) {
  auto config =
      tpnc::Singleton<PredictionParam>::GetInstance()->container_param();
  const auto sl_pt =
      tutil::TransformFrenet::TransformToFrenet(ref_line, obj.xy_center());

  if (std::abs(sl_pt.s()) >= config.min_predict_distance()) {
    return false;
  }
  if (sl_pt.l() < config.kLateralShift() &&
      sl_pt.l() > -config.kLateralShift()) {
    obj_lane_id = ref_line.id();
    return sl_pt.s() >= 0;
  } else if (sl_pt.l() < 3 * config.kLateralShift() &&
             sl_pt.l() > config.kLateralShift()) {
    obj_lane_id = cur_section_lanes.GetLeftLaneIdFromId(ref_line.id());
    return true;
  } else if (sl_pt.l() < 5 * config.kLateralShift() &&
             sl_pt.l() > 3 * config.kLateralShift()) {
    auto id = cur_section_lanes.GetLeftLaneIdFromId(ref_line.id());
    obj_lane_id = cur_section_lanes.GetLeftLaneIdFromId(id);
    return true;
  } else if (sl_pt.l() < -config.kLateralShift() &&
             sl_pt.l() > -3 * config.kLateralShift()) {
    obj_lane_id = cur_section_lanes.GetRightLaneIdFromId(ref_line.id());
    return true;
  } else if (sl_pt.l() < -3 * config.kLateralShift() &&
             sl_pt.l() > -5 * config.kLateralShift()) {
    auto id = cur_section_lanes.GetRightLaneIdFromId(ref_line.id());
    obj_lane_id = cur_section_lanes.GetRightLaneIdFromId(id);
    return true;
  }
  return true;
}

bool ObstacleContainer::GetPredictObjMatchLaneIdxBack(
    const data::Sections& sections, const tport::Point2D& obj_center,
    int cur_section_idx, data::Lane& match_lane, int& match_lane_idx,
    int& section_idx) {
  for (size_t idx = cur_section_idx + 1; idx < sections.size(); ++idx) {
    for (const auto& lane : sections.at(idx).lanes()) {
      if (tutil::TwoPointsDistance(lane.front(), match_lane.back()) < 1.0) {
        match_lane = lane;
        match_lane_idx =
            tutil::FindNearestWayPointIndex(lane, obj_center).first;
        if (match_lane_idx != lane.size() - 1) {
          section_idx = idx;
          return true;
        }
        break;
      }
    }
  }
  return false;
}

bool ObstacleContainer::GetPredictObjMatchLaneIdxFront(
    const data::Sections& sections, const tport::Point2D& obj_center,
    int cur_section_idx, data::Lane& match_lane, int& match_lane_idx,
    int& section_idx) {
  for (int idx = cur_section_idx - 1; idx >= 0; --idx) {
    for (const auto& lane : sections.at(idx).lanes()) {
      if (tutil::TwoPointsDistance(lane.back(), match_lane.front()) < 1) {
        match_lane = lane;
        match_lane_idx =
            tutil::FindNearestWayPointIndex(lane, obj_center).first;
        if (match_lane_idx != 0) {
          section_idx = idx;
          return true;
        };
        break;
      }
    }
  }
  return false;
}

bool ObstacleContainer::GetCruiseObjFeature(
    const data::Frame& frame, const tport::PredictionObstacle& obj,
    const data::Lane& obj_ref_lane, int section_idx) {
  
  // 防御：空Lane
  if (obj_ref_lane.empty()) {
    // 只保存基本信息，不做Frenet变换
    data::CruiseFeature feature;
    feature.set_speed(std::sqrt(
        std::pow(obj.xy_velocity().x(), 2) +
        std::pow(obj.xy_velocity().y(), 2)));
    tport::Point2D xy_v = obj.xy_velocity();
    util::Coordinate::TransformVelocityVehicleToUtmCoord2D(
        frame.vehicle().head_utm_yaw(), xy_v);
    feature.set_xy_velocity(xy_v);
    tport::Point2D xy = obj.xy_center();
    tutil::TransformUtm::TransformVehicleToUtmCoord2D(
        frame.vehicle().head_utm_x(),
        frame.vehicle().head_utm_y(),
        frame.vehicle().head_utm_yaw(), xy);
    feature.set_xy_center(xy);
    SaveCruiseHistoryFeature(obj, feature);
    return true;
  }
  
  auto frenet_info = tutil::TransformFrenet::TransformToFrenetdt(
      obj_ref_lane, obj.xy_center(), obj.xy_velocity());
  data::CruiseFeature feature;
  feature.set_s(frenet_info.first.s());
  feature.set_l(frenet_info.first.l());
  feature.set_ds(frenet_info.second.s());
  feature.set_dl(frenet_info.second.l());
  feature.set_speed(obj.velocity());
  feature.set_match_lane(obj_ref_lane);
  feature.set_section_idx(section_idx);
  tport::Point2D xy_v = obj.xy_velocity();
  util::Coordinate::TransformVelocityVehicleToUtmCoord2D(
      frame.vehicle().head_utm_yaw(), xy_v);
  feature.set_xy_velocity(xy_v);
  tport::Point2D xy = obj.xy_center();
  tutil::TransformUtm::TransformVehicleToUtmCoord2D(
      frame.vehicle().head_utm_x(), frame.vehicle().head_utm_y(),
      frame.vehicle().head_utm_yaw(), xy);
  feature.set_xy_center(xy);
  feature.set_speed(std::sqrt(std::pow(obj.xy_velocity().x(), 2) +
                              std::pow(obj.xy_velocity().y(), 2)));
  SaveCruiseHistoryFeature(obj, feature);
  return true;
}

void ObstacleContainer::SaveCruiseHistoryFeature(
    const tport::PredictionObstacle& obj, const data::CruiseFeature& feature) {
  auto config =
      tpnc::Singleton<PredictionParam>::GetInstance()->container_param();

  auto it = std::find_if(selected_obstacles_.begin(), selected_obstacles_.end(),
                         [obj](const data::PredictionObstacle& temp) {
                           return temp.id() == obj.id();
                         });
  if (it != selected_obstacles_.end()) {
    it->set_contain_count(it->contain_count() < config.obj_contain_time()
                              ? it->contain_count() + 1
                              : it->contain_count());
    it->mutable_cruise_features()->emplace_back(feature);
    if (it->cruise_features().size() >
        config.cruise_object_history_memory_size()) {
      it->mutable_cruise_features()->erase(it->cruise_features().begin());
    }
    it->set_xy_center(obj.xy_center());
    it->set_xy_velocity(obj.xy_velocity());
    it->mutable_junction_features()->clear();
    TK_LOG_INFO << "has been in selected_obstacles id:" << it->id()
             << " life:" << it->contain_count();
  } else {
    data::PredictionObstacle pred_obj;
    pred_obj.set_id(obj.id());
    pred_obj.set_is_predict_obj(true);
    pred_obj.set_contain_count(config.obj_contain_time());
    pred_obj.mutable_cruise_features()->emplace_back(feature);
    pred_obj.set_xy_velocity(obj.xy_velocity());
    pred_obj.set_xy_center(obj.xy_center());
    TK_LOG_INFO << "add to selected_obstacles";
    selected_obstacles_.emplace_back(pred_obj);
  }
}

void ObstacleContainer::SaveJunctionHistoryFeature(
    const tport::PredictionObstacle& obj,
    const data::JunctionFeature& feature) {
  auto config =
      tpnc::Singleton<PredictionParam>::GetInstance()->container_param();

  auto it = std::find_if(selected_obstacles_.begin(), selected_obstacles_.end(),
                         [obj](const data::PredictionObstacle& temp) {
                           return temp.id() == obj.id();
                         });
  if (it != selected_obstacles_.end()) {
    it->set_contain_count(it->contain_count() < config.obj_contain_time()
                              ? it->contain_count() + 1
                              : it->contain_count());
    it->mutable_junction_features()->emplace_back(feature);
    if (it->junction_features().size() >=
        config.junction_object_history_memory_size()) {
      it->mutable_junction_features()->erase(it->junction_features().begin());
    }
    it->set_xy_center(obj.xy_center());
    it->set_xy_velocity(obj.xy_velocity());
    it->mutable_cruise_features()->clear();
    TK_LOG_INFO << "has been in selected_obstacles";
  } else {
    data::PredictionObstacle pred_obj;
    pred_obj.set_id(obj.id());
    pred_obj.set_is_predict_obj(true);
    pred_obj.set_contain_count(config.obj_contain_time());
    pred_obj.mutable_junction_features()->emplace_back(feature);
    pred_obj.set_xy_velocity(obj.xy_velocity());
    pred_obj.set_xy_center(obj.xy_center());
    TK_LOG_INFO << "add to selected_obstacles";
    selected_obstacles_.emplace_back(pred_obj);
  }
}

void ObstacleContainer::DeleteJunctionHistoryFeature(
    const tport::PredictionObstacle& obj,
    const data::JunctionFeature& feature) {
  auto config =
      tpnc::Singleton<PredictionParam>::GetInstance()->container_param();

  auto it = std::find_if(selected_obstacles_.begin(), selected_obstacles_.end(),
                         [obj](const data::PredictionObstacle& temp) {
                           return temp.id() == obj.id();
                         });
  if (it != selected_obstacles_.end()) {
    it->set_contain_count(it->contain_count() < config.obj_contain_time()
                              ? it->contain_count() + 1
                              : it->contain_count());
    if (!it->mutable_junction_features()->empty()) {
      it->mutable_junction_features()->erase(
          it->mutable_junction_features()->begin());
    }
    it->set_xy_center(obj.xy_center());
    it->set_xy_velocity(obj.xy_velocity());
    it->mutable_cruise_features()->clear();
    TK_LOG_INFO << "has been in selected_obstacles";
  }
}

bool ObstacleContainer::GetJunctionObjFeature(
    const tport::PredictionObstacle& obj,
    const std::vector<data::Lane>& junction_ref_lanes) {
  auto config =
      tpnc::Singleton<PredictionParam>::GetInstance()->container_param();
  data::JunctionFeature feature;
  double min_theta_diff = DBL_MAX;
  for (const auto& map_lane : junction_ref_lanes) {
    auto nearest_pt = tutil::GetClosestMatchPoint(map_lane, obj.xy_center());
    if (tutil::TwoPointsDistance(nearest_pt, obj.xy_center()) <
        config.junction_map_lane_distance_threshold()) {
      double obj_heading =
          std::atan2(obj.xy_velocity().y(), obj.xy_velocity().x());
      double theta_diff = std::abs(obj_heading - nearest_pt.theta());
      if (theta_diff < min_theta_diff) {
        min_theta_diff = theta_diff;
        feature.set_match_lane(map_lane);
      }
    }
  }
  if (feature.match_lane().empty()) {
    return false;
  }
  SaveJunctionHistoryFeature(obj, feature);
  return true;
}

void ObstacleContainer::DeleteObjFromList(int obj_id) {
  auto it = std::find_if(selected_obstacles_.begin(), selected_obstacles_.end(),
                         [obj_id](const data::PredictionObstacle& predict_obj) {
                           return obj_id == predict_obj.id();
                         });
  if (it != selected_obstacles_.end()) {
    selected_obstacles_.erase(it);
  }
}

void ObstacleContainer::UpdatePredictObjList() {
  for (auto it = selected_obstacles_.begin();
       it != selected_obstacles_.end();) {
    it->set_contain_count(it->contain_count() > 0 ? it->contain_count() - 1
                                                   : it->contain_count());
    if (it->contain_count() == 0) {
      it = selected_obstacles_.erase(it);
    } else {
      ++it;
    }
  }
}

void ObstacleContainer::SetPredictionResult(
    data::PredictionResult& prediction_result) {
  prediction_result.set_predict_obstacles(selected_obstacles_);
}

void ObstacleContainer::SetPredictionResultOut(
    data::PredictionResult& prediction_result) {
  prediction_result.set_predict_out_of_map_obstacles(selected_obstacles_);
}

void ObstacleContainer::SetRawPredictionResult(
    const tport::PredictionObstacles& raw_objs,
    data::PredictionResult& prediction_result) {
  for (const auto& obj : raw_objs) {
    data::PredictionObstacle pred_obj;
    pred_obj.set_id(obj.id());
    pred_obj.set_is_predict_obj(true);
    pred_obj.set_xy_velocity(obj.xy_velocity());
    pred_obj.set_xy_center(obj.xy_center());
    selected_obstacles_.emplace_back(pred_obj);
  }
  prediction_result.set_predict_obstacles(selected_obstacles_);
}

void ObstacleContainer::Debug() {
  for (auto obstacle : selected_obstacles_) {
    TK_LOG_INFO << "id:" << obstacle.id();
  }
}

void ObstacleContainer::ClearSelectedObjList() {
  selected_obstacles_.clear();
}

void ObstacleContainer::ClearTracks() {
  tracks_.clear();
  current_frame_observed_ids_.clear();
}

void ObstacleContainer::ClearAll() {
  selected_obstacles_.clear();
  tracks_.clear();
  current_frame_observed_ids_.clear();
}

void ObstacleContainer::CleanupStaleTracksAndResetObserved() {
  // 1. 收集当前selected_obstacles_中的活跃ID
  std::set<int> active_ids;
  for (const auto& obs : selected_obstacles_) {
    active_ids.insert(obs.id());
  }

  // 2. 更新 tracks_ 的生命周期
  for (auto it = tracks_.begin(); it != tracks_.end();) {
    if (active_ids.find(it->first) == active_ids.end()) {
      // 当前帧未观测到，增加丢失计数
      it->second.lost_count++;
      if (it->second.lost_count >= it->second.max_lost_count) {
        // 超过最大丢失帧数，删除track
        it = tracks_.erase(it);
        continue;
      }
    } else {
      // 当前帧观测到，重置丢失计数
      it->second.lost_count = 0;
    }
    ++it;
  }

  // 3. 清空当前帧观测集合
  current_frame_observed_ids_.clear();
}


// ==================== Curve模式EKF方法 ====================

void ObstacleContainer::InitEKF() {
  auto config = tpnc::Singleton<PredictionParam>::GetInstance();
  estimator_config_ = &config->state_estimator_param();

  Q_.setZero();
  R_.setIdentity();

  // 增加yaw观测噪声
  R_(3, 3) = 1.0;   // 从0.2增到1.0，让EKF更信任模型预测的yaw
  
  // 减小yaw和yaw_rate的过程噪声
  Q_(3, 3) = 0.02;  // 从0.1减到0.02，航向角变化更平滑
  Q_(4, 4) = 0.005;  // 从0.05减到0.005，角速度变化更缓慢

  Q_(0, 0) = estimator_config_->process_noise_x();
  Q_(1, 1) = estimator_config_->process_noise_y();
  Q_(2, 2) = estimator_config_->process_noise_v();
  Q_(3, 3) = estimator_config_->process_noise_yaw();
  Q_(4, 4) = estimator_config_->process_noise_yaw_rate();

  R_(0, 0) = estimator_config_->obs_noise_x();
  R_(1, 1) = estimator_config_->obs_noise_y();
  R_(2, 2) = estimator_config_->obs_noise_v();
  R_(3, 3) = estimator_config_->obs_noise_yaw();

  // tracks_.clear();
  // current_frame_observed_ids_.clear();
  ekf_initialized_ = true;
}

data::ObstacleTrackInfo& ObstacleContainer::GetOrCreateTrack(int obstacle_id) {
  auto it = tracks_.find(obstacle_id);
  if (it != tracks_.end()) {
    return it->second;
  }

  auto result = tracks_.emplace(obstacle_id, data::ObstacleTrackInfo{});
  auto& track = result.first->second;

  track.obstacle_id = obstacle_id;
  track.max_history_size = estimator_config_->max_history_size();
  track.max_lost_count = estimator_config_->max_lost_count();
  track.min_frames_to_predict = estimator_config_->min_frames_to_predict();

  auto container_config =
      tpnc::Singleton<PredictionParam>::GetInstance()->container_param();
  track.max_cruise_feature_size =
      container_config.cruise_object_history_memory_size();
  track.max_junction_feature_size =
      container_config.junction_object_history_memory_size();
  track.contain_count = container_config.obj_contain_time();
  return track;
}

void ObstacleContainer::MarkObserved(int obstacle_id) {
  current_frame_observed_ids_.insert(obstacle_id);
}

bool ObstacleContainer::ProcessStateEstimation(
    int obstacle_id, uint64_t timestamp,
    double ego_utm_x, double ego_utm_y, double ego_utm_yaw,
    double obs_local_x, double obs_local_y,
    double obs_local_vx, double obs_local_vy,
    data::ObstacleStateUtm& filtered_state,
    bool& has_enough_history) {

  if (!ekf_initialized_ || estimator_config_ == nullptr) {
    TK_LOG_DEBUG << "EKF not initialized or config missing";
    has_enough_history = false;
    return false;
  }

  // 防止同一帧同一障碍物重复处理
  if (current_frame_observed_ids_.count(obstacle_id) > 0) {
    // 已处理过，直接返回当前状态
    auto it = tracks_.find(obstacle_id);
    if (it != tracks_.end()) {
      filtered_state = it->second.filtered_state.ToLightweight();
      has_enough_history = it->second.HasEnoughHistory();
      return true;
    }
    has_enough_history = false;
    return false;
  }

  // 标记为本帧已处理
  current_frame_observed_ids_.insert(obstacle_id);

  // 内部使用完整版
  data::ObstacleStateUtmFull measurement;
  measurement.timestamp = timestamp;

  tport::Point2D utm_center(obs_local_x, obs_local_y);
  tutil::TransformUtm::TransformVehicleToUtmCoord2D(
      ego_utm_x, ego_utm_y, ego_utm_yaw, utm_center);
  measurement.utm_x = utm_center.x();
  measurement.utm_y = utm_center.y();

  tport::Point2D utm_velocity(obs_local_vx, obs_local_vy);
  util::Coordinate::TransformVelocityVehicleToUtmCoord2D(
      ego_utm_yaw, utm_velocity);
  measurement.utm_vx = utm_velocity.x();
  measurement.utm_vy = utm_velocity.y();

  measurement.speed = std::sqrt(
      measurement.utm_vx * measurement.utm_vx +
      measurement.utm_vy * measurement.utm_vy);

  if (measurement.speed > estimator_config_->min_speed_for_yaw()) {
    measurement.utm_yaw = NormalizeAngle(
        std::atan2(measurement.utm_vy, measurement.utm_vx));
  }

  // TK_LOG_DEBUG << obstacle_id << " veh : " << obs_local_x << " , " << obs_local_y << " , " << obs_local_vx << " , " << obs_local_vy;
  // TK_LOG_DEBUG << obstacle_id << " utm : " << measurement.utm_x << " , " << measurement.utm_y << " , " << measurement.utm_vx << " , " << measurement.utm_vy;
  // TK_LOG_ERROR << "ego " << " utm : " << ego_utm_x << " , " << ego_utm_y << " , " << ego_utm_yaw;

  data::ObstacleTrackInfo& track = GetOrCreateTrack(obstacle_id);

  if (track.utm_history.empty()) {
    if (measurement.speed < estimator_config_->min_speed_for_yaw()) {
      measurement.utm_yaw = 0.0;
    }
    track.filtered_state = measurement;
    track.filtered_state.yaw_rate = 0.0;
    track.AddUtmState(measurement);

    // 输出轻量版
    filtered_state = track.filtered_state.ToLightweight();
    has_enough_history = false;

    bool is_new_track = track.utm_history.empty();
    TK_LOG_DEBUG << obstacle_id
            << " is_new=" << is_new_track
            << " timestamp=" << timestamp
            << " last_ts=" << (is_new_track ? 0 : track.filtered_state.timestamp)
            << " history_size=" << track.utm_history.size()
            << " tracks_count=" << tracks_.size()
            << " utm_speed=" << measurement.speed
            << " utm_yaw=" << measurement.utm_yaw;
      
    return true;
  }

  if (timestamp <= track.filtered_state.timestamp) {
    filtered_state = track.filtered_state.ToLightweight();
    has_enough_history = track.HasEnoughHistory();
    TK_LOG_DEBUG << obstacle_id << " : timestamp not advancing";
    return true;
  }

  double dt = static_cast<double>(
      timestamp - track.filtered_state.timestamp) / 1e9;

  if (dt <= 0.01) {
    filtered_state = track.filtered_state.ToLightweight();
    has_enough_history = track.HasEnoughHistory();
    TK_LOG_DEBUG << obstacle_id << " : dt too small";
    return true;
  }

  if (dt > 2.0) {
    if (measurement.speed < estimator_config_->min_speed_for_yaw()) {
      measurement.utm_yaw = track.filtered_state.utm_yaw;
    }
    track.filtered_state = measurement;
    track.filtered_state.yaw_rate = 0.0;
    track.utm_history.clear();
    track.AddUtmState(measurement);
    filtered_state = track.filtered_state.ToLightweight();
    has_enough_history = false;
    TK_LOG_DEBUG << obstacle_id << " : dt too large, reset track";
    bool is_new_track = track.utm_history.empty();
    TK_LOG_DEBUG << obstacle_id
            << " is_new=" << is_new_track
            << " timestamp=" << timestamp
            << " last_ts=" << (is_new_track ? 0 : track.filtered_state.timestamp)
            << " history_size=" << track.utm_history.size()
            << " tracks_count=" << tracks_.size()
            << " utm_speed=" << measurement.speed
            << " utm_yaw=" << measurement.utm_yaw;
    return true;
  }

  if (measurement.speed < estimator_config_->min_speed_for_yaw()) {
    measurement.utm_yaw = track.filtered_state.utm_yaw;
    TK_LOG_DEBUG << obstacle_id << " : low speed, using last filtered yaw";
  }

  bool is_new_track = track.utm_history.empty();
  TK_LOG_DEBUG << obstacle_id
           << " is_new=" << is_new_track
           << " timestamp=" << timestamp
           << " last_ts=" << (is_new_track ? 0 : track.filtered_state.timestamp)
           << " history_size=" << track.utm_history.size()
           << " tracks_count=" << tracks_.size()
           << " utm_speed=" << measurement.speed
           << " utm_yaw=" << measurement.utm_yaw;

  EKFPredict(track, dt);
  EKFUpdate(track, measurement);

  // // ===== yaw_rate融合：速度差分 + 位置差分 =====
  // double vel_yaw_rate = EstimateYawRateFromHistory(track);
  // double pos_yaw_rate = EstimateYawRateFromPositionHistory(track);

  // double fused_yaw_rate;
  // if (track.utm_history.size() >= 6) {
  //   // 历史足够，两者加权融合
  //   // 位置推导的更稳定，给更高权重
  //   fused_yaw_rate = 0.3 * vel_yaw_rate + 0.7 * pos_yaw_rate;
  // } else if (track.utm_history.size() >= 3) {
  //   // 历史有限，主要用速度差分
  //   fused_yaw_rate = 0.7 * vel_yaw_rate + 0.3 * pos_yaw_rate;
  // } else {
  //   fused_yaw_rate = vel_yaw_rate;
  // }

  // 与EKF自身的yaw_rate状态加权融合
  // double alpha = 0.8;  // 外部估计的权重
  // track.filtered_state.yaw_rate =
  //     (1.0 - alpha) * track.filtered_state.yaw_rate +
  //     alpha * fused_yaw_rate;

  // // 限幅
  // double max_yr = estimator_config_->max_yaw_rate();
  // track.filtered_state.yaw_rate = std::max(-max_yr,
  //     std::min(max_yr, track.filtered_state.yaw_rate));

  // track.filtered_state.timestamp = timestamp;
  // track.filtered_state.UpdateVelocityFromSpeedYaw();
  // track.AddUtmState(track.filtered_state);

  // double observed_yaw_rate = EstimateYawRateFromHistory(track);
  // alpha = 0.05 ：极重的平滑，yaw_rate变化非常缓慢
  // double alpha = 0.05;
  // if (track.utm_history.size() < 10) {
  //   alpha = 0.15;
  // }

  // track.filtered_state.yaw_rate =
  //     (1.0 - alpha) * track.filtered_state.yaw_rate +
  //     alpha * observed_yaw_rate;

  // 低速时冻结yaw_rate为0
  // if (track.filtered_state.speed < 1.5) {
  //   track.filtered_state.yaw_rate = 0.0;
  // } else {
  //   double observed_yaw_rate = EstimateYawRateFromHistory(track);
    
  //   // ===== 检测弯道→直道过渡 =====
  //   double recent_yaw_change = 0.0;
  //   bool is_transitioning_to_straight = false;

  //   if (track.utm_history.size() >= 5) {
  //     // 计算最近5帧的累计yaw变化量
  //     size_t n = track.utm_history.size();
  //     double total_dyaw = 0.0;
  //     for (size_t i = n - 4; i < n; ++i) {
  //       total_dyaw += std::abs(NormalizeAngle(
  //           track.utm_history[i].utm_yaw -
  //           track.utm_history[i - 1].utm_yaw));
  //     }
  //     double dt_window = static_cast<double>(
  //         track.utm_history[n - 1].timestamp -
  //         track.utm_history[n - 5].timestamp) / 1e9;

  //     if (dt_window > 0.1) {
  //       recent_yaw_change = total_dyaw / dt_window;
  //     }

  //     // 如果近期yaw变化率很小，但历史yaw_rate还较大
  //     // → 说明刚从弯道驶出
  //     if (recent_yaw_change < 0.03 &&
  //         std::abs(track.filtered_state.yaw_rate) > 0.02) {
  //       is_transitioning_to_straight = true;
  //     }
  //   }

  //   // 根据状态选择不同的alpha
  //   double alpha;
  //   if (is_transitioning_to_straight) {
  //     // 快速衰减：弯道→直道过渡
  //     alpha = 0.5;
  //   } else if (track.utm_history.size() < 10) {
  //     alpha = 0.15;
  //   } else {
  //     alpha = 0.05;
  //   }

  //   track.filtered_state.yaw_rate =
  //       (1.0 - alpha) * track.filtered_state.yaw_rate +
  //       alpha * observed_yaw_rate;

  //   // 死区
  //   if (std::abs(track.filtered_state.yaw_rate) < 0.01) {
  //     track.filtered_state.yaw_rate = 0.0;
  //   }

  //   double max_yr = estimator_config_->max_yaw_rate();
  //   track.filtered_state.yaw_rate = std::max(-max_yr,
  //       std::min(max_yr, track.filtered_state.yaw_rate));
  // }

  // // 死区加大
  // if (std::abs(track.filtered_state.yaw_rate) < 0.01) {
  //   track.filtered_state.yaw_rate = 0.0;
  // }

  // // 限幅
  // double max_yr = estimator_config_->max_yaw_rate();
  // track.filtered_state.yaw_rate = std::max(-max_yr,
  //     std::min(max_yr, track.filtered_state.yaw_rate));

  // track.filtered_state.timestamp = timestamp;
  // track.filtered_state.UpdateVelocityFromSpeedYaw();
  // track.AddUtmState(track.filtered_state);

  // // 输出轻量版
  // filtered_state = track.filtered_state.ToLightweight();
  // has_enough_history = track.HasEnoughHistory();
  // return true;

  if (track.filtered_state.speed < 1.5) {
    track.filtered_state.yaw_rate = 0.0;
  } else {
    double observed_yaw_rate =
        EstimateYawRateFromHistory(track);

    // 检测弯道→直道过渡
    bool is_transitioning = false;
    if (track.utm_history.size() >= 5) {
      size_t n = track.utm_history.size();
      double total_dyaw = 0.0;
      for (size_t i = n - 4; i < n; ++i) {
        total_dyaw += std::abs(NormalizeAngle(
            track.utm_history[i].utm_yaw -
            track.utm_history[i - 1].utm_yaw));
      }
      double dt_w = static_cast<double>(
          track.utm_history[n-1].timestamp -
          track.utm_history[n-5].timestamp) / 1e9;
      if (dt_w > 0.1) {
        double recent_rate = total_dyaw / dt_w;
        if (recent_rate < 0.03 &&
            std::abs(track.filtered_state.yaw_rate) > 0.02) {
          is_transitioning = true;
        }
      }
    }

    double alpha;
    if (is_transitioning) {
      alpha = 0.5;   // 快速衰减
    } else if (track.utm_history.size() < 10) {
      alpha = 0.2;   // 较快响应
    } else {
      alpha = 0.12;  // 从0.05改为0.12，提高响应速度
    }

    track.filtered_state.yaw_rate =
        (1.0 - alpha) * track.filtered_state.yaw_rate +
        alpha * observed_yaw_rate;

    if (std::abs(track.filtered_state.yaw_rate) < 0.008) {
      track.filtered_state.yaw_rate = 0.0;
    }

    double max_yr = estimator_config_->max_yaw_rate();
    track.filtered_state.yaw_rate = std::max(-max_yr,
        std::min(max_yr, track.filtered_state.yaw_rate));
  }

  track.filtered_state.timestamp = timestamp;
  track.filtered_state.UpdateVelocityFromSpeedYaw();
  track.AddUtmState(track.filtered_state);

  if (map_query_.IsMapDataValid()) {
    auto match = map_query_.FindNearestLane(
        track.filtered_state.utm_x,
        track.filtered_state.utm_y);

    if (match.valid && match.lateral_distance < 10.0) {
      track.filtered_state.lane_heading = match.lane_heading;
      track.filtered_state.lane_curvature = match.lane_curvature;
      track.filtered_state.matched_lane_id = match.lane_id;
      track.filtered_state.matched_section_id = match.section_id;
      track.filtered_state.matched_point_idx = match.nearest_point_idx;
      track.filtered_state.lane_matched = true;
    } else {
      track.filtered_state.lane_matched = false;
    }
  }

  // 输出轻量版
  filtered_state = track.filtered_state.ToLightweight();
  has_enough_history = track.HasEnoughHistory();
  return true;
}

void ObstacleContainer::EKFPredict(
    data::ObstacleTrackInfo& track, double dt) {
  auto& state = track.filtered_state;
  auto& P = state.covariance;  // MatrixXd

  if (P.rows() != 5 || P.cols() != 5) {
    P = Eigen::MatrixXd::Identity(5, 5) * 10.0;
  }

  double v = state.speed;
  double yaw = state.utm_yaw;
  double yaw_rate = state.yaw_rate;

  if (std::abs(yaw_rate) > 1e-6) {
    double r = v / yaw_rate;
    state.utm_x += r * (std::sin(yaw + yaw_rate * dt) - std::sin(yaw));
    state.utm_y += r * (std::cos(yaw) - std::cos(yaw + yaw_rate * dt));
  } else {
    state.utm_x += v * std::cos(yaw) * dt;
    state.utm_y += v * std::sin(yaw) * dt;
  }
  state.utm_yaw = NormalizeAngle(yaw + yaw_rate * dt);

  Eigen::Matrix<double, 5, 5> F;
  F.setIdentity();

  if (std::abs(yaw_rate) > 1e-6) {
    double r = v / yaw_rate;
    F(0, 2) = (std::sin(yaw + yaw_rate * dt) - std::sin(yaw)) / yaw_rate;
    F(0, 3) = r * (std::cos(yaw + yaw_rate * dt) - std::cos(yaw));
    F(0, 4) = v * dt * std::cos(yaw + yaw_rate * dt) / yaw_rate;
    F(1, 2) = (std::cos(yaw) - std::cos(yaw + yaw_rate * dt)) / yaw_rate;
    F(1, 3) = r * (std::sin(yaw + yaw_rate * dt) - std::sin(yaw));
    F(1, 4) = v * dt * std::sin(yaw + yaw_rate * dt) / yaw_rate;
  } else {
    F(0, 2) = std::cos(yaw) * dt;
    F(0, 3) = -v * std::sin(yaw) * dt;
    F(1, 2) = std::sin(yaw) * dt;
    F(1, 3) = v * std::cos(yaw) * dt;
  }
  F(3, 4) = dt;

  P = F * P * F.transpose() + Q_ * dt;
}

void ObstacleContainer::EKFUpdate(
    data::ObstacleTrackInfo& track,
    const data::ObstacleStateUtmFull& measurement) {
  auto& state = track.filtered_state;
  auto& P = state.covariance;

  if (P.rows() != 5 || P.cols() != 5) {
    P = Eigen::MatrixXd::Identity(5, 5) * 10.0;
  }

  Eigen::Vector4d z;
  z << measurement.utm_x, measurement.utm_y,
       measurement.speed, measurement.utm_yaw;

  Eigen::Vector4d z_pred;
  z_pred << state.utm_x, state.utm_y,
            state.speed, state.utm_yaw;

  Eigen::Matrix<double, 4, 5> H;
  H.setZero();
  H(0, 0) = 1;
  H(1, 1) = 1;
  H(2, 2) = 1;
  H(3, 3) = 1;

  Eigen::Vector4d y = z - z_pred;
  y(3) = NormalizeAngle(y(3));

  // ===== 动态调整yaw观测噪声 =====
  Eigen::Matrix4d R_dynamic = R_;
  double speed = measurement.speed;

  if (speed < 0.5) {
    // 极低速：几乎不信任yaw观测
    R_dynamic(3, 3) = 100.0;
  } else if (speed < 2.0) {
    // 低速：大幅增加yaw噪声
    R_dynamic(3, 3) = R_(3, 3) * (4.0 / (speed * speed));
  } else if (speed < 5.0) {
    // 中速：适度增加
    R_dynamic(3, 3) = R_(3, 3) * (2.0 / speed);
  }
  // 高速：使用默认R_(3,3)

  Eigen::Matrix4d S = H * P * H.transpose() + R_dynamic;
  Eigen::Matrix<double, 5, 4> K = P * H.transpose() * S.inverse();

  Eigen::Matrix<double, 5, 1> x_vec;
  x_vec << state.utm_x, state.utm_y,
           state.speed, state.utm_yaw, state.yaw_rate;
  x_vec = x_vec + K * y;

  state.utm_x = x_vec(0);
  state.utm_y = x_vec(1);
  state.speed = std::max(0.0, x_vec(2));
  state.utm_yaw = NormalizeAngle(x_vec(3));

  Eigen::Matrix<double, 5, 5> I;
  I.setIdentity();
  P = (I - K * H) * P;

  /* if (P.rows() != 5 || P.cols() != 5) {
    P = Eigen::MatrixXd::Identity(5, 5) * 10.0;
  }

  // 尝试从位置历史获取更稳定的航向角
  double position_yaw = measurement.utm_yaw;
  double position_yaw_confidence = 0.0;
  bool has_position_yaw = EstimateYawFromPosition(
      track, position_yaw, position_yaw_confidence);

  // 决定使用哪个航向角作为观测
  double obs_yaw;
  double yaw_noise;

  if (has_position_yaw && measurement.speed > 0.5) {
    // 融合速度航向和位置航向
    double vel_yaw = measurement.utm_yaw;

    // 检查两者是否一s致（差距不大说明都可靠）
    double yaw_diff = std::abs(NormalizeAngle(vel_yaw - position_yaw));

    if (yaw_diff < 0.3) {
      // 两者一致，使用位置航向（更稳定）
      obs_yaw = position_yaw;
      yaw_noise = R_(3, 3) * (1.0 - 0.5 * position_yaw_confidence);
    } else if (yaw_diff < 1.0) {
      // 差异中等，加权融合
      double w_pos = position_yaw_confidence * 0.6;
      double w_vel = 1.0 - w_pos;
      // 圆形加权平均
      double sin_avg = w_vel * std::sin(vel_yaw) + w_pos * std::sin(position_yaw);
      double cos_avg = w_vel * std::cos(vel_yaw) + w_pos * std::cos(position_yaw);
      obs_yaw = std::atan2(sin_avg, cos_avg);
      yaw_noise = R_(3, 3);
    } else {
      // 差异太大，可能目标在横向移动或数据异常，用速度方向
      obs_yaw = vel_yaw;
      yaw_noise = R_(3, 3) * 2.0;  // 增大噪声
    }
  } else {
    // 没有位置航向或速度太低
    obs_yaw = measurement.utm_yaw;
    yaw_noise = R_(3, 3);
  }

  // 构造观测向量
  Eigen::Vector4d z;
  z << measurement.utm_x, measurement.utm_y, measurement.speed, obs_yaw;

  Eigen::Vector4d z_pred;
  z_pred << state.utm_x, state.utm_y, state.speed, state.utm_yaw;

  Eigen::Matrix<double, 4, 5> H;
  H.setZero();
  H(0, 0) = 1;
  H(1, 1) = 1;
  H(2, 2) = 1;
  H(3, 3) = 1;

  Eigen::Vector4d y = z - z_pred;
  y(3) = NormalizeAngle(y(3));

  Eigen::Matrix4d S = H * P * H.transpose() + R_;

  Eigen::Matrix<double, 5, 4> K = P * H.transpose() * S.inverse();

  Eigen::Matrix<double, 5, 1> x_vec;
  x_vec << state.utm_x, state.utm_y,
           state.speed, state.utm_yaw, state.yaw_rate;
  x_vec = x_vec + K * y;

  state.utm_x = x_vec(0);
  state.utm_y = x_vec(1);
  state.speed = std::max(0.0, x_vec(2));
  state.utm_yaw = NormalizeAngle(x_vec(3));

  Eigen::Matrix<double, 5, 5> I;
  I.setIdentity();
  P = (I - K * H) * P; */
}

double ObstacleContainer::EstimateYawRateFromHistory(
    const data::ObstacleTrackInfo& track) {
  const auto& history = track.utm_history;

  if (history.size() < 4) {
    return 0.0;
  }

  std::vector<std::pair<double, double>> estimates;

  // 基线5帧（最稳定）
  if (history.size() >= 6) {
    size_t i1 = history.size() - 6;
    size_t i2 = history.size() - 1;
    double dt_h = static_cast<double>(
        history[i2].timestamp - history[i1].timestamp) / 1e9;
    if (dt_h > 0.2 && dt_h < 2.0) {
      double dyaw = NormalizeAngle(
          history[i2].utm_yaw - history[i1].utm_yaw);
      estimates.push_back({dyaw / dt_h, 1.0});
    }
  }

  // 基线3帧（响应快）
  if (history.size() >= 4) {
    size_t i1 = history.size() - 4;
    size_t i2 = history.size() - 1;
    double dt_h = static_cast<double>(
        history[i2].timestamp - history[i1].timestamp) / 1e9;
    if (dt_h > 0.1 && dt_h < 1.0) {
      double dyaw = NormalizeAngle(
          history[i2].utm_yaw - history[i1].utm_yaw);
      estimates.push_back({dyaw / dt_h, 0.7});
    }
  }

  // 基线8帧（超稳定）
  if (history.size() >= 9) {
    size_t i1 = history.size() - 9;
    size_t i2 = history.size() - 1;
    double dt_h = static_cast<double>(
        history[i2].timestamp - history[i1].timestamp) / 1e9;
    if (dt_h > 0.3 && dt_h < 3.0) {
      double dyaw = NormalizeAngle(
          history[i2].utm_yaw - history[i1].utm_yaw);
      estimates.push_back({dyaw / dt_h, 1.2});
    }
  }

  if (estimates.empty()) {
    return 0.0;
  }

  double sum_w = 0.0;
  double sum_wr = 0.0;
  for (const auto& e : estimates) {
    sum_wr += e.first * e.second;
    sum_w += e.second;
  }
  double result = sum_wr / sum_w;

  if (std::abs(result) < 0.008) {
    return 0.0;
  }

  double max_yr = estimator_config_->max_yaw_rate();
  return std::max(-max_yr, std::min(max_yr, result));

  // if (history.size() < 8) {
  //   return 0.0;
  // }

  // int window_size = estimator_config_->yaw_rate_window_size();
  // std::vector<double> yaw_rates;

  // size_t start_idx = history.size() > static_cast<size_t>(window_size)
  //                        ? history.size() - window_size
  //                        : 0;

  // for (size_t i = start_idx + 1; i < history.size(); ++i) {
  //   double dt_hist = static_cast<double>(
  //       history[i].timestamp - history[i - 1].timestamp) / 1e9;
  //   if (dt_hist > 0.05 && dt_hist < 0.5) {
  //     double dyaw = NormalizeAngle(
  //         history[i].utm_yaw - history[i - 1].utm_yaw);
  //     yaw_rates.push_back(dyaw / dt_hist);
  //   }
  // }

  // if (yaw_rates.empty()) {
  //   return 0.0;
  // }

  // // 中值滤波
  // std::sort(yaw_rates.begin(), yaw_rates.end());
  // size_t mid = yaw_rates.size() / 2;
  // double median_yaw_rate;

  // if (yaw_rates.size() % 2 == 0 && yaw_rates.size() >= 2) {
  //   median_yaw_rate = (yaw_rates[mid - 1] + yaw_rates[mid]) / 2.0;
  // } else {
  //   median_yaw_rate = yaw_rates[mid];
  // }

  // // 去除离群值后求均值（更稳定）
  // double threshold = std::max(0.1, std::abs(median_yaw_rate) * 2.0);
  // double sum = 0.0;
  // int count = 0;
  // for (double yr : yaw_rates) {
  //   if (std::abs(yr - median_yaw_rate) < threshold) {
  //     sum += yr;
  //     count++;
  //   }
  // }

  // double result = (count > 0) ? sum / count : median_yaw_rate;

  // // 死区
  // if (std::abs(result) < 0.01) {
  //   return 0.0;
  // }

  // double max_yaw_rate = estimator_config_->max_yaw_rate();
  // if (result > max_yaw_rate) result = max_yaw_rate;
  // if (result < -max_yaw_rate) result = -max_yaw_rate;

  // return result;
}

double ObstacleContainer::NormalizeAngle(double angle) {
  while (angle > M_PI) angle -= 2.0 * M_PI;
  while (angle < -M_PI) angle += 2.0 * M_PI;
  return angle;
}

/**
 * @brief 从UTM位置历史序列估计航向角
 * @detail 使用间隔N帧的位置差分计算，比单帧速度方向更稳定
 * @param track 障碍物跟踪信息
 * @param[out] position_yaw 从位置推导的航向角
 * @param[out] confidence 置信度 (0~1)
 * @return 是否成功计算
 */
bool ObstacleContainer::EstimateYawFromPosition(
    const data::ObstacleTrackInfo& track,
    double& position_yaw,
    double& confidence) {

  const auto& history = track.utm_history;

  // 至少需要2帧
  if (history.size() < 2) {
    return false;
  }

  // 策略：使用多个不同间隔的位置差分，加权平均
  // 间隔越大越稳定但响应越慢

  std::vector<std::pair<double, double>> yaw_weight_pairs;  // (yaw, weight)

  // 间隔1帧（响应快，噪声大）
  {
    const auto& p1 = history[history.size() - 2];
    const auto& p2 = history[history.size() - 1];
    double dx = p2.utm_x - p1.utm_x;
    double dy = p2.utm_y - p1.utm_y;
    double dist = std::sqrt(dx * dx + dy * dy);
    if (dist > 0.05) {  // 至少5cm位移才可靠
      double yaw = std::atan2(dy, dx);
      double w = std::min(1.0, dist / 0.5);  // 位移越大权重越高
      yaw_weight_pairs.push_back({yaw, w * 0.3});
    }
  }

  // 间隔3帧
  if (history.size() >= 4) {
    const auto& p1 = history[history.size() - 4];
    const auto& p2 = history[history.size() - 1];
    double dx = p2.utm_x - p1.utm_x;
    double dy = p2.utm_y - p1.utm_y;
    double dist = std::sqrt(dx * dx + dy * dy);
    if (dist > 0.1) {
      double yaw = std::atan2(dy, dx);
      double w = std::min(1.0, dist / 1.0);
      yaw_weight_pairs.push_back({yaw, w * 0.5});
    }
  }

  // 间隔5帧（最稳定）
  if (history.size() >= 6) {
    const auto& p1 = history[history.size() - 6];
    const auto& p2 = history[history.size() - 1];
    double dx = p2.utm_x - p1.utm_x;
    double dy = p2.utm_y - p1.utm_y;
    double dist = std::sqrt(dx * dx + dy * dy);
    if (dist > 0.2) {
      double yaw = std::atan2(dy, dx);
      double w = std::min(1.0, dist / 1.5);
      yaw_weight_pairs.push_back({yaw, w * 1.0});
    }
  }

  if (yaw_weight_pairs.empty()) {
    return false;
  }

  // 加权圆形平均（处理角度环绕）
  double sum_sin = 0.0;
  double sum_cos = 0.0;
  double total_weight = 0.0;

  for (const auto& pair : yaw_weight_pairs) {
    sum_sin += pair.second * std::sin(pair.first);
    sum_cos += pair.second * std::cos(pair.first);
    total_weight += pair.second;
  }

  if (total_weight < 1e-6) {
    return false;
  }

  position_yaw = std::atan2(sum_sin / total_weight, sum_cos / total_weight);
  confidence = std::min(1.0, total_weight / 1.5);

  return true;
}

/**
 * @brief 从位置推导的航向角序列估计角速度
 * @detail 比直接用速度方向差分更稳定
*/
double ObstacleContainer::EstimateYawRateFromPositionHistory(
    const data::ObstacleTrackInfo& track) {

  const auto& history = track.utm_history;

  if (history.size() < 5) {
    return 0.0;
  }

  // 用间隔3帧的位置差分计算航向角序列
  std::vector<std::pair<double, double>> yaw_time_pairs;  // (yaw, time)

  for (size_t i = 3; i < history.size(); ++i) {
    const auto& p_prev = history[i - 3];
    const auto& p_curr = history[i];

    double dx = p_curr.utm_x - p_prev.utm_x;
    double dy = p_curr.utm_y - p_prev.utm_y;
    double dist = std::sqrt(dx * dx + dy * dy);

    if (dist > 0.15) {  // 有足够位移
      double yaw = std::atan2(dy, dx);
      double t = static_cast<double>(p_curr.timestamp) / 1e9;
      yaw_time_pairs.push_back({yaw, t});
    }
  }

  if (yaw_time_pairs.size() < 2) {
    return 0.0;
  }

  // 从航向角序列计算角速度
  std::vector<double> yaw_rates;
  for (size_t i = 1; i < yaw_time_pairs.size(); ++i) {
    double dt = yaw_time_pairs[i].second - yaw_time_pairs[i - 1].second;
    if (dt > 0.05 && dt < 1.0) {
      double dyaw = NormalizeAngle(
          yaw_time_pairs[i].first - yaw_time_pairs[i - 1].first);
      yaw_rates.push_back(dyaw / dt);
    }
  }

  if (yaw_rates.empty()) {
    return 0.0;
  }

  // 中值滤波
  std::sort(yaw_rates.begin(), yaw_rates.end());
  size_t mid = yaw_rates.size() / 2;
  double median = (yaw_rates.size() % 2 == 0 && yaw_rates.size() >= 2)
                      ? (yaw_rates[mid - 1] + yaw_rates[mid]) / 2.0
                      : yaw_rates[mid];

  double max_yr = estimator_config_->max_yaw_rate();
  return std::max(-max_yr, std::min(max_yr, median));
}

void ObstacleContainer::SetMapData(
    const data::Sections& sections,
    const data::Sections& complete_sections) {
  map_query_.SetMapData(sections, complete_sections);
}

}  // namespace contain
}  // namespace prediction
}  // namespace TK
