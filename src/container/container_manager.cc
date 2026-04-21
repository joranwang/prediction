// Copyright 2021, TK Inc. All rights reserved

#include "container_manager.h"
#include "../util/coordinate.h"

namespace TK {
namespace prediction {
namespace contain {

bool ContainerManager::Init() {
  map_info_container_ = std::make_unique<MapInfoContainer>();
  obstacle_container_ = std::make_unique<ObstacleContainer>();
  out_of_map_obstacle_container_ = std::make_unique<ObstacleContainer>();

  if (!map_info_container_ || !obstacle_container_ ||
      !out_of_map_obstacle_container_) {
    return false;
  }

  // Curve模式下初始化EKF
  obstacle_container_->InitEKF();
  out_of_map_obstacle_container_->InitEKF();

  // auto config = tpnc::Singleton<PredictionParam>::GetInstance();
  // const std::string& predictor_type = config->predictor_name();
  // predictor_name_ = predictor_type;
  // if (config->predictor_name() == "Curve") {
  //   obstacle_container_->InitEKF();
  //   out_of_map_obstacle_container_->InitEKF();
  // }

  return true;
}

tpnc::Status ContainerManager::Contain(data::Frame& frame,
                                       data::PredictionResult& result) {

  auto config = tpnc::Singleton<PredictionParam>::GetInstance();

  // 每帧设置地图数据到obstacle_container
  obstacle_container_->SetMapData(
      frame.sections(), frame.complete_sections());
  out_of_map_obstacle_container_->SetMapData(
      frame.sections(), frame.complete_sections());

  tpnc::Status status;
  if (config->scenario_name() == "junction") {
    last_scenario_type_ = "junction";
    status = BuildObjsJunctionScenarioFeatures(frame, result);
  } else {
    if (last_scenario_type_ == "junction") {
      obstacle_container_->ClearTracks();
      out_of_map_obstacle_container_->ClearTracks();
    }
    status = BuildObjsCruiseScenarioFeatures(frame, result);
    last_scenario_type_ = "normal";
  }

  if (status != tpnc::Status::OK()) {
    return status;
  }

  // Curve模式下执行EKF状态估计
  // const std::string& predictor_type = config->predictor_name();
  // if (predictor_name_ != predictor_type) {
  //   predictor_name_ = predictor_type;
  //   obstacle_container_->InitEKF();
  //   out_of_map_obstacle_container_->InitEKF();
  //   TK_LOG_DEBUG << "Predictor Changed. ContainerManager: EKF initialized for " << predictor_name_;
  // }

  if (config->predictor_name() == "Curve") {
    // 确保EKF已初始化
    if (!obstacle_container_->IsEKFInitialized()) {
      obstacle_container_->InitEKF();
    }
    // 确保EKF已初始化
    if (!out_of_map_obstacle_container_->IsEKFInitialized()) {
      out_of_map_obstacle_container_->InitEKF();
    }
    ProcessAllObstacleStates(frame, result);
    // 清理不再活跃的tracks
    obstacle_container_->CleanupStaleTracksAndResetObserved();
    out_of_map_obstacle_container_->CleanupStaleTracksAndResetObserved();
  } 

  return tpnc::Status::OK();
}

tpnc::Status ContainerManager::BuildObjsJunctionScenarioFeatures(
    data::Frame& frame, data::PredictionResult& result) {
  auto config = tpnc::Singleton<PredictionParam>::GetInstance();
  if (config->evaluator_name() == "Cost") {
    if (last_scenario_type_ == "junction") {
      obstacle_container_->ClearSelectedObjList();
    }
    obstacle_container_->SetRawPredictionResult(frame.obstacles(), result);
    return tpnc::Status::OK();
  } else if (config->evaluator_name() == "HeadingJunction") {
    for (const auto& raw_obj : frame.obstacles()) {
      data::JunctionFeature feature;
      tport::Point2D xy_v = raw_obj.xy_velocity();
      util::Coordinate::TransformVelocityVehicleToUtmCoord2D(
          frame.vehicle().head_utm_yaw(), xy_v);
      feature.set_xy_velocity(xy_v);
      obstacle_container_->SaveJunctionHistoryFeature(raw_obj, feature);
    }
    obstacle_container_->UpdatePredictObjList();
    obstacle_container_->SetPredictionResult(result);
    return tpnc::Status::OK();
  }

  // map_topo
  data::Sections junction_predecessors;
  data::Sections junction_successors;
  data::Sections intersection_core_sections;
  // 把路口所有前继和后继找出来
  if (!map_info_container_->GetJunctionCoreSections(
          frame.sections(), frame.complete_sections(), junction_predecessors,
          junction_successors, intersection_core_sections)) {
    TK_LOG_ERROR << "GetJunctionCoreSections Failed ";
    return tpnc::Status(tpnc::ErrorCode::PREDICTION_HISTORY_PROCESS_FAILED,
                        "GetJunctionCoreSections failed");
  };
  frame.set_junction_successors(junction_successors);
  frame.set_junction_predecessors(junction_predecessors);
  frame.set_intersection_core_sections(intersection_core_sections);
  tport::Contour2D intersection;
  GetBoundary(intersection_core_sections, intersection);
  frame.set_intersection(intersection);
  for (const auto& raw_obj : frame.obstacles()) {
    // 过滤掉已经在后继的障碍物
    /// TODO: filter fix
    tport::Contour2D obj_pose;
    obj_pose.emplace_back(raw_obj.xy_center());
    bool is_crossing = util::GjkCheck(intersection, obj_pose);
    if (!is_crossing) {
      continue;
    }
    data::JunctionFeature feature;
    int junction_predecessor_id = -1;
    if (IsObjinJunctionPredecessor(raw_obj, junction_predecessors, true,
                                   junction_predecessor_id)) {
      feature.set_junction_predecessor_id(junction_predecessor_id);
    }
    tport::Point2D xy_v = raw_obj.xy_velocity();
    util::Coordinate::TransformVelocityVehicleToUtmCoord2D(
        frame.vehicle().head_utm_yaw(), xy_v);
    feature.set_xy_velocity(xy_v);
    tport::Point2D xy = raw_obj.xy_center();
    tutil::TransformUtm::TransformVehicleToUtmCoord2D(
        frame.vehicle().head_utm_x(), frame.vehicle().head_utm_y(),
        frame.vehicle().head_utm_yaw(), xy);
    feature.set_xy_center(xy);
    feature.set_speed(std::sqrt(std::pow(raw_obj.xy_velocity().x(), 2) +
                                std::pow(raw_obj.xy_velocity().y(), 2)));
    obstacle_container_->SaveJunctionHistoryFeature(raw_obj, feature);
  }
  obstacle_container_->UpdatePredictObjList();
  obstacle_container_->SetPredictionResult(result);
  return tpnc::Status::OK();

  // 以下是地图参考线的方法，暂时先不用
  //   if (frame.junction_reference_line().empty()) {
  //     LOG(INFO) << "junction_reference_line is empty";
  //     return tpnc::Status::OK();
  //   }
  //
  //   for (auto& obj_ref : frame.junction_reference_line()) {
  //     //    if (obj_ref.second.empty()) {
  //     //      //没进入交叉口的或者没被查询到的障碍物执行Cruise
  //     //      data::Lane ref_line;
  //     //      GetCruiseCurRefLine(frame, ref_line);
  //     //      BuildObjCruiseScenarioFeatures(frame, obj_ref.first, ref_line);
  //     //      continue;
  //     //    }
  //     //    LOG(INFO) << "Build_Junction_Scenario";
  //     if (!obstacle_container_->GetJunctionObjFeature(obj_ref.first,
  //                                                     obj_ref.second)) {
  //       continue;
  //     };
  //   }
  //   obstacle_container_->UpdatePredictObjList();
  //   obstacle_container_->SetPredictionResult(result);
  //   return tpnc::Status::OK();
}

tpnc::Status ContainerManager::BuildObjsCruiseScenarioFeatures(
    data::Frame& frame, data::PredictionResult& result) {
  // 1.筛选障碍物
  // 1.1 拼接本车周边预测范围的地图
  last_scenario_type_ = "normal";
  frame.mutable_junction_successors()->clear();
  data::Lane ref_line;
  GetCruiseCurRefLine(frame, ref_line);
  // 1.2 找出在这个地图内的障碍物
  for (const auto& obj : frame.obstacles()) {
    // TK_LOG_INFO << "frame.obstacle id:" << obj.id();
    BuildObjCruiseScenarioFeatures(frame, obj, ref_line);
  }
  // 更新预测障碍物列表
  obstacle_container_->UpdatePredictObjList();
  obstacle_container_->SetPredictionResult(result);
  //  TK_LOG_INFO << "map:";
  //  obstacle_container_->Debug();
  out_of_map_obstacle_container_->UpdatePredictObjList();
  out_of_map_obstacle_container_->SetPredictionResultOut(result);
  //  TK_LOG_INFO << "out map:";
  //  out_of_map_obstacle_container_->Debug();
  return tpnc::Status::OK();
}

void ContainerManager::GetCruiseCurRefLine(const data::Frame& frame,
                                           data::Lane& ref_line) {
  auto config = tpnc::Singleton<PredictionParam>::GetInstance();
  const auto& map_lanes = frame.cur_section().lanes();
  data::Lane current_lane;
  map_lanes.FindLaneFromId(current_lane, map_lanes.cur_lane_id());
  // 1.筛选障碍物
  // 1.1 拼接本车周边预测范围的地图
  ref_line.set_id(current_lane.id());
  size_t ref_idx = tutil::FindNearestPointIndexInVehicleCoord(current_lane);
  map_info_container_->GetForwardTargetLane(
      frame.sections(), current_lane, ref_idx,
      frame.sections().current_section_idx(),
      config->container_param().min_predict_distance(), ref_line);
  map_info_container_->GetBackwardTargetLane(
      frame.sections(), current_lane, ref_idx,
      frame.sections().current_section_idx(),
      config->container_param().min_predict_distance(), ref_line);
}

void ContainerManager::BuildObjCruiseScenarioFeatures(
    const data::Frame& frame, const tport::PredictionObstacle& obj,
    const data::Lane& ref_line) {
  data::Lane empty_lane;
  TK_LOG_INFO << obj.id() << ", Build_Cruise_Scenario";
  auto config = tpnc::Singleton<PredictionParam>::GetInstance();
  std::string obj_lane_id = "-1";
  if (!obstacle_container_->SelectCruisePredictObj(
          frame.cur_section().lanes(), obj, ref_line, obj_lane_id)) {
    out_of_map_obstacle_container_->DeleteObjFromList(obj.id());
    TK_LOG_INFO << obj.id() << ", SelectCruisePredictObj false";
    return;
  }
  if (obj_lane_id == "-1") {
    out_of_map_obstacle_container_->GetCruiseObjFeature(frame, obj, empty_lane,
                                                        0);
    TK_LOG_INFO << obj.id() << ", lane_id -1";
    return;
  }

  //  ————————筛选障碍物完成——————————

  // 2. 对筛选出的障碍物的当前车道做拼接,拼接长度为当前速度乘预测时间
  // 2.1 找到预测障碍物当前所在车道，以及对应的所在车道的idx
  data::Lane obj_match_lane;
  // 在当前section找最近
  if (!frame.cur_section().lanes().FindLaneFromId(obj_match_lane,
                                                  obj_lane_id)) {
    return;
  }
  if (config->project_type() == "port" &&
      static_cast<data::Lane::PortRegionType>(obj_match_lane.type()) ==
          data::Lane::PortRegionType::CROSS) {
    TK_LOG_DEBUG << "PortRegionType is CROSS";
    return;
  }
  int section_idx = frame.sections().current_section_idx();
  int obj_match_idx =
      tutil::FindNearestWayPointIndex(obj_match_lane, obj.xy_center()).first;
  // obj_match_idx obj匹配的车道上的最近点的index
  if (static_cast<int>(obj_match_idx) == obj_match_lane.size() - 1) {
    if (!obstacle_container_->GetPredictObjMatchLaneIdxBack(
            frame.sections(), obj.xy_center(),
            frame.sections().current_section_idx(), obj_match_lane,
            obj_match_idx, section_idx)) {
      TK_LOG_ERROR << "Cannot Find ObjMatchLaneBack!";
      obstacle_container_->DeleteObjFromList(obj.id());
      return;
    }
  } else if (static_cast<int>(obj_match_idx) == 0) {
    if (!obstacle_container_->GetPredictObjMatchLaneIdxFront(
            frame.sections(), obj.xy_center(),
            frame.sections().current_section_idx(), obj_match_lane,
            obj_match_idx, section_idx)) {
      TK_LOG_ERROR << "Cannot Find ObjMatchLaneFront!";
      obstacle_container_->DeleteObjFromList(obj.id());
      return;
    }
  }
  // ————————完成2.1————————————
  data::Lane obj_ref_lane;
  map_info_container_->GetForwardTargetLane(
      frame.sections(), obj_match_lane, obj_match_idx, section_idx,
      obj.velocity() * config->predictor_param().total_predict_time(),
      obj_ref_lane);
  obj_ref_lane.set_id(obj_match_lane.id());
  //  TK_LOG_INFO << "obj.id: " << obj.id();
  //  TK_LOG_INFO << "obj_ref_lane.id: " << obj_ref_lane.id();
  // ——————————完成2———————————
  // 3.将predict_obj的feature存储
  obstacle_container_->GetCruiseObjFeature(frame, obj, obj_ref_lane,
                                           section_idx);
  out_of_map_obstacle_container_->DeleteObjFromList(obj.id());
}

bool ContainerManager::IsObjinJunctionSuccessor(
    const tport::PredictionObstacle& raw_obj,
    const data::Sections& junction_successors) {
  auto config = tpnc::Singleton<PredictionParam>::GetInstance();
  for (const auto& section : junction_successors) {
    for (const auto& lane : section.lanes()) {
      auto idx = tutil::FindNearestWayPointIndex(lane, raw_obj.xy_center());
      if (idx.first > 0 && idx.second <= config->kLateralShift()) {
        return true;
      }
    }
  }
  return false;
}

bool ContainerManager::IsObjinJunctionPredecessor(
    const tport::PredictionObstacle& raw_obj,
    const data::Sections& junction_predecessors, bool find_predecessor,
    int& id) {
  auto config = tpnc::Singleton<PredictionParam>::GetInstance();
  const auto& predecessors = junction_predecessors;
  for (const auto& section : predecessors) {
    for (const auto& lane : section.lanes()) {
      auto idx = tutil::FindNearestWayPointIndex(lane, raw_obj.xy_center());
      const auto sl_pt =
          tutil::TransformFrenet::TransformToFrenet(lane, raw_obj.xy_center());
      if ((idx.first < lane.size() - 1 &&
           std::abs(sl_pt.l()) <= config->kLateralShift()) ||
          (idx.first == lane.size() - 1 && idx.second < 0.6)) {
        if (find_predecessor) {
          id = section.id();
        }
        return true;
      }
    }
  }
  return false;
}

void ContainerManager::UpdateOptionalJunctionSuccessors(
    const tport::PredictionObstacle& raw_obj,
    data::Sections& junction_predecessors,
    data::Sections& junction_successors) {}

void ContainerManager::GetBoundary(
    const data::Sections& intersection_core_sections,
    tport::Contour2D& intersection) {
  tport::Point2D boundary_pt;
  double s = 10.0;
  for (auto section : intersection_core_sections) {
    for (auto lane : section.lanes()) {
      boundary_pt.set_x(lane.back().x() +
                        s * cos(tutil::NormalizeAngle(lane.back().theta())));
      boundary_pt.set_y(lane.back().y() +
                        s * sin(tutil::NormalizeAngle(lane.back().theta())));
      intersection.emplace_back(boundary_pt);
      boundary_pt.set_x(lane.front().x() -
                        s * cos(tutil::NormalizeAngle(lane.front().theta())));
      boundary_pt.set_y(lane.front().y() -
                        s * sin(tutil::NormalizeAngle(lane.front().theta())));
      intersection.emplace_back(boundary_pt);
      //      for (auto pt : lane) {
      //        boundary_pt.set_x(pt.x());
      //        boundary_pt.set_y(pt.y());
      //        intersection.emplace_back(boundary_pt);
      //      }
      // TK_LOG_INFO << "lane heading:" << lane.back().theta();
    }
  }
}

void ContainerManager::ProcessAllObstacleStates(data::Frame& frame, data::PredictionResult& result) {
  const auto& vehicle = frame.vehicle();
  uint64_t timestamp = frame.timestamp();

  if (timestamp == 0) {
    TK_LOG_WARN << "Invalid timestamp, skip state estimation";
    return;
  }

  for (auto& obstacle : *result.mutable_predict_obstacles()) {
    data::ObstacleStateUtm filtered_state;
    bool has_enough_history = false;
    TK_LOG_DEBUG << obstacle.id() << " veh : " << obstacle.xy_center().x() << " , " << obstacle.xy_center().y() << " , " << obstacle.xy_velocity().x() << " , " << obstacle.xy_velocity().y();

    bool success = obstacle_container_->ProcessStateEstimation(
        obstacle.id(), timestamp,
        vehicle.head_utm_x(), vehicle.head_utm_y(), vehicle.head_utm_yaw(),
        obstacle.xy_center().x(), obstacle.xy_center().y(),
        obstacle.xy_velocity().x(), obstacle.xy_velocity().y(),
        filtered_state, has_enough_history);
    
    if (success) {
      obstacle.set_filtered_utm_state(filtered_state);
    }
    // 无论成功与否，都要设置history标志和标记观测
    obstacle.set_has_enough_history(has_enough_history);
    obstacle_container_->MarkObserved(obstacle.id());
  }

  for (auto& obstacle : *result.mutable_predict_out_of_map_obstacles()) {
    data::ObstacleStateUtm filtered_state;
    bool has_enough_history = false;

    bool success = out_of_map_obstacle_container_->ProcessStateEstimation(
        obstacle.id(), timestamp,
        vehicle.head_utm_x(), vehicle.head_utm_y(), vehicle.head_utm_yaw(),
        obstacle.xy_center().x(), obstacle.xy_center().y(),
        obstacle.xy_velocity().x(), obstacle.xy_velocity().y(),
        filtered_state, has_enough_history);

    if (success) {
      obstacle.set_filtered_utm_state(filtered_state);
    }
    // 无论成功与否，都要设置history标志和标记观测
    obstacle.set_has_enough_history(has_enough_history);
    out_of_map_obstacle_container_->MarkObserved(obstacle.id());
    TK_LOG_DEBUG << obstacle.id() << ": EKF Processed " << " with " << success;
  }
}

void ContainerManager::Reset() {
  obstacle_container_->ClearAll();
  out_of_map_obstacle_container_->ClearAll();
  last_scenario_type_ = "normal";
}

}  // namespace contain
}  // namespace prediction
}  // namespace TK
