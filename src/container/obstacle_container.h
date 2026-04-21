// Copyright 2021, TK Inc. All rights reserved

#ifndef TK_PREDICTION_CONTAINER_OBSTACLE_CONTAINER_H_
#define TK_PREDICTION_CONTAINER_OBSTACLE_CONTAINER_H_

#include <deque>
#include <unordered_map>
#include <set>
#include <Eigen/Dense>
#include "../config.h"
#include "../data/frame.h"
#include "../data/prediction_obstacle.h"
#include "container.h"

namespace TK {
namespace prediction {
namespace contain {

class ObstacleContainer : public Container {
 public:
  ObstacleContainer();
  virtual ~ObstacleContainer() = default;

  bool SelectCruisePredictObj(const data::Lanes& cur_section_lanes,
                              const tport::PredictionObstacle& obj,
                              const data::Lane& ref_line,
                              std::string& obj_lane_id);

  bool GetPredictObjMatchLaneIdxBack(const data::Sections& sections,
                                     const tport::Point2D& obj_center,
                                     int cur_section_idx,
                                     data::Lane& match_lane,
                                     int& match_lane_idx, int& section_idx);

  bool GetPredictObjMatchLaneIdxFront(const data::Sections& sections,
                                      const tport::Point2D& obj_center,
                                      int cur_section_idx,
                                      data::Lane& match_lane,
                                      int& match_lane_idx, int& section_idx);

  bool GetCruiseObjFeature(const data::Frame& frame,
                           const tport::PredictionObstacle& obj,
                           const data::Lane& obj_ref_lane, int section_idx);

  bool GetJunctionObjFeature(const tport::PredictionObstacle& obj,
                             const std::vector<data::Lane>& junction_ref_lanes);

  void UpdatePredictObjList();
  void SetPredictionResult(data::PredictionResult& prediction_result);
  void SetPredictionResultOut(data::PredictionResult& prediction_result);
  void SetRawPredictionResult(const tport::PredictionObstacles& raw_objs,
                              data::PredictionResult& prediction_result);
  void SaveJunctionHistoryFeature(const tport::PredictionObstacle& obj,
                                  const data::JunctionFeature& feature);
  void DeleteObjFromList(int obj_id);
  void ClearSelectedObjList();
  void ClearTracks();
  void ClearAll();
  void CleanupStaleTracksAndResetObserved();
  void Debug();
  bool EkfInitialized() {return ekf_initialized_;};

  // ========== Curve模式EKF相关 ==========
  /* @brief 处理障碍物EKF状态估计（仅Curve模式调用）*/
  bool ProcessStateEstimation(int obstacle_id,
                              uint64_t timestamp,
                              double ego_utm_x, double ego_utm_y,
                              double ego_utm_yaw,
                              double obs_local_x, double obs_local_y,
                              double obs_local_vx, double obs_local_vy,
                              data::ObstacleStateUtm& filtered_state,
                              bool& has_enough_history);

  void MarkObserved(int obstacle_id);
  /* @brief 初始化EKF矩阵（仅Curve模式调用）*/
  bool IsEKFInitialized() const { return ekf_initialized_;};
  void InitEKF();

 private:
  void SaveCruiseHistoryFeature(const tport::PredictionObstacle& obj,
                                const data::CruiseFeature& feature);

  void DeleteJunctionHistoryFeature(const tport::PredictionObstacle& obj,
                                    const data::JunctionFeature& feature);

  // ========== EKF相关私有方法 ==========
  void EKFPredict(data::ObstacleTrackInfo& track, double dt);
  void EKFUpdate(data::ObstacleTrackInfo& track,
                 const data::ObstacleStateUtmFull& measurement);
  double EstimateYawRateFromHistory(const data::ObstacleTrackInfo& track);
  bool EstimateYawFromPosition(const data::ObstacleTrackInfo& track, double& position_yaw, double& confidence);
  double EstimateYawRateFromPositionHistory(const data::ObstacleTrackInfo& track);

  double NormalizeAngle(double angle);
  data::ObstacleTrackInfo& GetOrCreateTrack(int obstacle_id);

  /* @brief 设置当前帧地图数据（每帧调用一次）*/
  void SetMapData(const data::Sections& sections,
                  const data::Sections& complete_sections);

  /* @brief 获取地图查询器（供predictor使用）*/
  const util::MapQuery& GetMapQuery() const { return map_query_; }

 private:
  // 原有：障碍物列表（Straight和Curve都用）
  data::PredictionObstacles selected_obstacles_;

  // Curve模式专用：EKF跟踪信息
  std::unordered_map<int, data::ObstacleTrackInfo> tracks_;
  std::set<int> current_frame_observed_ids_;

  // EKF矩阵
  Eigen::Matrix<double, 5, 5> Q_;
  Eigen::Matrix<double, 4, 4> R_;
  const StateEstimatorParam* estimator_config_ = nullptr;
  bool ekf_initialized_ = false;

  util::MapQuery map_query_;
};

}  // namespace contain
}  // namespace prediction
}  // namespace TK

#endif  // TK_PREDICTION_CONTAINER_OBSTACLE_CONTAINER_H_
