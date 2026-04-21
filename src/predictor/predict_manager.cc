// Copyright 2021, TK Inc. All rights reserved

#include "predict_manager.h"
#include "straight_predictor.h"
#include "curve_predictor.h"

namespace TK {
namespace prediction {
namespace predict {

bool PredictorManager::Init() {
  auto config = tpnc::Singleton<PredictionParam>::GetInstance();
  predictor_config_ = &config->predictor_param();
  const std::string& predictor_type = config->predictor_name();
  predictor_name_ = predictor_type;
  
  // 创建主预测器
  predictor_ =
      tpnc::Factory<Predictor>::GetInstance().GetClassByName(predictor_type);
  if (predictor_ == nullptr) {
    TK_LOG_ERROR << "Failed to create predictor: " << predictor_type;
    return false;
  }
  predictor_->Init();
  TK_LOG_INFO << "Primary predictor created: " << predictor_type;
  
  // 始终创建直线预测器作为回退（当主预测器为Curve时需要）
  if (predictor_type == "Curve") {
    straight_fallback_ =
        tpnc::Factory<Predictor>::GetInstance().GetClassByName("Straight");
    if (straight_fallback_) {
      straight_fallback_->Init();
      TK_LOG_INFO << "Straight fallback predictor created";
    } else {
      TK_LOG_WARN << "Failed to create Straight fallback predictor";
    }
  }
  
  return true;
}

tpnc::Status PredictorManager::Predict(data::Frame& frame,
                                       data::PredictionResult& result) {
  // 确保配置已加载
  auto config = tpnc::Singleton<PredictionParam>::GetInstance();
  if (!predictor_config_) {
    predictor_config_ = &config->predictor_param();
  }
  // 检查是否需要切换预测器
  const std::string& predictor_type = config->predictor_name();
  if (predictor_name_ != predictor_type) {
    LOG_INFO << "Switching predictor from " << predictor_name_ 
             << " to " << predictor_type;
    predictor_name_ = predictor_type;
    predictor_ =
        tpnc::Factory<Predictor>::GetInstance().GetClassByName(predictor_type);
    if (predictor_) {
      predictor_->Init();
    } else {
      TK_LOG_ERROR << "Failed to create predictor: " << predictor_type;
      return tpnc::Status(tpnc::ErrorCode::PREDICTION_OTHERS,
                          "Failed to create predictor");
    }
    
    // Curve模式下确保有直线回退预测器
    if (predictor_type == "Curve" && !straight_fallback_) {
      straight_fallback_ =
          tpnc::Factory<Predictor>::GetInstance().GetClassByName("Straight");
      if (straight_fallback_) {
        straight_fallback_->Init();
      }
    }
  }

  // port项目特殊处理（原有逻辑）
  if (config->project_type() == "port" && config->scenario_name() == "normal") {
    data::PredictionObstacles addition_objs;
    for (const auto& raw_obj : frame.obstacles()) {
      auto it = std::find_if(result.predict_obstacles().begin(),
                             result.predict_obstacles().end(),
                             [raw_obj](const data::PredictionObstacle& obj) {
                               return raw_obj.id() == obj.id();
                             });
      if (it != result.predict_obstacles().end())
        continue;
      if (raw_obj.xy_center().x() < 0 || raw_obj.xy_center().y() > 0)
        continue;
      data::PredictionObstacle temp_obj;
      temp_obj.set_id(raw_obj.id());
      temp_obj.set_is_predict_obj(true);
      temp_obj.set_intent_valid(false);
      temp_obj.set_xy_velocity(raw_obj.xy_velocity());
      temp_obj.set_xy_center(raw_obj.xy_center());
      addition_objs.emplace_back(temp_obj);
    }
    result.mutable_predict_obstacles()->insert(
        result.predict_obstacles().end(),
        addition_objs.begin(),
        addition_objs.end());
  }

  // 处理地图内障碍物
  for (auto& obstacle : *result.mutable_predict_obstacles()) {
    tpnc::Status status;
    
    if (predictor_name_ == "Curve") {
      // Curve模式：根据障碍物状态选择预测器
      std::string selected = SelectPredictorForObstacle(frame, obstacle);
      
      if (selected == "Curve") {
        status = predictor_->Predict(frame, obstacle);
        // Curve失败时回退到Straight
        if (status != tpnc::Status::OK()) {
          TK_LOG_WARN << "CurvePredictor failed for obstacle " << obstacle.id()
                   << ", fallback to Straight";
          status = StraightFallbackPredict(frame, obstacle);
        }
      } else {
        // 选择了Straight
        status = StraightFallbackPredict(frame, obstacle);
      }
    } else {
      // Straight模式：直接使用
      status = predictor_->Predict(frame, obstacle);
    }

    if (status != tpnc::Status::OK()) {
      TK_LOG_ERROR << "Prediction failed for obstacle " << obstacle.id();
      // 不返回错误，继续处理其他障碍物
      continue;
    }
  }

  // 处理地图外障碍物
  for (auto& obstacle : *result.mutable_predict_out_of_map_obstacles()) {
    tpnc::Status status;
    
    if (predictor_name_ == "Curve") {
      status = predictor_->Predict(frame, obstacle);
      if (status != tpnc::Status::OK()) {
        status = StraightFallbackPredict(frame, obstacle);
      }
    } else {
      status = predictor_->Predict(frame, obstacle);
    }
    
    if (status != tpnc::Status::OK()) {
      TK_LOG_ERROR << "Out-of-map prediction failed for obstacle " << obstacle.id();
      continue;
    }
  }
  
  return tpnc::Status::OK();
}

std::string PredictorManager::SelectPredictorForObstacle(
    const data::Frame& frame,
    const data::PredictionObstacle& obstacle) {
  
  auto config = tpnc::Singleton<PredictionParam>::GetInstance();
  
  // 1. 没有滤波状态 → 使用Straight
  if (!obstacle.has_filtered_state()) {
    return "Straight";
  }
  
  // 2. 路口场景 → 使用Curve
  if (config->scenario_name() == "junction") {
    return "Curve";
  }
  
  // 3. 意图为左转/右转 → 使用Curve
  if (obstacle.intent_valid() && (obstacle.intent() == 1 || obstacle.intent() == 2)) {
    return "Curve";
  }
  
  // 4. 角速度超过阈值 → 使用Curve
  double yaw_rate = std::abs(obstacle.filtered_utm_state().yaw_rate);
  if (yaw_rate > config->curve_predictor_param().yaw_rate_threshold()) {
    return "Curve";
  }
  
  // 5. 历史不足 → 使用Straight（Curve效果不好）
  if (!obstacle.has_enough_history()) {
    return "Straight";
  }
  
  // 6. 默认使用Curve（因为配置选择了Curve模式）
  return "Curve";
}

tpnc::Status PredictorManager::StraightFallbackPredict(
    const data::Frame& frame,
    data::PredictionObstacle& obstacle) {
  
  if (straight_fallback_) {
    return straight_fallback_->Predict(frame, obstacle);
  }
  
  // 如果连回退预测器都没有，做最简单的直线预测
  auto config = tpnc::Singleton<PredictionParam>::GetInstance();
  double predict_time = config->predictor_param().total_predict_time();
  constexpr double dt = 0.2;
  int num_steps = static_cast<int>(predict_time / dt);
  
  tport::Trajectory traj;
  traj.reserve(num_steps + 1);
  
  double x = obstacle.xy_center().x();
  double y = obstacle.xy_center().y();
  double vx = obstacle.xy_velocity().x();
  double vy = obstacle.xy_velocity().y();
  
  for (int i = 0; i <= num_steps; ++i) {
    tport::TrajectoryPoint pt;
    pt.set_x(x + vx * i * dt);
    pt.set_y(y + vy * i * dt);
    pt.set_relative_time(i * dt);
    if (i == 0) {
      pt.set_s(0.0);
    } else {
      double prev_s = traj.at(i - 1).s();
      double dis = tutil::TwoPointsDistance(traj.at(i - 1), pt);
      pt.set_s(prev_s + dis);
    }
    traj.emplace_back(pt);
  }
  
  obstacle.set_predict_traj_valid(true);
  obstacle.set_trajectory(traj);
  return tpnc::Status::OK();
}

void PredictorManager::Reset() {}

}  // namespace predict
}  // namespace prediction
}  // namespace TK