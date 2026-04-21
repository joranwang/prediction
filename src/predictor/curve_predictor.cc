#include "curve_predictor.h"
#include <cmath>

namespace TK {
namespace prediction {
namespace predict {

REGISTER(TK::prediction::predict, Predictor, Curve);

void CurvePredictor::Init() {
  auto config = tpnc::Singleton<PredictionParam>::GetInstance();
}

tpnc::Status CurvePredictor::Predict(const data::Frame& frame,
                                     data::PredictionObstacle& obstacle) {

  const auto& config = tpnc::Singleton<PredictionParam>::GetInstance();
  auto predictor_config = &config->predictor_param();
  auto curve_predictor_config = &config->curve_predictor_param();
  const auto& vehicle = frame.vehicle();
  double predict_time = predictor_config->total_predict_time();
  double wheelbase = curve_predictor_config->kWheelBase();
  double dt = curve_predictor_config->predict_time_step();

  if (dt <= 0.0) {
    dt = 0.1;
  }
  
  // 1. 检查是否有滤波后的UTM状态
  // 没有滤波状态，回退到直线预测
  if (!obstacle.has_filtered_state()) {
    TK_LOG_DEBUG << obstacle.id()  << " : no filtered state, degrade to linear";
    return PredictStraightFallback(
        frame, obstacle, predict_time, dt);
  }
  
  data::ObstacleStateUtm state = obstacle.filtered_utm_state();

  TK_LOG_DEBUG << "Predict obstacle " << obstacle.id()
            << " speed=" << state.speed
            << " yaw_rate=" << state.yaw_rate
            << " delta=" << (std::abs(state.speed) > 0.5
                ? std::atan(state.yaw_rate * wheelbase / state.speed)
                : 0.0);
  
  // 2. 速度过低，预测静止
  if (state.speed < curve_predictor_config->min_speed_threshold()) {
    TK_LOG_DEBUG << obstacle.id() << " : speed too low, degrade to stationary";
    return PredictStraightFallback(frame, obstacle, predict_time, dt);
  }
  
  // 3. 获取角速度
  double yaw_rate = state.yaw_rate;
  
  // 4. 历史不足时，使用简化预测（假设直行或小角速度）
  if (!obstacle.has_enough_history()) {
    TK_LOG_DEBUG << obstacle.id() << " : not enough history, degrade to simplified prediction, yaw_rate=0.0";
    yaw_rate = 0.0;
  }
  
  // 5. 限制角速度范围
  yaw_rate = ClampYawRate(yaw_rate, state.speed);
  state.yaw_rate = yaw_rate;
  
  // 6. 在UTM坐标系下执行CTRV预测
  // std::vector<data::ObstacleStateUtm> trajectory_utm;
  // CTRVPredictUtm(state, predict_time, dt, trajectory_utm);
  // BicyclePredictUtm(state, predict_time, dt, trajectory_utm);
  // 更新地图数据
  map_query_.SetMapData(&frame.sections(), &frame.complete_sections());
  // 使用带车道约束的CTRV预测
  std::vector<data::ObstacleStateUtm> trajectory_utm;
  CTRVPredictWithLaneConstraint(
      state,
      frame.sections(),
      frame.complete_sections(),
      predict_time, dt,
      trajectory_utm);

  // 7. 防御：轨迹为空
  if (trajectory_utm.empty()) {
    TK_LOG_WARN << "CTRV prediction produced empty trajectory for obstacle " 
             << obstacle.id();
    return PredictStraightFallback(frame, obstacle, predict_time, dt);
  }
  
  // 8. 转换到当前车体系
  tport::Trajectory trajectory_vehicle;
  TransformTrajectoryToVehicle(vehicle.head_utm_x(),
                               vehicle.head_utm_y(),
                               vehicle.head_utm_yaw(),
                               trajectory_utm,
                               trajectory_vehicle);
  
  // 9. 平滑轨迹航向（可选，减少输出抖动）
  SmoothTrajectoryHeading(trajectory_vehicle);

  // 10. 设置预测结果
  obstacle.set_predict_traj_valid(true);
  obstacle.set_trajectory(trajectory_vehicle);
  
  return tpnc::Status::OK();
}

void CurvePredictor::CTRVPredictUtm(
    const data::ObstacleStateUtm& init_state,
    double predict_time,
    double dt,
    std::vector<data::ObstacleStateUtm>& trajectory_utm) {
  
  const auto& config = tpnc::Singleton<PredictionParam>::GetInstance();
  auto predictor_config = &config->predictor_param();
  auto curve_predictor_config = &config->curve_predictor_param();

  int num_steps = static_cast<int>(predict_time / dt);
  trajectory_utm.reserve(num_steps + 1);
  
  // 初始状态
  data::ObstacleStateUtm current = init_state;
  trajectory_utm.push_back(current);
  
  double x = init_state.utm_x;
  double y = init_state.utm_y;
  double v = init_state.speed;
  double yaw = init_state.utm_yaw;
  double yaw_rate = init_state.yaw_rate;

  double decay_start = curve_predictor_config->yaw_rate_decay_start();
  double decay_factor = curve_predictor_config->yaw_rate_decay_factor();
  
  for (int i = 1; i <= num_steps; ++i) {
    double t = i * dt; // 单位为秒
    
    // 角速度衰减（长时间预测时转向趋于直行）
    double cur_yaw_rate = yaw_rate;
    if (t > curve_predictor_config->yaw_rate_decay_start()) {
      int decay_steps = static_cast<int>((t - curve_predictor_config->yaw_rate_decay_start()) / dt);
      cur_yaw_rate = yaw_rate * std::pow(curve_predictor_config->yaw_rate_decay_factor(), decay_steps);
    }
    
    // CTRV模型更新
    double new_x, new_y, new_yaw;
    
    // 1e-6合理吗？
    if (std::abs(cur_yaw_rate) > 1e-6) {
      // 有转向
      double r = v / cur_yaw_rate;
      new_x = x + r * (std::sin(yaw + cur_yaw_rate * dt) - std::sin(yaw));
      new_y = y + r * (std::cos(yaw) - std::cos(yaw + cur_yaw_rate * dt));
      new_yaw = NormalizeAngle(yaw + cur_yaw_rate * dt);
    } else {
      // 直行
      new_x = x + v * std::cos(yaw) * dt;
      new_y = y + v * std::sin(yaw) * dt;
      new_yaw = yaw;
    }
    
    // 创建新状态
    data::ObstacleStateUtm state;
    state.timestamp = init_state.timestamp + (uint64_t)(t * 1000000.0 * 1000.0);
    state.utm_x = new_x;
    state.utm_y = new_y;
    state.utm_yaw = new_yaw;
    state.speed = v;
    state.yaw_rate = cur_yaw_rate;
    state.UpdateVelocityFromSpeedYaw();
    
    trajectory_utm.push_back(state);
    
    // 更新当前状态
    x = new_x;
    y = new_y;
    yaw = new_yaw;
  }
}

void CurvePredictor::BicyclePredictUtm(
    const data::ObstacleStateUtm& init_state,
    double predict_time, double dt,
    std::vector<data::ObstacleStateUtm>& trajectory_utm) {

  const auto& config =
      tpnc::Singleton<PredictionParam>::GetInstance();
  auto curve_config = &config->curve_predictor_param();
  double wheelbase = curve_config->kWheelBase();

  int num_steps = static_cast<int>(predict_time / dt);
  trajectory_utm.reserve(num_steps + 1);
  trajectory_utm.push_back(init_state);

  double x = init_state.utm_x;
  double y = init_state.utm_y;
  double v = init_state.speed;
  double yaw = init_state.utm_yaw;
  double yaw_rate = init_state.yaw_rate;

  // 从yaw_rate反推前轮转角
  double delta = 0.0;
  if (std::abs(v) > 0.5) {
    delta = std::atan(yaw_rate * wheelbase / v);
  }

  constexpr double kMaxDelta = 0.52;
  delta = std::max(-kMaxDelta, std::min(kMaxDelta, delta));

  for (int i = 1; i <= num_steps; ++i) {
    double t = i * dt;

    // 前轮转角自然回正
    if (t > 2.0) {
      delta *= 0.98;
    }
    if (t > 4.0) {
      delta *= 0.95;
    }

    if (std::abs(delta) < 0.003) {
      delta = 0.0;
    }

    // 从前轮转角计算当前步的yaw_rate
    double cur_yaw_rate = v / wheelbase * std::tan(delta);

    // ===== 关键修改：使用精确弧线积分 =====
    double new_x, new_y, new_yaw;

    if (std::abs(cur_yaw_rate) > 1e-6) {
      // 弧线运动：精确积分
      double r = v / cur_yaw_rate;
      new_x = x + r * (std::sin(yaw + cur_yaw_rate * dt)
                        - std::sin(yaw));
      new_y = y + r * (std::cos(yaw)
                        - std::cos(yaw + cur_yaw_rate * dt));
      new_yaw = yaw + cur_yaw_rate * dt;
    } else {
      // 直行
      new_x = x + v * std::cos(yaw) * dt;
      new_y = y + v * std::sin(yaw) * dt;
      new_yaw = yaw;
    }

    while (new_yaw > M_PI) new_yaw -= 2 * M_PI;
    while (new_yaw < -M_PI) new_yaw += 2 * M_PI;

    data::ObstacleStateUtm state;
    state.timestamp = init_state.timestamp +
        static_cast<uint64_t>(t * 1e9);
    state.utm_x = new_x;
    state.utm_y = new_y;
    state.utm_yaw = new_yaw;
    state.speed = v;
    state.yaw_rate = cur_yaw_rate;
    state.UpdateVelocityFromSpeedYaw();

    trajectory_utm.push_back(state);

    x = new_x;
    y = new_y;
    yaw = new_yaw;
  }
}

void CurvePredictor::CTRVPredictWithLaneConstraint(
    const data::ObstacleStateUtm& init_state,
    const data::Sections& sections,
    const data::Sections& complete_sections,
    double predict_time, double dt,
    std::vector<data::ObstacleStateUtm>& trajectory_utm) {

  const auto& config =
      tpnc::Singleton<PredictionParam>::GetInstance();
  auto curve_config = &config->curve_predictor_param();

  int num_steps = static_cast<int>(predict_time / dt);
  trajectory_utm.clear();
  trajectory_utm.reserve(num_steps + 1);
  trajectory_utm.push_back(init_state);

  double x = init_state.utm_x;
  double y = init_state.utm_y;
  double v = init_state.speed;
  double yaw = init_state.utm_yaw;
  double yaw_rate = init_state.yaw_rate;

  double decay_start = curve_config->yaw_rate_decay_start();
  double decay_factor = curve_config->yaw_rate_decay_factor();

  // 获取初始车道匹配（用于沿拓扑查询）
  data::Lane matched_lane;
  int matched_sec_id = -1;
  int matched_pt_idx = -1;
  bool has_lane_match = false;

  if (init_state.lane_matched) {
    // 从EKF阶段已有匹配结果
    for (const auto& sec : sections) {
      if (sec.id() != init_state.matched_section_id) continue;
      for (const auto& lane : sec.lanes()) {
        if (lane.id() == init_state.matched_lane_id) {
          matched_lane = lane;
          matched_sec_id = init_state.matched_section_id;
          matched_pt_idx = init_state.matched_point_idx;
          has_lane_match = true;
          break;
        }
      }
      if (has_lane_match) break;
    }
  }

  if (!has_lane_match) {
    auto match = map_query_.FindNearestLane(x, y);
    if (match.valid) {
      for (const auto& sec : sections) {
        if (sec.id() != match.section_id) continue;
        for (const auto& lane : sec.lanes()) {
          if (lane.id() == match.lane_id) {
            matched_lane = lane;
            matched_sec_id = match.section_id;
            matched_pt_idx = match.nearest_point_idx;
            has_lane_match = true;
            break;
          }
        }
        if (has_lane_match) break;
      }
    }
  }

  for (int i = 1; i <= num_steps; ++i) {
    double t = i * dt;

    // 角速度衰减
    double cur_yaw_rate = yaw_rate;
    if (t > decay_start) {
      int decay_steps =
          static_cast<int>((t - decay_start) / dt);
      cur_yaw_rate =
          yaw_rate * std::pow(decay_factor, decay_steps);
    }

    // CTRV运动学更新
    double new_x, new_y, new_yaw;
    if (std::abs(cur_yaw_rate) > 1e-6) {
      double r = v / cur_yaw_rate;
      new_x = x + r * (std::sin(yaw + cur_yaw_rate * dt) -
                        std::sin(yaw));
      new_y = y + r * (std::cos(yaw) -
                        std::cos(yaw + cur_yaw_rate * dt));
      new_yaw = NormalizeAngle(yaw + cur_yaw_rate * dt);
    } else {
      new_x = x + v * std::cos(yaw) * dt;
      new_y = y + v * std::sin(yaw) * dt;
      new_yaw = yaw;
    }

    // 车道约束：查询预测点处的车道航向并修正
    if (has_lane_match && map_query_.IsMapDataValid()) {
      double dist_from_start = v * t;

      util::LanePointInfo lane_info =
          map_query_.GetPointAlongLaneByTopology(
              matched_lane, matched_pt_idx,
              matched_sec_id, dist_from_start);

      if (lane_info.valid) {
        double lane_heading = lane_info.heading;
        double heading_diff =
            NormalizeAngle(new_yaw - lane_heading);

        // 如果预测航向偏离车道航向过大，做软约束修正
        double max_heading_dev = 0.5;  // ~28度
        if (std::abs(heading_diff) > max_heading_dev) {
          // 将航向向车道方向拉回
          double alpha = 0.3;  // 修正强度
          new_yaw = NormalizeAngle(
              new_yaw -
              alpha * (heading_diff -
                       std::copysign(max_heading_dev,
                                     heading_diff)));
          // 同时修正位置
          new_x = new_x * (1.0 - alpha * 0.5) +
                  lane_info.x * alpha * 0.5;
          new_y = new_y * (1.0 - alpha * 0.5) +
                  lane_info.y * alpha * 0.5;
        }
      }
    }

    data::ObstacleStateUtm state;
    state.timestamp = init_state.timestamp +
        static_cast<uint64_t>(t * 1e9);
    state.utm_x = new_x;
    state.utm_y = new_y;
    state.utm_yaw = new_yaw;
    state.speed = v;
    state.yaw_rate = cur_yaw_rate;
    state.UpdateVelocityFromSpeedYaw();

    trajectory_utm.push_back(state);

    x = new_x;
    y = new_y;
    yaw = new_yaw;
  }
}

void CurvePredictor::TransformTrajectoryToVehicle(
    double ego_utm_x, double ego_utm_y, double ego_utm_yaw,
    const std::vector<data::ObstacleStateUtm>& trajectory_utm,
    tport::Trajectory& trajectory_vehicle) {
  
  trajectory_vehicle.reserve(trajectory_utm.size());
  
  double cos_yaw = std::cos(ego_utm_yaw);
  double sin_yaw = std::sin(ego_utm_yaw);
  
  double cumulative_s = 0.0;
  
  for (size_t i = 0; i < trajectory_utm.size(); ++i) {
    const auto& utm_pt = trajectory_utm[i];
    
    // UTM -> 车体系坐标
    double dx = utm_pt.utm_x - ego_utm_x;
    double dy = utm_pt.utm_y - ego_utm_y;
    
    tport::TrajectoryPoint pt;
    pt.set_x(dx * cos_yaw + dy * sin_yaw);
    pt.set_y(-dx * sin_yaw + dy * cos_yaw);
    
    // 航向角转换
    double local_yaw = NormalizeAngle(utm_pt.utm_yaw - ego_utm_yaw);
    pt.set_theta(local_yaw);
    
    // 速度
    pt.set_v(utm_pt.speed);
    
    // 相对时间
    if (i == 0) {
      pt.set_relative_time(0.0);
    } else {
      pt.set_relative_time((utm_pt.timestamp - trajectory_utm[0].timestamp) / 1000000.0 / 1000.0); // 相对时间单位为秒
    }
    
    // 曲率
    if (utm_pt.speed > 0.1) {
      pt.set_kappa(utm_pt.yaw_rate / utm_pt.speed);
    } else {
      pt.set_kappa(0.0);
    }
    
    // 弧长
    if (i == 0) {
      pt.set_s(0.0);
    } else {
      double seg_dx = pt.x() - trajectory_vehicle.back().x();
      double seg_dy = pt.y() - trajectory_vehicle.back().y();
      cumulative_s += std::sqrt(seg_dx * seg_dx + seg_dy * seg_dy);
      pt.set_s(cumulative_s);
    }
    
    // 保存UTM坐标（用于调试）
    pt.set_utm_x(utm_pt.utm_x);
    pt.set_utm_y(utm_pt.utm_y);
    pt.set_utm_theta(utm_pt.utm_yaw);
    
    trajectory_vehicle.emplace_back(pt);
  }
}

double CurvePredictor::ClampYawRate(double yaw_rate, double speed) {

  const auto& config = tpnc::Singleton<PredictionParam>::GetInstance();
  auto predictor_config = &config->predictor_param();
  auto curve_predictor_config = &config->curve_predictor_param();
  double max_yaw_rate_dynamic = std::abs(std::tan(curve_predictor_config->kMaxSteerAngle()) / curve_predictor_config->kWheelBase() * speed);
  double max_yaw_rate = std::min(max_yaw_rate_dynamic, curve_predictor_config->max_yaw_rate());
  
  if (yaw_rate > max_yaw_rate) return max_yaw_rate;
  if (yaw_rate < -max_yaw_rate) return -max_yaw_rate;
  return yaw_rate;
}
  
tpnc::Status CurvePredictor::PredictStraightFallback(
    const data::Frame& frame,
    data::PredictionObstacle& obstacle,
    double predict_time,
    double dt) {
  
  if (dt <= 0.001) dt = 0.1;
  int num_steps = static_cast<int>(predict_time / dt);
  
  tport::Trajectory trajectory;
  trajectory.reserve(num_steps + 1);
  
  double x = obstacle.xy_center().x();
  double y = obstacle.xy_center().y();
  double vx = obstacle.xy_velocity().x();
  double vy = obstacle.xy_velocity().y();
  double speed = std::sqrt(vx * vx + vy * vy);
  double yaw = (speed > 0.1) ? std::atan2(vy, vx) : 0.0;
  
  for (int i = 0; i <= num_steps; ++i) {
    tport::TrajectoryPoint pt;
    pt.set_x(x + vx * i * dt);
    pt.set_y(y + vy * i * dt);
    pt.set_theta(yaw);
    pt.set_v(speed);
    pt.set_relative_time(i * dt);
    pt.set_kappa(0.0);
    
    if (i == 0) {
      pt.set_s(0.0);
    } else {
      double seg_dx = pt.x() - trajectory.back().x();
      double seg_dy = pt.y() - trajectory.back().y();
      double prev_s = trajectory.back().s();
      pt.set_s(prev_s + std::sqrt(seg_dx * seg_dx + seg_dy * seg_dy));
    }
    
    trajectory.emplace_back(pt);
  }
  
  obstacle.set_predict_traj_valid(true);
  obstacle.set_trajectory(trajectory);
  
  return tpnc::Status::OK();
}

double CurvePredictor::NormalizeAngle(double angle) {
  while (angle > M_PI) angle -= 2.0 * M_PI;
  while (angle < -M_PI) angle += 2.0 * M_PI;
  return angle;
}

void CurvePredictor::SmoothTrajectoryHeading(
    tport::Trajectory& trajectory) {
  if (trajectory.size() < 3) return;

  // 用相邻点的位置差重新计算航向角（比直接用状态中的yaw更平滑）
  for (size_t i = 1; i < trajectory.size() - 1; ++i) {
    double dx = trajectory[i + 1].x() - trajectory[i - 1].x();
    double dy = trajectory[i + 1].y() - trajectory[i - 1].y();
    double dist = std::sqrt(dx * dx + dy * dy);
    if (dist > 0.01) {
      double smooth_theta = std::atan2(dy, dx);
      // 加权：80%用平滑值，20%用原始值
      double original = trajectory[i].theta();
      double diff = NormalizeAngle(smooth_theta - original);
      trajectory[i].set_theta(
          NormalizeAngle(original + 0.8 * diff));
    }
  }
}

}  // namespace predict
}  // namespace prediction
}  // namespace TK