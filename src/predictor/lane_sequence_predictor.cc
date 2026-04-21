// Copyright 2021, TK Inc. All rights reserved

#include "lane_sequence_predictor.h"

namespace TK {
namespace prediction {
namespace predict {

REGISTER(TK::prediction::predict, Predictor, LaneSequence);

void LaneSequencePredictor::Init() {
  straight_predictor_ = std::make_unique<StraightPredictor>();
}

tpnc::Status LaneSequencePredictor::Predict(
    const data::Frame& frame, data::PredictionObstacle& obstacle) {
  auto config = tpnc::Singleton<PredictionParam>::GetInstance();
  if (!obstacle.intent_valid()) {
    TK_LOG_WARN << obstacle.id() << " intent_invalid";
    straight_predictor_->Predict(frame, obstacle);
    return tpnc::Status::OK();
  }
  double total_predict_time = config->predictor_param().total_predict_time();
  double period = 0.1;
  tport::Trajectory predict_traj;
  if (!obstacle.cruise_features().empty()) {
    if (!DrawSequeceTrajectoryPoints(obstacle, frame.sections(),
                                     total_predict_time, period,
                                     predict_traj)) {
      TK_LOG_ERROR << "DrawSequeceTrajectoryPoints is error";
      return tpnc::Status(tpnc::ErrorCode::PREDICTION_TRAJ_GEN_FAILED,
                          "DrawSequeceTrajectoryPoints is error");
    }
  } else if (!obstacle.junction_features().empty()) {
    if (!DrawJunctionTrajectoryPoints(obstacle, total_predict_time, period,
                                      predict_traj)) {
      TK_LOG_ERROR << "DrawJunctionTrajectoryPoints is error";
      return tpnc::Status(tpnc::ErrorCode::PREDICTION_TRAJ_GEN_FAILED,
                          "DrawJunctionTrajectoryPoints is error");
    }
  } else {
    TK_LOG_ERROR << "features empty";
    straight_predictor_->Predict(frame, obstacle);
    return tpnc::Status(tpnc::ErrorCode::PREDICTION_TRAJ_GEN_FAILED,
                        "features empty");
  }
  if (!predict_traj.empty()) {
    tutil::FillPathS(predict_traj);
    obstacle.set_predict_traj_valid(true);
    obstacle.set_trajectory(predict_traj);
    TK_LOG_WARN << obstacle.id() << " finish lane_sequence_predictor";
  } else {
    straight_predictor_->Predict(frame, obstacle);
    TK_LOG_WARN << obstacle.id() << " predict_traj.empty!";
  }
  return tpnc::Status::OK();
}

bool LaneSequencePredictor::DrawSequeceTrajectoryPoints(
    const data::PredictionObstacle& obstacle, const data::Sections& sections,
    double total_predict_time, double period, tport::Trajectory& predict_traj) {
  auto config = tpnc::Singleton<PredictionParam>::GetInstance();
  std::array<double, 6> lateral_coeffs;
  std::array<double, 5> longitudinal_coeffs;
  std::pair<double, double> lon_end_vt;  // first:end_v  second:end_t
  lon_end_vt.second = total_predict_time;
  //获取预测目标车道id
  int cur_lane_idx = obstacle.cruise_features().back().match_lane().idx();
  int target_lane_idx = cur_lane_idx;
  int obj_section_idx = obstacle.cruise_features().back().section_idx();
  if (obj_section_idx == -1 || obj_section_idx > sections.size() - 1) {
    return false;
  }
  // left intent
  if (obstacle.intent() == 1 &&
      sections[obj_section_idx].lanes().front().idx() != cur_lane_idx) {
    target_lane_idx -= 1;
    TK_LOG_WARN << "left_intent";
  } else if (obstacle.intent() == 2 &&
             sections[obj_section_idx].lanes().back().idx() != cur_lane_idx) {
    target_lane_idx += 1;
    TK_LOG_WARN << "right_intent";
  }
  //获取横向换道完成时间
  double time_to_lat_end_state = std::abs(
      (obstacle.cruise_features().back().l() +
       (target_lane_idx - cur_lane_idx) *
           config->container_param().kLateralShift() * 2) /
      std::fmax(std::abs(obstacle.cruise_features().back().dl()), 0.01));
  //计算横向多项式系数
  if (!GetLateralPolynomial(obstacle, time_to_lat_end_state,
                            obstacle.cruise_features().back().dl(),
                            obstacle.cruise_features().back().l(),
                            -(target_lane_idx - cur_lane_idx) *
                                config->container_param().kLateralShift() * 2,
                            &lateral_coeffs)) {
    return false;
  }
  //计算纵向多项式系数
  if (!GetLongitudinalPolynomial(
          obstacle, &lon_end_vt, obstacle.cruise_features().back().ds(),
          obstacle.cruise_features().back().s(), &longitudinal_coeffs)) {
    return false;
  }
  //预测计算
  double predict_s = 0.0;
  double predict_l = 0.0;
  size_t total_num = static_cast<size_t>(total_predict_time / period);
  //    LOG(INFO) << "begin:lastest
  //    feature.s="<<obstacle.history_feature.back().s;
  // 地图插值选点
  std::vector<double> pts_x, pts_y, pts_s, pts_theta;
  unsigned int idx = 1;
  for (const auto& pt : obstacle.cruise_features().back().match_lane()) {
    pts_x.push_back(pt.x());
    pts_y.push_back(pt.y());
    pts_s.push_back(pt.s());
    pts_theta.push_back(pt.theta());
  }

  for (size_t i = 0; i < total_num; ++i) {
    double relative_time = static_cast<double>(i + 1) * period;
    //获取横向位置
    double curr_s =
        EvaluateLongitudinalPolynomial(longitudinal_coeffs, relative_time, 0,
                                       lon_end_vt.second, lon_end_vt.first);
    double prev_s = (i > 0) ? EvaluateLongitudinalPolynomial(
                                  longitudinal_coeffs, relative_time - period,
                                  0, lon_end_vt.second, lon_end_vt.first)
                            : 0.0;
    predict_s += std::max(0.0, (curr_s - prev_s));
    predict_l = EvaluateLateralPolynomial(lateral_coeffs, relative_time, 0,
                                          time_to_lat_end_state, 0);
    double predict_speed_s =
        EvaluateLongitudinalPolynomial(longitudinal_coeffs, relative_time, 1,
                                       lon_end_vt.second, lon_end_vt.first);
    double predict_speed_l = EvaluateLateralPolynomial(
        lateral_coeffs, relative_time, 1, time_to_lat_end_state, 0);
    //获得预测轨迹predict_traj 参考系的问题

    tport::TrajectoryPoint temp_point;
    double delta_s = DBL_MAX;
    tport::PathPoint ref_pt;
    // 【BUG】多个预测时间点会找到地图上的同一个点
    // for (const auto &pt : obstacle.cruise_features().back().match_lane()) {
    //   if (std::fabs(pt.s() - predict_s) < delta_s) {
    //     delta_s = std::fabs(pt.s() - predict_s);
    //     ref_pt = pt;
    //   }
    // }

    double delta, d_index;
    if (predict_s < pts_s.front()) {
      delta = 0.0;
      d_index = 1.0;
      idx = 1;
    } else if (predict_s > pts_s.back()) {
      delta = 1.0;
      d_index = 1.0;
      idx = pts_s.size() - 1;
      return true;  // 路径上最后一个点忽略
    } else {
      while (predict_s > pts_s[idx]) {
        //        TK_LOG_WARN << "pts_s[idx]: " << pts_s[idx];
        ++idx;
      }
      delta = predict_s - pts_s[idx - 1];
      d_index = pts_s[idx] - pts_s[idx - 1];
    }
    const double x =
        ((d_index - delta) * pts_x[idx - 1] + delta * pts_x[idx]) / d_index;
    const double y =
        ((d_index - delta) * pts_y[idx - 1] + delta * pts_y[idx]) / d_index;
    const double theta =
        ((d_index - delta) * pts_theta[idx - 1] + delta * pts_theta[idx]) /
        d_index;
    ref_pt.set_x(x);
    ref_pt.set_y(y);
    ref_pt.set_theta(theta);

    // LOG(INFO) << "[DEB] size: "
    //           << obstacle.cruise_features().back().match_lane().size();
    // LOG(INFO) << "[DEB] ref_pt idx: " << i << " x: " << ref_pt.x()
    //           << " y: " << ref_pt.y() << " theta: " << ref_pt.theta();
    // todo:确定ref_pt里面的各个值都有
    auto temp_point2D =
        tutil::CartesianFrenetConverter::CalculateCartesianPoint(
            ref_pt.theta(), tport::Point2D(ref_pt.x(), ref_pt.y()), predict_l);
    temp_point.set_x(temp_point2D.x());
    temp_point.set_y(temp_point2D.y());
    temp_point.set_s(predict_s);
    temp_point.set_relative_time(relative_time);
    temp_point.set_v(
        std::sqrt(std::pow(predict_speed_s, 2) + std::pow(predict_speed_l, 2)));
    predict_traj.emplace_back(temp_point);
    // LOG(INFO) << "[DEB] idx: " << i << " x: " << temp_point.x()
    //           << " y: " << temp_point.y() << " s: " << temp_point.s();
  }
  return true;
}

bool LaneSequencePredictor::DrawJunctionTrajectoryPoints(
    data::PredictionObstacle& obstacle, double total_predict_time,
    double period, tport::Trajectory& predict_traj) {
  auto config = tpnc::Singleton<PredictionParam>::GetInstance();
  std::array<double, 6> lateral_coeffs;
  std::array<double, 5> longitudinal_coeffs;
  std::pair<double, double> lon_end_vt;  // first:end_v  second:end_t
  lon_end_vt.second = total_predict_time;
  //获取预测目标车道id
  auto frenet_info = tutil::TransformFrenet::TransformToFrenetdt(
      obstacle.junction_features().back().match_lane(), obstacle.xy_center(),
      obstacle.xy_velocity());
  //  TK_LOG_INFO << "match_point.s: " << frenet_info.first.s();
  //获取横向换道完成时间
  double time_to_lat_end_state =
      std::abs(frenet_info.first.l()) /
      std::fmax(std::abs(frenet_info.second.l()), 0.01);
  //计算横向多项式系数
  if (!GetLateralPolynomial(obstacle, time_to_lat_end_state,
                            frenet_info.second.l(), frenet_info.first.l(), 0.0,
                            &lateral_coeffs)) {
    return false;
  }
  //计算纵向多项式系数
  if (!GetLongitudinalPolynomial(obstacle, &lon_end_vt, frenet_info.second.s(),
                                 frenet_info.first.s(), &longitudinal_coeffs)) {
    return false;
  }
  //预测计算
  double predict_s = 0.0;
  double predict_l = 0.0;
  size_t total_num = static_cast<size_t>(total_predict_time / period);
  //    LOG(INFO) << "begin:lastest
  //    feature.s="<<obstacle.history_feature.back().s;
  for (size_t i = 0; i < total_num; ++i) {
    double relative_time = static_cast<double>(i) * period;
    //获取横向位置
    double curr_s =
        EvaluateLongitudinalPolynomial(longitudinal_coeffs, relative_time, 0,
                                       lon_end_vt.second, lon_end_vt.first);
    double prev_s = (i > 0) ? EvaluateLongitudinalPolynomial(
                                  longitudinal_coeffs, relative_time - period,
                                  0, lon_end_vt.second, lon_end_vt.first)
                            : 0.0;
    predict_s += std::max(0.0, (curr_s - prev_s));
    //    LOG(INFO)<< "curr_s : "<<curr_s<<", prev_s: "<<prev_s<<", predict_s :
    //    "<< predict_s;
    predict_l = EvaluateLateralPolynomial(lateral_coeffs, relative_time, 0,
                                          time_to_lat_end_state, 0);
    double predict_speed_s =
        EvaluateLongitudinalPolynomial(longitudinal_coeffs, relative_time, 1,
                                       lon_end_vt.second, lon_end_vt.first);
    double predict_speed_l = EvaluateLateralPolynomial(
        lateral_coeffs, relative_time, 1, time_to_lat_end_state, 0);
    //获得预测轨迹predict_traj 参考系的问题

    tport::TrajectoryPoint temp_point;
    double delta_s = DBL_MAX;
    tport::PathPoint ref_pt;
    const tport::PathPoint& match_lane_last_point =
        obstacle.junction_features().back().match_lane().back();
    const tport::PathPoint& match_lane_first_point =
        obstacle.junction_features().back().match_lane().front();
    if (predict_s < match_lane_first_point.s()) {
      ref_pt.set_theta(match_lane_first_point.theta());
      ref_pt.set_x(match_lane_first_point.x() -
                   (match_lane_first_point.s() - predict_s) *
                       std::cos(ref_pt.theta()));
      ref_pt.set_y(match_lane_first_point.y() -
                   (match_lane_first_point.s() - predict_s) *
                       std::sin(ref_pt.theta()));
    } else if (predict_s > match_lane_last_point.s()) {
      ref_pt.set_theta(match_lane_last_point.theta());
      ref_pt.set_x(match_lane_last_point.x() +
                   (predict_s - match_lane_last_point.s()) *
                       std::cos(ref_pt.theta()));
      ref_pt.set_y(match_lane_last_point.y() +
                   (predict_s - match_lane_last_point.s()) *
                       std::sin(ref_pt.theta()));
    } else {
      for (const auto& pt : obstacle.junction_features().back().match_lane()) {
        if (std::fabs(pt.s() - predict_s) < delta_s) {
          delta_s = std::fabs(pt.s() - predict_s);
          ref_pt = pt;
        }
      }
    }
    // todo:确定ref_pt里面的各个值都有
    auto temp_point2D =
        tutil::CartesianFrenetConverter::CalculateCartesianPoint(
            ref_pt.theta(), tport::Point2D(ref_pt.x(), ref_pt.y()), predict_l);
    temp_point.set_x(temp_point2D.x());
    temp_point.set_y(temp_point2D.y());
    temp_point.set_s(predict_s);
    temp_point.set_relative_time(relative_time);
    temp_point.set_v(
        std::sqrt(std::pow(predict_speed_s, 2) + std::pow(predict_speed_l, 2)));
    predict_traj.emplace_back(temp_point);
  }
  //    LOG(INFO) << "end";
  return true;
};

bool LaneSequencePredictor::GetLateralPolynomial(
    const data::PredictionObstacle& obstacle, double time_to_end_state,
    double v, double l_0, double l_1, std::array<double, 6>* coefficients) {
  double v_l = v;
  double a_l = 0;

  double l0 = l_0;
  double dl0 = v_l;
  double ddl0 = a_l;

  double l1 = l_1;
  double dl1 = 0.0;
  double ddl1 = 0.0;

  coefficients->operator[](0) = l0;
  coefficients->operator[](1) = dl0;
  coefficients->operator[](2) = ddl0 / 2.0;
  double p = time_to_end_state;
  double p2 = p * p;
  double p3 = p2 * p;
  double c0 = (l1 - 0.5 * p2 * ddl0 - dl0 * p - l0) / p3;
  double c1 = (dl1 - ddl0 * p - dl0) / p2;
  double c2 = (ddl1 - ddl0) / p;

  coefficients->operator[](3) = 0.5 * (20.0 * c0 - 8.0 * c1 + c2);
  coefficients->operator[](4) = (-15.0 * c0 + 7.0 * c1 - c2) / p;
  coefficients->operator[](5) = (6.0 * c0 - 3.0 * c1 + 0.5 * c2) / p2;
  return true;
}

bool LaneSequencePredictor::GetLongitudinalPolynomial(
    const data::PredictionObstacle& obstacle,
    std::pair<double, double>* lon_end_state, double v_l, double s,
    std::array<double, 5>* coefficients) {
  double v = v_l;
  double a = 0.0;

  double s0 = s;
  double ds0 = v;
  double dds0 = a;
  // double min_end_speed = std::min(FLAGS_still_obstacle_speed_threshold,ds0);
  // double ds1 = std::max(min_end_speed, ds0 + dds0 * time_to_end_state);

  double ds1 = v + a * lon_end_state->second;
  double dds1 = 0.0;
  double p = lon_end_state->second;  // time to lon end state
  coefficients->operator[](0) = s0;
  coefficients->operator[](1) = ds0;
  coefficients->operator[](2) = 0.5 * dds0;
  double b0 = ds1 - dds0 * p - ds0;
  double b1 = dds1 - dds0;
  double p2 = p * p;
  double p3 = p2 * p;
  coefficients->operator[](3) = b0 / p2 - b1 / 3.0 / p;
  coefficients->operator[](4) = -0.5 / p3 * b0 + 0.25 / p2 * b1;
  lon_end_state->first = ds1;
  return true;
}

double LaneSequencePredictor::EvaluateLateralPolynomial(
    const std::array<double, 6>& coeffs, double t, uint32_t order, double end_t,
    double end_v) {
  if (t >= end_t) {
    switch (order) {
      case 0: {
        double end_value =
            ((((coeffs[5] * end_t + coeffs[4]) * end_t + coeffs[3]) * end_t +
              coeffs[2]) *
                 end_t +
             coeffs[1]) *
                end_t +
            coeffs[0];
        return end_value + end_v * (t - end_t);
      }
      case 1: {
        return end_v;
      }
      default: { return 0.0; }
    }
  }
  switch (order) {
    case 0: {
      return ((((coeffs[5] * t + coeffs[4]) * t + coeffs[3]) * t + coeffs[2]) *
                  t +
              coeffs[1]) *
                 t +
             coeffs[0];
    }
    case 1: {
      return (((5.0 * coeffs[5] * t + 4.0 * coeffs[4]) * t + 3.0 * coeffs[3]) *
                  t +
              2.0 * coeffs[2]) *
                 t +
             coeffs[1];
    }
    case 2: {
      return (((20.0 * coeffs[5] * t + 12.0 * coeffs[4]) * t) +
              6.0 * coeffs[3]) *
                 t +
             2.0 * coeffs[2];
    }
    case 3: {
      return (60.0 * coeffs[5] * t + 24.0 * coeffs[4]) * t + 6.0 * coeffs[3];
    }
    case 4: {
      return 120.0 * coeffs[5] * t + 24.0 * coeffs[4];
    }
    case 5: {
      return 120.0 * coeffs[5];
    }
    default:
      return 0.0;
  }
}

double LaneSequencePredictor::EvaluateLongitudinalPolynomial(
    const std::array<double, 5>& coeffs, double t, uint32_t order, double end_t,
    double end_v) {
  if (t >= end_t) {
    switch (order) {
      case 0: {
        double end_value =
            (((coeffs[4] * end_t + coeffs[3]) * end_t + coeffs[2]) * end_t +
             coeffs[1]) *
                end_t +
            coeffs[0];
        return end_value + (t - end_t) * end_v;
      }
      case 1: {
        return end_v;
      }
      default: { return 0.0; }
    }
  }
  switch (order) {
    case 0: {
      return (((coeffs[4] * t + coeffs[3]) * t + coeffs[2]) * t + coeffs[1]) *
                 t +
             coeffs[0];
    }
    case 1: {
      return ((4.0 * coeffs[4] * t + 3.0 * coeffs[3]) * t + 2.0 * coeffs[2]) *
                 t +
             coeffs[1];
    }
    case 2: {
      return (12.0 * coeffs[4] * t + 6.0 * coeffs[3]) * t + 2.0 * coeffs[2];
    }
    case 3: {
      return 24.0 * coeffs[4] * t + 6.0 * coeffs[3];
    }
    case 4: {
      return 24.0 * coeffs[4];
    }
    default:
      return 0.0;
  }
}

}  // namespace predict
}  // namespace prediction
}  // namespace TK