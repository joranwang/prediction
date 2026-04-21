// Copyright 2024, TK Inc. All right reserved.

#include "trajectory_predict_task.h"
#include <boost/current_function.hpp>
#include "port/obstacle.h"
#include "TK/common/util/coordinate/cartesian_frenet_conversion.h"
#include "TK/common/util/tools/tools.h"
#include "util/key.h"

namespace TK {
namespace prediction {
namespace task {

REGISTER(TK::prediction::task, Task, TrajectoryPredict);

TrajectoryPredictTask::TrajectoryPredictTask()
    : Task("intent prediction task") {}

tpnc::Status TrajectoryPredictTask::Execute(
    const std::shared_ptr<port::Frame>& frame) {
  for (auto& obs : obstacles()) {
    if (obs.ignore() || obs.infos().empty()) {
      continue;
    }
    auto& cur_info = obs.mutable_infos()->back();
    auto& cur_lane = *frame->GetInfoById(cur_info.lane_id());
    auto& tar_ref_line = *frame->GetReferenceLineById(
        cur_info.tar_lane_id() != ""
            ? cur_info.tar_lane_id()
            : (obs.intent() == port::Obstacle::Intent::LEFT
                   ? cur_lane.l_lane_id
                   : (obs.intent() == port::Obstacle::Intent::RIGHT
                          ? cur_lane.r_lane_id
                          : cur_lane.lane_id)));

    const auto match_point =
        tutil::GetClosestMatchPoint(tar_ref_line, cur_info.xy_center());
    const auto sl = tport::SLPoint(
        match_point.s(),
        tutil::CartesianFrenetConverter::CalculateLateral(
            match_point.x(), match_point.y(), match_point.theta(),
            cur_info.xy_center().x(), cur_info.xy_center().y()));
    // 变道距离 k * L * v * l -->  变道距离 k * L * l;
    const double change_end_lon_state =
        std::abs(sl.l()) / util::kHighwayLaneWidth *
        tutil::clamp(obs.length() * obs.velocity(), 4.0 * obs.length(), 200.0);
    Polynomial5Order lateral(
        sl.l(),
        std::tan(cur_info.heading() - match_point.theta()) *
            (1.0 - sl.l() * match_point.kappa()),
        0.0, 0.0, 0.0, 0.0, change_end_lon_state);
    const double start_s = sl.s();
    for (double t = 0.0; t <= config_.total_time(); t += config_.dt()) {
      auto lon_state = GetObstaclePredictedLonState(obs, t);
      double l = 0.0;
      double dl = 0.0;
      double ddl = 0.0;
      if (lon_state[0] < change_end_lon_state) {
        l = lateral.Evaluate(0, lon_state[0]);
        dl = lateral.Evaluate(1, lon_state[0]);
        ddl = lateral.Evaluate(2, lon_state[0]);
      }
      const auto ref_p = tar_ref_line.EvaluateByS(start_s + lon_state[0]);
      obs.mutable_trajectory()->emplace_back(tport::PathPoint(
          tutil::CartesianFrenetConverter::CalculateCartesianPoint(
              ref_p.theta(), ref_p, l)));
      auto& p = obs.mutable_trajectory()->back();
      p.set_theta(tutil::CartesianFrenetConverter::CalculateTheta(
          ref_p.theta(), ref_p.kappa(), l, dl));
      p.set_kappa(tutil::CartesianFrenetConverter::CalculateKappa(
          ref_p.kappa(), ref_p.dkappa(), l, dl, ddl));
      p.set_s(lon_state[0]);
      p.set_v(lon_state[1]);
      p.set_a(lon_state[2]);
      obs.mutable_trajectory()->back().set_relative_time(t);
    }
  }
  return tpnc::Status::OK();
}

std::array<double, 3> TrajectoryPredictTask::GetObstaclePredictedLonState(
    const port::ObstacleInfos& obs, double t) const {
  std::array<double, 3> state;
  auto& cur_info = obs.infos().back();
  double t_max = std::numeric_limits<double>::max();
  // 速度不能小于0，减速时需计算最大减速时间
  const double acc = std::min(0.0, cur_info.acceleration());
  if (acc < 0.0) {
    double buf =
        1 + (config_.acceleration_bandwidth() * cur_info.velocity()) / acc;
    if (buf > 0.0 && buf <= 1.0) {
      t_max = -std::log(buf) / config_.acceleration_bandwidth();
    }
  }
  auto fac = [this](double time) -> double {
    return std::exp(-config_.acceleration_bandwidth() * time);
  };
  double factor = fac(std::min(t, t_max));

  state[2] = t >= t_max ? 0.0 : acc * factor;
  state[1] = t >= t_max
                 ? 0.0
                 : cur_info.velocity() +
                       acc / config_.acceleration_bandwidth() * (1.0 - factor);
  auto s = [&acc, &cur_info, this, &factor](double time) -> double {
    return cur_info.velocity() * time +
           acc / config_.acceleration_bandwidth() *
               (time - 1.0 / config_.acceleration_bandwidth() * (1.0 - factor));
  };
  state[0] = s(std::min(t, t_max));
  return state;
}
Polynomial5Order::Polynomial5Order(double y0, double dy0, double ddy0,
                                   double y1, double dy1, double ddy1,
                                   double total_x) {
  coefficients_[0] = y0;
  coefficients_[1] = dy0;
  coefficients_[2] = ddy0 * 0.5;
  double p = total_x;
  double p2 = p * p;
  double p3 = p2 * p;
  double c0 = (y1 - 0.5 * p2 * ddy0 - dy0 * p - y0) / p3;
  double c1 = (dy1 - ddy0 * p - dy0) / p2;
  double c2 = (ddy1 - ddy0) / p;

  coefficients_[3] = 0.5 * (20.0 * c0 - 8.0 * c1 + c2);
  coefficients_[4] = (-15.0 * c0 + 7.0 * c1 - c2) / p;
  coefficients_[5] = (6.0 * c0 - 3.0 * c1 + 0.5 * c2) / p2;
}

double Polynomial5Order::Evaluate(int order, double x) const {
  switch (order) {
    case 0: {
      return ((((coefficients_[5] * x + coefficients_[4]) * x +
                coefficients_[3]) *
                   x +
               coefficients_[2]) *
                  x +
              coefficients_[1]) *
                 x +
             coefficients_[0];
    }
    case 1: {
      return (((5.0 * coefficients_[5] * x + 4.0 * coefficients_[4]) * x +
               3.0 * coefficients_[3]) *
                  x +
              2.0 * coefficients_[2]) *
                 x +
             coefficients_[1];
    }
    case 2: {
      return (((20.0 * coefficients_[5] * x + 12.0 * coefficients_[4]) * x) +
              6.0 * coefficients_[3]) *
                 x +
             2.0 * coefficients_[2];
    }
    case 3: {
      return (60.0 * coefficients_[5] * x + 24.0 * coefficients_[4]) * x +
             6.0 * coefficients_[3];
    }
    case 4: {
      return 120.0 * coefficients_[5] * x + 24.0 * coefficients_[4];
    }
    case 5: {
      return 120.0 * coefficients_[5];
    }
    default:
      return 0.0;
  }
}

}  // namespace task
}  // namespace prediction
}  // namespace TK
