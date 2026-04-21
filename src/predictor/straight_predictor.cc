// Copyright 2021, TK Inc. All rights reserved

#include "straight_predictor.h"

namespace TK {
namespace prediction {
namespace predict {

REGISTER(TK::prediction::predict, Predictor, Straight);

void StraightPredictor::Init() {
  auto config = tpnc::Singleton<PredictionParam>::GetInstance();
}

tpnc::Status StraightPredictor::Predict(const data::Frame& frame,
                                        data::PredictionObstacle& obstacle) {
  const auto& config = tpnc::Singleton<PredictionParam>::GetInstance();
  constexpr double v = 0.2; // 预测间隔
  int size_traj =
      static_cast<int>(config->predictor_param().total_predict_time() / v);
  tport::Trajectory predict_traj;
  predict_traj.resize(size_traj + 1);
  for (int i = 0; i <= size_traj; ++i) {
    tport::TrajectoryPoint& pt = predict_traj.at(i);
    pt.set_x(obstacle.xy_center().x() + obstacle.xy_velocity().x() * i * v);
    pt.set_y(obstacle.xy_center().y() + obstacle.xy_velocity().y() * i * v);
    pt.set_relative_time((i + 1) * v);
    if (i == 0) {
      pt.set_s(0.0);
    } else {
      double prev_s = predict_traj.at(i - 1).s();
      double dis =
          tutil::TwoPointsDistance(predict_traj.at(i - 1), predict_traj.at(i));
      pt.set_s(prev_s + dis);
    }
    TK_LOG_DEBUG << "predict_s: " << pt.s();
  }
  obstacle.set_predict_traj_valid(true);
  obstacle.set_trajectory(predict_traj);
  return tpnc::Status::OK();
}

}  // namespace predict
}  // namespace prediction
}  // namespace TK
