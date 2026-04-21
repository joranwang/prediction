// Copyright 2024, TK Inc. All rights reserved.

#pragma once

#include <Eigen/Dense>

#include "../task.h"
#include "param/task/trajectory_predict_task_param.h"

namespace TK {
namespace prediction {
namespace task {

class TrajectoryPredictTask : public Task {
 public:
  TrajectoryPredictTask();
  virtual ~TrajectoryPredictTask() = default;

  virtual tpnc::Status Execute(const std::shared_ptr<port::Frame>& frame);

 private:
  inline std::array<double, 3> GetObstaclePredictedLonState(
      const port::ObstacleInfos& obs, double t) const;

 private:
  const TrajectoryPredictTaskParam& config_ =
      tpnc::Singleton<tpnc::Config>::GetInstance()
          ->GetConfig<TrajectoryPredictTaskParam>("trajectory_predict_task");
};

class Polynomial5Order {
 public:
  Polynomial5Order() = default;
  Polynomial5Order(double y0, double dy0, double ddy0, double y1, double dy1,
                   double ddy1, double total_x);
  double Evaluate(int order, double x) const;

 private:
  std::array<double, 6> coefficients_;
};
}  // namespace task
}  // namespace prediction
}  // namespace TK
