// Copyright 2024, TK Inc. All right reserved.

#include "kf_modified_task.h"

#include "log.h"
#include "util/key.h"

namespace TK {
namespace prediction {
namespace task {

REGISTER(TK::prediction::task, Task, KfModified);

KfModifiedTask::KfModifiedTask() : Task("kf modified task") {
  // 离线模式
  A_ << 1, util::sys_config_.dt(), 0, 0, 1, util::sys_config_.dt(), 0, 0, 1;
  B_ << 0, 0, util::sys_config_.dt();
  C_ << 1, 0, 0, 0, 1, 0;

  if (config_.process_variance().size() != 3) {
    TK_LOG_ERROR << "process_variance size != 3";
    assert(config_.process_variance().size() == 3);
  }
  if (config_.measure_variance().size() != 2) {
    TK_LOG_ERROR << "measure_variance size != 2";
    assert(config_.process_variance().size() == 2);
  }

  Eigen::Matrix3d Q =
      (Eigen::Vector3d() << config_.process_variance()[0],
       config_.process_variance()[1], config_.process_variance()[2])
          .finished()
          .asDiagonal();

  Eigen::Matrix2d R = (Eigen::Vector2d() << config_.measure_variance()[0],
                       config_.measure_variance()[1])
                          .finished()
                          .asDiagonal();

  Eigen::Matrix3d I = Eigen::Matrix3d::Identity();

  K_.setZero();
  Eigen::Matrix3d P = Eigen::Matrix3d::Zero();
  double err = std::numeric_limits<double>::max();

  for (int i = 0;
       err > config_.kalman_gain_tol() && i < config_.kalman_gain_max_iter();
       ++i) {
    auto P_p = A_ * P * A_.transpose() + Q;
    const Eigen::Matrix<double, 3, 2> K =
        P_p * C_.transpose() * (C_ * P_p * C_.transpose() + R).inverse();
    P = (I - K_ * C_) * P_p;
    err = (K_ - K).norm();
    K_ = K;
  }
  if (err > config_.kalman_gain_max_iter()) {
    TK_LOG_WARN << "kalman_gain iter final error is: " << err;
  }
}

tpnc::Status KfModifiedTask::Execute(
    const std::shared_ptr<port::Frame>& frame) {
  for (auto& obs : obstacles()) {
    if (!obs.infos().empty() && !obs.disappeared()) {
      const auto& last = obs.infos().back();
      Eigen::Vector3d x_last(last.xy_center().x(), last.xy_velocity().x(),
                             last.xy_acceleration().x());
      Eigen::Vector2d x_obser(obs.xy_center().x(), obs.xy_velocity().x());
      const double ux = -config_.acceleration_bandwidth() * x_last(2);
      auto x_p = A_ * x_last + B_ * ux;
      auto x_hat = x_p + K_ * (x_obser - C_ * x_p);

      Eigen::Vector3d y_last(last.xy_center().y(), last.xy_velocity().y(),
                             last.xy_acceleration().y());
      Eigen::Vector2d y_obser(obs.xy_center().y(), obs.xy_velocity().y());
      const double uy = -config_.acceleration_bandwidth() * y_last(2);
      auto y_p = A_ * y_last + B_ * uy;
      auto y_hat = y_p + K_ * (y_obser - C_ * y_p);
      // obs.Reset(tport::Point2D(x_hat(0), y_hat(0)),
      //           tport::Point2D(x_hat(1), y_hat(1)),
      //           tport::Point2D(x_hat(2), y_hat(2)));
      obs.set_xy_acceleration(tport::Point2D(x_hat(2), y_hat(2)));
      obs.set_acceleration(x_hat(2) * std::cos(obs.heading()) +
                           y_hat(2) * std::sin(obs.heading()));
    }
  }
  return tpnc::Status::OK();
}

}  // namespace task
}  // namespace prediction
}  // namespace TK
