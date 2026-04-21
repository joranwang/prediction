//
// Created by rhine on 2023/7/10.
//

#include "KalmanFilter.h"
namespace TK {
namespace prediction {

int KalmanFilter::init(const Eigen::VectorXd& x0) {
  if (x_state_.size() != x0.size()) {
    TK_LOG_ERROR
        << "[LinearKalmanFilter] init state do not have the same size!";
    return 1;
  }

  x_state_ = x0;
  P_ = P0_;
  initialized_ = true;
  return 0;
}

int KalmanFilter::predict(const double dt) {
  if (!initialized_) {
    TK_LOG_ERROR << "[LinearKalmanFilter] not initialized!";
    return 1;
  }

  x_state_ = A_ * x_state_;
  P_ = A_ * P_ * A_.transpose() + Q_;
  dt_ = dt;
  return 0;
}

int KalmanFilter::update(const Eigen::VectorXd& z) {
  if (!initialized_) {
    TK_LOG_ERROR << "[LinearKalmanFilter] not initialized!";
    return 1;
  }

  const Eigen::MatrixXd K_ =
      P_ * H_.transpose() * (H_ * P_ * H_.transpose() + R_).inverse();
  x_state_ += K_ * (z - H_ * x_state_);
  P_ = (Eigen::MatrixXd::Identity(A_.rows(), A_.rows()) - K_ * H_) * P_;
  return 0;
}

int KalmanFilter::setState(const Eigen::VectorXd& state) {
  if (!initialized_) {
    TK_LOG_ERROR << "[LinearKalmanFilter] not initialized!";
    return 1;
  }

  if (x_state_.size() != state.size()) {
    TK_LOG_ERROR
        << "[LinearKalmanFilter] new state do not have the same size!";
    return 2;
  }

  x_state_ = state;
  return 0;
}

int KalmanFilter::setStateTransitionMatrix(const Eigen::MatrixXd& A) {
  if (!initialized_) {
    TK_LOG_ERROR << "[LinearKalmanFilter] not initialized!";
    return 1;
  }

  if (A_.size() != A.size()) {
    TK_LOG_ERROR
        << "[LinearKalmanFilter] new state transition matrix do not have "
           "the same size!";
    return 2;
  }

  A_ = A;
  return 0;
}

int KalmanFilter::setProcessNoiseMatrix(const Eigen::MatrixXd& Q) {
  if (!initialized_) {
    TK_LOG_ERROR << "[LinearKalmanFilter] not initialized!";
    return 1;
  }

  if (Q_.size() != Q.size()) {
    TK_LOG_ERROR
        << "[LinearKalmanFilter] new process noise matrix do not have the "
           "same size!";
    return 2;
  }

  Q_ = Q;
  return 0;
}

int KalmanFilter::setMeasurementNoiseMatrix(const Eigen::MatrixXd& R) {
  if (!initialized_) {
    TK_LOG_ERROR << "[LinearKalmanFilter] not initialized!";
    return 1;
  }

  if (R_.size() != R.size()) {
    TK_LOG_ERROR
        << "[LinearKalmanFilter] new measurement noise matrix do not have "
           "the same size!";
    return 2;
  }

  R_ = R;
  return 0;
}

void ObstacleW::InitKalmanFilter(const data::CruiseFeatures& obstacle_features,
                                 Eigen::VectorXd& object_state,
                                 double& obstacle_w) {
  auto config = tpnc::Singleton<PredictionParam>::GetInstance();
  //
  double x, y, vx, vy, v, w, heading, dt;
  Eigen::MatrixXd A;
  A.setIdentity(5, 5);

  object_state.resize(5);
  Eigen::VectorXd x_state(5);
  for (auto iterator = obstacle_features.begin() + 20;
       iterator < obstacle_features.end(); iterator += 3) {
    auto xy_v = iterator->xy_velocity();
    auto xy_v0 = (iterator - 9)->xy_velocity();
    dt = 0.12;
    heading = std::atan2(xy_v.y(), xy_v.x());
    v = iterator->speed();
    double max_w = std::abs(std::tan(0.52) / 5.0 * v);
    w = tutil::clamp((heading - std::atan2(xy_v0.y(), xy_v0.x())) / 0.4, -max_w,
                     max_w);
    obstacle_w = w;
    if (!kalman_filter_->getInitialized()) {
      x_state << iterator->xy_center().x(), iterator->xy_center().y(), v,
          heading, w;
      kalman_filter_->init(x_state);
      object_state = x_state;
    }

    // A
    A.setIdentity(5, 5);
    A(0, 2) = cos(heading) * v * dt;
    // A(0, 3) = -sin(heading) * v * dt;
    A(1, 2) = sin(heading) * v * dt;
    // A(1, 3) = cos(heading) * v * dt;
    A(3, 4) = dt;
    // A(3, 4) = 0.0;

    Eigen::VectorXd z(4);
    z << iterator->xy_center().x(), iterator->xy_center().y(), v, heading;
    kalman_filter_->setStateTransitionMatrix(A);
    kalman_filter_->predict(dt);
    kalman_filter_->update(z);
    object_state = kalman_filter_->getState();
    TK_LOG_INFO << object_state[0] << " " << object_state[1] << " "
                   << object_state[2] << " " << object_state[3] << " "
                   << object_state[4] << " " << iterator->xy_center().x() << " "
                   << iterator->xy_center().y() << " " << iterator->speed()
                   << " "
                   << atan2(iterator->xy_velocity().y(),
                            iterator->xy_velocity().x())
                   << " " << w;
    object_state[4] = tutil::clamp(object_state[4], -max_w, max_w);
    w = object_state[4];
    // TK_LOG_INFO << object_state[4];
  }
  if (std::isnan(object_state[0]))
    TK_LOG_WARN << "kalman_state:\n"
                   << object_state << "\nA:\n"
                   << A << "\nP:\n"
                   << kalman_filter_->getP();
}

void ObstacleW::CalKalmanFilter(const data::CruiseFeatures& obstacle_features,
                                Eigen::VectorXd& object_state,
                                double& obstacle_w) {
  auto config = tpnc::Singleton<PredictionParam>::GetInstance();
  //
  double x, y, vx, vy, v, w, heading, dt;
  std::deque<double> w_filter_window_;

  object_state.resize(5);

  auto xy_v = obstacle_features.back().xy_velocity();
  auto xy_v0 = (obstacle_features.end() - 10)->xy_velocity();
  dt = 0.12;
  heading = std::atan2(xy_v.y(), xy_v.x());
  v = obstacle_features.back().speed();
  double max_w = std::abs(std::tan(0.52) / 5.0 * v);
  w = tutil::clamp((heading - std::atan2(xy_v0.y(), xy_v0.x())) / 0.4, -max_w,
                   max_w);
  obstacle_w = w;
  if (!kalman_filter_->getInitialized()) {
    TK_LOG_ERROR << "can not find this obstacle!!!";
  }

  Eigen::VectorXd z(4);
  z << obstacle_features.back().xy_center().x(),
      obstacle_features.back().xy_center().y(), v, heading;
  kalman_filter_->predict(dt);
  kalman_filter_->update(z);
  object_state = kalman_filter_->getState();
  //  TK_LOG_INFO << object_state[0] << " " << object_state[1] << " "
  //                 << object_state[2] << " " << object_state[3] << " "
  //                 << object_state[4] << " "
  //                 <<
  //                 obstacle_features.junction_features().back().xy_center().x()
  //                 << "
  //                 "
  //                 <<
  //                 obstacle_features.junction_features().back().xy_center().y()
  //                 << "
  //                 "
  //                 << obstacle_features.junction_features().back().speed() <<
  //                 " "
  //                 <<
  //                 atan2(obstacle_features.junction_features().back().xy_velocity().y(),
  //                          obstacle_features.junction_features().back().xy_velocity().x())
  //                 << " " << w << " obw:" << obstacle_w;
  object_state[4] = tutil::clamp(object_state[4], -max_w, max_w);
  w = object_state[4];

  if (std::isnan(object_state[0]))
    TK_LOG_WARN << "kalman_state:\n"
                   << object_state << "\nA:\n"
                   << kalman_filter_->getInitialized() << "\nP:\n"
                   << kalman_filter_->getP();
}

void ObstacleW::InitKalmanFilter(
    const data::JunctionFeatures& obstacle_features,
    Eigen::VectorXd& object_state, double& obstacle_w) {
  auto config = tpnc::Singleton<PredictionParam>::GetInstance();
  //
  double x, y, vx, vy, v, w, heading, dt;
  Eigen::MatrixXd A;
  A.setIdentity(5, 5);

  object_state.resize(5);
  Eigen::VectorXd x_state(5);
  for (auto iterator = obstacle_features.begin() + 20;
       iterator < obstacle_features.end(); iterator += 3) {
    auto xy_v = iterator->xy_velocity();
    auto xy_v0 = (iterator - 9)->xy_velocity();
    dt = 0.12;
    heading = std::atan2(xy_v.y(), xy_v.x());
    v = iterator->speed();
    double max_w = std::abs(std::tan(0.52) / 5.0 * v);
    w = tutil::clamp((heading - std::atan2(xy_v0.y(), xy_v0.x())) / 0.4, -max_w,
                     max_w);
    obstacle_w = w;
    if (!kalman_filter_->getInitialized()) {
      x_state << iterator->xy_center().x(), iterator->xy_center().y(), v,
          heading, w;
      kalman_filter_->init(x_state);
      object_state = x_state;
    }

    // A
    A.setIdentity(5, 5);
    A(0, 2) = cos(heading) * v * dt;
    // A(0, 3) = -sin(heading) * v * dt;
    A(1, 2) = sin(heading) * v * dt;
    // A(1, 3) = cos(heading) * v * dt;
    A(3, 4) = dt;
    // A(3, 4) = 0.0;

    Eigen::VectorXd z(4);
    z << iterator->xy_center().x(), iterator->xy_center().y(), v, heading;
    kalman_filter_->setStateTransitionMatrix(A);
    kalman_filter_->predict(dt);
    kalman_filter_->update(z);
    object_state = kalman_filter_->getState();
    TK_LOG_INFO << object_state[0] << " " << object_state[1] << " "
                   << object_state[2] << " " << object_state[3] << " "
                   << object_state[4] << " " << iterator->xy_center().x() << " "
                   << iterator->xy_center().y() << " " << iterator->speed()
                   << " "
                   << atan2(iterator->xy_velocity().y(),
                            iterator->xy_velocity().x())
                   << " " << w;
    object_state[4] = tutil::clamp(object_state[4], -max_w, max_w);
    w = object_state[4];
    // TK_LOG_INFO << object_state[4];
  }
  if (std::isnan(object_state[0]))
    TK_LOG_WARN << "kalman_state:\n"
                   << object_state << "\nA:\n"
                   << A << "\nP:\n"
                   << kalman_filter_->getP();
}

void ObstacleW::CalKalmanFilter(const data::JunctionFeatures& obstacle_features,
                                Eigen::VectorXd& object_state,
                                double& obstacle_w) {
  auto config = tpnc::Singleton<PredictionParam>::GetInstance();
  //
  double x, y, vx, vy, v, w, heading, dt;
  std::deque<double> w_filter_window_;

  object_state.resize(5);

  auto xy_v = obstacle_features.back().xy_velocity();
  auto xy_v0 = (obstacle_features.end() - 10)->xy_velocity();
  dt = 0.12;
  heading = std::atan2(xy_v.y(), xy_v.x());
  v = obstacle_features.back().speed();
  double max_w = std::abs(std::tan(0.52) / 5.0 * v);
  w = tutil::clamp((heading - std::atan2(xy_v0.y(), xy_v0.x())) / 0.4, -max_w,
                   max_w);
  obstacle_w = w;
  if (!kalman_filter_->getInitialized()) {
    TK_LOG_ERROR << "can not find this obstacle!!!";
  }

  Eigen::VectorXd z(4);
  z << obstacle_features.back().xy_center().x(),
      obstacle_features.back().xy_center().y(), v, heading;
  kalman_filter_->predict(dt);
  kalman_filter_->update(z);
  object_state = kalman_filter_->getState();
  //  TK_LOG_INFO << object_state[0] << " " << object_state[1] << " "
  //                 << object_state[2] << " " << object_state[3] << " "
  //                 << object_state[4] << " "
  //                 <<
  //                 obstacle_features.junction_features().back().xy_center().x()
  //                 << "
  //                 "
  //                 <<
  //                 obstacle_features.junction_features().back().xy_center().y()
  //                 << "
  //                 "
  //                 << obstacle_features.junction_features().back().speed() <<
  //                 " "
  //                 <<
  //                 atan2(obstacle_features.junction_features().back().xy_velocity().y(),
  //                          obstacle_features.junction_features().back().xy_velocity().x())
  //                 << " " << w << " obw:" << obstacle_w;
  object_state[4] = tutil::clamp(object_state[4], -max_w, max_w);
  w = object_state[4];

  if (std::isnan(object_state[0]) || true)
    TK_LOG_WARN << "kalman_state:\n"
                   << object_state << "\nA:\n"
                   << kalman_filter_->getInitialized() << "\nP:\n"
                   << kalman_filter_->getP();
}
}  // namespace prediction
}  // namespace TK