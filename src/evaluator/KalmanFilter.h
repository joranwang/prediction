//
// Created by rhine on 2023/7/10.
//

#ifndef TK_PREDICTION_KALMANFILTER_H
#define TK_PREDICTION_KALMANFILTER_H

#include "evaluator.h"
namespace TK {
namespace prediction {

class KalmanFilter {
 public:
  KalmanFilter(const Eigen::MatrixXd& A, const Eigen::MatrixXd& H,
               const Eigen::MatrixXd& P, const Eigen::MatrixXd& Q,
               const Eigen::MatrixXd& R, const double dt)
      : A_(A),
        H_(H),
        P_(P),
        Q_(Q),
        R_(R),
        P0_(P),
        initialized_(false),
        num_state_(A.rows()),
        num_meas_(H.rows()),
        dt_(dt),
        x_state_(Eigen::VectorXd::Zero(A.rows())) {}
  ~KalmanFilter() { TK_LOG_INFO << "reset kalman"; };

  int init(const Eigen::VectorXd& x0);

  int predict(const double dt);

  int update(const Eigen::VectorXd& z);

  int setState(const Eigen::VectorXd& state);

  const Eigen::VectorXd& getState() const { return x_state_; }

  const Eigen::MatrixXd& getP() const { return P_; }

  const bool& getInitialized() const { return initialized_; }

  int setStateTransitionMatrix(const Eigen::MatrixXd& A);

  int setProcessNoiseMatrix(const Eigen::MatrixXd& Q);

  int setMeasurementNoiseMatrix(const Eigen::MatrixXd& R);

 private:
  Eigen::MatrixXd A_;
  Eigen::MatrixXd H_;
  Eigen::MatrixXd P_;
  Eigen::MatrixXd Q_;
  Eigen::MatrixXd R_;
  Eigen::MatrixXd P0_;
  Eigen::VectorXd x_state_;
  bool initialized_;
  int num_state_;
  int num_meas_;
  double dt_;
};

class ObstacleW {
 public:
  ObstacleW(const int id, const Eigen::MatrixXd& A, const Eigen::MatrixXd& H,
            const Eigen::MatrixXd& P, const Eigen::MatrixXd& Q,
            const Eigen::MatrixXd& R, const double dt)
      : id_(id) {
    kalman_filter_ = std::make_shared<KalmanFilter>(A, H, P, Q, R, dt);
  };
  // Getter for predict_obj id
  int id() const { return id_; }

  // Setter for predict_obj id
  void set_id(const int id) { id_ = id; }

  // Getter for predict_obj w_vec
  std::vector<double> w_vec() const { return w_vec_; }

  std::vector<double>* mutable_w_vec() { return &w_vec_; }

  // Setter for predict_obj w_vec
  void set_w_vec(const std::vector<double> w_vec) { w_vec_ = w_vec; }

  std::vector<double>* mutable_obstacle_w_vec() { return &obstacle_w_vec_; }

  std::vector<Eigen::VectorXd>* mutable_x_state() { return &x_state_; }

  // Getter for predict_obj life_count
  int life_count() const { return life_count_; }

  // Setter for predict_obj life_count
  void set_life_count(const int life_count) { life_count_ = life_count; }

  void InitKalmanFilter(const data::JunctionFeatures& obstacle_features,
                        Eigen::VectorXd& object_state, double& obstacle_w);

  void CalKalmanFilter(const data::JunctionFeatures& obstacle_features,
                       Eigen::VectorXd& object_state, double& obstacle_w);

  void InitKalmanFilter(const data::CruiseFeatures& obstacle_features,
                        Eigen::VectorXd& object_state, double& obstacle_w);

  void CalKalmanFilter(const data::CruiseFeatures& obstacle_features,
                       Eigen::VectorXd& object_state, double& obstacle_w);

 private:
  int id_ = 0;
  int life_count_ = 0;
  std::vector<double> w_vec_;
  std::vector<double> obstacle_w_vec_;
  std::vector<Eigen::VectorXd> x_state_;
  std::shared_ptr<KalmanFilter> kalman_filter_;
};
}  // namespace prediction
}  // namespace TK
#endif  // TK_PREDICTION_KALMANFILTER_H
