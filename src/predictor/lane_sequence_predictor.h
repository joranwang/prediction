// Copyright 2021, TK Inc. All rights reserved

#ifndef TK_PREDICTION_PREDICTOR_LANE_SEQUENCE_PREDICTOR_H_
#define TK_PREDICTION_PREDICTOR_LANE_SEQUENCE_PREDICTOR_H_

#include "predictor.h"
#include "straight_predictor.h"

namespace TK {
namespace prediction {
namespace predict {

class LaneSequencePredictor : public Predictor {
 public:
  /**
   * @brief Constructor
   */
  LaneSequencePredictor() = default;

  void Init() override;

  /**
   * @brief Make prediction
   * @param Obstacle pointer
   * @param Obstacles container
   * @return If predicted successfully
   */
  tpnc::Status Predict(const data::Frame& frame,
                       data::PredictionObstacle& obstacle) override final;

 private:
  bool DrawSequeceTrajectoryPoints(const data::PredictionObstacle& obstacle,
                                   const data::Sections& sections,
                                   double total_predict_time, double period,
                                   tport::Trajectory& predict_traj);
  bool DrawJunctionTrajectoryPoints(data::PredictionObstacle& obstacle,
                                    double total_predict_time, double period,
                                    tport::Trajectory& predict_traj);
  bool GetLateralPolynomial(const data::PredictionObstacle& obstacle,
                            double time_to_end_state, double v, double l_0,
                            double l_1, std::array<double, 6>* coefficients);
  bool GetLongitudinalPolynomial(const data::PredictionObstacle& obstacle,
                                 std::pair<double, double>* lon_end_state,
                                 double v_l, double s,
                                 std::array<double, 5>* coefficients);
  double EvaluateLateralPolynomial(const std::array<double, 6>& coeffs,
                                   double t, uint32_t order, double end_t,
                                   double end_v);
  double EvaluateLongitudinalPolynomial(const std::array<double, 5>& coeffs,
                                        double t, uint32_t order, double end_t,
                                        double end_v);

 private:
  std::unique_ptr<StraightPredictor> straight_predictor_ = nullptr;
};

}  // namespace predict
}  // namespace prediction
}  // namespace TK

#endif  // TK_PREDICTION_PREDICTOR_LANE_SEQUENCE_PREDICTOR_H_
