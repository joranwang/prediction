// Copyright 2021, TK Inc. All rights reserved

#ifndef TK_PREDICTION_PREDICTOR_STRAIGHT_PREDICTOR_H_
#define TK_PREDICTION_PREDICTOR_STRAIGHT_PREDICTOR_H_

#include "predictor.h"

namespace TK {
namespace prediction {
namespace predict {

class StraightPredictor : public Predictor {
 public:
  /**
   * @brief Constructor
   */
  StraightPredictor() = default;

  void Init() override;

  /**
   * @brief Make prediction
   * @param Obstacle pointer
   * @param Obstacles container
   * @return If predicted successfully
   */
  tpnc::Status Predict(const data::Frame& frame,
                       data::PredictionObstacle& obstacle) override final;
};

}  // namespace predict
}  // namespace prediction
}  // namespace TK

#endif  // TK_PREDICTION_PREDICTOR_LANE_SEQUENCE_PREDICTOR_H_
