// Copyright 2021, TK Inc. All rights reserved

#ifndef TK_PREDICTION_PREDICTOR_PREDICTOR_H_
#define TK_PREDICTION_PREDICTOR_PREDICTOR_H_

#include "../config.h"
#include "../data/frame.h"
#include <absl/strings/str_format.h>

namespace TK {
namespace prediction {
namespace predict {

class Predictor {
 public:
  /**
   * @brief Constructor
   */
  Predictor() = default;

  /**
   * @brief Destructor
   */
  virtual ~Predictor() = default;

  virtual void Init() = 0;

  /**
   * @brief Make prediction
   * @param Obstacle pointer
   * @param Obstacles container
   * @return If predicted successfully
   */
  virtual tpnc::Status Predict(const data::Frame& frame,
                               data::PredictionObstacle& obstacle) = 0;
};

}  // namespace predict
}  // namespace prediction
}  // namespace TK

#endif  // TK_PREDICTION_PREDICTOR_PREDICTOR_H_
