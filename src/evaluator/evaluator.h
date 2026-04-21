// Copyright 2021, TK Inc. All rights reserved
#ifndef TK_PREDICTION_EVALUATOR_EVALUATOR_H_
#define TK_PREDICTION_EVALUATOR_EVALUATOR_H_

#include "../config.h"
#include "../data/frame.h"
#include "../util/coordinate.h"

namespace TK {
namespace prediction {
namespace evaluate {

class Evaluator {
 public:
  /**
   * @brief Constructor
   */
  Evaluator() = default;

  /**
   * @brief Destructor
   */
  virtual ~Evaluator() = default;

  /**
   * @brief Evaluate an obstacle
   * @param Obstacle pointer
   * @param Obstacles container
//             */
  virtual tpnc::Status CruiseEvaluate(const data::Frame& frame,
                                      data::PredictionObstacle& obstacle) = 0;

  virtual tpnc::Status JunctionEvaluate(const data::Frame& frame,
                                        data::PredictionObstacle& obstacle) = 0;

  virtual tpnc::Status OutOfMapEvaluate(const data::Frame& frame,
                                        data::PredictionObstacle& obstacle) {
    TK_LOG_INFO << "out of map!";
    return tpnc::Status::OK();
  }

  virtual void Update(){};

  virtual void Reset() = 0;
};

}  // namespace evaluate
}  // namespace prediction
}  // namespace TK

#endif  // TK_PREDICTION_EVALUATOR_EVALUATOR_H_