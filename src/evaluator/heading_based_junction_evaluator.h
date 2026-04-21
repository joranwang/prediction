//
// Created by zijia on 2021/10/29.
//

#ifndef TK_PREDICTION_EVALUATOR_HEADING_BASED_JUNCTION_EVALUATOR_H_
#define TK_PREDICTION_EVALUATOR_HEADING_BASED_JUNCTION_EVALUATOR_H_

#include <unordered_map>
#include "evaluator.h"

namespace TK {
namespace prediction {
namespace evaluate {

class HeadingJunctionEvaluator : public Evaluator {
 public:
  /**
   *@brief Constructor
   */
  HeadingJunctionEvaluator() = default;

  /**
   * @brief Evaluate an obstacle
   * @param Obstacle pointer
   * @param Obstacles container
   */
  tpnc::Status CruiseEvaluate(
      const data::Frame& frame,
      data::PredictionObstacle& obstacle) override final;

  tpnc::Status JunctionEvaluate(
      const data::Frame& frame,
      data::PredictionObstacle& obstacle) override final;

  void Reset() override;

 private:
  bool GetJunctionLane(const data::Frame& frame, data::Lane& junction_lane,
                       int& junction_section_idx);

  bool CompleteJunctionLane(const data::Frame& frame,
                            data::Lane& junction_lane);
};

}  // namespace evaluate
}  // namespace prediction
}  // namespace TK

#endif  // TK_PREDICTION_EVALUATOR_HEADING_BASED_JUNCTION_EVALUATOR_H_
