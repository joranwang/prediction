//
// Created by zijia on 2021/10/29.
//

#ifndef TK_PREDICTION_EVALUATOR_MAP_TOPOLOGICAL_JUNCTION_EVALUATOR_H_
#define TK_PREDICTION_EVALUATOR_MAP_TOPOLOGICAL_JUNCTION_EVALUATOR_H_

#include <unordered_map>
#include "evaluator.h"

namespace TK {
namespace prediction {
namespace evaluate {

class MapTopoJunctionEvaluator : public Evaluator {
 public:
  /**
   *@brief Constructor
   */
  MapTopoJunctionEvaluator() = default;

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
  void SolveVectorFeature(const tport::VehicleStatus& vehicle_info,
                          const data::PredictionObstacle& obstacle,
                          const data::Sections& optional_sucs,
                          std::vector<std::vector<double>>& vec_scores);

  void SolveHeadingAverage(const tport::VehicleStatus& vehicle_info,
                           const data::PredictionObstacle& obstacle,
                           const data::Sections& optional_sucs,
                           std::vector<std::vector<double>>& vec_scores);

  void SolveHeadingFitLine(const tport::VehicleStatus& vehicle_info,
                           const data::PredictionObstacle& obstacle,
                           const data::Sections& optional_sucs,
                           std::vector<std::vector<double>>& vec_scores);

  void NormalizationFeature(std::vector<std::vector<double>>& vec_scores);

  void SolveFinalScores(const std::vector<std::vector<double>>& vec_scores,
                        data::Sections& optional_sucs);

  void FilterSuccessorsByPredecessor(
      const data::Sections& junction_predecessors,
      const data::PredictionObstacle& obstacle, data::Sections& optional_sucs);
};

}  // namespace evaluate
}  // namespace prediction
}  // namespace TK

#endif  // TK_PREDICTION_EVALUATOR_MAP_TOPOLOGICAL_JUNCTION_EVALUATOR_H_
