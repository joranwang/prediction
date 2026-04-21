// Copyright 2021, TK Inc. All rights reserved

#ifndef TK_PREDICTION_CONTAINER_CONTAINER_MANAGER_H_
#define TK_PREDICTION_CONTAINER_CONTAINER_MANAGER_H_

#include "map_info_container.h"
#include "obstacle_container.h"


namespace TK {
namespace prediction {
namespace contain {

class ContainerManager {
 public:
  /**
   * @brief Destructor
   */
  virtual ~ContainerManager() = default;

  /**
   * @brief Initializer
   * @param Prediction config
   */
  bool Init();

  void Reset();

  tpnc::Status Contain(data::Frame& frame, data::PredictionResult& result);

 private:
  tpnc::Status BuildObjsJunctionScenarioFeatures(
      data::Frame& frame, data::PredictionResult& result);

  tpnc::Status BuildObjsCruiseScenarioFeatures(data::Frame& frame,
                                               data::PredictionResult& result);

  void BuildObjCruiseScenarioFeatures(const data::Frame& frame,
                                      const tport::PredictionObstacle& obj,
                                      const data::Lane& ref_line);

  void GetCruiseCurRefLine(const data::Frame& frame, data::Lane& ref_line);

  bool IsObjinJunctionSuccessor(const tport::PredictionObstacle& raw_obj,
                                const data::Sections& junction_successors);

  bool IsObjinJunctionPredecessor(const tport::PredictionObstacle& raw_obj,
                                  const data::Sections& junction_predecessors,
                                  bool find_predecessor, int& id);

  void UpdateOptionalJunctionSuccessors(
      const tport::PredictionObstacle& raw_obj,
      data::Sections& junction_predecessors,
      data::Sections& junction_successors);

  void GetBoundary(const data::Sections& intersection_core_sections,
                   tport::Contour2D& intersection);

  /* @brief 处理所有障碍物的状态估计 */
  void ProcessAllObstacleStates(data::Frame& frame, data::PredictionResult& result);

 private:
  std::unique_ptr<MapInfoContainer> map_info_container_ = nullptr;
  std::unique_ptr<ObstacleContainer> obstacle_container_ = nullptr;
  std::unique_ptr<ObstacleContainer> out_of_map_obstacle_container_ = nullptr;
  std::string last_scenario_type_ = "normal";
  std::string predictor_name_;
};

}  // namespace contain
}  // namespace prediction
}  // namespace TK

#endif  // TK_PREDICTION_CONTAINER_CONTAINER_MANAGER_H_
