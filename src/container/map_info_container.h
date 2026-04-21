// Copyright 2021, TK Inc. All rights reserved

#ifndef TK_PREDICTION_CONTAINER_MAP_INFO_CONTAINER_H_
#define TK_PREDICTION_CONTAINER_MAP_INFO_CONTAINER_H_

#include "container.h"

namespace TK {
namespace prediction {
namespace contain {

class MapInfoContainer : public Container {
 public:
  virtual ~MapInfoContainer() = default;

  void GetForwardTargetLane(const data::Sections& sections,
                            const data::Lane& ref_lane, size_t ref_idx,
                            int cur_sec_idx, double target_lane_length,
                            data::Lane& target_lane);

  void GetBackwardTargetLane(const data::Sections& sections,
                             const data::Lane& ref_lane, size_t ref_idx,
                             int cur_sec_idx, double target_lane_length,
                             data::Lane& target_lane);

  bool GetJunctionCoreSections(const data::Sections& sections,
                               const data::Sections& full_sections,
                               data::Sections& junction_predecessors,
                               data::Sections& junction_successors,
                               data::Sections& intersection_core_sections);

 private:
  /**
   * @brief 一般路口
   * @detail 十字路口
   * */
  bool GetNormalIntersectionCoreSections(
      const data::Sections& sections, const data::Sections& full_sections,
      data::Sections& junction_predecessors,
      data::Sections& junction_successors,
      data::Sections& intersection_core_sections);

  /**
   * @brief 丁字路口
   * @detail 入口的后继是路口,出口的前序是路口
   * */
  bool GetTShapeIntersectionCoreSections(const data::Sections& sections,
                                         const data::Sections& current_sections,
                                         data::Sections& junction_predecessors,
                                         data::Sections& junction_successors);

  /**
   * @brief 获取路口车道
   * @detail 根据PortRegionType是否为CROSS或者CONNECTION判断是否处于路口
   * */
  bool GetJunctionlane(const data::Sections& sections,
                       data::Lane& junction_lane);

  /**
   * @brief 选出路口section
   *  选出filter_sections 80m范围内的路口直道
   *  选出core_sections 10m范围内的filter_sections
   * */
  void SoftFilterSections(const data::Lane& junction_lane,
                          const data::Sections& full_sections,
                          data::Sections& filter_sections,
                          data::Sections& core_sections);

  /**
   * @brief 给定section判断是否在当前section左右两侧一定范围内
   * 1. distance
   * 2. turn_type
   * */
  bool SectionsLeftRightFilter(tport::Point2D cur_sec_pt1,
                               tport::Point2D cur_sec_pt2,
                               tport::Point2D section_pt, int turn_type);

  void FindNormalInterSectionSuccessorsBySection(
      const data::Sections& complete_sections,
      const std::vector<int>& successor_ids, data::Sections& successors);

  void FindNormalInterSectionPredecessorsBySection(
      const data::Sections& complete_sections,
      const std::vector<int>& predecessors_ids, data::Sections& predecessors);
};

}  // namespace contain
}  // namespace prediction
}  // namespace TK

#endif  // TK_PREDICTION_CONTAINER_MAP_INFO_CONTAINER_H_
