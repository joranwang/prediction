// Copyright 2021, TK Inc. All rights reserved

#include "map_info_container.h"
#include "../util/util.h"

namespace TK {
namespace prediction {
namespace contain {

REGISTER(TK::prediction::contain, Container, MapInfo);

void MapInfoContainer::GetForwardTargetLane(const data::Sections& sections,
                                            const data::Lane& ref_lane,
                                            size_t ref_idx, int cur_sec_idx,
                                            double target_lane_length,
                                            data::Lane& target_lane) {
  for (size_t idx = ref_idx; idx < ref_lane.size(); ++idx) {
    target_lane.emplace_back(ref_lane.at(idx));
    if (idx < ref_lane.l_boundary().size()) {
      target_lane.mutable_l_boundary()->emplace_back(
          ref_lane.l_boundary()[idx]);
    }
    if (idx < ref_lane.r_boundary().size()) {
      target_lane.mutable_r_boundary()->emplace_back(
          ref_lane.r_boundary()[idx]);
    }
    int target_lane_idx = target_lane.size() - 1;
    if (target_lane_idx == 0) {
      target_lane.at(target_lane_idx).set_s(0.0);
    } else {
      double prev_s = target_lane.at(target_lane_idx - 1).s();
      double dis = tutil::TwoPointsDistance(target_lane.at(target_lane_idx - 1),
                                            target_lane.at(target_lane_idx));
      target_lane.at(target_lane_idx).set_s(prev_s + dis);
    }
    if (target_lane.at(target_lane_idx).s() >= target_lane_length) {
      return;
    }
  }
  data::Lane ref_lane_sec = ref_lane;
  for (size_t idx = cur_sec_idx + 1; idx < sections.size(); ++idx) {
    for (const auto& lane : sections.at(idx).lanes()) {
      if (std::sqrt(std::pow(lane.front().x() - ref_lane_sec.back().x(), 2) +
                    std::pow(lane.front().y() - ref_lane_sec.back().y(), 2)) <
          1) {
        ref_lane_sec = lane;
        for (size_t lane_idx = 0; lane_idx < lane.size(); ++lane_idx) {
          target_lane.emplace_back(lane.at(lane_idx));
          if (lane_idx < lane.l_boundary().size()) {
            target_lane.mutable_l_boundary()->emplace_back(
                lane.l_boundary()[lane_idx]);
          }
          if (lane_idx < lane.r_boundary().size()) {
            target_lane.mutable_r_boundary()->emplace_back(
                lane.r_boundary()[lane_idx]);
          }
          int target_lane_idx = target_lane.size() - 1;
          double prev_s = target_lane.at(target_lane_idx - 1).s();
          double dis =
              tutil::TwoPointsDistance(target_lane.at(target_lane_idx - 1),
                                       target_lane.at(target_lane_idx));
          target_lane.at(target_lane_idx).set_s(prev_s + dis);
          if (target_lane.at(target_lane_idx).s() >= target_lane_length) {
            return;
          }
        }
      }
    }
  }
}

void MapInfoContainer::GetBackwardTargetLane(const data::Sections& sections,
                                             const data::Lane& ref_lane,
                                             size_t ref_idx, int cur_sec_idx,
                                             double target_lane_length,
                                             data::Lane& target_lane) {
  for (int idx = ref_idx; idx >= 0; --idx) {
    target_lane.insert(target_lane.begin(), ref_lane.at(idx));
    double prev_s = target_lane.at(1).s();
    double dis = tutil::TwoPointsDistance(target_lane.at(0), target_lane.at(1));
    target_lane.at(0).set_s(prev_s - dis);
    if (std::abs(target_lane.at(0).s()) >= target_lane_length) {
      return;
    }
  }
  data::Lane ref_lane_sec = ref_lane;
  for (int idx = cur_sec_idx - 1; idx >= 0; --idx) {
    for (const auto& lane : sections.at(idx).lanes()) {
      if (std::sqrt(std::pow(lane.back().x() - ref_lane_sec.front().x(), 2) +
                    std::pow(lane.back().y() - ref_lane_sec.front().y(), 2)) <
          1) {
        ref_lane_sec = lane;
        for (int lane_idx = lane.size() - 1; lane_idx >= 0; --lane_idx) {
          target_lane.insert(target_lane.begin(), lane.at(lane_idx));
          double prev_s = target_lane.at(1).s();
          double dis =
              tutil::TwoPointsDistance(target_lane.at(1), target_lane.at(0));
          target_lane.at(0).set_s(prev_s - dis);
          if (std::abs(target_lane.at(0).s()) >= target_lane_length) {
            return;
          }
        }
      }
    }
  }
}

bool MapInfoContainer::GetJunctionCoreSections(
    const data::Sections& sections, const data::Sections& full_sections,
    data::Sections& junction_predecessors, data::Sections& junction_successors,
    data::Sections& intersection_core_sections) {
  auto config = tpnc::Singleton<PredictionParam>::GetInstance();
  if (full_sections.empty()) {
    TK_LOG_ERROR << "No full_sections !";
    return false;
  }
  if (config->project_type() == "highway") {
    return GetNormalIntersectionCoreSections(
        sections, full_sections, junction_predecessors, junction_successors,
        intersection_core_sections);
  }

  if (static_cast<data::Lane::PortRegionType>(sections.current_region()) ==
          data::Lane::PortRegionType::YARD ||
      static_cast<data::Lane::PortRegionType>(sections.current_region()) ==
          data::Lane::PortRegionType::YARD_CHANGE ||
      static_cast<data::Lane::PortRegionType>(sections.current_region()) ==
          data::Lane::PortRegionType::YARD_WORK ||
      static_cast<data::Lane::PortRegionType>(sections.current_region()) ==
          data::Lane::PortRegionType::YARD_CROSS) {
    return GetTShapeIntersectionCoreSections(
        full_sections, sections, junction_predecessors, junction_successors);
  }

  data::Lane yard_junction;
  for (int idx = sections.current_section_idx(); idx < sections.size(); ++idx) {
    for (const auto& lane : sections.at(idx).lanes()) {
      if (static_cast<data::Lane::PortRegionType>(lane.type()) ==
          data::Lane::PortRegionType::YARD_CROSS) {
        if (lane.id() == sections.at(idx).lanes().target_point_lane_id()) {
          yard_junction = lane;
          break;
        }
      }
    }
    if (!yard_junction.empty()) {
      break;
    }
  }

  if (yard_junction.empty()) {
    return GetNormalIntersectionCoreSections(
        sections, full_sections, junction_predecessors, junction_successors,
        intersection_core_sections);
  }

  if (util::IsLaneTypeJunction(sections.current_region())) {
    if (tutil::TwoPointsDistance(tport::Point2D(0, 0), yard_junction.front()) <
        20) {
      return GetTShapeIntersectionCoreSections(
          full_sections, sections, junction_predecessors, junction_successors);
    }
  } else if (tutil::TwoPointsDistance(tport::Point2D(0, 0),
                                      yard_junction.front()) < 30) {
    return GetTShapeIntersectionCoreSections(
        full_sections, sections, junction_predecessors, junction_successors);
  }
  return GetNormalIntersectionCoreSections(
      sections, full_sections, junction_predecessors, junction_successors,
      intersection_core_sections);
}

bool MapInfoContainer::GetNormalIntersectionCoreSections(
    const data::Sections& sections, const data::Sections& full_sections,
    data::Sections& junction_predecessors, data::Sections& junction_successors,
    data::Sections& intersection_core_sections) {
  TK_LOG_WARN << "Solve Normal Intersection Core Sections";
  data::Lane junction_lane;
  if (!GetJunctionlane(sections, junction_lane)) {
    TK_LOG_ERROR << "GetJunctionLane failed ! ";
    return false;
  }
  data::Sections filter_sections;
  data::Sections core_sections;  //路口
  SoftFilterSections(junction_lane, full_sections, filter_sections,
                     core_sections);
  if (core_sections.empty()) {
    TK_LOG_WARN << "core_sections empty ! ";
    return false;
  }
  for (const auto& section : filter_sections) {
    for (const auto& core_section : core_sections) {
      // 判断两条section是否相交
      if (util::CheckIntersectLanes(section.lanes().front(),
                                    core_section.lanes().front())) {
        if (!core_sections.FindSectionFromId(section.id())) {
          core_sections.emplace_back(section);
          break;
        }
      }
    }
  }
  intersection_core_sections = core_sections;  //路口计算结束

  for (const auto& section : core_sections) {
    FindNormalInterSectionPredecessorsBySection(
        full_sections, section.predecessors(), junction_predecessors);
    FindNormalInterSectionSuccessorsBySection(
        full_sections, section.successors(), junction_successors);
  }

  if (junction_successors.empty() || junction_predecessors.empty()) {
    TK_LOG_WARN << "Successors or Predecessors empty !";
    return false;
  }
  return true;
}

bool MapInfoContainer::GetJunctionlane(const data::Sections& sections,
                                       data::Lane& junction_lane) {
  for (int idx = sections.current_section_idx(); idx < sections.size(); ++idx) {
    for (const auto& lane : sections.at(idx).lanes()) {
      if (util::IsLaneTypeJunction(lane.type())) {
        if (lane.id() == sections.at(idx).lanes().target_point_lane_id()) {
          junction_lane = lane;
          return true;
        }
      }
    }
  }
  return false;
}

void MapInfoContainer::SoftFilterSections(const data::Lane& junction_lane,
                                          const data::Sections& full_sections,
                                          data::Sections& filter_sections,
                                          data::Sections& core_sections) {
  for (const auto& section : full_sections) {
    if (util::IsLaneTypeJunction(section.lanes().front().type()) &&
        section.lanes().front().turn_type() == 0 &&
        (tutil::TwoPointsDistance(section.lanes().front().front(),
                                  tport::Point2D(0, 0)) < 80 ||
         tutil::TwoPointsDistance(section.lanes().front().back(),
                                  tport::Point2D(0, 0)) < 80)) {
      //          if (IsLaneTypeAllJunction(section.lanes().front().type())) {
      filter_sections.emplace_back(section);
      // 换个思路，用local_map的点去筛选
      if (tutil::TwoPointsDistance(section.lanes().front().front(),
                                   junction_lane.front()) < 10 ||
          tutil::TwoPointsDistance(section.lanes().front().back(),
                                   junction_lane.front()) < 10 ||
          tutil::TwoPointsDistance(section.lanes().back().front(),
                                   junction_lane.front()) < 10 ||
          tutil::TwoPointsDistance(section.lanes().back().back(),
                                   junction_lane.front()) < 10) {
        core_sections.emplace_back(section);
      }
    }
  }
}

void MapInfoContainer::FindNormalInterSectionSuccessorsBySection(
    const data::Sections& complete_sections,
    const std::vector<int>& successor_ids, data::Sections& successors) {
  //  LOG(WARNING) << "successor_ids.size: " << successor_ids.size();
  for (auto id : successor_ids) {
    data::Section successor;
    if (!complete_sections.FindSectionFromId(successor, id)) {
      continue;
    };
    if (!util::IsLaneTypeJunction(successor.lanes().front().type())) {
      if (!successors.FindSectionFromId(id)) {
        successors.emplace_back(successor);
        break;
      }
    }
  }
}

void MapInfoContainer::FindNormalInterSectionPredecessorsBySection(
    const data::Sections& complete_sections,
    const std::vector<int>& predecessors_ids, data::Sections& predecessors) {
  for (auto id : predecessors_ids) {
    //    LOG(WARNING) << "ele: " << id;
    data::Section predecessor;
    if (!complete_sections.FindSectionFromId(predecessor, id)) {
      continue;
    };
    if (!util::IsLaneTypeJunction(predecessor.lanes().front().type())) {
      if (!predecessors.FindSectionFromId(id)) {
        predecessors.emplace_back(predecessor);
        break;
      }
    }
  }
}

bool MapInfoContainer::GetTShapeIntersectionCoreSections(
    const data::Sections& sections, const data::Sections& current_sections,
    data::Sections& junction_predecessors,
    data::Sections& junction_successors) {
  if (current_sections.empty()) {
    return false;
  } else if (current_sections.front().lanes().size() < 2) {
    return false;
  }
  std::set<int> intersec_idxs;
  for (const auto& sec : sections) {
    for (const auto& lane : sec.lanes()) {
      if (util::IsLaneTypeJunctionWithYard(lane.type())) {
        intersec_idxs.insert(sec.id());  // 获取路口的id
      }
    }
  }

  for (const auto& sec : sections) {
    if (util::IsLaneTypeJunctionWithYard(sec.lanes().front().type())) {
      continue;  // 本段section是路口的排除
    }
    bool flag = false;
    for (const auto& sec_pre : sec.predecessors()) {
      std::set<int>::iterator iter =
          find(intersec_idxs.begin(), intersec_idxs.end(), sec_pre);
      if (iter == intersec_idxs.end())
        continue;
      flag = true;
      break;
    }
    bool filter_pass = SectionsLeftRightFilter(
        current_sections.front().lanes().front()[0],
        current_sections.front().lanes().front()[1],
        sec.lanes().front().front(), sec.lanes().front().turn_type());
    if (flag && filter_pass) {
      junction_predecessors.emplace_back(sec);
    }
  }

  for (const auto& sec : sections) {
    bool flag = false;
    for (const auto& sec_suc : sec.successors()) {
      std::set<int>::iterator iter =
          find(intersec_idxs.begin(), intersec_idxs.end(), sec_suc);
      if (iter == intersec_idxs.end())
        continue;
      flag = true;
      break;
    }
    bool filter_pass = SectionsLeftRightFilter(
        current_sections.front().lanes().front()[0],
        current_sections.front().lanes().front()[1], sec.lanes().front().back(),
        sec.lanes().front().turn_type());
    if (flag && filter_pass) {
      junction_successors.emplace_back(sec);
    }
  }

  // debug 画图用
  for (auto sec : junction_predecessors) {
    for (auto pre : sec.lanes()) {
      for (auto lane : pre) {
        TK_LOG_DEBUG << "plot_pre_x" << lane.utm_x() << "plot_pre_y"
                        << lane.utm_y();
      }
    }
  }
  for (auto sec : junction_successors) {
    for (auto pre : sec.lanes()) {
      for (auto lane : pre) {
        TK_LOG_DEBUG << "plot_suc_x" << lane.utm_x() << "plot_suc_y"
                        << lane.utm_y();
      }
    }
  }

  return true;
}

bool MapInfoContainer::SectionsLeftRightFilter(tport::Point2D cur_sec_pt1,
                                               tport::Point2D cur_sec_pt2,
                                               tport::Point2D section_pt,
                                               int turn_type) {
  if (turn_type != 0) {
    return false;  // 当前处于弯道滤除
  }
  tport::Point2D project_pt =
      tutil::FindProjectPointInPath(cur_sec_pt1, cur_sec_pt2, section_pt);
  if ((cur_sec_pt2 - cur_sec_pt1).InnerProd(section_pt - cur_sec_pt1) < 0) {
    return false;  // 本段section之后的部分不考虑
  }
  bool right_side =
      tutil::PointRightofLine(cur_sec_pt1, cur_sec_pt2, section_pt);
  tport::Point2D cur_pt(0.0, 0.0);
  if (right_side) {
    // 右侧选取路径40m范围内的路口, 80m范围内
    return tutil::TwoPointsDistance(project_pt, section_pt) < 40.0 &&
           tutil::TwoPointsDistance(section_pt, cur_pt) < 80.0;
  } else {
    // 右侧选取路径50m范围内的路口, 80m范围内
    return tutil::TwoPointsDistance(project_pt, section_pt) < 50.0 &&
           tutil::TwoPointsDistance(section_pt, cur_pt) < 80.0;
  }
}

}  // namespace contain
}  // namespace prediction
}  // namespace TK
