
#include "util.h"

namespace TK {
namespace prediction {
namespace util {

std::pair<double, double> LineFit(const std::vector<double>& values) {
  if (values.empty())
    return {0, 0};
  int len = values.size();
  double x_mean = 0;
  double y_mean = 0;
  double nume = 0;
  double deno = 0;
  for (int i = 0; i < len; i++) {
    x_mean += i;
    y_mean += values[i];
  }
  x_mean /= len;
  y_mean /= len;
  for (int i = 0; i < len; i++) {
    nume += (i - x_mean) * (values[i] - y_mean);
    deno += (i - x_mean) * (i - x_mean);
  }
  double k = nume / deno;
  double b = y_mean - k * x_mean;
  return {k, b};
}

bool IsLaneTypeJunction(int lane_type) {
  const auto config = tpnc::Singleton<PredictionParam>::GetInstance();
  if (config->project_type() == "highway") {
    if (static_cast<data::Lane::HighwayRegionType>(lane_type) ==
        data::Lane::HighwayRegionType::JUNCTION) {
      return true;
    }
  } else if (config->project_type() == "port") {
    if (static_cast<data::Lane::PortRegionType>(lane_type) ==
            data::Lane::PortRegionType::CROSS ||
        static_cast<data::Lane::PortRegionType>(lane_type) ==
            data::Lane::PortRegionType::CONNECTION) {
      return true;
    }
  }
  return false;
}

// XXX: may duplicated
bool IsLaneTypeJunctionWithYard(int lane_type) {
  const auto config = tpnc::Singleton<PredictionParam>::GetInstance();
  if (config->project_type() == "highway") {
    if (static_cast<data::Lane::HighwayRegionType>(lane_type) ==
        data::Lane::HighwayRegionType::JUNCTION) {
      return true;
    }
  } else if (config->project_type() == "port") {
    if (static_cast<data::Lane::PortRegionType>(lane_type) ==
            data::Lane::PortRegionType::CROSS ||
        static_cast<data::Lane::PortRegionType>(lane_type) ==
            data::Lane::PortRegionType::YARD_CROSS ||
        static_cast<data::Lane::PortRegionType>(lane_type) ==
            data::Lane::PortRegionType::CONNECTION) {
      return true;
    }
  }
  return false;
}
// void FindAllJunctionSuccessorsBySection(const data::Sections&
// complete_sections,
//                                        const std::vector<int>& successor_ids,
//                                        data::Sections& successors) {
//  for (auto id : successor_ids) {
//    data::Section successor;
//    if (!complete_sections.FindSectionFromId(successor, id)) {
//      continue;
//    };
//    if (!IsLaneTypeAllJunction(successor.lanes().front().type())) {
//      if (!successors.FindSectionFromId(id)) {
//        successors.emplace_back(successor);
//      }
//    } else {
//      FindAllJunctionSuccessorsBySection(complete_sections,
//                                         successor.successors(), successors);
//    }
//  }
//}

// void FindAllJunctionPredecessorsBySection(
//    const data::Sections& complete_sections,
//    const std::vector<int>& predecessors_ids, data::Sections& predecessors) {
//  for (auto id : predecessors_ids) {
//    data::Section predecessor;
//    if (!complete_sections.FindSectionFromId(predecessor, id)) {
//      continue;
//    };
//    if (!IsLaneTypeAllJunction(predecessor.lanes().front().type())) {
//      if (!predecessors.FindSectionFromId(id)) {
//        predecessors.emplace_back(predecessor);
//      }
//    } else {
//      FindAllJunctionPredecessorsBySection(
//          complete_sections, predecessor.predecessors(), predecessors);
//    }
//  }
//}

bool CheckIntersectLanes(const data::Lane& lane1, const data::Lane& lane2) {
  auto vec_x = lane1.front().x() - lane1.back().x();
  auto vec_y = lane1.front().y() - lane1.back().y();
  auto vec_x1 = lane1.front().x() - lane2.front().x();
  auto vec_y1 = lane1.front().y() - lane2.front().y();
  auto vec_x2 = lane1.front().x() - lane2.back().x();
  auto vec_y2 = lane1.front().y() - lane2.back().y();
  if ((vec_x * vec_y1 - vec_x1 * vec_y) * (vec_x * vec_y2 - vec_x2 * vec_y) >=
      0) {
    return false;
  };
  vec_x = lane2.front().x() - lane2.back().x();
  vec_y = lane2.front().y() - lane2.back().y();
  vec_x1 = lane2.front().x() - lane1.front().x();
  vec_y1 = lane2.front().y() - lane1.front().y();
  vec_x2 = lane2.front().x() - lane1.back().x();
  vec_y2 = lane2.front().y() - lane1.back().y();
  if ((vec_x * vec_y1 - vec_x1 * vec_y) * (vec_x * vec_y2 - vec_x2 * vec_y) >=
      0) {
    return false;
  };
  return true;
}

// template <class T>
void Normalization(std::vector<double>& vec) {
  auto it_max = std::max_element(vec.begin(), vec.end());
  auto it_min = std::min_element(vec.begin(), vec.end());
  double max = *it_max;
  double min = *it_min;
  for (auto& it : vec) {
    it = (it - min) / (max - min);
  }
}

}  // namespace util
}  // namespace prediction
}  // namespace TK
