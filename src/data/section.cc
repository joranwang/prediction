//
// Created by zijia on 2022/3/3.
//

#include "section.h"

namespace TK {
namespace prediction {
namespace data {

void Sections::FindCurSectionIdx() {
  for (int sec_idx = 0; sec_idx < this->size(); ++sec_idx) {
    current_section_idx_ = sec_idx;
    const Lane& longest_lane = this->at(sec_idx).lanes().FindLongestLane();
    auto idx = tpnc::util::FindNearestPointIndexInVehicleCoord(longest_lane);
    if (idx >= 0 && idx < longest_lane.size() - 1) {
      break;
    }
  }
}

bool Sections::FindSectionFromId(Section& section, int id) const {
  auto it = std::find_if(begin(), end(),
                         [id](const auto& sec) { return sec.id() == id; });
  if (it == end()) {
    return false;
  }
  section = *it;
  return true;
}

bool Sections::FindSectionFromId(int id) {
  auto it = std::find_if(begin(), end(),
                         [id](const auto& sec) { return sec.id() == id; });
  if (it == end()) {
    return false;
  }
  return true;
}

}  // namespace data
}  // namespace prediction
}  // namespace TK
