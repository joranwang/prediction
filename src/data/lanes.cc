// Copyright 2021, TK Inc. All rights reserved

#include "lanes.h"

namespace TK {
namespace prediction {
namespace data {

bool Lanes::CheckLanesPointsEmpty() const {
  for (auto it = begin(); it != end(); ++it) {
    if (!it->empty()) {
      return false;
    }
  }
  return true;
}

bool Lanes::CheckLaneIdValid() const {
  for (auto it = begin(); it != end(); ++it) {
    if (it->id() == "-1") {
      return false;
    }
  }
  return true;
}

bool Lanes::FindLaneFromId(Lane& lane, const std::string& id) const {
  auto it = std::find_if(begin(), end(),
                         [id](const auto& lane) { return lane.id() == id; });
  if (it == end()) {
    return false;
  }
  lane = *it;
  return true;
}

bool Lanes::FindLaneFromIdx(Lane& lane, int idx) const {
  auto it = std::find_if(begin(), end(),
                         [idx](const auto& lane) { return lane.idx() == idx; });
  if (it == end()) {
    return false;
  }
  lane = *it;
  return true;
}

Lane* Lanes::GetMutableLaneFromId(const std::string& id) {
  auto it = std::find_if(begin(), end(),
                         [id](const auto& lane) { return lane.id() == id; });
  if (it == end()) {
    return nullptr;
  }
  return &(*it);
}

Lane* Lanes::GetMutableLaneFromIdx(int idx) {
  auto it = std::find_if(begin(), end(),
                         [idx](const auto& lane) { return lane.idx() == idx; });
  if (it == end()) {
    return nullptr;
  }
  return &(*it);
}

std::string Lanes::GetLaneIdFromIdx(int idx) const {
  auto it = std::find_if(begin(), end(),
                         [idx](const auto& lane) { return lane.idx() == idx; });
  std::string id = "-1";
  if (it != end()) {
    id = it->id();
  }
  return id;
}

int Lanes::GetLaneIdxFromId(const std::string& id) const {
  auto it = std::find_if(begin(), end(),
                         [id](const auto& lane) { return lane.id() == id; });
  int idx = -1;
  if (it != end()) {
    idx = it->idx();
  }
  return idx;
}

std::string Lanes::GetRightLaneIdFromId(const std::string& id) const {
  std::string right_id = "-1";
  auto it = std::find_if(begin(), end(),
                         [id](const auto& lane) { return lane.id() == id; });
  if (it == end()) {
    return right_id;
  }
  return GetLaneIdFromIdx(it->idx() + 1);
}

std::string Lanes::GetLeftLaneIdFromId(const std::string& id) const {
  std::string right_id = "-1";
  auto it = std::find_if(begin(), end(),
                         [id](const auto& lane) { return lane.id() == id; });
  if (it == end()) {
    return right_id;
  }
  return GetLaneIdFromIdx(it->idx() - 1);
}

const Lane& Lanes::FindLongestLane() const {
  auto it = std::max_element(begin(), end(),
                             [](const auto& lane0, const auto& lane1) {
                               return lane0.size() < lane1.size();
                             });
  return *it;
}

}  // namespace data
}  // namespace prediction
}  // namespace TK
