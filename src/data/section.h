//
// Created by zijia on 2022/3/3.
//

#ifndef TK_PREDICTION_DATA_SECTION_H_
#define TK_PREDICTION_DATA_SECTION_H_

#include "lanes.h"

namespace TK {
namespace prediction {
namespace data {

class Section {
 public:
  // Getter for id component
  int id() const { return id_; }

  // Setter for id component
  void set_id(const int id) { id_ = id; }

  // Getter for lanes component
  const Lanes& lanes() const { return lanes_; }

  // Setter for lanes component
  Lanes* mutable_lanes() { return &lanes_; }

  // Getter for predecessors component
  const std::vector<int>& predecessors() const { return predecessors_; }

  // Setter for predecessors component
  std::vector<int>* mutable_predecessors() { return &predecessors_; }

  // Getter for successors component
  const std::vector<int>& successors() const { return successors_; }

  // Setter for successors component
  std::vector<int>* mutable_successors() { return &successors_; }

 private:
  int id_;

  Lanes lanes_;

  std::vector<int> predecessors_;

  std::vector<int> successors_;
};

class Sections : public std::vector<Section> {
 public:
  /**
   *@brief find current section idx
   */
  void FindCurSectionIdx();

  // Getter for current_region_idx component
  int current_section_idx() const { return current_section_idx_; }

  // Getter for current_region component
  int current_region() const { return current_region_; }

  // Setter for current_region component
  void set_current_region(const int current_region) {
    current_region_ = current_region;
  }

  bool FindSectionFromId(Section& section, int id) const;

  bool FindSectionFromId(int id);

 private:
  int current_section_idx_ = -1;

  int current_region_ = -1;
};

}  // namespace data
}  // namespace prediction
}  // namespace TK

#endif  // TK_PREDICTION_DATA_SECTION_H_
