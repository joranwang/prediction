//
// Created by zijia on 2021/11/3.
//

#ifndef TK_PREDICTION_DATA_FRAME_H_
#define TK_PREDICTION_DATA_FRAME_H_

#include "../util/util.h"
#include "prediction_obstacle.h"
#include "section.h"

namespace TK {
namespace prediction {
namespace data {

class Frame final : public tport::Environment {
 public:
  Frame() = default;

  Frame(const tport::Environment& env) : tport::Environment(env) {}

  // Getter for cur_section component
  const Section& cur_section() const {
    return sections_.at(sections_.current_section_idx());
  }
  Section* mutable_cur_section() {
    return &(sections_.at(sections_.current_section_idx()));
  }

  MEMBER_COMPLEX_TYPE(Sections, sections);
  MEMBER_COMPLEX_TYPE(Sections, complete_sections);
  MEMBER_COMPLEX_TYPE(Sections, junction_successors);
  MEMBER_COMPLEX_TYPE(Sections, junction_predecessors);
  MEMBER_COMPLEX_TYPE(Sections, intersection_core_sections);
  MEMBER_COMPLEX_TYPE(tport::Contour2D, intersection);
  MEMBER_BASIC_TYPE(uint64_t, timestamp, 0);
};

/**
 * @brief prediction module output
 */
class PredictionResult {
  MEMBER_COMPLEX_TYPE(PredictionObstacles, predict_obstacles);
  MEMBER_COMPLEX_TYPE(PredictionObstacles, predict_out_of_map_obstacles);
};

}  // namespace data
}  // namespace prediction
}  // namespace TK

#endif  // TK_PREDICTION_DATA_FRAME_H_
