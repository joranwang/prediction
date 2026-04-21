#ifndef TK_PREDICTION_PARAM_EVALUATOR_MAP_TOPO_JUNCTION_EVALUATOR_PARAM_H_
#define TK_PREDICTION_PARAM_EVALUATOR_MAP_TOPO_JUNCTION_EVALUATOR_PARAM_H_

#include <TK/common/config.h>

namespace TK {
namespace prediction {

/**
 * @brief config class can only be constructed by singleton
 */
class MapTopoJunctionEvaluatorParam {
  MEMBER_BASIC_TYPE(double, min_history_size_to_predict, 0.0);
  MEMBER_BASIC_TYPE(double, vector_coeff, 0.0);
  MEMBER_BASIC_TYPE(double, heading_ave_coeff, 0.0);
  MEMBER_BASIC_TYPE(double, heading_fit_line_coeff, 0.0);
};

}  // namespace prediction
}  // namespace TK

#endif  // TK_PREDICTION_PARAM_EVALUATOR_MAP_TOPO_JUNCTION_EVALUATOR_PARAM_H_
