#ifndef TK_PREDICTION_PARAM_EVALUATOR_EVALUATOR_PARAM_H_
#define TK_PREDICTION_PARAM_EVALUATOR_EVALUATOR_PARAM_H_

#include "map_topo_junction_evaluator_param.h"

namespace TK {
namespace prediction {

/**
 * @brief config class can only be constructed by singleton
 */
class PredictionEvaluatorParam {
  //满足预测条件的障碍物历史信息容量
  MEMBER_BASIC_TYPE(double, min_history_size_to_predict, 0.0);
  // cost_evaluator中判断换道的阈值
  MEMBER_BASIC_TYPE(double, lanechange_threshold, 0.0);
  // heading_junction_evaluator斜率阈值
  MEMBER_BASIC_TYPE(double, turn_theta_threshold, 0.0);
  // heading_junction_evaluator斜率放大倍数
  MEMBER_BASIC_TYPE(int, theta_enlarge_times, -1);

  MEMBER_COMPLEX_TYPE(MapTopoJunctionEvaluatorParam,
                      map_topo_junction_evaluator_param);
};

}  // namespace prediction
}  // namespace TK

#endif  // TK_PREDICTION_PARAM_EVALUATOR_EVALUATOR_PARAM_H_
