#ifndef TK_PREDICTION_PARAM_CONTAINER_PARAM_H_
#define TK_PREDICTION_PARAM_CONTAINER_PARAM_H_

#include <TK/common/config.h>

namespace TK {
namespace prediction {

/**
 * @brief config class can only be constructed by singleton
 */
class PredictionContainerParam {
  MEMBER_BASIC_TYPE(double, kLateralShift, 0.0);
  //纵向预测范围
  MEMBER_BASIC_TYPE(double, min_predict_distance, 0.0);
  //预测列表中障碍物留存时间
  MEMBER_BASIC_TYPE(int, obj_contain_time, 0);
  //存储的历史信息容量
  MEMBER_BASIC_TYPE(double, cruise_object_history_memory_size, 0.0);
  MEMBER_BASIC_TYPE(double, junction_object_history_memory_size, 0.0);
  //交叉口目标车道选取距离范围
  MEMBER_BASIC_TYPE(double, junction_map_lane_distance_threshold, 0.0);
};

}  // namespace prediction
}  // namespace TK

#endif  // TK_PREDICTION_PARAM_CONTAINER_PARAM_H_
