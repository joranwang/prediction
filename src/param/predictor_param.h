#ifndef TK_PREDICTION_PARAM_PREDICTOR_PARAM_H_
#define TK_PREDICTION_PARAM_PREDICTOR_PARAM_H_

#include <TK/common/config.h>

namespace TK {
namespace prediction {

/**
 * @brief config class can only be constructed by singleton
 */
class PredictionPredictorParam {
  //预测步长
  MEMBER_BASIC_TYPE(double, total_predict_time, 5.0);
  //程序运行时间
  MEMBER_BASIC_TYPE(double, main_loop_hz, 0.0);
};

class PredictionCurvePredictorParam {
  MEMBER_BASIC_TYPE(double, predict_time_step, 0.2);        // 预测时间步长 (秒)
  MEMBER_BASIC_TYPE(double, min_speed_threshold, 0.3);      // 最小速度阈值
  MEMBER_BASIC_TYPE(double, max_yaw_rate, 0.5);             // 最大角速度 (rad/s)
  MEMBER_BASIC_TYPE(double, yaw_rate_decay_start, 3.0);     // 角速度开始衰减时间
  MEMBER_BASIC_TYPE(double, yaw_rate_decay_factor, 0.95);   // 角速度衰减因子
  MEMBER_BASIC_TYPE(double, yaw_rate_threshold, 0.05);      // 使用弯道预测的角速度阈值
  // 这里假设预测的都是truck，实际上应该根据障碍物的类型，估计其轴距和最大转向角
  MEMBER_BASIC_TYPE(double, kMaxSteerAngle, 0.52);          // rad, ~30度
  MEMBER_BASIC_TYPE(double, kWheelBase, 5.9);               // 轴距
};

}  // namespace prediction
}  // namespace TK

#endif  // TK_PREDICTION_PARAM_PREDICTOR_PARAM_H_
