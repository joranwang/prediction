#ifndef TK_PREDICTION_PARAM_STATE_ESTIMATOR_PARAM_H_
#define TK_PREDICTION_PARAM_STATE_ESTIMATOR_PARAM_H_

#include <TK/common/config.h>

namespace TK {
namespace prediction {

class StateEstimatorParam {
  // 过程噪声
  MEMBER_BASIC_TYPE(double, process_noise_x, 0.5); //卡车 0.5, 小型车辆 2.0
  MEMBER_BASIC_TYPE(double, process_noise_y, 0.5);
  MEMBER_BASIC_TYPE(double, process_noise_v, 0.1);
  MEMBER_BASIC_TYPE(double, process_noise_yaw, 0.1);
  MEMBER_BASIC_TYPE(double, process_noise_yaw_rate, 0.05);

  // 观测噪声
  MEMBER_BASIC_TYPE(double, obs_noise_x, 2.0);
  MEMBER_BASIC_TYPE(double, obs_noise_y, 2.0);
  MEMBER_BASIC_TYPE(double, obs_noise_v, 0.5);
  MEMBER_BASIC_TYPE(double, obs_noise_yaw, 0.2);

  // 历史管理
  MEMBER_BASIC_TYPE(int, max_history_size, 50);
  MEMBER_BASIC_TYPE(int, max_lost_count, 10);
  MEMBER_BASIC_TYPE(int, min_frames_to_predict, 5);

   // ======== 角速度估计 ========
  MEMBER_BASIC_TYPE(int, yaw_rate_window_size, 5);          // 角速度估计窗口大小
  MEMBER_BASIC_TYPE(double, max_yaw_rate, 0.5);             // 最大角速度限制 (rad/s)
  MEMBER_BASIC_TYPE(double, min_speed_for_yaw, 0.3);        // 计算航向角的最小速度
};

}  // namespace prediction
}  // namespace TK

#endif  // TK_PREDICTION_PARAM_STATE_ESTIMATOR_PARAM_H_