//
// Created by rhine on 2023/5/23.
//

#ifndef TK_PREDICTION_STATE_LATTICE_PARAM_H
#define TK_PREDICTION_STATE_LATTICE_PARAM_H
#include <TK/common/config.h>
#include "vector"
namespace TK {
namespace prediction {

typedef struct CalibrateValue {
  double x;
  double y;
  double yaw;
  double arc_length;
  double front_wheel_middle;
  double front_wheel_final;
  double rear_wheel_middle;
  double rear_wheel_final;
} CalibrateValue;

class StateLatticeParam {
  MEMBER_BASIC_TYPE(bool, enable, false);
  MEMBER_BASIC_TYPE(double, max_dis, 25.0);
  MEMBER_BASIC_TYPE(double, delta_arc_length, 0.5);
  MEMBER_BASIC_TYPE(double, delta_front_wheel_middle, 0.02);
  MEMBER_BASIC_TYPE(double, delta_front_wheel_final, 0.02);
  MEMBER_BASIC_TYPE(double, delta_rear_wheel_middle, 0.02);
  MEMBER_BASIC_TYPE(double, delta_rear_wheel_final, 0.02);
  MEMBER_BASIC_TYPE(int, optimal_trajectory_iteration, 50);
  MEMBER_BASIC_TYPE(double, optimal_trajectory_convergence_cost, 0.5);
  MEMBER_BASIC_TYPE(double, optimal_x_weight, 0.5);
  MEMBER_BASIC_TYPE(double, optimal_y_weight, 3.0);
  MEMBER_BASIC_TYPE(double, optimal_yaw_weight, 7.0);
  MEMBER_BASIC_TYPE(double, optimal_trajectory_learning_ratio, 0.1);
  MEMBER_BASIC_TYPE(double, optimal_trajectory_interval, 0.5);
  MEMBER_BASIC_TYPE(double, lateral_sample_interval, 0.5);
  MEMBER_BASIC_TYPE(double, lateral_sample_total_dis, 3.0);
  MEMBER_BASIC_TYPE(double, single_phase_arc_length, 11.5);
  MEMBER_BASIC_TYPE(int, path_size, 50);
  MEMBER_BASIC_TYPE(double, stitch_path_length, 0.0);
  MEMBER_BASIC_TYPE(double, expand_value, 1.2);
  MEMBER_COMPLEX_TYPE(std::vector<CalibrateValue>, lookup_table);
};

CONFIG_REGISTER(state_lattice, StateLatticeParam);

}  // namespace prediction
}  // namespace TK
#endif  // TK_PREDICTION_STATE_LATTICE_PARAM_H
