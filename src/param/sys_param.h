// Copyright 2024, TK Inc. All rights reserved

#pragma once

#include <TK/common/config.h>

namespace TK {
namespace prediction {

class SysParam {
 public:
  void CalcParam() { dt_ = 1.0 / main_loop_frequency_; }

 private:
  MEMBER_COMPLEX_TYPE(std::vector<std::string>, task_list);
  MEMBER_BASIC_TYPE(int, max_obstacle_liveness, 5);
  MEMBER_BASIC_TYPE(int, max_retained_info_num, 20);
  MEMBER_BASIC_TYPE(double, dt, 0.040);
  MEMBER_BASIC_TYPE(double, main_loop_frequency, 5.0);
  MEMBER_BASIC_TYPE(double, ref_line_front_length, 300.0);
  MEMBER_BASIC_TYPE(double, ref_line_back_length, 30.0);
  MEMBER_BASIC_TYPE(double, static_velocity_threshold, 1.0);
};

CONFIG_REGISTER(prediction_sys, SysParam);

}  // namespace prediction
}  // namespace TK
