// Copyright 2024, TK Inc. All rights reserved

#pragma once

#include <TK/common/config.h>
#include <vector>

namespace TK {
namespace prediction {

class KfModifiedTaskParam {
  MEMBER_COMPLEX_TYPE(std::vector<double>, process_variance);
  MEMBER_COMPLEX_TYPE(std::vector<double>, measure_variance);
  MEMBER_BASIC_TYPE(double, kalman_gain_tol, 0.001);
  MEMBER_BASIC_TYPE(double, acceleration_bandwidth, 0.001);
  MEMBER_BASIC_TYPE(int, kalman_gain_max_iter, 100);
};

CONFIG_REGISTER(kf_modified_task, KfModifiedTaskParam);

}  // namespace prediction
}  // namespace TK
