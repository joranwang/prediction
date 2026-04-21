// Copyright 2024, TK Inc. All rights reserved

#pragma once

#include <TK/common/config.h>

namespace TK {
namespace prediction {

class TrajectoryPredictTaskParam {
  MEMBER_BASIC_TYPE(double, dt, 10.0);
  MEMBER_BASIC_TYPE(double, acceleration_bandwidth, 1.0);
  MEMBER_BASIC_TYPE(double, total_time, 8.0);
  MEMBER_BASIC_TYPE(double, lane_change_time, 8.0);
};

CONFIG_REGISTER(trajectory_predict_task, TrajectoryPredictTaskParam);

}  // namespace prediction
}  // namespace TK
