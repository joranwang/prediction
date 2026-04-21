// Copyright 2024, TK Inc. All rights reserved

#pragma once

#include <TK/common/config.h>

namespace TK {
namespace prediction {

class IntentPredictTaskParam {
  MEMBER_BASIC_TYPE(double, threshold_arg_lat_displacement, 10.0);
  MEMBER_BASIC_TYPE(int, determined_frame_num, 5);
  MEMBER_BASIC_TYPE(int, intent_predict_frame_num, 5);
  MEMBER_BASIC_TYPE(double, max_reverse_displacement_ratio, 0.8);
  MEMBER_BASIC_TYPE(double, threshold_lane_change_redundant_dis, 0.0);
  MEMBER_BASIC_TYPE(double, threshold_merge_acc, 0.8);
  MEMBER_BASIC_TYPE(double, threshold_merge_speed, 0.8);
  MEMBER_BASIC_TYPE(std::vector<double>, threshold_merge_collision_time_table,
                    {});
  MEMBER_BASIC_TYPE(std::vector<double>, threshold_merge_cutin_distance_table,
                    {});
};

CONFIG_REGISTER(intent_predict_task, IntentPredictTaskParam);

}  // namespace prediction
}  // namespace TK
