// Copyright 2024, TK Inc. All rights reserved

#pragma once

#include <TK/common/config.h>

namespace TK {
namespace prediction {

class LocationClassificationTaskParam {
  MEMBER_BASIC_TYPE(double, emergency_lane_ignore_speed_threshold, 5.5);
};

CONFIG_REGISTER(location_classification_task, LocationClassificationTaskParam);

}  // namespace prediction
}  // namespace TK
