// Copyright 2024, TK Inc. All rights reserved

#pragma once

#include <TK/common/common.h>

#include <cstddef>

#include "../param/sys_param.h"
#include "../port/frame.h"

namespace TK {
namespace prediction {
namespace util {

extern const SysParam& sys_config_;

class HistoryFrame : private std::shared_ptr<port::Frame> {
 public:
  HistoryFrame();
  // port::Frame* GetHistoryFrame();
  bool SetHistoryFrame(const std::shared_ptr<port::Frame>& frame);
  void UpdateHistoryFrame(const tport::VehiclePose& vehicle);
  port::Frame* operator->();
  bool operator==(std::nullptr_t);
  bool operator!=(std::nullptr_t);
};
extern const tcommon::model::Truck& model_;
extern HistoryFrame last_frame_;
extern const double kHighwayLaneWidth;
extern const double kHighwayLaneHalfWidth;
extern const double kHighwayEmergencyLaneWidth;
extern const double kHighwayEmergencyLaneHalfWidth;
extern const double kDt;

}  // namespace util
}  // namespace prediction
}  // namespace TK
