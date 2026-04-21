// Copyright 2023, TK Inc. All rights reserved

#include "task.h"

#include <absl/time/clock.h>
#include <absl/time/time.h>

#include "../log.h"

namespace TK {
namespace prediction {
namespace task {

port::ObstaclesInfos Task::obstacles_;
tpnc::Status Task::ExecuteAndCalRunTime(
    const std::shared_ptr<port::Frame>& frame) {
  const auto start_run_time = absl::Now();
  tpnc::Status ret = tpnc::Status::OK();
  ret = Execute(frame);
  const double run_time =
      absl::ToDoubleMilliseconds(absl::Now() - start_run_time);
  frame->AddRunTime(run_time);
  TK_LOG_DEBUG << GetName() << " use time: " << run_time << " ms.";
  return ret;
}

}  // namespace task
}  // namespace prediction
}  // namespace TK
