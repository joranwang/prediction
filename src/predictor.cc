// Copyright 2024, TK Inc. All rights reserved
#include "predictor.h"

#include <absl/time/clock.h>
#include "log.h"
#include "task/task.h"
#include "util/key.h"

namespace TK {
namespace prediction {

Predictor::Predictor() = default;

Predictor::~Predictor() = default;

bool Predictor::Init() {
  for (const auto& task : util::sys_config_.task_list()) {
    tasks_.push_back(
        tpnc::Factory<task::Task>::GetInstance().GetClassByName(task));
  }
  port::ObstacleInfos::SetObstacleParam(
      util::sys_config_.max_obstacle_liveness(),
      util::sys_config_.max_retained_info_num());
  port::Obstacle::SetStaticVelocityThreshold(
      util::sys_config_.static_velocity_threshold());
  return true;
}

tpnc::Status Predictor::RunOnce(const std::shared_ptr<port::Frame>& frame) {
  auto start_run_time = absl::Now();
  if (frame->fusion_objects_stamp() != last_fusion_stamp_) {
    util::last_frame_.UpdateHistoryFrame(frame->vehicle());
    if (!frame->Init()) {
      return tpnc::Status::ERROR("frame init failed");
    }
    task::Task::obstacles().Update(frame->obstacles(), frame->vehicle());
    for (const auto& task : tasks_) {
      auto ret = task->ExecuteAndCalRunTime(frame);
      if (!ret.ok()) {
        TK_LOG_ERROR << ret.error_message();
      }
    }
  }
  last_fusion_stamp_ = frame->fusion_objects_stamp();
  frame->set_predicted_obstacles(task::Task::obstacles());
  frame->set_utm_predicted_obstacles(task::Task::obstacles());
  frame->mutable_predicted_obstacles()->TransformToVehicleCoordinate(
      frame->vehicle());
  util::last_frame_.SetHistoryFrame(frame);
  // TODO: 策略模式选择Scenario
  frame->set_run_time(absl::ToDoubleMilliseconds(absl::Now() - start_run_time));
  TK_LOG_DEBUG << "one run time: " << frame->run_time();

  return tpnc::Status::OK();
}

void Predictor::Reset() { util::last_frame_.SetHistoryFrame(nullptr); }

}  // namespace prediction
}  // namespace TK
