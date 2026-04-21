// Copyright 2024, TK Inc. All rights reserved.

#pragma once

#include "../task.h"
#include "param/task/intent_predict_task_param.h"

namespace TK {
namespace prediction {
namespace task {

class IntentPredictTask : public Task {
 public:
  IntentPredictTask();
  virtual ~IntentPredictTask() = default;

  virtual tpnc::Status Execute(const std::shared_ptr<port::Frame>& frame);

 private:
  port::Obstacle::Intent IntentionStatistics(port::ObstacleInfos& obs);

 private:
  const IntentPredictTaskParam& config_ =
      tpnc::Singleton<tpnc::Config>::GetInstance()
          ->GetConfig<IntentPredictTaskParam>("intent_predict_task");
};

}  // namespace task
}  // namespace prediction
}  // namespace TK
