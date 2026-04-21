// Copyright 2024, TK Inc. All rights reserved.

#pragma once

#include <Eigen/Dense>

#include "../task.h"
#include "param/task/location_classification_task_param.h"

namespace TK {
namespace prediction {
namespace task {

class LocationClassificationTask : public Task {
 public:
  LocationClassificationTask();
  virtual ~LocationClassificationTask() = default;

  virtual tpnc::Status Execute(const std::shared_ptr<port::Frame>& frame);

 private:
  const LocationClassificationTaskParam& config_ =
      tpnc::Singleton<tpnc::Config>::GetInstance()
          ->GetConfig<LocationClassificationTaskParam>(
              "location_classification_task");
};

}  // namespace task
}  // namespace prediction
}  // namespace TK
