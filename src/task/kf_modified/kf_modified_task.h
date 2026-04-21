// Copyright 2024, TK Inc. All rights reserved.

#pragma once

#include <Eigen/Dense>

#include "../task.h"
#include "param/task/kf_modified_task_param.h"

namespace TK {
namespace prediction {
namespace task {

class KfModifiedTask : public Task {
 public:
  KfModifiedTask();
  virtual ~KfModifiedTask() = default;

  virtual tpnc::Status Execute(const std::shared_ptr<port::Frame>& frame);

 private:
  const KfModifiedTaskParam& config_ =
      tpnc::Singleton<tpnc::Config>::GetInstance()
          ->GetConfig<KfModifiedTaskParam>("kf_modified_task");
  Eigen::Matrix<double, 3, 2> K_;
  Eigen::Matrix3d A_;
  Eigen::Matrix<double, 2, 3> C_;
  Eigen::Vector3d B_;
};

}  // namespace task
}  // namespace prediction
}  // namespace TK
