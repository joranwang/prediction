// Copyright 2024, TK Inc. All rights reserved

#pragma once

#include <vector>

#include "port/frame.h"

namespace TK {
namespace prediction {

namespace task {
class Task;
}

class SysParam;

class Predictor {
 public:
  Predictor();

  ~Predictor();

  bool Init();

  tpnc::Status RunOnce(const std::shared_ptr<port::Frame>& frame);

  void Reset();

 private:
  std::vector<std::unique_ptr<task::Task>> tasks_;
  uint64_t last_fusion_stamp_ = 0;
};

}  // namespace prediction
}  // namespace TK
