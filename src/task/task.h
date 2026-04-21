// Copyright 2023, TK Inc. All rights reserved

#pragma once

#include "../port/frame.h"
#include "../port/obstacle.h"

namespace TK {
namespace prediction {
namespace task {

class Task {
 public:
  Task() = default;

  explicit Task(const std::string s) : name_(s) {}

  virtual ~Task() = default;

  virtual tpnc::Status Execute(const std::shared_ptr<port::Frame>& frame) = 0;

  const std::string& GetName() const { return name_; }

  tpnc::Status ExecuteAndCalRunTime(const std::shared_ptr<port::Frame>& frame);

  static port::ObstaclesInfos& obstacles() { return obstacles_; };

 private:
  std::string name_;
  static port::ObstaclesInfos obstacles_;
};

}  // namespace task
}  // namespace prediction
}  // namespace TK
