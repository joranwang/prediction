// Copyright 2021, TK Inc. All rights reserved

#ifndef TK_PREDICTION_CONTAINER_CONTAINER_H_
#define TK_PREDICTION_CONTAINER_CONTAINER_H_

#include <memory>
#include "../config.h"
#include "../data/section.h"

namespace TK {
namespace prediction {
namespace contain {

class Container {
 public:
  /**
   * @brief Constructor
   */
  Container() = default;

  /**
   * @brief Destructor
   */
  virtual ~Container() = default;
};

}  // namespace contain
}  // namespace prediction
}  // namespace TK

#endif  // TK_PREDICTION_CONTAINER_CONTAINER_H_
