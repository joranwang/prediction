// Copyright 2021, TK Inc. All rights reserved

#ifndef TK_PREDICTION_EVALUATOR_EVALUATOR_MANAGER_H_
#define TK_PREDICTION_EVALUATOR_EVALUATOR_MANAGER_H_

#include "evaluator.h"

namespace TK {
namespace prediction {
namespace evaluate {

class EvaluatorManager {
 public:
  /**
   * @brief Destructor
   */
  virtual ~EvaluatorManager() = default;

  /**
   * @brief Initializer
   * @param Prediction config
   */
  bool Init();

  void Reset();

  tpnc::Status Evaluate(data::Frame& frame, data::PredictionResult& result);

 private:
  std::unique_ptr<Evaluator> evaluator_ = nullptr;

  std::string evaluator_name_;
};

}  // namespace evaluate
}  // namespace prediction
}  // namespace TK

#endif  // TK_PREDICTION_EVALUATOR_EVALUATOR_MANAGER_H_
