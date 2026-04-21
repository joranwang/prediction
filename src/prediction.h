// Copyright 2021, TK Inc. All rights reserved

#ifndef TK_PREDICTION_PREDICTION_H_
#define TK_PREDICTION_PREDICTION_H_

#include "config.h"
#include "container/container_manager.h"
#include "evaluator/evaluator_manager.h"
#include "predictor/predict_manager.h"
#include "util/coordinate.h"

namespace TK {
namespace prediction {

class Prediction {
 public:
  /**
   * @brief default ctor
   */
  Prediction() = default;

  /**
   * @brief init decision module with decision params
   */
  bool Init();

  /**
   * @brief run once decide process
   */
  tpnc::Status Execute(data::Frame& frame, data::PredictionResult& result);

  /**
   * @brief rest
   */
  void Reset();

  Prediction(Prediction&& prediction) = default;

  Prediction& operator=(Prediction&& prediction) = default;

 private:
  std::unique_ptr<contain::ContainerManager> container_manager_ = nullptr;
  std::unique_ptr<evaluate::EvaluatorManager> evaluator_manager_ = nullptr;
  std::unique_ptr<predict::PredictorManager> predictor_manager_ = nullptr;
};

}  // namespace prediction
}  // namespace TK

#endif  // TK_PREDICTION_PREDICTION_H_
