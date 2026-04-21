// Copyright 2021, TK Inc. All rights reserved

#ifndef TK_PREDICTION_PREDICTOR_PREDICTOR_MANAGER_H_
#define TK_PREDICTION_PREDICTOR_PREDICTOR_MANAGER_H_

#include "predictor.h"

namespace TK {
namespace prediction {
namespace predict {

class PredictorManager {
 public:
  /**
   * @brief Destructor
   */
  virtual ~PredictorManager() = default;

  /**
   * @brief Initializer
   * @param Prediction config
   */
  bool Init();

  void Reset();

  /**
   * @brief Get predictor
   * @return Pointer to the predictor
   */
  tpnc::Status Predict(data::Frame& frame, data::PredictionResult& result);

 private:
  /* @brief 对单个障碍物选择合适的预测器名称
   */
  std::string SelectPredictorForObstacle(
      const data::Frame& frame,
      const data::PredictionObstacle& obstacle);
  
  /* @brief 直线预测回退（当Curve预测器不可用时）
   */
  tpnc::Status StraightFallbackPredict(
      const data::Frame& frame,
      data::PredictionObstacle& obstacle);

  std::unique_ptr<Predictor> predictor_ = nullptr;

  // 回退用直线预测器（始终可用）
  std::unique_ptr<Predictor> straight_fallback_ = nullptr;

  std::string predictor_name_;

  // 配置参数缓存
  const PredictionPredictorParam* predictor_config_ = nullptr;
};

}  // namespace predict
}  // namespace prediction
}  // namespace TK

#endif  // TK_PREDICTION_PREDICTOR_PREDICTOR_MANAGER_H_
