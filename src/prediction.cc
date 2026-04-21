#include "prediction.h"

namespace TK {
namespace prediction {

bool Prediction::Init() {
  container_manager_ =
      std::unique_ptr<contain::ContainerManager>(new contain::ContainerManager);
  evaluator_manager_ = std::unique_ptr<evaluate::EvaluatorManager>(
      new evaluate::EvaluatorManager);
  predictor_manager_ =
      std::unique_ptr<predict::PredictorManager>(new predict::PredictorManager);

  if (!container_manager_->Init()) {
    TK_LOG_ERROR << "init failed!";
    return false;
  }

  if (!evaluator_manager_->Init()) {
    TK_LOG_ERROR << "init failed!";
    return false;
  }

  if (!predictor_manager_->Init()) {
    TK_LOG_ERROR << "init failed!";
    return false;
  }

  TK_LOG_INFO << "init success!";

  return true;
}

tpnc::Status Prediction::Execute(data::Frame& frame,
                                 data::PredictionResult& result) {
  if (frame.sections().current_section_idx() == -1) {
    TK_LOG_ERROR << "not find current section idx";
    return tpnc::Status(tpnc::ErrorCode::PREDICTION_OTHERS,
                        "not find current section idx");
  }
  auto status = container_manager_->Contain(frame, result);
  if (status != tpnc::Status::OK()) {
    TK_LOG_ERROR << "container_manager is error";
    return tpnc::Status(tpnc::ErrorCode::PREDICTION_HISTORY_PROCESS_FAILED,
                        "history info container failed");
  }

  status = evaluator_manager_->Evaluate(frame, result);
  if (status != tpnc::Status::OK()) {
    TK_LOG_ERROR << "evaluator_manager is error";
    return tpnc::Status(tpnc::ErrorCode::PREDICTION_INTENT_IDENTITY_FAILED,
                        "intent identity failed");
  }

  status = predictor_manager_->Predict(frame, result);
  if (status != tpnc::Status::OK()) {
    TK_LOG_ERROR << "predictor_manager is error";
    return status;
  }
  //  for (auto& pred_obj : *result.mutable_predict_obstacles()) {
  //    if (pred_obj.predict_traj_valid()) {
  //      tutil::TransformUtm::Vehicle2Utm(frame.vehicle(),
  //                                       *pred_obj.mutable_trajectory());
  //    }
  //  }

  return status;
}

void Prediction::Reset() {
  container_manager_->Reset();
  evaluator_manager_->Reset();
  predictor_manager_->Reset();
}

}  // namespace prediction
}  // namespace TK