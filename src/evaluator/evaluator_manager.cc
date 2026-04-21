// Copyright 2021, TK Inc. All rights reserved

#include "evaluator_manager.h"

namespace TK {
namespace prediction {
namespace evaluate {

bool EvaluatorManager::Init() {
  auto config = tpnc::Singleton<PredictionParam>::GetInstance();
  const std::string& evaluator_type = config->evaluator_name();
  evaluator_name_ = evaluator_type;
  evaluator_ =
      tpnc::Factory<Evaluator>::GetInstance().GetClassByName(evaluator_type);
  return !(evaluator_ == nullptr);
}

tpnc::Status EvaluatorManager::Evaluate(data::Frame& frame,
                                        data::PredictionResult& result) {
  tpnc::Status status;
  auto config = tpnc::Singleton<PredictionParam>::GetInstance();
  if (config->evaluator_name() != evaluator_name_) {
    evaluator_name_ = config->evaluator_name();
    evaluator_ =
        tpnc::Factory<Evaluator>::GetInstance().GetClassByName(evaluator_name_);
  }
  for (auto& obstacle : *result.mutable_predict_obstacles()) {
    //    TK_LOG_WARN << "obj.id: " << obstacle.id()
    //              << ", cru_features_size: " <<
    //              obstacle.cruise_features().size()
    //              << ", jun_features_size: " <<
    //              obstacle.junction_features().size();
    if (config->scenario_name() == "junction") {
      status = evaluator_->JunctionEvaluate(frame, obstacle);
    } else if (!obstacle.cruise_features().empty()) {
      status = evaluator_->CruiseEvaluate(frame, obstacle);
    }
    if (status != tpnc::Status::OK()) {
      return status;
    }
  }
  for (auto& obstacle : *result.mutable_predict_out_of_map_obstacles()) {
    TK_LOG_WARN << "out map obj.id: " << obstacle.id()
                   << ", cru_features_size: "
                   << obstacle.cruise_features().size();

    status = evaluator_->OutOfMapEvaluate(frame, obstacle);

    if (status != tpnc::Status::OK()) {
      return status;
    }
  }
  evaluator_->Update();
  //      LOG(INFO)<< "obstacle.intent_valid:"<< obstacle.intent_valid;
  return tpnc::Status::OK();
}

void EvaluatorManager::Reset() { evaluator_->Reset(); }

}  // namespace evaluate
}  // namespace prediction
}  // namespace TK