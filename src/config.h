
#ifndef TK_PREDICTION_CONFIG_H_
#define TK_PREDICTION_CONFIG_H_

#include <TK/common/singleton.h>
#include "param/container_param.h"
#include "param/evaluator/evaluator_param.h"
#include "param/predictor_param.h"
#include "param/state_estimator_param.h"
#include "param/state_lattice_param.h"
#include "param/sys_param.h"
#include "param/task/intent_predict_task_param.h"
#include "param/task/kf_modified_task_param.h"
#include "param/task/location_classification_task_param.h"
#include "param/task/trajectory_predict_task_param.h"

namespace TK {
namespace prediction {

/**
 * @brief config class can only be constructed by singleton
 */

class PredictionParam {
  MEMBER_COMPLEX_TYPE(std::string, project_type);
  MEMBER_COMPLEX_TYPE(std::string, scenario_name);
  MEMBER_COMPLEX_TYPE(std::string, evaluator_name);
  MEMBER_COMPLEX_TYPE(std::string, predictor_name);
  MEMBER_COMPLEX_TYPE(PredictionContainerParam, container_param);
  MEMBER_COMPLEX_TYPE(PredictionEvaluatorParam, evaluator_param);
  MEMBER_COMPLEX_TYPE(PredictionPredictorParam, predictor_param);
  MEMBER_COMPLEX_TYPE(PredictionCurvePredictorParam, curve_predictor_param);
  MEMBER_COMPLEX_TYPE(StateEstimatorParam, state_estimator_param);
  MEMBER_BASIC_TYPE(double, kLateralShift, 0.0);

 private:
  PredictionParam() {}

  PredictionParam(const PredictionParam&);

  PredictionParam& operator=(const PredictionParam&);

  friend class tpnc::Singleton<PredictionParam>;
};

}  // namespace prediction
}  // namespace TK

#endif  // TK_PREDICTION_CONFIG_H_
