#ifndef TK_PREDICTION_PREDICTOR_CURVE_PREDICTOR_H_
#define TK_PREDICTION_PREDICTOR_CURVE_PREDICTOR_H_

#include "predictor.h"
#include "../data/prediction_obstacle.h"
#include "../util/map_query.h"

namespace TK {
namespace prediction {
namespace predict {

/* @brief 弯道轨迹预测器
 * @detail 使用CTRV模型在UTM坐标系下预测，然后转换回车体系
 */
class CurvePredictor : public Predictor {
 public:
  CurvePredictor() = default;
  ~CurvePredictor() override = default;
  
  void Init() override;
  
  /* @brief 执行弯道轨迹预测 */
  tpnc::Status Predict(const data::Frame& frame,
                       data::PredictionObstacle& obstacle) override;

 private:
  /* @brief CTRV模型预测（UTM坐标系下）
   * @param init_state 初始状态
   * @param predict_time 预测总时长（秒）
   * @param dt 时间步长（秒）
   * @param trajectory_utm 输出的UTM轨迹
   */
  void CTRVPredictUtm(const data::ObstacleStateUtm& init_state,
                      double predict_time,
                      double dt,
                      std::vector<data::ObstacleStateUtm>& trajectory_utm);
    
  void BicyclePredictUtm(const data::ObstacleStateUtm& init_state,
                      double predict_time,
                      double dt,
                      std::vector<data::ObstacleStateUtm>& trajectory_utm);

  /* @brief 带车道约束的CTRV预测 */
  void CTRVPredictWithLaneConstraint(
                      const data::ObstacleStateUtm& init_state,
                      const data::Sections& sections,
                      const data::Sections& complete_sections,
                      double predict_time, double dt,
                      std::vector<data::ObstacleStateUtm>& trajectory_utm);

  /* @brief 将UTM轨迹转换到当前车体系
   * @param ego_utm_x 自车UTM x
   * @param ego_utm_y 自车UTM y
   * @param ego_utm_yaw 自车UTM航向角
   * @param trajectory_utm UTM轨迹
   * @param trajectory_vehicle 输出的车体系轨迹
   */
  void TransformTrajectoryToVehicle(
      double ego_utm_x, double ego_utm_y, double ego_utm_yaw,
      const std::vector<data::ObstacleStateUtm>& trajectory_utm,
      tport::Trajectory& trajectory_vehicle);
  
  /* @brief 限制角速度范围 */
  double ClampYawRate(double yaw_rate, double speed);
  
  /* @brief 预测静止障碍物 */
  tpnc::Status PredictStraightFallback(const data::Frame& frame,
                                 data::PredictionObstacle& obstacle,
                                 double predict_time,
                                 double dt);

  void SmoothTrajectoryHeading(tport::Trajectory& trajectory);
  
  /* @brief 角度归一化 */
  double NormalizeAngle(double angle);

  util::MapQuery map_query_;
};

}  // namespace predict
}  // namespace prediction
}  // namespace TK

#endif  // TK_PREDICTION_PREDICTOR_CURVE_PREDICTOR_H_