//
// Created by rhine on 2023/8/15.
//

#include "junction_predictor.h"

namespace TK {
namespace prediction {
namespace predict {

REGISTER(TK::prediction::predict, Predictor, Junction);

void JunctionPredictor::Init() {
  TK_LOG_WARN << "StateLatticePlanner Init !";
  iteration_interval_.clear();
  look_up_table_.clear();
  const auto model = tpnc::Singleton<tmodel::Truck>::GetInstance();
  const auto statelattice_param =
      tpnc::Singleton<tpnc::Config>::GetInstance()
          ->GetConfig<StateLatticeParam>("state_lattice");
  wheel_base_ = model->geometry().wheelbase();
  path_size_ = statelattice_param.path_size();
  // expand_value_ = statelattice_param.expand_value();
  //  truck_param_.set_head_base2front(model->geometry().base2front());
  //  truck_param_.set_head_base2tail(model->geometry().base2tail());
  //  truck_param_.set_head_wheelbase(model->geometry().wheelbase());
  //  truck_param_.set_head_width(model->geometry().width());
  //  truck_param_expand_.set_head_base2front(model->geometry().base2front());
  //  truck_param_expand_.set_head_base2tail(model->geometry().base2tail());
  //  truck_param_expand_.set_head_wheelbase(model->geometry().wheelbase());
  //  truck_param_expand_.set_head_width(model->geometry().width() +
  //  expand_value_);
  lateral_sample_interval_ = statelattice_param.lateral_sample_interval();
  lateral_sample_total_dis_ = statelattice_param.lateral_sample_total_dis();
  single_phase_arc_length_ = statelattice_param.single_phase_arc_length();
  Weight weight = {statelattice_param.optimal_x_weight(),
                   statelattice_param.optimal_y_weight(),
                   statelattice_param.optimal_yaw_weight()};
  /// optimal trajectory generator
  model_base_optimal_trajectory_ = std::make_shared<ModelBaseOptimalTrajectory>(
      wheel_base_, statelattice_param.optimal_trajectory_interval(),
      statelattice_param.optimal_trajectory_convergence_cost(),
      statelattice_param.optimal_trajectory_iteration(),
      statelattice_param.optimal_trajectory_learning_ratio(), weight);
  /// iteration interval
  iteration_interval_ = {statelattice_param.delta_arc_length(),
                         statelattice_param.delta_front_wheel_middle(),
                         statelattice_param.delta_front_wheel_final(),
                         statelattice_param.delta_rear_wheel_middle(),
                         statelattice_param.delta_rear_wheel_final()};
  look_up_table_ = statelattice_param.lookup_table();
}

tpnc::Status JunctionPredictor::Predict(const data::Frame& frame,
                                        data::PredictionObstacle& obstacle) {
  return tpnc::Status::OK();
  auto config = tpnc::Singleton<PredictionParam>::GetInstance();

  if (obstacle.optional_lanes().empty()) {
    TK_LOG_ERROR << "optional_successors is empty ! id:" << obstacle.id();
    GenerateStraightTraj(obstacle);
    return tpnc::Status::OK();
  }

  if (!obstacle.intent_valid()) {
    GenerateStraightTraj(obstacle);
    return tpnc::Status::OK();
  }

  auto selected_successor = obstacle.optional_successors().front();

  TK_LOG_WARN << absl::StrFormat("obj.id: %d, selected_successor.id: %.2f",
                                    obstacle.id(), selected_successor.id());

  auto xy_center = obstacle.xy_center();

  tport::PathPoint target_point;

  // GetTargetPoint(selected_successor, xy_center, target_point);
  target_point = obstacle.optional_lanes().front().front();
  TK_LOG_INFO << absl::StrFormat("target x: %.2f, y: %.2f",
                                    target_point.utm_x(), target_point.utm_y());
  auto obj_heading =
      atan2(obstacle.xy_velocity().y(), obstacle.xy_velocity().x());
  auto new_x = (target_point.x() - xy_center.x()) * std::cos(obj_heading) +
               (target_point.y() - xy_center.y()) * std::sin(obj_heading);
  auto new_y = (target_point.y() - xy_center.y()) * std::cos(obj_heading) -
               (target_point.x() - xy_center.x()) * std::sin(obj_heading);
  target_point.set_x(new_x);
  target_point.set_y(new_y);
  target_point.set_theta(
      target_point.theta() -
      atan2(obstacle.xy_velocity().y(), obstacle.xy_velocity().x()));
  TK_LOG_WARN << "obstacle.id: " << obstacle.id()
                 << ", tar_point.x: " << target_point.x()
                 << ", tar_point.y: " << target_point.y()
                 << ", tar_point.theta: " << target_point.theta();
  //  if (target_point.y() < 0.5) {
  //    GenerateStraightTraj(obstacle);
  //    return tpnc::Status::OK();
  //  }
  auto parameter = FindNearestCalibrateValue(target_point);

  auto obj_speed = std::sqrt(std::pow(obstacle.xy_velocity().x(), 2) +
                             std::pow(obstacle.xy_velocity().y(), 2));
  tport::Trajectory predict_traj;
  //  auto traj =
  //      CalculatePathWithSteering(parameter[0], parameter[1], parameter[2],
  //                                parameter[3], parameter[4], 0, obj_speed,
  //                                0);
  //  predict_traj.resize(traj.size());
  //  for (auto i = 0; i < traj.size(); ++i) {
  //    predict_traj.at(i).set_x(traj[i].x() * std::cos(obj_heading) -
  //                             traj[i].y() * std::sin(obj_heading) +
  //                             xy_center.x());
  //    predict_traj.at(i).set_y(traj[i].x() * std::sin(obj_heading) +
  //                             traj[i].y() * std::cos(obj_heading) +
  //                             xy_center.y());
  //    if (i == 0) {
  //      predict_traj.at(i).set_s(0.0);
  //    } else {
  //      double prev_s = predict_traj.at(i - 1).s();
  //      double dis =
  //          tutil::TwoPointsDistance(predict_traj.at(i - 1),
  //          predict_traj.at(i));
  //      predict_traj.at(i).set_s(prev_s + dis);
  //    }
  //    predict_traj.at(i).set_relative_time(predict_traj.at(i).s() /
  //    obj_speed);
  //  }
  tport::PathPoint start_point(xy_center.x(), xy_center.y(), obj_heading);
  //  while (check_) {
  //    static int count = 1;
  //    if (count == 1)
  //      TK_LOG_ERROR << "CHECK"
  //                      << "\nstart:" << reference_line_[0]
  //                      << "\narc_end:" << reference_line_[1]
  //                      << "\ninter:" << reference_line_[2]
  //                      << "\ntarget:" << reference_line_[3]
  //                      << "\ntrans:" << reference_line_[4];
  //    count++;
  //  }
  auto reference_line =
      GetReferenceLine(start_point, obstacle.optional_lanes().front());
  for (auto pt : reference_line) predict_traj.emplace_back(pt);
  for (auto pt : selected_successor.lanes().front()) {
    predict_traj.emplace_back(pt);
  }
  //  for (int i = 0; i <= 50; ++i) {
  //    tport::TrajectoryPoint pt;
  //    double theta =
  //        atan2(obstacle.xy_velocity().y(), obstacle.xy_velocity().x());
  //    pt.set_x(obstacle.xy_center().x() +
  //             cos(theta) * obstacle.junction_features().back().speed() * i *
  //                 0.1);
  //    pt.set_y(obstacle.xy_center().y() +
  //             sin(theta) * obstacle.junction_features().back().speed() * i *
  //                 0.1);
  //    predict_traj.emplace_back(pt);
  //  }
  obstacle.set_predict_traj_valid(true);
  obstacle.set_trajectory(predict_traj);
  return tpnc::Status::OK();
}

void JunctionPredictor::GenerateStraightTraj(
    data::PredictionObstacle& obstacle) {
  tport::Trajectory predict_traj;
  predict_traj.resize(41);
  for (int i = 0; i <= 40; ++i) {
    tport::TrajectoryPoint& pt = predict_traj.at(i);
    pt.set_x(obstacle.xy_center().x() + obstacle.xy_velocity().x() * i * 0.1);
    pt.set_y(obstacle.xy_center().y() + obstacle.xy_velocity().y() * i * 0.1);
    pt.set_relative_time((i + 1) * 0.2);
    if (i == 0) {
      pt.set_s(0.0);
    } else {
      double prev_s = predict_traj.at(i - 1).s();
      double dis =
          tutil::TwoPointsDistance(predict_traj.at(i - 1), predict_traj.at(i));
      pt.set_s(prev_s + dis);
    }
    //          LOG(WARNING)<<"predict_s: "<<pt.s();
  }
  obstacle.set_predict_traj_valid(true);
  obstacle.set_trajectory(predict_traj);
}

void JunctionPredictor::GetTargetPoint(const data::Section& selected_successor,
                                       const tport::Point2D& obj_xy_center,
                                       tport::PathPoint& target_point) {
  auto min_dis = DBL_MAX;
  for (const auto& lane : selected_successor.lanes()) {
    auto dis = tutil::TwoPointsDistance(obj_xy_center, lane.front());
    if (dis < min_dis) {
      min_dis = dis;
      target_point = lane.front();
    }
  }
}

Eigen::VectorXd JunctionPredictor::FindNearestCalibrateValue(
    const tport::PathPoint& target_point) {
  Eigen::VectorXd calibrate_param = Eigen::VectorXd::Zero(5);
  double min_euclid_distance = std::numeric_limits<double>::max();
  int min_euclid_distance_index = 0;
  for (int i = 0; i < look_up_table_.size(); i++) {
    auto dx = look_up_table_[i].x - target_point.x();
    auto dy = look_up_table_[i].y - target_point.y();
    auto dyaw = 200.0 * (look_up_table_[i].yaw - target_point.theta());
    auto euclid_distance = sqrt(dx * dx + dy * dy + dyaw * dyaw);
    if (euclid_distance < min_euclid_distance) {
      min_euclid_distance_index = i;
      min_euclid_distance = euclid_distance;
    }
  }
  calibrate_param << look_up_table_[min_euclid_distance_index].arc_length,
      look_up_table_[min_euclid_distance_index].front_wheel_middle,
      look_up_table_[min_euclid_distance_index].front_wheel_final,
      look_up_table_[min_euclid_distance_index].rear_wheel_middle,
      look_up_table_[min_euclid_distance_index].rear_wheel_final;
  //  TK_LOG_INFO << "min_euclid_distance_index:" <<
  //  min_euclid_distance_index
  //                 << " total:" << look_up_table_.size();
  return calibrate_param;
}

void JunctionPredictor::SingleStepUpdate(const double& front_steering_angle,
                                         const double& dt,
                                         const double& velocity) {
  state_x_ = state_x_ + velocity * cos(state_yaw_) * dt;
  state_y_ = state_y_ + velocity * sin(state_yaw_) * dt;
  state_arc_length_ = state_arc_length_ + velocity * dt;
  state_yaw_ = tpnc::util::NormalizeAngle(
      state_yaw_ + velocity * tan(front_steering_angle) * dt / wheel_base_);
}

void JunctionPredictor::StateReset() {
  state_x_ = 0.0;
  state_y_ = 0.0;
  state_yaw_ = 0.0;
  state_arc_length_ = 0.0;
}

tport::Path JunctionPredictor::CalculatePathWithSteering(
    const double& arc_length, const double& front_steering_angle_middle,
    const double& front_steering_angle_terminal,
    const double& rear_steering_angle_middle,
    const double& rear_steering_angle_terminal, const double& initial_kappa,
    const double& velocity, const double& init_s) {
  tpnc::port::Path path;
  auto total_time = arc_length / velocity;
  auto number_of_points = static_cast<int>(arc_length / point_interval_);
  Eigen::VectorXd front_wheel_vector = Eigen::VectorXd::Zero(3),
                  rear_wheel_vector = Eigen::VectorXd::Zero(3),
                  time_vector = Eigen::VectorXd::Zero(3);
  front_wheel_vector << initial_kappa, front_steering_angle_middle,
      front_steering_angle_terminal;
  rear_wheel_vector << -initial_kappa, rear_steering_angle_middle,
      rear_steering_angle_terminal;
  time_vector << 0.0, total_time / 2, total_time;
  Eigen::VectorXd front_wheel_fit_result =
      tpnc::util::Polyfit(time_vector, front_wheel_vector, 2);
  Eigen::VectorXd rear_wheel_fit_result =
      tpnc::util::Polyfit(time_vector, rear_wheel_vector, 2);
  StateReset();
  for (int i = 0; i < number_of_points; i++) {
    auto ti = i * total_time / number_of_points;
    auto i_front_wheel = tpnc::util::PolyValue(front_wheel_fit_result, ti);
    SingleStepUpdate(i_front_wheel, total_time / number_of_points, velocity);
    auto pt = tpnc::port::PathPoint(state_x_, state_y_, state_yaw_);
    pt.set_s(state_arc_length_ + init_s);
    path.emplace_back(pt);
  }
  return path;
}

tport::Path JunctionPredictor::GetReferenceLine(
    const tport::PathPoint& start_point, const tpnc::port::Path& target_line) {
  tpnc::port::Path reference_line;
  reference_line_.clear();
  // find intersection
  auto target_point = target_line.front();
  tport::PathPoint arc_start_pt;
  tport::PathPoint arc_end_pt;
  tport::PathPoint path_pt(start_point.x(), start_point.y(),
                           start_point.theta());
  double b1, b2, k1, k2, x, y;
  k1 = tan(start_point.theta());
  k2 = tan(target_point.theta());
  b1 = start_point.y() - k1 * start_point.x();
  b2 = target_point.y() - k2 * target_point.x();
  x = (b2 - b1) / (k1 - k2);
  y = k1 * x + b1;
  tport::PathPoint intersection(x, y, 0.0);
  if (std::fabs(start_point.theta() - target_point.theta()) < 0.1) {
    intersection.set_x((start_point.x() + target_point.x()) * 0.5);
    intersection.set_y((start_point.y() + target_point.y()) * 0.5);
  } else {
    TK_LOG_WARN << "start_theta:" << start_point.theta()
                   << " target_theta:" << target_point.theta();
  }
  TK_LOG_INFO << "\nintersection: " << x << "," << y
                 << "\nstart:" << start_point << "\nend:  " << target_point;
  double dis_start, dis_target;
  double kappa;
  double long_direction, turn_direction;
  double ds = 0.5;

  dis_start = TwoPointDis(start_point, intersection);
  dis_target = TwoPointDis(intersection, target_point);
  double interval = ds / (dis_target + dis_start);
  auto s = 8.0;
  auto trans_target = target_point;
  util::TransformOnBasePoint(start_point.x(), start_point.y(),
                             start_point.theta(), trans_target);
  double k = trans_target.y() >= 0.0 ? 1.0 : -1.0;

  double start_theta = std::atan2(intersection.y() - start_point.y(),
                                  intersection.x() - start_point.x());
  double target_theta = std::atan2(-intersection.y() + target_point.y(),
                                   -intersection.x() + target_point.x());
  TK_LOG_WARN << absl::StrFormat(
      "\nstart_theta: %.2f, start_pt.theta: %.2f, \ntarget_theta: %.2f, "
      "target_pt.theta: %.2f",
      start_theta, start_point.theta(), target_theta, target_point.theta());
  bool flag = false;
  if (std::fabs(start_theta - start_point.theta()) > 0.1 ||
      std::fabs(target_theta - target_point.theta()) > 0.1 ||
      dis_start > 30.0) {
    flag = false;
    arc_start_pt.set_x(start_point.x() +
                       s * cos(tutil::NormalizeAngle(start_point.theta())));
    arc_start_pt.set_y(start_point.y() +
                       s * sin(tutil::NormalizeAngle(start_point.theta())));

    arc_end_pt.set_x(target_point.x() +
                     -s * cos(tutil::NormalizeAngle(target_point.theta())));
    arc_end_pt.set_y(target_point.y() +
                     -s * sin(tutil::NormalizeAngle(target_point.theta())));

  } else {
    flag = true;
  }
  vector<Vector2d> Ps;
  if (flag) {
    Ps.emplace_back(Vector2d(start_point.x(), start_point.y()));
    Ps.emplace_back(Vector2d(intersection.x(), intersection.y()));
    Ps.emplace_back(Vector2d(target_point.x(), target_point.y()));
  } else {
    Ps.emplace_back(Vector2d(start_point.x(), start_point.y()));
    Ps.emplace_back(Vector2d(arc_start_pt.x(), arc_start_pt.y()));
    Ps.emplace_back(Vector2d(arc_end_pt.x(), arc_end_pt.y()));
    Ps.emplace_back(Vector2d(target_point.x(), target_point.y()));
  }
  int n = Ps.size() - 1;  // 控制点个数-1
  int bk = 3;             // k阶、k-1次B样条
  Vector2d p_u(0, 0);
  vector<double> bik_u(n + 1);
  vector<double> node_vector = u_quasi_uniform(n, bk);
  for (double u = 0; u < 1; u += interval * 2) {
    for (int i = 0; i < n + 1; i++) {
      bik_u[i] = baseFunction(i, bk, u, node_vector);
    }
    for (int i = 0; i < Ps.size(); i++) {
      p_u = p_u + Ps[i] * bik_u[i];
      // cout<<p_u<<","<<endl;
    }
    tport::PathPoint b_spline_pt;
    b_spline_pt.set_x(p_u[0]);
    b_spline_pt.set_y(p_u[1]);
    p_u = Vector2d(0, 0);
    reference_line_.emplace_back(b_spline_pt);
  }
  return reference_line_;
}

double JunctionPredictor::TwoPointDis(const tport::PathPoint& a,
                                      const tport::PathPoint& b) {
  return std::sqrt((a.x() - b.x()) * (a.x() - b.x()) +
                   (a.y() - b.y()) * (a.y() - b.y()));
}
}  // namespace predict
}  // namespace prediction
}  // namespace TK
