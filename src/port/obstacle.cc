// Copyright 2023, TK Inc. All rights reserved

#include "obstacle.h"
#include <absl/strings/internal/str_format/parser.h>
#include "log.h"
#include "util/coordinate.h"

namespace TK {
namespace prediction {
namespace port {

double Obstacle::static_velocity_threshold_ = 1.0;
int ObstacleInfos::max_liveness_ = 20;
int ObstacleInfos::max_retained_num_ = 5;

void Obstacle::SetStaticVelocityThreshold(const double v) {
  static_velocity_threshold_ = v;
}
void ObstacleInfos::SetMaxLiveness(int ml) { max_liveness_ = ml; }
void ObstacleInfos::SetMaxRetainNum(int mrn) { max_retained_num_ = mrn; }
void ObstacleInfos::SetObstacleParam(int ml, int mrn) {
  ObstacleInfos::SetMaxLiveness(ml);
  ObstacleInfos::SetMaxRetainNum(mrn);
}

void Obstacle::Reset(tport::Point2D&& p, tport::Point2D&& v,
                     tport::Point2D&& a) {
  auto ep = p - xy_center();
  set_xy_center(p);
  set_xy_velocity(v);
  set_xy_acceleration(a);
  for (auto& p : *mutable_xy_contour()) {
    p += ep;
  }
}
bool Obstacle::IsStaticObstacle() {
  return static_cast<port::Obstacle::Type>(this->type()) ==
             port::Obstacle::Type::CONE ||
         static_cast<port::Obstacle::Type>(this->type()) ==
             port::Obstacle::Type::BARREL ||
         this->velocity() < static_velocity_threshold_;
}

ObstacleInfo::ObstacleInfo(const Obstacle& obs)
    : xy_center_(obs.xy_center()),
      xy_velocity_(obs.xy_velocity()),
      xy_acceleration_(obs.xy_acceleration()),
      heading_(obs.heading()),
      velocity_(std::hypot(xy_velocity_.x(), xy_velocity_.y())),
      acceleration_(obs.acceleration()) {};

ObstacleInfos::ObstacleInfos(const Obstacle& obs) : Obstacle(obs) {}

void ObstacleInfo::SetSlBoundary(const tport::Path& path,
                                 const tport::Contour2D& contour) {
  std::vector<double> s, l;
  for (auto& p : contour) {
    auto sl = tutil::TransformFrenet::TransformToFrenet(path, p);
    s.push_back(sl.s());
    l.push_back(sl.l());
  }
  sort(s.begin(), s.end());
  sort(l.begin(), l.end());
  set_min_s(s.front());
  set_max_s(s.back());
  set_min_l(l.front());
  set_max_l(l.back());
}

void ObstacleInfos::AddInfo() {
  infos_.emplace_back(*this);
  if (infos_.size() > max_retained_num_) {
    infos_.pop_front();
  }
}

bool ObstacleInfos::Update(const Obstacle* obs,
                           const tport::VehiclePose& vehicle) {
  if (obs == nullptr) {
    if (!disappeared_) {
      disappeared_ = true;
      TK_LOG_INFO << this->id() << "# tfusion obstacle is disappeared!";
    }
    if (--liveness_ <= 0) {
      return false;
    }
    // 有轨迹预测位置，无轨迹不动
    if (!this->trajectory().empty() && this->trajectory().size() > 1) {
      auto p0 = this->trajectory().EvaluateByT(0.040);

      auto ep = tport::Point2D(p0) - xy_center();
      this->set_xy_center(p0);
      this->set_xy_velocity(tport::Point2D(std::cos(p0.theta()) * p0.v(),
                                           std::sin(p0.theta()) * p0.v()));
      this->set_xy_acceleration(tport::Point2D(std::cos(p0.theta()) * p0.a(),
                                               std::sin(p0.theta()) * p0.a()));
      //此处不用加head_utm_yaw，丢失前加过了没有消去。
      this->set_heading(this->heading());
      // this->set_heading(p0.theta());
      for (auto& p : *this->mutable_xy_contour()) {
        p += ep;
      }
    }
  } else {
    if (liveness_ != max_liveness_) {
      ++liveness_;
      if (disappeared_) {
        disappeared_ = false;
        TK_LOG_WARN << obs->id() << "# obstacle has flickered!";
      }
    }
    this->Obstacle::operator=(*obs);
    util::Coordinate::TransformVelocityVehicleToUtmCoord2D(
        vehicle.head_utm_yaw(), *this->mutable_xy_velocity());
    tutil::TransformUtm::TransformVehicleToUtmCoord2D(
        vehicle, *this->mutable_xy_center());
    for (auto& p : *this->mutable_xy_contour()) {
      tutil::TransformUtm::TransformVehicleToUtmCoord2D(vehicle, p);
    }
    this->set_heading(this->heading() + vehicle.head_utm_yaw());
  }
  this->mutable_trajectory()->clear();
  this->mutable_trajectory()->reserve(100);
  return true;
}

void ObstacleInfos::TransformToVehicleCoordinate(
    const tport::VehiclePose& vehicle) {
  util::Coordinate::TransformVelocityUtmToVehicleCoord2D(
      vehicle.head_utm_yaw(), *this->mutable_xy_velocity());

  tutil::TransformUtm::TransformUtmToVehicleCoord2D(vehicle,
                                                    *this->mutable_xy_center());
  for (auto& p : *this->mutable_xy_contour()) {
    tutil::TransformUtm::TransformUtmToVehicleCoord2D(vehicle, p);
  }
  this->set_heading(this->heading() - vehicle.head_utm_yaw());
  for (auto& p : *this->mutable_trajectory()) {
    tutil::TransformUtm::TransformUtmToVehicleCoord(vehicle, p);
  }
}

void ObstaclesInfos::Update(const Id2Obstacle& obstacles,
                            const tport::VehiclePose& vehicle) {
  for (auto& ii : obstacles) {
    if (!id_set_.count(ii.first)) {
      this->emplace_back(ii.second);
      id_set_.insert(ii.first);
    }
  }
  for (auto obs = this->begin(); obs != this->end();) {
    auto it = obstacles.find(obs->id());
    if (!obs->Update(it == obstacles.end() ? nullptr : &it->second, vehicle)) {
      id_set_.erase(obs->id());
      obs = this->erase(obs);
    } else {
      ++obs;
    };
  }
}

void ObstaclesInfos::TransformToVehicleCoordinate(
    const tport::VehiclePose& vehicle) {
  for (auto& obs : *this) {
    obs.TransformToVehicleCoordinate(vehicle);
  }
}

}  // namespace port
}  // namespace prediction
}  // namespace TK
