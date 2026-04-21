// Copyright 2024, TK Inc. All right reserved.

#include "intent_predict_task.h"
#include "port/lane_type.h"
#include "util/key.h"

namespace TK {
namespace prediction {
namespace task {

REGISTER(TK::prediction::task, Task, IntentPredict);

IntentPredictTask::IntentPredictTask() : Task("intent prediction task") {}

tpnc::Status IntentPredictTask::Execute(
    const std::shared_ptr<port::Frame>& frame) {
  for (auto& obs : obstacles()) {
    if (obs.ignore() || obs.infos().empty()) {
      continue;
    }
    do {
      auto& cur_info = obs.mutable_infos()->back();
      auto& cur_lane = *frame->GetInfoById(cur_info.lane_id());
      auto& cur_line = *frame->GetReferenceLineById(cur_info.lane_id());
      auto r_line =
          frame->GetReferenceLineById(cur_line.infos().back().r_lane_id);
      if ((cur_lane.IsEntrance(cur_line.lane_boundaries()) ||
           cur_lane.type == port::HighwayRegionType::INLANE &&
               tutil::TwoPointsDistance(
                   cur_line.lane_boundaries().first.back(),
                   cur_line.lane_boundaries().second.back()) < 1.0) &&
          cur_lane.l_lane_id != "" &&
          frame->GetInfoById(cur_lane.l_lane_id)->type ==
              port::HighwayRegionType::INLANE) {
        // 匝道入口
        const double distance_obs2ego =
            cur_info.min_s() -
            (cur_line.self_sl().s() + util::model_.geometry().base2front());
        const double velocity_ego2obs =
            frame->vehicle().velocity() - cur_info.velocity();
        const double collision_time =
            distance_obs2ego /
            std::copysign(
                std::max(std::abs(velocity_ego2obs), tport::kMathEpsilon),
                velocity_ego2obs);
        auto& left_line = *frame->GetReferenceLineById(cur_lane.l_lane_id);
        double left_min_l = std::numeric_limits<double>::lowest();
        for (auto& p : obs.xy_contour()) {
          left_min_l = std::max(
              left_min_l,
              tutil::TransformFrenet::TransformToFrenet(left_line, p).l());
        }
        // | |
        // | |
        // | |    --
        // | |<->|  |
        // | |    --
        // | |
        // | |
        // cutin_dis 是车辆和车道边界线之间的dis
        // cutin_dis < 0 --> 没有侵入车道
        // curin_dis > 0 --> 已经侵入车道
        // 越小的时候，障碍物merge需要的时间越长
        // 反之亦然
        // 越小的时候，就需要跟多的碰撞时间
        const double cutin_dis = util::kHighwayLaneHalfWidth + left_min_l;
        if ((collision_time < 0.0 &&
             (cur_info.max_s() < cur_line.self_sl().s() -
                                     util::model_.geometry().base2tail() ||
              distance_obs2ego > 0.0)) ||
            obs.velocity() > config_.threshold_merge_speed() &&
                obs.acceleration() > config_.threshold_merge_acc() &&
                cutin_dis > -util::kHighwayLaneHalfWidth + obs.width() / 2 &&
                (distance_obs2ego >= 0.0 &&
                 collision_time >
                     std::max(
                         0.0,
                         tutil::LookupTableLinear(
                             cutin_dis,
                             config_.threshold_merge_cutin_distance_table(),
                             config_
                                 .threshold_merge_collision_time_table())))) {
          cur_info.set_intent(port::Obstacle::Intent::MERGE);
        } else {
          obs.set_ignore(true);
        }
        break;
        // 相邻车道，且有碰撞风险，则不变道
      } else if (r_line && r_line->infos().back().IsAuxiliaryLane() &&
                 cur_lane.type == port::HighwayRegionType::INLANE &&
                 r_line->infos().back().is_target) {
        cur_info.set_intent(port::Obstacle::Intent::TO_AUX);
        cur_info.set_tar_lane_id(r_line->infos().front().lane_id);
        break;
      } else if (std::abs(cur_line.self_sl().l()) <
                         util::kHighwayLaneWidth +
                             util::kHighwayEmergencyLaneHalfWidth &&
                     cur_info.min_s() <
                         cur_line.self_sl().s() +
                             util::model_.geometry().base2front() &&
                     cur_info.max_s() >
                         cur_line.self_sl().s() -
                             util::model_.trailer().geometry().length() ||
                 cur_info.sl_p().l() * cur_info.sl_v().l() <= 0.0) {
        cur_info.set_intent(port::Obstacle::Intent::STRAIGHT);
      } else if (obs.turn_light() == 1) {
        cur_info.set_intent(port::Obstacle::Intent::LEFT);
      } else if (obs.turn_light() == 2) {
        cur_info.set_intent(port::Obstacle::Intent::RIGHT);
      } else if (obs.infos().size() >= config_.determined_frame_num()) {
        // double p_diff = 0.0;
        // double n_diff = 0.0;
        // int i = config_.determined_frame_num() - 1;
        // for (auto it = std::next(obs.infos().rbegin());
        //      it != obs.infos().rend() && i > 0; ++it, --i) {
        //   const auto diff = std::prev(it)->sl_p().l() - it->sl_p().l();
        //   p_diff += std::max(0.0, diff);
        //   n_diff += std::min(0.0, diff);
        // }
        // p_diff /= double(config_.determined_frame_num() - 1);
        // n_diff /= double(config_.determined_frame_num() - 1);
        // const double diff_arg = p_diff + n_diff;
        //// diff: 帧间位移
        //// p_diff: 平均左向
        //// n_diff: 平均右
        //// ratio:
        ////
        /// 和变道方向相反的位移占据总位移的比例，表征在连续的观测样本中，反向运动的概率
        // if (std::abs(diff_arg) > config_.threshold_arg_lat_displacement()) {
        //   double max_reverse_displacement_ratio =
        //       config_.max_reverse_displacement_ratio();
        //   if (obs.intent() != port::Obstacle::Intent::STRAIGHT) {
        //     max_reverse_displacement_ratio =
        //         2.0 * max_reverse_displacement_ratio;
        //   }
        //   const double ratio = -std::min(p_diff / diff_arg, n_diff /
        //   diff_arg); if (ratio < max_reverse_displacement_ratio) {
        //     if (diff_arg > 0.0 &&
        //         cur_info.max_l() >
        //             util::kHighwayLaneHalfWidth +
        //                 config_.threshold_lane_change_redundant_dis()) {
        //       cur_info.set_intent(port::Obstacle::Intent::LEFT);
        //     } else if (diff_arg < 0.0 &&
        //                cur_info.min_l() <
        //                    -util::kHighwayLaneHalfWidth -
        //                        config_.threshold_lane_change_redundant_dis())
        //                        {
        //       cur_info.set_intent(port::Obstacle::Intent::RIGHT);
        //     }
        //   }
        // }
        Eigen::VectorXd local_path_l(config_.determined_frame_num());
        Eigen::VectorXd local_path_t(config_.determined_frame_num());
        int i = config_.determined_frame_num() - 1;
        for (auto it = obs.infos().rbegin(); i >= 0 && it != obs.infos().rend();
             ++it, --i) {
          local_path_l[i] = it->sl_p().l();
          local_path_t[i] = double(i) / util::sys_config_.main_loop_frequency();
        }
        Eigen::VectorXd poly_coef =
            tutil::Polyfit(local_path_t, local_path_l, 1);
        if (std::abs(poly_coef[1]) > config_.threshold_arg_lat_displacement()) {
          if (poly_coef[1] > 0.0 &&
              cur_info.max_l() >
                  util::kHighwayLaneHalfWidth +
                      config_.threshold_lane_change_redundant_dis()) {
            cur_info.set_intent(port::Obstacle::Intent::LEFT);
          } else if (poly_coef[1] < 0.0 &&
                     cur_info.min_l() <
                         -util::kHighwayLaneHalfWidth -
                             config_.threshold_lane_change_redundant_dis()) {
            cur_info.set_intent(port::Obstacle::Intent::RIGHT);
          }
        }
      }
    } while (false);

    IntentionStatistics(obs);
    obs.set_intent(
        frame->CheckIntentVaild(obs.infos().back().lane_id(), obs.intent()));
  }

  return tpnc::Status::OK();
}

port::Obstacle::Intent IntentPredictTask::IntentionStatistics(
    port::ObstacleInfos& obs) {
  int i = config_.intent_predict_frame_num();
  for (auto it = obs.infos().rbegin(); i > 0 && it != obs.infos().rend();
       ++it, --i) {
    if (it->intent() != port::Obstacle::Intent::STRAIGHT) {
      if (it->intent() == port::Obstacle::Intent::MERGE) {
        obs.set_intent(port::Obstacle::Intent::LEFT);
        return obs.intent();
      }
      const double direction =
          it->intent() == port::Obstacle::Intent::LEFT ? 1.0 : -1.0;
      if (direction * obs.infos().back().sl_p().l() <= 0.0) {
        obs.set_intent(port::Obstacle::Intent::STRAIGHT);
      } else {
        obs.set_intent(it->intent());
      }
      break;
    }
  }
  return obs.intent();
}
}  // namespace task
}  // namespace prediction
}  // namespace TK
