// Copyright 2021, TK Inc. All rights reserved

#ifndef TK_PREDICTION_DATA_LANES_H_
#define TK_PREDICTION_DATA_LANES_H_

#include "lane.h"

namespace TK {
namespace prediction {
namespace data {

class Lanes : public std::vector<Lane> {
 public:
  /**
   * @brief return true if all the lanes' points are empty
   */
  bool CheckLanesPointsEmpty() const;

  /**
   * @brief return false if has one lane id not set
   */
  bool CheckLaneIdValid() const;

  /**
   * @brief find longest lane
   */
  const Lane& FindLongestLane() const;

  /**
   * @brief find lane from lane id
   */
  bool FindLaneFromId(Lane& lane, const std::string& id) const;

  bool FindLaneFromIdx(Lane& lane, int idx) const;

  Lane* GetMutableLaneFromId(const std::string& id);

  Lane* GetMutableLaneFromIdx(int idx);

  std::string GetLaneIdFromIdx(int idx) const;

  int GetLaneIdxFromId(const std::string& id) const;

  std::string GetRightLaneIdFromId(const std::string& id) const;

  std::string GetLeftLaneIdFromId(const std::string& id) const;

  // Getter for cur_lane_id component
  const std::string& cur_lane_id() const { return cur_lane_id_; }

  // Setter for cur_lane_id component
  void set_cur_lane_id(const std::string& cur_lane_id) {
    cur_lane_id_ = cur_lane_id;
  }

  // Getter for cur_lane_idx component
  int cur_lane_idx() const { return cur_lane_idx_; }

  // Setter for cur_lane_idx component
  void set_cur_lane_idx(const int cur_lane_idx) {
    cur_lane_idx_ = cur_lane_idx;
  }

  // Getter for target_point_lane_id component
  const std::string& target_point_lane_id() const {
    return target_point_lane_id_;
  }

  // Setter for target_point_lane_id component
  void set_target_point_lane_id(const std::string& target_point_lane_id) {
    target_point_lane_id_ = target_point_lane_id;
  }

  // Getter for target_point_lane_idx component
  int target_point_lane_idx() const { return target_point_lane_idx_; }

  // Setter for target_point_lane_idx component
  void set_target_point_lane_idx(const int target_point_lane_idx) {
    target_point_lane_idx_ = target_point_lane_idx;
  }

  // Getter for rt_speed_limit component
  double rt_speed_limit() const { return rt_speed_limit_; }

  // Setter for rt_speed_limit component
  void set_rt_speed_limit(const double rt_speed_limit) {
    rt_speed_limit_ = rt_speed_limit;
  }

 private:
  std::string cur_lane_id_ = "-1";

  int cur_lane_idx_ = -1;

  std::string target_point_lane_id_ = "-1";

  int target_point_lane_idx_ = -1;

  double rt_speed_limit_ = 0.0;  // m/s
};

}  // namespace data
}  // namespace prediction
}  // namespace TK

#endif  // TK_PREDICTION_DATA_LANES_H_
