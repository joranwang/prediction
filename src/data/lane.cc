// Copyright 2021, TK Inc. All rights reserved

#include "lane.h"

namespace TK {
namespace prediction {
namespace data {

bool Lane::IsInLane() {
  return tutil::GetClosestLatDistance(l_boundary_) *
             tutil::GetClosestLatDistance(r_boundary_) <=
         0;
}

bool Lane::IsInLane(const tport::Point2D& pt) {
  return tutil::GetClosestLatDistance(l_boundary_,pt) *
             tutil::GetClosestLatDistance(r_boundary_,pt) <=
         0;
}

}  // namespace data
}  // namespace prediction
}  // namespace TK
