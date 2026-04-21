// Copyright 2023, TK Inc. All rights reserved

#include "key.h"

#include <cstddef>

#include "../log.h"

namespace TK {
namespace prediction {
namespace util {

const SysParam& sys_config_ =
    tpnc::Singleton<tpnc::Config>::GetInstance()->GetConfig<SysParam>(
        "prediction_sys");
const tcommon::model::Truck& model_ =
    *tpnc::Singleton<tcommon::model::Truck>::GetInstance();

void HistoryFrame::UpdateHistoryFrame(const tport::VehiclePose& vehicle) {
  if (this->get() == nullptr) {
    TK_LOG_INFO << "last frame is nullptr";
    return;
  }
  this->get()->ResetLastPointer();
  for (auto& last_reference_line : *this->get()->mutable_reference_lines()) {
    tutil::TransformUtm::Utm2Vehicle(vehicle, last_reference_line);
  }
}
HistoryFrame::HistoryFrame() : std::shared_ptr<port::Frame>(nullptr) {}
// port::Frame* HistoryFrame::GetHistoryFrame() { return this->get(); }
bool HistoryFrame::SetHistoryFrame(const std::shared_ptr<port::Frame>& frame) {
  this->std::shared_ptr<port::Frame>::operator=(frame);
  return true;
}
port::Frame* HistoryFrame::operator->() { return this->get(); }
bool HistoryFrame::operator==(std::nullptr_t) { return this->get() == nullptr; }
bool HistoryFrame::operator!=(std::nullptr_t) { return this->get() != nullptr; }

HistoryFrame last_frame_;
const double kHighwayLaneWidth = 3.75;
const double kHighwayLaneHalfWidth = kHighwayLaneWidth * 0.5;
const double kHighwayEmergencyLaneWidth = 3.0;
const double kHighwayEmergencyLaneHalfWidth = kHighwayEmergencyLaneWidth * 0.5;
const double kDt = 0.25;

}  // namespace util
}  // namespace prediction
}  // namespace TK
