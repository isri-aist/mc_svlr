#include "MCSLVRController_Initial.h"

#include "../MCSLVRController.h"

void MCSLVRController_Initial::configure(const mc_rtc::Configuration & config)
{
}

void MCSLVRController_Initial::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<MCSLVRController &>(ctl_);
}

bool MCSLVRController_Initial::run(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<MCSLVRController &>(ctl_);
  output("OK");
  return true;
}

void MCSLVRController_Initial::teardown(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<MCSLVRController &>(ctl_);
}

EXPORT_SINGLE_STATE("MCSLVRController_Initial", MCSLVRController_Initial)
