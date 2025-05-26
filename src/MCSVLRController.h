#pragma once

#include <mc_control/mc_controller.h>
#include <mc_control/fsm/Controller.h>

#include "api.h"

struct MCSVLRController_DLLAPI MCSVLRController : public mc_control::fsm::Controller
{
  MCSVLRController(mc_rbdyn::RobotModulePtr rm, double dt, const mc_rtc::Configuration & config);

  bool run() override;

  void reset(const mc_control::ControllerResetData & reset_data) override;

  float stiffness_ = 50.0;
  float damping_ = 100.0;
};