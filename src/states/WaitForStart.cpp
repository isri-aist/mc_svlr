#include "WaitForStart.h"

#include "../RobotState.h"

#include <mc_control/fsm/Controller.h>
#include <mc_rtc/gui/Button.h>
#include <mc_rtc/logging.h>

void WaitForStart::start(mc_control::fsm::Controller & ctl)
{
  startRequested_ = false;

  ctl.gui()->addElement({"SVLR", "Safety"},
                        mc_rtc::gui::Button("Enable initial motion", [this]() { startRequested_ = true; }));

  mc_rtc::log::warning("SVLR motion is blocked. Press 'Enable initial motion' in the GUI to continue.");
}

bool WaitForStart::run(mc_control::fsm::Controller & ctl)
{
  ctl.datastore().assign(ROBOT_STATE_KEY, RobotState::WaitingForStart);

  if(startRequested_)
  {
    output("Start");
    return true;
  }

  return false;
}

void WaitForStart::teardown(mc_control::fsm::Controller & ctl)
{
  ctl.gui()->removeCategory({"SVLR", "Safety"});
}

EXPORT_SINGLE_STATE("WaitForStart", WaitForStart)
