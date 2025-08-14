#include "MCSVLRController.h"

MCSVLRController::MCSVLRController(mc_rbdyn::RobotModulePtr rm, double dt,
                                   const mc_rtc::Configuration &config)
    : mc_control::fsm::Controller(rm, dt, config, Backend::TVM) {
  
      compPostureTask = std::make_shared<mc_tasks::CompliantPostureTask>(
          solver(), robot().robotIndex(), 1, 1);
      compPostureTask->reset();
      compPostureTask->stiffness(1.0);
      compPostureTask->damping(30.0);
      compPostureTask->weight(1.0);
      compPostureTask->makeCompliant(false);
      solver().addTask(compPostureTask);
  mc_rtc::log::success("MCSVLRController init done ");
}

bool MCSVLRController::run() { return mc_control::fsm::Controller::run(); }

void MCSVLRController::reset(
    const mc_control::ControllerResetData &reset_data) {
  mc_control::fsm::Controller::reset(reset_data);
}
