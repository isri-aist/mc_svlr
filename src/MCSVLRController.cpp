#include "MCSVLRController.h"

MCSVLRController::MCSVLRController(mc_rbdyn::RobotModulePtr rm, double dt,
                                   const mc_rtc::Configuration &config)
    : mc_control::fsm::Controller(rm, dt, config, Backend::TVM) 
{

  selfCollisionConstraint->setCollisionsDampers(solver(), {1.2, 200.0});
  solver().removeConstraintSet(dynamicsConstraint);
  dynamicsConstraint = mc_rtc::unique_ptr<mc_solver::DynamicsConstraint>(
    new mc_solver::DynamicsConstraint(robots(), 0, {0.1, 0.01, 0.0, 1.2, 100.0}, 0.9, true));
  solver().addConstraintSet(dynamicsConstraint);
  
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

bool MCSVLRController::run() 
{ 
  bool r = mc_control::fsm::Controller::run(); 
  // auto & real_robot = realRobot(robots()[0].name());
  // Eigen::VectorXd ddot_qp = rbd::dofToVector(robot().mb(), robot().mbc().alphaD);
  // rbd::ForwardDynamics fd(real_robot.mb());
  // fd.computeH(real_robot.mb(), real_robot.mbc());
  // fd.computeC(real_robot.mb(), real_robot.mbc());
  // Eigen::MatrixXd M = fd.H();
  // Eigen::VectorXd Cg = fd.C();

  // auto extTorqueSensor = robot().device<mc_rbdyn::VirtualTorqueSensor>("ExtTorquesVirtSensor");
  // Eigen::VectorXd tau_cmd = M*ddot_qp + Cg - extTorqueSensor.torques();
  // std::vector<std::vector<double>> tau = robot().mbc().jointTorque;
  // int i = 0;
  // for (const auto &j : robot().mb().joints())
  // {
  //   if(j.type() == rbd::Joint::Type::Rev)
  //   {
  //     tau[robot().jointIndexByName(j.name())][0] = tau_cmd[i];
  //     i++;
  //   }
  // }
  // // Update joint torques
  // robot().mbc().jointTorque = tau;
  return r;
}

void MCSVLRController::reset(
    const mc_control::ControllerResetData &reset_data) {
  mc_control::fsm::Controller::reset(reset_data);
}
