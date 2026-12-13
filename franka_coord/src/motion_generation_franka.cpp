// Copyright (c) 2017 Franka Emika GmbH
// Use of this source code is governed by the Apache-2.0 license, see LICENSE
//
// libfranka-only members of MotionGeneration (real-robot path). NOT BUILT yet: the real-robot
// nodes are still ROS 1 code. Compile only with FRANKA_COORD_WITH_LIBFRANKA set PUBLIC on the
// motion_generation target (see CMakeLists.txt).
#include "franka_coord/motion_generation.hpp"

#ifdef FRANKA_COORD_WITH_LIBFRANKA
#include <stdexcept>

static int determineSign(double num) { return num > 0 ? 1 : -1; }

void MotionGeneration::ReInitialize2(ros::Publisher pub, double speed_factor, std::array<double, 7> q_f, double slowfactor)
{
  state_pub = pub;

  dq_max = speed_factor * dq_max_con;
  ddq_max = speed_factor * ddq_max_con;
  // slow_factor = slowfactor;

  for (size_t i = 0; i < 7; i++) {
    q_goal_[i] = q_f[i];           //v0
  }
}

void MotionGeneration::publishState(franka::RobotState robot_state) {
  for (size_t i = 0; i < 7; i++) {
      states.position[i] = robot_state.q_d[i];
      states.velocity[i] = robot_state.dq_d[i];
  }
  state_pub.publish(states);
}


franka::JointPositions MotionGeneration::controlOffline(const franka::RobotState& robot_state,franka::Duration period) {

  time_ += period.toSec();
  if (time_ == 0.0) 
  {
    dq_0_ = Vector7d(robot_state.dq_d.data());
    q_start_ = Vector7d(robot_state.q_d.data());
    for (size_t i = 0; i < 7; i++) {
      q_delta_[i] = std::abs(q_goal_[i] - q_start_[i]);     //qc
      sign_q_[i] = determineSign(q_goal_[i] - q_start_[i]);
    }

    calculateTminTraj();
    proportionalSlowTraj(slow_factor);  
  }

  Vector7d delta_q_d;
  motion_finished = calculateDesiredValues(time_, &delta_q_d);
  if (motion_finished) {time_ = 0;}

  std::array<double, 7> joint_positions;
  Eigen::VectorXd::Map(&joint_positions[0], 7) = (q_start_ + delta_q_d);

  // franka::JointPositions output(joint_positions);
  // output.motion_finished = motion_finished;
  
  return joint_positions;
}

franka::JointPositions MotionGeneration::controlOnline(const franka::RobotState& robot_state,franka::Duration period) {

  publishState(robot_state);
  
  // if (time_ > 5)
  {
    time_ = 0;
  }

  
  if (time_total_ == 0.0) 
  {    
    dq_0_ = Vector7d(robot_state.dq_d.data());
    q_start_ = Vector7d(robot_state.q_d.data());
    for (size_t i = 0; i < 7; i++) {
      q_delta_[i] = std::abs(q_goal_[i] - q_start_[i]);     //qc
      sign_q_[i] = determineSign(q_goal_[i] - q_start_[i]);

      sign_dq_[i] = determineSign(dq_0_[i]);
      dq_0_[i] = sign_dq_[i]*sign_q_[i] * std::abs(dq_0_[i]);
    }

    calculateTminTraj();
  }

  if ((time_total_ != 0) && (time_ == 0.0)) 
  {        
    for (size_t i = 0; i < 7; i++) {
      q_start_[i] = q_current[i];
      q_delta_[i] = std::abs(q_goal_[i] - q_start_[i]);     //qc value
      sign_q_[i] = determineSign(q_goal_[i] - q_start_[i]); //qc sign

      sign_dq_[i] = determineSign(dq_current[i]);
      dq_0_[i] = sign_dq_[i]*sign_q_[i] * std::abs(dq_current[i]);
      
    }

    calculateTminTraj();
  }

  if (motiondataq.is_open()) motiondataq << robot_state.q_d[0] << " "
              << robot_state.q_d[1] << " "
              << robot_state.q_d[2] << " "
              << robot_state.q_d[3] << " "
              << robot_state.q_d[4] << " "
              << robot_state.q_d[5] << " "
              << robot_state.q_d[6] << " "
              << std::endl;
  motiondatadq <<robot_state.dq_d[0] << " "
              << robot_state.dq_d[1] << " "
              << robot_state.dq_d[2] << " "
              << robot_state.dq_d[3] << " "
              << robot_state.dq_d[4] << " "
              << robot_state.dq_d[5] << " "
              << robot_state.dq_d[6] << " "
              << std::endl;
  motiondatat << time_total_ << " " << time_ << std::endl;

  time_ += period.toSec();
  time_total_ += period.toSec();

  Vector7d delta_q_d;
  motion_finished = calculateDesiredValues(time_, &delta_q_d);
  if (motion_finished) {
    time_ = 0;
    time_total_ = 0;

    motiondataq.close();
    motiondatadq.close();
  }

  std::array<double, 7> joint_positions;
  Eigen::VectorXd::Map(&joint_positions[0], 7) = (q_start_ + delta_q_d);

  for (size_t i = 0; i < 7; i++)
  {
    dq_current[i] = (joint_positions[i] - q_current[i]) / period.toSec();
    q_current[i] = joint_positions[i];
  }  
  // motiondataq << joint_positions[0] << " "
  //             << joint_positions[1] << " "
  //             << joint_positions[2] << " "
  //             << joint_positions[3] << " "
  //             << joint_positions[4] << " "
  //             << joint_positions[5] << " "
  //             << joint_positions[6] << " "
  //             << std::endl;
  // motiondatadq <<dq_current[0] << " "
  //             << dq_current[1] << " "
  //             << dq_current[2] << " "
  //             << dq_current[3] << " "
  //             << dq_current[4] << " "
  //             << dq_current[5] << " "
  //             << dq_current[6] << " "
  //             << std::endl;
  // motiondatat << time_total_ << " " << time_ << std::endl;

  // franka::JointPositions output(joint_positions);
  // output.motion_finished = motion_finished;
  
  return joint_positions;
}

franka::JointPositions MotionGeneration::operator()(const franka::RobotState& robot_state,franka::Duration period) {
  
  // joint_positions = controlOnline(robot_state, period);
  
  if (control_mode == 1)
  {
      franka::JointPositions output(controlOffline(robot_state, period));
      output.motion_finished = motion_finished;
      return output;
  }
  if (control_mode == 2)
  {
      franka::JointPositions output(controlOnline(robot_state, period));
      output.motion_finished = motion_finished;
      return output;
  }
  throw std::logic_error("MotionGeneration: control_mode must be 1 or 2");
}

#endif  // FRANKA_COORD_WITH_LIBFRANKA
