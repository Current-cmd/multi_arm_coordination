// Copyright (c) 2017 Franka Emika GmbH
// Use of this source code is governed by the Apache-2.0 license, see LICENSE
#include "franka_coord/motion_generation.hpp"

static int determineSign(double num)
  {    
    if(num > 0){
      return 1;
    } else {
      return -1;
    }
  }

MotionGeneration::MotionGeneration(double speed_factor, std::array<double, 7> q_0, std::array<double, 7> q_f, std::array<double, 7> dq_0)
{
  dq_max = speed_factor * dq_max_con;
  ddq_max = speed_factor * ddq_max_con;

  for (size_t i = 0; i < 7; i++) {
    q_current[i] = q_0[i];
    dq_current[i] = dq_0[i];

    q_0_[i] = q_0[i];
    q_goal_[i] = q_f[i];
    dq_0_[i] = dq_0[i];             //v0
  }

  ddq_.setZero();
  dq_m_.setZero();
  t_1_.setZero();
  t_2_.setZero();
  t_f_.setZero();

  ddq_sync_.setZero();
  dq_m_sync_.setZero();
  t_1_sync_.setZero();
  t_2_sync_.setZero();
  t_f_sync_ = 0;
}

void MotionGeneration::ReInitialize(double speed_factor, std::array<double, 7> q_f, double slowfactor)
{
  dq_max = speed_factor * dq_max_con;
  ddq_max = speed_factor * ddq_max_con;
  slow_factor = slowfactor;

  for (size_t i = 0; i < 7; i++) {
    q_goal_[i] = q_f[i];           //v0
  }
}

void MotionGeneration::ReInitialize3(double speed_factor, std::array<double, 7> q_0, std::array<double, 7> q_f, std::array<double, 7> dq_0)
{
  time_ = 0.0;
  dq_max = speed_factor * dq_max_con;
  ddq_max = speed_factor * ddq_max_con;

  for (size_t i = 0; i < 7; i++) {
    q_current[i] = q_0[i];
    dq_current[i] = dq_0[i];

    q_0_[i] = q_0[i];
    q_goal_[i] = q_f[i];
    dq_0_[i] = dq_0[i];             //v0
  }

  ddq_.setZero();
  dq_m_.setZero();
  t_1_.setZero();
  t_2_.setZero();
  t_f_.setZero();

  ddq_sync_.setZero();
  dq_m_sync_.setZero();
  t_1_sync_.setZero();
  t_2_sync_.setZero();
  t_f_sync_ = 0;
}



bool MotionGeneration::calculateTminTraj(){
  // traj_para: a, vm, t1, t2, tf

  /* Tmin traj of each joint */
  for (size_t i = 0; i < 7; i++) {
    ddq_[i] = ddq_max[i];
    dq_m_[i] = std::sqrt(std::pow(dq_0_[i], 2.0)/2.0 + ddq_max[i]*q_delta_[i]);
    if (dq_max[i] > dq_m_[i]){
      t_f_[i] = (2.0*dq_m_[i] - dq_0_[i]) / ddq_max[i];
    } else{
      t_f_[i] = q_delta_[i]/dq_max[i] + (dq_max[i] - dq_0_[i] + std::pow(dq_0_[i], 2.0)/(2.0*dq_max[i])) / ddq_max[i];
    }
  }

   /* Synchronized min motion time */ 
  t_f_sync_ = t_f_.maxCoeff();

  /* Adjust each traj to sync */
  std::array<double, 7> dq_m_tri = {0,0,0,0,0,0,0};
  for (size_t i = 0; i < 7; i++) {
    if(q_delta_[i] > kDeltaQMotionFinished){
      dq_m_tri[i] = q_delta_[i]/t_f_sync_ + std::sqrt(std::pow((q_delta_[i]/t_f_sync_ - dq_0_[i]/2.0),2.0) + std::pow(dq_0_[i],2.0)/4.0);     // t1=t2, triangle
      dq_m_sync_[i] = std::min(dq_m_tri[i],dq_max[i]);        // triangle or trapezoid
      ddq_sync_[i] = (dq_0_[i]*dq_m_sync_[i] - std::pow(dq_m_sync_[i],2.0) - std::pow(dq_0_[i],2.0)/2.0) / (q_delta_[i] - t_f_sync_*dq_m_sync_[i]);
      t_1_sync_[i] = (dq_m_sync_[i]-dq_0_[i])/ddq_sync_[i];
      t_2_sync_[i] = t_f_sync_-dq_m_sync_[i]/ddq_sync_[i];
    } else{
      dq_m_sync_[i] = 0;
      ddq_sync_[i] = 0;
      t_1_sync_[i] = 0;
      t_2_sync_[i] = 0;
    }
      // if vel exceeds limit?
      if(dq_max[i]-dq_m_sync_[i] < -std::pow(10,-10)){
        feasible_dq_ *= 0;
      }
      // if acc exceeds limit?
      if(ddq_max[i]-ddq_sync_[i] < -std::pow(10,-10)){
        feasible_ddq_ *= 0;
      }
  }

  /* Synchronized tmin traj para */
  traj_para[0] = dq_m_sync_[0];
  traj_para[1] = dq_m_sync_[1];
  traj_para[2] = dq_m_sync_[2];
  traj_para[3] = dq_m_sync_[3];
  traj_para[4] = dq_m_sync_[4];
  traj_para[5] = dq_m_sync_[5];
  traj_para[6] = dq_m_sync_[6];
  traj_para[7] = t_f_sync_;
  
  // std::cout << "Tmin traj para: "
  //           << traj_para[0] << ", "
  //           << traj_para[1] << ", "
  //           << traj_para[2] << ", "
  //           << traj_para[3] << ", "
  //           << traj_para[4] << ", "
  //           << traj_para[5] << ", "
  //           << traj_para[6] << ", "
  //           << traj_para[7]
  //           << std::endl;

  feasible_ = feasible_q_ * feasible_dq_ * feasible_ddq_;
  if(feasible_ == 1){
    return true;
  } else{
    return false;
  }
}


bool MotionGeneration::proportionalSlowTraj(double slow_factor){
  
    t_f_sync_ *= slow_factor;
    for (int i = 0; i < 7; ++i)
    {
      t_1_sync_[i] *= slow_factor;
      t_2_sync_[i] *= slow_factor;
      dq_m_sync_[i] /= slow_factor;
      ddq_sync_[i] = ddq_sync_[i]/std::pow(slow_factor,2.0);
    }

    traj_para[0] = dq_m_sync_[0];
    traj_para[1] = dq_m_sync_[1];
    traj_para[2] = dq_m_sync_[2];
    traj_para[3] = dq_m_sync_[3];
    traj_para[4] = dq_m_sync_[4];
    traj_para[5] = dq_m_sync_[5];
    traj_para[6] = dq_m_sync_[6];
    traj_para[7] = t_f_sync_;

      // std::cout << "Slow traj para: "
      //       << traj_para[0] << ", "
      //       << traj_para[1] << ", "
      //       << traj_para[2] << ", "
      //       << traj_para[3] << ", "
      //       << traj_para[4] << ", "
      //       << traj_para[5] << ", "
      //       << traj_para[6] << ", "
      //       << traj_para[7]
      //       << std::endl;
    
    return true;
}

bool MotionGeneration::calculateDesiredValues(double t, Vector7d* delta_q_d) const {

  std::array<bool, 7> joint_motion_finished{};

  for (size_t i = 0; i < 7; i++) {
    if (std::abs(q_delta_[i]) < kDeltaQMotionFinished) {
      (*delta_q_d)[i] = 0;
      joint_motion_finished[i] = true;
    } else {
      if (t < t_1_sync_[i]) {
        (*delta_q_d)[i] = dq_0_[i]*t + 0.5*ddq_sync_[i]*std::pow(t, 2.0);
      } else if (t >= t_1_sync_[i] && t < t_2_sync_[i]) {
        (*delta_q_d)[i] = 
        dq_0_[i]*t_1_sync_[i] + 0.5*ddq_sync_[i]*std::pow(t_1_sync_[i], 2.0) +
        (t-t_1_sync_[i])*dq_m_sync_[i];
      } else if (t >= t_2_sync_[i] && t < t_f_sync_) {
        (*delta_q_d)[i] = dq_0_[i]*t_1_sync_[i] + 0.5*ddq_sync_[i]*std::pow(t_1_sync_[i], 2.0) +
        (t_2_sync_[i]-t_1_sync_[i])*dq_m_sync_[i] +
        dq_m_sync_[i]*(t-t_2_sync_[i])-0.5*ddq_sync_[i]*std::pow(t-t_2_sync_[i], 2.0);
      } else {
        (*delta_q_d)[i] = q_delta_[i];
        joint_motion_finished[i] = true;
      }
    }
    (*delta_q_d)[i] *= sign_q_[i];
  }

  return std::all_of(joint_motion_finished.cbegin(), joint_motion_finished.cend(),
                     [](bool x) { return x; });
}

void MotionGeneration::motionInitialize(){ 
    for (size_t i = 0; i < 7; i++) {
      q_start_[i] = q_0_[i];
      q_delta_[i] = std::abs(q_goal_[i] - q_start_[i]);     //qc value
      sign_q_[i] = determineSign(q_goal_[i] - q_start_[i]); //qc sign
    }
    calculateTminTraj();
    proportionalSlowTraj(slow_factor);    
}

// offline
bool MotionGeneration::generateMotion(double sample_time) {  
  if (time_ == 0.0) {
    for (size_t i = 0; i < 7; i++) {
      q_start_[i] = q_0_[i];    // for collision check
      q_delta_[i] = std::abs(q_goal_[i] - q_start_[i]);     //qc value
      sign_q_[i] = determineSign(q_goal_[i] - q_start_[i]); //qc sign
    }   
    calculateTminTraj();
    proportionalSlowTraj(slow_factor);
  }

  Vector7d delta_q_d;
  time_ += sample_time;
  motion_finished = calculateDesiredValues(time_, &delta_q_d);

  std::array<double, 7> joint_positions;
  Eigen::VectorXd::Map(&joint_positions[0], 7) = (q_start_ + delta_q_d);
  for (size_t i = 0; i < 7; i++)
  {
    dq_current[i] = (joint_positions[i] - q_current[i]) / sample_time;
  }
  q_current = joint_positions;

  if (motion_finished) {time_ = 0;}

  return motion_finished;
}

bool MotionGeneration::generateMotionOnline(double sample_time) {
  // Measured velocity is a finite difference of commanded positions; cap it at the joint limits so
  // a single bad step cannot feed back into ever larger replans (ROS 1 diverged here).
  for (size_t i = 0; i < 7; i++) {
    dq_current[i] = std::max(-dq_max[i], std::min(dq_max[i], dq_current[i]));
  }
  const std::array<double, 7> q_prev = q_current;
  const std::array<double, 7> dq_prev = dq_current;

  // Original online replanning: time-optimal synchronized profile from the current state.
  time_ = 0;
  for (size_t i = 0; i < 7; i++) {
    q_start_[i] = q_current[i];
    q_delta_[i] = std::abs(q_goal_[i] - q_start_[i]);     //qc value
    sign_q_[i] = determineSign(q_goal_[i] - q_start_[i]); //qc sign

    sign_dq_[i] = determineSign(dq_current[i]);
    dq_0_[i] = sign_dq_[i]*sign_q_[i] * std::abs(dq_current[i]);
  }
  calculateTminTraj();

  Vector7d delta_q_d;
  time_ += sample_time;
  motion_finished = calculateDesiredValues(time_, &delta_q_d);

  std::array<double, 7> joint_positions;
  Eigen::VectorXd::Map(&joint_positions[0], 7) = (q_start_ + delta_q_d);

  // The closed-form profile has no case for "cannot stop before the goal" (e.g. a temporary goal
  // raised by a small step while moving fast) and then yields steps that violate the velocity /
  // acceleration limits or are not finite. Detect that and take a bounded tracking step instead.
  bool valid = true;
  for (size_t i = 0; i < 7 && valid; i++) {
    const double v = (joint_positions[i] - q_prev[i]) / sample_time;
    valid = std::isfinite(joint_positions[i]) &&
            std::abs(v) <= 1.05 * dq_max[i] + 1e-9 &&
            std::abs(v - dq_prev[i]) <= 1.5 * ddq_max[i] * sample_time + 1e-9;
  }
  if (!valid) {
    motion_finished = true;
    for (size_t i = 0; i < 7; i++) {
      const double e = q_goal_[i] - q_prev[i];
      // Brake-aware target speed towards the goal, reached with bounded acceleration.
      const double v_des = (e >= 0 ? 1.0 : -1.0) * std::min(dq_max[i], std::sqrt(2.0 * ddq_max[i] * std::abs(e)));
      const double dv = std::max(-ddq_max[i] * sample_time, std::min(ddq_max[i] * sample_time, v_des - dq_prev[i]));
      double step = (dq_prev[i] + dv) * sample_time;
      if (std::abs(e) < 1e-9 || (step * e > 0 && std::abs(step) >= std::abs(e))) {
        step = e;  // arrive
      } else {
        motion_finished = false;
      }
      joint_positions[i] = q_prev[i] + step;
    }
  }

  for (size_t i = 0; i < 7; i++)
  {
    dq_current[i] = (joint_positions[i] - q_prev[i]) / sample_time;
  }
  q_current = joint_positions;

  if (motion_finished) {time_ = 0;}

  return motion_finished;
}
