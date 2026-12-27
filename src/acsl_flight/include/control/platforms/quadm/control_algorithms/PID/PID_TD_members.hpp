/***********************************************************************************************************************
 * Copyright (c) 2024 Giri M. Kumar, Mattia Gramuglia, Andrea L'Afflitto. All rights reserved.
 * 
 * Redistribution and use in source and binary forms, with or without modification, are permitted provided that the
 * following conditions are met:
 * 
 * 1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following
 *    disclaimer.
 * 
 * 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the
 *    following disclaimer in the documentation and/or other materials provided with the distribution.
 * 
 * 3. Neither the name of the copyright holder nor the names of its contributors may be used to endorse or promote
 *    products derived from this software without specific prior written permission.
 * 
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS “AS IS” AND ANY EXPRESS OR IMPLIED WARRANTIES,
 * INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 **********************************************************************************************************************/

/***********************************************************************************************************************
 * File:        PID_TD_members.hpp
 * Author:      Giri Mugundan Kumar
 * Date:        July 10, 2024
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 * 
 * Description: PID controller class members.
 * 
 * GitHub:    https://github.com/andrealaffly/ACSL-flightstack-winged
 **********************************************************************************************************************/

/*               _           _      _                      
 $$$$$$\  $$\   $$\  $$$$$$\  $$$$$$$\  $$\      $$\ 
$$  __$$\ $$ |  $$ |$$  __$$\ $$  __$$\ $$$\    $$$ |
$$ /  $$ |$$ |  $$ |$$ /  $$ |$$ |  $$ |$$$$\  $$$$ |
$$ |  $$ |$$ |  $$ |$$$$$$$$ |$$ |  $$ |$$\$$\$$ $$ |
$$ |  $$ |$$ |  $$ |$$  __$$ |$$ |  $$ |$$ \$$$  $$ |
$$ $$\$$ |$$ |  $$ |$$ |  $$ |$$ |  $$ |$$ |\$  /$$ |
\$$$$$$ / \$$$$$$  |$$ |  $$ |$$$$$$$  |$$ | \_/ $$ |
 \___$$$\  \______/ \__|  \__|\_______/ \__|     \__|
     \___|                                           
*/

#ifndef CONTROLLERS_PID_TD_MEMBERS_HPP_
#define CONTROLLERS_PID_TD_MEMBERS_HPP_

#include "Eigen/Dense"
#include "command_filter.hpp"                // Command filters
#include <chrono>
#include "quadm.hpp"           // Header file for vehicle specific information and some other functions

using namespace Eigen;
namespace _quadm_{
namespace _pid_{

// Structure for all parameter members of the controller
struct controller_internal_parameters
{
  // Proportional Gains for translational
  Matrix<double, 3, 3> Kp_tran;

  // Integral Gains for translational
  Matrix<double, 3, 3> Ki_tran;

  // Differential Gains for translational
  Matrix<double, 3, 3> Kd_tran;

  // Proportional Gains for rotational
  Matrix<double, 3, 3> Kp_rot;

  // Integral Gains for rotational
  Matrix<double, 3, 3> Ki_rot;

  // Differential Gains for rotational
  Matrix<double, 3, 3> Kd_rot;

};


// Structure for the members that are mapped to the rk4 vector after integration
struct controller_integrated_state_members
{
  // Translational Integral error
  Matrix<double, 3, 1> e_tran_pos_I;

  // Integral error in Euler angles
  Matrix<double, 3, 1> e_eta_I;

};

// Structure for the internal members of the controller
struct controller_internal_members
{
  // Time
  double t; 

  // Control execution duration
  double alg_duration;
  std::chrono::high_resolution_clock::time_point alg_start_time;
  std::chrono::high_resolution_clock::time_point alg_end_time;

  // Rotation matrices
  Matrix<double, 3,3> R_J_I;
  Matrix<double, 3,3> R_I_J;
  Matrix<double, 3,3> R_W_J;

  // Jacobian matrices
  Matrix<double, 3,3> Jacobian;
  Matrix<double, 3,3> Jacobian_inv;
  
  // Translational User Commands
  Matrix<double, 3, 1> r_user;
  Matrix<double, 3, 1> r_dot_user;
  Matrix<double, 3, 1> r_ddot_user;

  // Quaternion
  Quaterniond q;

  // Position in I
  Matrix<double, 3, 1> x_tran_pos;

  // Velocity in I
  Matrix<double, 3, 1> x_tran_vel;

  // Translational velocities in J
  Matrix<double, 3,1> x_tran_vel_J;

  // Translational error
  Matrix<double, 3, 1> e_tran_pos;
  Matrix<double, 3, 1> e_tran_vel;

  // Translational baseline control input 
  Matrix<double, 3, 1> mu_tran_baseline;

  // Translational control input in the inertial frame
  Matrix<double, 3, 1> mu_tran_I;

  // Translational control input in the body frame
  Matrix<double, 3, 1> mu_tran_J;

  // Desired Euler Angles
  Matrix<double, 3, 1> eta_rot_d;

  // Desired Euler Rates
  Matrix<double, 3, 1> eta_rot_rate_d;

  // Desired Euler Acceleration
  Matrix<double, 3, 1> eta_rot_acceleration_d;

  // Command filters
  _command_filters_::CommandFilter<2> filter_roll_d;            // Command filter, input eta_rot_d(0), output eta_rot_rate_d(0)
  _command_filters_::CommandFilter<2> filter_pitch_d;           // Command filter, input eta_rot_d(1), output eta_rot_rate_d(1)

  _command_filters_::CommandFilter<2> filter_roll_dot_d;        // Command filter, input eta_rot_rate_d(0), output eta_rot_acceleration_d(0)
  _command_filters_::CommandFilter<2> filter_pitch_dot_d;       // Command filter, input eta_rot_rate_d(1), output eta_rot_acceleration_d(1)
  
  // Euler Angles
  Matrix<double, 3, 1> eta_rot;

  // Angular rates
  Matrix<double, 3, 1> eta_rot_rate;

  // Angular velocities
  Matrix<double, 3, 1> omega_rot;

  // Error in Euler angles and rates
  Matrix<double, 3, 1> e_eta;
  Matrix<double, 3, 1> e_eta_rate;

  // Rotational Baseline control input
  Matrix<double, 3, 1> tau_rot_baseline;

  // Rotational control input
  Matrix<double, 3, 1> tau_rot;
  
  // Final Control Input
  Matrix<double, 4, 1> u;

  // Thrust 
  Matrix<double, 4,1> Thrust;

  // Thrust after Saturation
  Matrix<double, 4,1> Sat_Thrust;

};

} // namespace _pid_
} // namespace _quadm_

#endif // CONTROLLERS_PID_TD_MEMBERS_HPP_