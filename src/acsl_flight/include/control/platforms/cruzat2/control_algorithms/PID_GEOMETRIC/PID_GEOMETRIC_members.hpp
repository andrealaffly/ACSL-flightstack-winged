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
 * File:        PID_GEOMETRIC_members.hpp
 * Author:      Xavier Casanova, Giri Mugundan Kumar
 * Date:        December 19, 2026
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 * 
 * Description: PID with SO(3) controller class members.
 * 
 * GitHub:    https://github.com/andrealaffly/ACSL-flightstack-winged
 **********************************************************************************************************************/

/*
 $$$$$$\  $$$$$$$\  $$\   $$\ $$$$$$$$\  $$$$$$\  $$$$$$$$\  $$$$$$\  
$$  __$$\ $$  __$$\ $$ |  $$ |\____$$  |$$  __$$\ \__$$  __|$$  __$$\ 
$$ /  \__|$$ |  $$ |$$ |  $$ |    $$  / $$ /  $$ |   $$ |   \__/  $$ |
$$ |      $$$$$$$  |$$ |  $$ |   $$  /  $$$$$$$$ |   $$ |    $$$$$$  |
$$ |      $$  __$$< $$ |  $$ |  $$  /   $$  __$$ |   $$ |   $$  ____/ 
$$ |  $$\ $$ |  $$ |$$ |  $$ | $$  /    $$ |  $$ |   $$ |   $$ |      
\$$$$$$  |$$ |  $$ |\$$$$$$  |$$$$$$$$\ $$ |  $$ |   $$ |   $$$$$$$$\ 
 \______/ \__|  \__| \______/ \________|\__|  \__|   \__|   \________|
*/

#ifndef CONTROLLERS_PID_GEOMETRIC_MEMBERS_HPP_
#define CONTROLLERS_PID_GEOMETRIC_MEMBERS_HPP_

#include "Eigen/Dense"
#include "command_filter.hpp"                // Command filters
#include <chrono>
#include "cruzat2.hpp"                         // Header file for vehicle specific information and some other functions

using namespace Eigen;
namespace _cruzat2_{
namespace _pid_geometric_{

// Structure for all parameter members of the controller
struct controller_internal_parameters {
    Matrix<double, 3, 3> Kp_tran;            // Proportional Gains for the translational control
    Matrix<double, 3, 3> Ki_tran;            // Integral Gains for the translational control
    Matrix<double, 3, 3> Kd_tran;            // Derivative Gains for the translational control

    Matrix<double, 3, 3> A_filter_mu;        // Differentiator A matrix for \mu
    Matrix<double, 3, 1> B_filter_mu;        // Differentiator B matrix for \mu
    Matrix<double, 1, 3> C_filter_mu;        // Differentiator C matrix for \mu

    Matrix<double, 3, 3> Kp_att;             // Proportional Gains for the rotational control
    Matrix<double, 3, 3> Ki_att;             // Integral Gains for the rotational control
    Matrix<double, 3, 3> Kd_att;             // Derivative Gains for the rotational control
    Matrix<double, 3, 1> Ka_att;             // The axis scaling gaisn for the rotational control
};

// Structure for all the members that are mapped to the rk4 vector AFTER integration
struct controller_integrated_state_members {
  Matrix<double, 3, 1> e_tran_pos_I;               // Translational integral error
  Matrix<double, 3, 1> Xi_e_I;                     // Rotational integral error
};

// Structure for all the internal members of the controller
struct controller_internal_members {
  double t;                                                      // Time
  Matrix<double, 3, 1> r_user;                            // Translational user position command
  Matrix<double, 3, 1> r_dot_user;                        // Translational user veloctiy command
  Matrix<double, 3, 1> r_ddot_user;                       // Translational user acceleration command 
  double psi_user;                                               // Rotational command for psi
  double psi_dot_user;                                           // Rotational command for psi rate
  double psi_ddot_user;                                          // Rotational command for psi acceleration
  double theta_user;                                             // Rotational command for theta
  double theta_dot_user;                                         // Rotational command for theta rate
  double theta_ddot_user;                                        // Rotational command for theta acceleration
  Matrix<double, 6, 1> x_tran;                            // Translational states [position; velocity]
  Matrix<double, 3, 1> x_tran_pos;                        // Translational position
  Matrix<double, 3, 1> x_tran_vel;                        // Translational velocity
  Matrix<double, 6, 1> e_tran;                            // Translational error in states [e_pos; e_vel]
  Matrix<double, 3, 1> e_tran_pos;                        // Translational error in position
  Matrix<double, 3, 1> e_tran_vel;                        // Translational error in velocity
  Matrix<double, 3, 1> mu_tran_raw;                       // Virtual control action without the weight, before the limits
  Matrix<double, 3, 1> mu_tran_limited;                   // Virtual control action without the weight, after the limits
  Matrix<double, 3, 1> mu_tran_I;                         // Virtual control action in the inertial frame
  Matrix<double, 3, 1> mu_tran_I_dot;                     // Rate of virtual control action in the inertial frame
  Matrix<double, 3, 1> mu_tran_I_ddot;                    // Second rate of virtual control action in the inertial frame

  Matrix<double, 3, 3> Rji;                               // Rotation matrix from the body to the inertial frame
  Matrix<double, 3, 3> Rij;                               // Rotation matrix from the inertial to the body frame
  Matrix<double, 3, 1> b3d;                               // Desired body z axis
  Matrix<double, 3, 1> b2d;                               // Desired body y axis
  Matrix<double, 3, 1> b1d;                               // Desired body x axis
  Matrix<double, 3, 3> R_d;                               // Desired rotation matrix

  Matrix<double, 3, 1> f_perp;                            // Force perpendicular to the desired body x axis
  Matrix<double, 3, 1> f_perp_dot;                        // Rate of the force perpendicular to the desired body x axis
  Matrix<double, 3, 1> b3d_dot;                           // Differential of Desired body z axis
  Matrix<double, 3, 1> b2d_dot;                           // Differential of Desired body y axis
  Matrix<double, 3, 1> b1d_dot;                           // Differential of Desired body x axis
  Matrix<double, 3, 1> b1d_ddot;                          // Second differential of Desired body x axis
  Matrix<double, 3, 3> R_d_dot;                           // Differential of Desired rotation matrix

  // Command filters
  _command_filters_::CommandFilter<3> filter_mu_x;      // Command filter, input mu_tran_I(0), output mu_tran_I_dot(0) and its rate
  _command_filters_::CommandFilter<3> filter_mu_y;      // Command filter, input mu_tran_I(1), output mu_tran_I_dot(1) and its rate
  _command_filters_::CommandFilter<3> filter_mu_z;      // Command filter, input mu_tran_I(2), output mu_tran_I_dot(2) and its rate

  Matrix<double, 3, 1> omega_d_in_K;                      // Desired angular velocity in the desired frame
  Matrix<double, 3, 1> omega_d;                           // Desired angular velocity 
  Matrix<double, 3, 1> alpha_d_in_K;                      // Desired angular acceleration in the desired frame
  Matrix<double, 3, 1> alpha_d;                           // Desired angular acceleration in current body coordinates

  Quaterniond q;                                          // Quaternion
  Matrix<double, 3, 1> omega;                             // Angular velocity
  Matrix<double, 3, 1> omega_e;                           // Error in the angular velocities
  Matrix<double, 3, 1> Xi_e;                              // Error in the attitude states
  Matrix<double, 3, 1> tau_rot;                           // Rotational Control action

  Matrix<double, 5, 1> u;                                 // [thrust; mx; my; mz; forward force]
  Matrix<double, 5, 1> motor_forces;                      // [x_r; z_r; x_l; z_l; T_t] Newtons
  Matrix<double, 3, 1> Thrust;                            // [right; left; tail] Newtons
  Matrix<double, 3, 1> Sat_Thrust;                        // Saturated thrust
  Matrix<double, 2, 1> tilt;                              // [right; left] degrees
  Matrix<double, 2, 1> Sat_tilt;                          // Saturated tilt
  double alg_duration;                                           // Control execution duration
  std::chrono::high_resolution_clock::time_point alg_start_time; // Algorithm Start timepoint
  std::chrono::high_resolution_clock::time_point alg_end_time;   // Algorithm End timepoint
};

} // namespace _pid_geometric_
} // namespace _cruzat2_

#endif // CONTROLLERS_PID_GEOMETRIC_MEMBERS_HPP_