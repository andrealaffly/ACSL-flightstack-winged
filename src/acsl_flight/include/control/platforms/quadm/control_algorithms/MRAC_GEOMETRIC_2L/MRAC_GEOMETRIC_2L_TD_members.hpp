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
 * File:        MRAC_GEOMETRIC_2L_TD_members.hpp
 * Author:      Giri Mugundan Kumar
 * Date:        December 06, 2026
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 * 
 * Description: MRAC with SO(3) controller class members.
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

#ifndef CONTROLLERS_MRAC_GEOMETRIC_2L_TD_MEMBERS_HPP_
#define CONTROLLERS_MRAC_GEOMETRIC_2L_TD_MEMBERS_HPP_

#include "Eigen/Dense"
#include "control_law_helpers.hpp"
#include <chrono>
#include "quadm.hpp"                         // Header file for vehicle specific information and some other functions

using namespace Eigen;
namespace _quadm_{
namespace _mrac_geometric_2l_{

// Structure for all parameter members of the controller
struct controller_internal_parameters {
  _hybrid_mrac_::GeneratorParameters generator; // Force/heading gains, activity thresholds and mission fallback.
    _hybrid_mrac_::Parameters<5> rotation; // Direct attitude MRAC gains and startup architecture choice.
  _hybrid_mrac_::TranslationParameters<3> translation; // Two-layer position reference/transient and adaptation gains.
};

// Integrated controller states
struct controller_integrated_state_members {
  _hybrid_mrac_::GeneratorState generator; // Integrated reference frames, rates and retained hybrid modes.
  _hybrid_mrac_::State<5> rotation; // Attitude reference/transient states and direct adaptive gains.
  _hybrid_mrac_::TranslationState<3> translation; // Two-layer position states and direct adaptive gains.
};

// Structure for all the internal members of the controller
struct controller_internal_members {
  _hybrid_mrac_::GeneratorOutput generator; // Current generated command, held derivatives and force residual.
  double t;                                                      // Time
  Matrix<double, 3, 1> r_user;                            // Translational user position command
  Matrix<double, 3, 1> r_dot_user;                        // Translational user veloctiy command
  Matrix<double, 3, 1> r_ddot_user;                       // Translational user acceleration command 
  double psi_user;                                               // Rotational command for psi
  double psi_user_unwrapped;                                     // Rotational command for psi without the -pi to pi jumps but as a continuous signal
  double psi_dot_user;                                           // Rotational command for psi rate
  Matrix<double, 3, 1> r_cmd_tran;                        // Translational reference command
  Matrix<double, 6, 1> x_tran_ref_dot;                    // Translational reference model
  Matrix<double, 6, 1> x_tran;                            // Translational states [position; velocity]
  Matrix<double, 3, 1> x_tran_pos;                        // Translational position
  Matrix<double, 3, 1> x_tran_vel;                        // Translational velocity
  Matrix<double, 3, 1> e_tran_pos_ref;                    // Translational reference model error
  Matrix<double, 6, 1> e_tran;                            // Translational error in states [e_pos; e_vel]
  Matrix<double, 3, 1> e_tran_pos;                        // Translational error in position
  Matrix<double, 3, 1> e_tran_vel;                        // Translational error in velocity
  Matrix<double, 3, 1> mu_tran_baseline;                  // Baseline control input
  Matrix<double, 3, 1> mu_tran_adaptive;                  // Adaptive control input
  Matrix<double, 3, 1> mu_tran_I;                         // Virtual control action in the inertial frame
  Matrix<double, 3, 1> mu_tran_J;                         // Virtual control action in the body frame

  Matrix<double, 3, 3> Rji;                               // Rotation matrix from the body to the inertial frame
  Matrix<double, 3, 3> Rij;                               // Rotation matrix from the inertial to the body frame
  Matrix<double, 3, 3> R_d;                               // Desired rotation matrix

  Matrix<double, 3, 3> R_d_dot;                           // Differential of Desired rotation matrix



  Matrix<double, 3, 1> omega_d_in_K;                      // Desired angular velocity in the desired frame
  Matrix<double, 3, 1> omega_d;                           // Desired angular velocity 
  Matrix<double, 3, 1> alpha_d;                           // Generator angular acceleration in desired coordinates

  Quaterniond q;                                          // Quaternion
  Matrix<double, 3, 1> omega;                             // Angular velocity
  _hybrid_mrac_::Output<5> rotation; // Current torque, attitude errors and held adaptive derivatives.
  _hybrid_mrac_::TranslationOutput<3> translation; // Two-layer force, errors and held adaptive derivatives.
  Matrix<double, 3, 1> tau_rot_baseline;
  Matrix<double, 3, 1> tau_rot_adaptive;
  Matrix<double, 3, 1> tau_rot;

  Matrix<double, 4, 1> u;                                 // [thrust; mx; my; mz]
  Matrix<double, 4, 1> Thrust;                            // Newtons
  Matrix<double, 4, 1> Sat_Thrust;                        // Saturated thrust 
  double alg_duration;                                           // Control execution duration
  std::chrono::high_resolution_clock::time_point alg_start_time; // Algorithm Start timepoint
  std::chrono::high_resolution_clock::time_point alg_end_time;   // Algorithm End timepoint
};





} // namespace _mrac_geometric_2l_
} // namespace _quadm_

#endif // CONTROLLERS_MRAC_GEOMETRIC_2L_TD_MEMBERS_HPP_