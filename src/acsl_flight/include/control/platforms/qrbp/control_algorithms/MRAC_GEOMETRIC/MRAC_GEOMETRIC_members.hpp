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
 * File:        MRAC_GEOMETRIC_members.hpp
 * Author:      Giri Mugundan Kumar
 * Date:        December 06, 2026
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 * 
 * Description: MRAC with SO(3) controller class members.
 * 
 * GitHub:    https://github.com/andrealaffly/ACSL-flightstack-winged
 **********************************************************************************************************************/

#ifndef CONTROLLERS_MRAC_GEOMETRIC_MEMBERS_HPP_
#define CONTROLLERS_MRAC_GEOMETRIC_MEMBERS_HPP_

#include "Eigen/Dense"
#include "control_law_helpers.hpp"
#include <chrono>
#include "qrbp.hpp"                         // Header file for vehicle specific information and some other functions
#include "aero_qrbp.hpp"                    // Header file for the aerodynamic model of the qrbp (wings only)

using namespace Eigen;
namespace _qrbp_{
namespace _mrac_geometric_{

// Structure for all parameter members of the controller
struct controller_internal_parameters {
  _hybrid_mrac_::GeneratorParameters generator; // Force/heading gains, activity thresholds and mission fallback.
    Matrix<double, 3, 3> Kp_refmod_tran;     // Proportional Gains for the translational reference model
    Matrix<double, 3, 3> Kd_refmod_tran;     // Derivative Gains for the translational reference model
    Matrix<double, 3, 3> Ki_refmod_tran;     // Integral Gains for the translational reference command
    Matrix<double, 3, 3> Kp_tran;            // Proportional Gains for the translational control
    Matrix<double, 3, 3> Ki_tran;            // Integral Gains for the translational control
    Matrix<double, 3, 3> Kd_tran;            // Derivative Gains for the translational control
    Matrix<double, 6, 6> Gamma_x_tran;       // Adaptive Gains for the translational control
    Matrix<double, 3, 3> Gamma_r_tran;       // Adaptive Gains for the translational control
    Matrix<double, 4, 4> Gamma_Theta_tran;   // Adaptive Gains for the translational control
    Matrix<double, 2, 2> Gamma_Theta1_tran;  // Adaptive Gains for the translational aerodynamic (DCM) terms
    Matrix<double, 6, 6> Q_tran;          	// Lyapunov weighting matrix
    Matrix<double, 6, 6> P_tran;          	// Solution matrix to continuous Lyapunov equation
    Matrix<double, 6, 6> A_tran;          	// Translational system matrix
    Matrix<double, 6, 3> B_tran;          	// Translational input matrix
    Matrix<double, 6, 6> A_ref_tran;      	// Reference model system matrix
    Matrix<double, 6, 3> B_ref_tran;      	// Reference model input matrix
    double dead_zone_delta_translational;        	// Translational deadzone delta radius
    double dead_zone_e0_translational;           	// Translational deadzone error tolerance
    double sigma_x_translational;                	// Translational E-mod gain for x (states)
    double sigma_r_translational;                	// Translational E-mod gain for r (commands)
    double sigma_Theta_translational;            	// Translational E-mod gain for Theta (parameters)
    double projection_x_max_x_translational;     	// Translational Projection limit for Kx_hat
    double projection_epsilon_x_translational;   	// Translational Projection tolerance for Kx_hat
    double projection_x_max_r_translational;     	// Translational Projection limit for Kr_hat
    double projection_epsilon_r_translational;   	// Translational Projection tolerance for Kr_hat
    double projection_x_max_Theta_translational; 	// Translational Projection limit for Theta_hat
    double projection_epsilon_Theta_translational; 	// Translational Projection tolerance for Theta_hat
    

    _hybrid_mrac_::Parameters<8> rotation; // Direct attitude MRAC gains and startup architecture choice.
  _hybrid_mrac_::TranslationParameters<2> translation; // Two-layer position reference/transient and adaptation gains.
  _hybrid_mrac_::VSTranslationParameters<2> vs_translation; // Clamping gains, uncertainty bounds and weighted projection sets.

};

// Integrated controller states
struct controller_integrated_state_members {
  _hybrid_mrac_::GeneratorState generator; // Integrated reference frames, rates and retained hybrid modes.
  Matrix<double, 3, 1> e_tran_pos_I;               // Translational integral error
  Matrix<double, 3, 1> e_tran_pos_ref_I;		    // Translational Integral error (reference model - user cmd)
  Matrix<double, 6, 1> x_tran_ref;				    // Reference model in I
  Matrix<double, 6, 3> K_hat_x_tran;   			// Translational Adaptive gains for x
  Matrix<double, 3, 3> K_hat_r_tran;	    		// Translational Adaptive gains for r
  Matrix<double, 4, 3> Theta_hat_tran;	    	// Translational Adaptive gains for Theta
  Matrix<double, 2, 3> Theta1_hat_tran;	    	// Translational Adaptive gains for the aerodynamic (DCM) terms

  _hybrid_mrac_::State<8> rotation; // Attitude reference/transient states and direct adaptive gains.
  _hybrid_mrac_::TranslationState<2> translation; // Two-layer position states and direct adaptive gains.
  _hybrid_mrac_::VSTranslationState<2> vs_translation; // Position reference and stacked direct gains for clamping MRAC.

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
  Matrix<double, 6, 3> K_hat_x_tran_dot;				   // Adaptive gain to be integrated
  Matrix<double, 3, 3> K_hat_r_tran_dot;				   // Adaptive gain to be integrated
  Matrix<double, 4, 3> Theta_hat_tran_dot;			   // Adaptive gain to be integrated
  Matrix<double, 2, 3> Theta1_hat_tran_dot;			   // Adaptive gain to be integrated (aerodynamic DCM terms)
  Matrix<double, 1, 1> outer_loop_regressor;			   // Outer loop regressor
  Matrix<double, 4, 1> augmented_outer_loop_regressor;    // Outer loop augmented regressor
  Matrix<double, 2, 1> outer_loop_regressor_DCM;          // Outer loop regressor for the aerodynamic (DCM) terms
  double dead_zone_value_translational;						   // Dead zone val - OL
  bool proj_op_activated_K_hat_x_translational;				   // Projection activation boolean - OL - K_hat_x
  bool proj_op_activated_K_hat_r_translational;				   // Projection activation boolean - OL - K_hat_r
  bool proj_op_activated_Theta_hat_translational;				   // Projection activation boolean - OL - Theta_hat
  bool proj_op_activated_Theta1_hat_translational;			   // Projection activation boolean - OL - Theta1_hat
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
  _hybrid_mrac_::Output<8> rotation; // Current torque, attitude errors and held adaptive derivatives.
  _hybrid_mrac_::TranslationOutput<2> translation; // Two-layer force, errors and held adaptive derivatives.
  _hybrid_mrac_::VSTranslationOutput<2> vs_translation; // Clamped force, error and projected adaptive derivatives.
  Matrix<double, 3, 1> tau_rot_baseline;
  Matrix<double, 3, 1> tau_rot_adaptive;
  Matrix<double, 3, 1> tau_rot;

  // Aerodynamics (wings only)
  Matrix<double, 3, 1> x_tran_vel_J;                      // Translational velocity in the body frame
  AeroStates aero_states;                                 // Airspeed and aerodynamic angles
  AeroCoeff aero_coeff;                                   // Aerodynamic coefficients of the wings
  AeroDynamicMembers aero_dyn;                            // Aerodynamic forces, moments and inversion terms
  Matrix<double, 3, 3> R_W_J;                             // Rotation matrix from the wind to the body frame
  Matrix<double, 3, 3> R_I_W;                             // Rotation matrix from the wind to the inertial frame

  Matrix<double, 4, 1> u;                                 // [thrust; mx; my; mz]
  Matrix<double, 4, 1> Thrust;                            // Newtons
  Matrix<double, 4, 1> Sat_Thrust;                        // Saturated thrust 
  double alg_duration;                                           // Control execution duration
  std::chrono::high_resolution_clock::time_point alg_start_time; // Algorithm Start timepoint
  std::chrono::high_resolution_clock::time_point alg_end_time;   // Algorithm End timepoint
};





} // namespace _mrac_geometric_
} // namespace _qrbp_

#endif // CONTROLLERS_MRAC_GEOMETRIC_MEMBERS_HPP_