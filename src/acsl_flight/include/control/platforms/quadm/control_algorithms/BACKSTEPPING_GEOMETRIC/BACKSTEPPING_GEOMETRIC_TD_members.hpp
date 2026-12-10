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
 * File:        BACKSTEPPING_GEOMETRIC_TD_members.hpp
 * Author:      Giri Mugundan Kumar
 * Date:        December 06, 2026
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 * 
 * Description: Adaptive backstepping on SO(3) (inner loop) with MRAC outer loop - controller class members.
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

#ifndef CONTROLLERS_BACKSTEPPING_GEOMETRIC_TD_MEMBERS_HPP_
#define CONTROLLERS_BACKSTEPPING_GEOMETRIC_TD_MEMBERS_HPP_

#include "Eigen/Dense"
#include "command_filter.hpp"                // Command filters
#include "projection_operator.hpp"           // Parameter projection
#include <chrono>
#include "quadm.hpp"                         // Header file for vehicle specific information and some other functions

using namespace Eigen;
namespace _quadm_{
namespace _backstepping_geometric_{

// Structure for all parameter members of the controller
struct controller_internal_parameters {
    // Translational reference model and baseline
    Matrix<double, 3, 3> Kp_refmod_tran;     // Proportional Gains for the translational reference model
    Matrix<double, 3, 3> Kd_refmod_tran;     // Derivative Gains for the translational reference model
    Matrix<double, 3, 3> Ki_refmod_tran;     // Integral Gains for the translational reference command
    Matrix<double, 3, 3> Kp_tran;            // Proportional Gains for the translational control
    Matrix<double, 3, 3> Ki_tran;            // Integral Gains for the translational control
    Matrix<double, 3, 3> Kd_tran;            // Derivative Gains for the translational control
    Matrix<double, 6, 6> A_ref_tran;      	// Reference model system matrix
    Matrix<double, 6, 3> B_ref_tran;      	// Reference model input matrix

    // Translational MRAC
    Matrix<double, 6, 6> Gamma_x_tran;       // Adaptive Gains for K_hat_x
    Matrix<double, 3, 3> Gamma_r_tran;       // Adaptive Gains for K_hat_r
    Matrix<double, 6, 6> Gamma_Theta_tran;   // Adaptive Gains for Theta_hat
    Matrix<double, 6, 6> Q_tran;          	// Lyapunov weighting matrix
    Matrix<double, 6, 6> P_tran;          	// Solution matrix to continuous Lyapunov equation
    Matrix<double, 6, 3> B_tran;          	// Translational input matrix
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

    // Differentiators
    Matrix<double, 2, 2> A_filter_mu;        // Differentiator A matrix for \mu
    Matrix<double, 2, 1> B_filter_mu;        // Differentiator B matrix for \mu
    Matrix<double, 1, 2> C_filter_mu;        // Differentiator C matrix for \mu
    Matrix<double, 2, 2> A_filter_omega_d;   // Differentiator A matrix for omega_d
    Matrix<double, 2, 1> B_filter_omega_d;   // Differentiator B matrix for omega_d
    Matrix<double, 1, 2> C_filter_omega_d;   // Differentiator C matrix for omega_d

    // Rotational baseline
    Matrix<double, 3, 3> Kp_att;             // Proportional Gains for the rotational control
    Matrix<double, 3, 3> Kd_att;             // Derivative Gains for the rotational control

    // Rotational adaptive backstepping
    Matrix<double, 3, 3> K_backstepping;     // Inner-loop adaptive backstepping gain K
    Matrix<double, 9, 9> Gamma_adap;         // Inner-loop adaptive backstepping rate matrix
    Matrix<double, 3, 3> M_constraint;       // Constraint metric for s
    double kappa_backstepping;                      // Backstepping virtual-control gain
    double s_max;                                   // Maximum constrained norm for s
    bool use_constraint;                            // true: barrier-constrained s, false: unconstrained
    double robust_mu;                            // Radius of B_mu for the robust projection state gate
    double projection_x_max_Theta_rotational;    	// Rotational Projection limit for Theta_hat
    double projection_epsilon_Theta_rotational;  	// Rotational Projection tolerance for Theta_hat

    // Fixed metrics for completed parameter steps
    _projection_operator_::_ball_::DiscreteProjection<6> discrete_projection_x_tran;
    _projection_operator_::_ball_::DiscreteProjection<3> discrete_projection_r_tran;
    _projection_operator_::_ball_::DiscreteProjection<6> discrete_projection_Theta_tran;
    _projection_operator_::_ball_::DiscreteProjection<9> discrete_projection_Theta_rot;
};

// Structure for all the members that are mapped to the rk4 vector AFTER integration
struct controller_integrated_state_members {
    Matrix<double, 3, 1> e_tran_pos_I;               // Translational integral error
    Matrix<double, 3, 1> e_tran_pos_ref_I;		    // Translational Integral error (reference model - user cmd)
	Matrix<double, 6, 1> x_tran_ref;				    // Reference model in I
	Matrix<double, 6, 3> K_hat_x_tran;   			// Translational Adaptive gains for x
	Matrix<double, 3, 3> K_hat_r_tran;	    		// Translational Adaptive gains for r
	Matrix<double, 6, 3> Theta_hat_tran;	    	    // Translational Adaptive gains for Theta

	Matrix<double, 9, 3> Theta_hat_rot;			    // Rotational adaptive parameters Theta_aug_hat
};

// Structure for all the internal members of the controller
struct controller_internal_members {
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
	Matrix<double, 6, 3> Theta_hat_tran_dot;			       // Adaptive gain to be integrated
    Matrix<double, 3, 1> outer_loop_regressor;			   // Outer loop regressor (aerodynamic drag)
	Matrix<double, 6, 1> augmented_outer_loop_regressor;    // [mu_tran_baseline; outer_loop_regressor]
    double dead_zone_value_translational;						   // Dead zone val - OL
    bool proj_op_activated_K_hat_x_translational;				   // Projection activation boolean - OL - K_hat_x
	bool proj_op_activated_K_hat_r_translational;				   // Projection activation boolean - OL - K_hat_r
	bool proj_op_activated_Theta_hat_translational;				   // Projection activation boolean - OL - Theta_hat
    Matrix<double, 3, 1> mu_tran_baseline;                  // Baseline control input
    Matrix<double, 3, 1> mu_tran_adaptive;                  // Adaptive control input
    Matrix<double, 3, 1> mu_tran_I;                         // Virtual control action in the inertial frame
    Matrix<double, 3, 1> mu_tran_I_dot;                     // Rate of virtual control action in the inertial frame
    
    Matrix<double, 3, 3> Rji;                               // Rotation matrix from the body to the inertial frame
    Matrix<double, 3, 3> Rij;                               // Rotation matrix from the inertial to the body frame
    Matrix<double, 3, 1> c1;                                // Desired "heading" vector in the inertial frame
    Matrix<double, 3, 1> b3d;                               // Desired body z axis
    Matrix<double, 3, 1> b2d;                               // Desired body y axis
    Matrix<double, 3, 1> b1d;                               // Desired body x axis
    Matrix<double, 3, 3> R_d;                               // Desired rotation matrix

    Matrix<double, 3, 1> c1_dot;                            // Desired "heading rate" vector in the inertial frame
    Matrix<double, 3, 1> n_hat;                             // Intermediate variable to compute b2d_dot
    Matrix<double, 3, 1> n_hat_dot;                         // Intermediate variable to compute b2d_dot
    double sigma;                                                  // Intermediate variable to compute b2d_dot
    Matrix<double, 3, 1> b3d_dot;                           // Differential of Desired body z axis
    Matrix<double, 3, 1> b2d_dot;                           // Differential of Desired body y axis
    Matrix<double, 3, 1> b1d_dot;                           // Differential of Desired body x axis
    Matrix<double, 3, 3> R_d_dot;                           // Differential of Desired rotation matrix

    // Command filters
    _command_filters_::CommandFilter filter_mu_x;            // Command filter, input mu_tran_I(0), output mu_tran_I_dot(0)
    _command_filters_::CommandFilter filter_mu_y;            // Command filter, input mu_tran_I(1), output mu_tran_I_dot(1)
    _command_filters_::CommandFilter filter_mu_z;            // Command filter, input mu_tran_I(2), output mu_tran_I_dot(2)
    _command_filters_::CommandFilter filter_omega_x_d;       // Command filter, input omega_d_in_K(0), output omega_d_dot_in_K(0)
    _command_filters_::CommandFilter filter_omega_y_d;       // Command filter, input omega_d_in_K(1), output omega_d_dot_in_K(1)
    _command_filters_::CommandFilter filter_omega_z_d;       // Command filter, input omega_d_in_K(2), output omega_d_dot_in_K(2)

    Matrix<double, 3, 1> omega_d_in_K;                      // Desired angular velocity in the desired frame
    Matrix<double, 3, 1> omega_d_dot_in_K;                  // Desired angular acceleration in the desired frame
    Matrix<double, 3, 3> Q_backstepping;                    // Attitude tracking rotation Q = R_d^T R
    Matrix<double, 3, 1> log_Q_vee;                         // SO(3) logarithm vector of Q
    Matrix<double, 3, 1> alpha_backstepping;                // Backstepping virtual angular velocity
    Matrix<double, 3, 1> q_transpose_omega_d;               // Q^T Omega_d
    Matrix<double, 3, 1> h_backstepping;                    // Feedforward term in adaptive backstepping dynamics
    Matrix<double, 3, 1> s_backstepping;                    // Backstepping sliding/error variable
    Matrix<double, 3, 1> gyro_regressor;                    // [w2*w3, w1*w3, w1*w2]^T
    Matrix<double, 9, 1> augmented_inner_loop_regressor;    // [gyro_regressor; omega; h]
    Matrix<double, 3, 3> adaptive_metric;                   // Constraint adaptive metric
    double constraint_alpha;                                       // s^T M_constraint s
    double barrier_h;                                              // s_max^2 - constraint_alpha
    double V_s;                                                    // Barrier Lyapunov term
    double adaptive_scale;                                         // 1 / barrier_h, or 1 unconstrained

    Quaterniond q;                                          // Quaternion
    Matrix<double, 3, 1> omega;                             // Angular velocity
    Matrix<double, 3, 1> tau_rot_baseline;                  // Baseline rotational control input 
    Matrix<double, 3, 1> tau_rot_adaptive;                  // Adaptive rotational control input 
    Matrix<double, 3, 1> tau_rot;                           // Rotational Control action
	Matrix<double, 9, 3> Theta_hat_rot_dot;				   // Adaptive gain to be integrated
	bool proj_op_activated_Theta_hat_rotational;				   // Projection activation boolean - IL - Theta_hat

    Matrix<double, 4, 1> u;                                 // [thrust; mx; my; mz]
    Matrix<double, 4, 1> Thrust;                            // Newtons
    Matrix<double, 4, 1> Sat_Thrust;                        // Saturated thrust 
    double alg_duration;                                           // Control execution duration
    std::chrono::high_resolution_clock::time_point alg_start_time; // Algorithm Start timepoint
    std::chrono::high_resolution_clock::time_point alg_end_time;   // Algorithm End timepoint
};





} // namespace _backstepping_geometric_
} // namespace _quadm_

#endif // CONTROLLERS_BACKSTEPPING_GEOMETRIC_TD_MEMBERS_HPP_