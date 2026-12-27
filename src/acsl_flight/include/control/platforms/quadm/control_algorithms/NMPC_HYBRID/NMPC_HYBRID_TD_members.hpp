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
 * File:        NMPC_HYBRID_TD_members.hpp
 * Author:      Giri Mugundan Kumar
 * Date:        November 15, 2026
 * For info:    Andrea L'Afflitto
 *              a.lafflitto@vt.edu
 *
 * Description: PID + NMPC + hybrid MRAC controller class members (constants, NMPC states, structures).
 *              Ported from the simulator (nmpc-hybrid-quadm.hpp). For reference: G. M. Kumar, X. E. Casanova Pabon,
 *              A. L'Afflitto, "Interconnected Nonlinear MPC and Hybrid MRAC with Applications to Multi-Rotor UAVs".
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

#ifndef CONTROLLERS_NMPC_HYBRID_TD_MEMBERS_HPP_
#define CONTROLLERS_NMPC_HYBRID_TD_MEMBERS_HPP_

#include "Eigen/Dense"
#include "command_filter.hpp"                // Command filters
#include <chrono>
#include <array>                             // Include for std::array (horizon members)
#include "quadm.hpp"                         // Header file for vehicle specific information and some other functions

namespace _quadm_{
namespace _nmpc_hybrid_{

// Define the number of steps in the prediction horizons (horizon length [s] = NH * dt)
constexpr int NH_O = 30;    // Outer (translational) NMPC
constexpr int NH_I = 20;    // Inner (attitude) NMPC

// Define the size of the augmented error state (plant error and PID integral) and of the input of both NMPCs
//   - Outer: error state [dp, dv, deta], input mu (force in the inertial frame)
//   - Inner: error state [dtheta, domega, deta] with R = R_bar Exp(dtheta), input tau (torque in the body frame)
constexpr int NX = 6;
constexpr int NZ = NX + 3;
constexpr int NU = 3;

// Define the size of the regressors and of the augmented regressors
constexpr int NPHI_TRAN = 4;                    // [1; ||v - w_hat|| (v - w_hat)]
constexpr int NPHI_ROT = 4;                     // [wx wy, wx wz, wy wz, wz^2 - wx^2]
constexpr int NTHETA_TRAN = NPHI_TRAN + 3;      // [Phi_o; mu_baseline]
constexpr int NTHETA_ROT = NPHI_ROT + 3;        // [Phi_in; tau_baseline]

// Eigen aliases used by the optimal control problems
using Vec9   = Eigen::Matrix<double, NZ, 1>;    // Augmented error state / cost gradient
using Mat9   = Eigen::Matrix<double, NZ, NZ>;   // State Jacobian A / cost Hessian
using Mat9x3 = Eigen::Matrix<double, NZ, NU>;   // Input Jacobian B
using Mat3x9 = Eigen::Matrix<double, NU, NZ>;   // Feedback gain K

// -------------------------------------------------------------------------------------------------------------------- //
// NMPC STATES
// -------------------------------------------------------------------------------------------------------------------- //

// Structure for the outer (translational) NMPC state: nominal plant and PID memory
struct outer_state {
    Eigen::Vector3d p = Eigen::Vector3d::Zero();      // Position in the inertial NED frame         [m]
    Eigen::Vector3d v = Eigen::Vector3d::Zero();      // Velocity in the inertial NED frame         [m/s]
    Eigen::Vector3d eta = Eigen::Vector3d::Zero();    // Integral of the position error              [m s]
};

// Structure for the inner (attitude) NMPC state: nominal plant and PID memory. R lives on SO(3)
struct inner_state {
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity();  // Rotation from the body to the inertial frame
    Eigen::Vector3d w = Eigen::Vector3d::Zero();      // Angular velocity in the body frame          [rad/s]
    Eigen::Vector3d eta = Eigen::Vector3d::Zero();    // Integral of the attitude error              [rad s]
};

// -------------------------------------------------------------------------------------------------------------------- //
// CONTROLLER STRUCTURES
// -------------------------------------------------------------------------------------------------------------------- //

// Structure for all parameter members of the controller
struct controller_internal_parameters {
    double dt;                                              // Controller period, shared by the PID, the NMPC and the MRAC [s]

    // Outer (translational) PID. The gains act on accelerations and are multiplied by the mass
    Eigen::Matrix<double, 3, 3> Kp_tran;                    // Proportional gains                                   [1/s^2]
    Eigen::Matrix<double, 3, 3> Ki_tran;                    // Integral gains                                       [1/s^3]
    Eigen::Matrix<double, 3, 3> Kd_tran;                    // Derivative gains                                     [1/s]
    Eigen::Matrix<double, 3, 1> integral_force_max;         // Largest force the integral term can give             [N]
    Eigen::Matrix<double, 3, 1> e_tran_pos_I_max;           // Integral state that gives integral_force_max         [m s]
    Mat3x9 K_pid_tran;                                      // PID gains on [e_pos; e_vel; eta]

    // Outer (translational) NMPC
    int max_iterations_outer;                               // Max Gauss-Newton iterations per outer solve
    int line_search_steps_outer;                            // Max step halvings in the outer line search
    Mat9 Q_outer;                                           // Outer stage cost on the error state (zero on the integral)
    Mat9 Qf_outer;                                          // Outer terminal cost on the augmented error state
    Eigen::Matrix<double, NU, NU> R_outer;                  // Outer stage cost on the deviation from the feedforward force
    Eigen::Matrix<double, NU, NU> S_outer;                  // Outer stage cost on the correction to the PID
    double thrust_min;                                      // Min allowed total thrust in the outer NMPC            [N]
    double thrust_max;                                      // Max allowed total thrust in the outer NMPC            [N]
    double cos_tilt_max;                                    // Cosine of the max allowed tilt in the outer NMPC

    // Inner (attitude) PID. The gains act on angular accelerations and are multiplied by the inertia matrix
    Eigen::Matrix<double, 3, 3> Kp_rot;                     // Proportional gains                                   [1/s^2]
    Eigen::Matrix<double, 3, 3> Ki_rot;                     // Integral gains                                       [1/s^3]
    Eigen::Matrix<double, 3, 3> Kd_rot;                     // Derivative gains                                     [1/s]
    Eigen::Matrix<double, 3, 1> integral_torque_max;        // Largest torque the integral term can give            [N m]
    Eigen::Matrix<double, 3, 1> e_R_I_max;                  // Integral state that gives integral_torque_max        [rad s]

    // Inner (attitude) NMPC
    int max_iterations_inner;                               // Max Gauss-Newton iterations per inner solve
    int line_search_steps_inner;                            // Max step halvings in the inner line search
    Mat9 Q_inner;                                           // Inner stage cost on [log(Q); e_omega; eta] (zero on eta)
    Mat9 Qf_inner;                                          // Inner terminal cost on [log(Q); e_omega; eta]
    Eigen::Matrix<double, NU, NU> R_inner;                  // Inner stage cost on the deviation from the feedforward torque
    Eigen::Matrix<double, NU, NU> S_inner;                  // Inner stage cost on the correction to the PID

    // Outer (translational) MRAC
    Eigen::Matrix<double, 3, 3> Kp_refmod_tran;             // Proportional gains of the translational reference model
    Eigen::Matrix<double, 3, 3> Kv_refmod_tran;             // Velocity gains of the translational reference model
    Eigen::Matrix<double, 3, 3> Kp_refmod_tran_inv;         // Inverse of Kp_refmod_tran (used by the reference command)
    Eigen::Matrix<double, 6, 6> Gamma_x_tran;               // Adaptive Gains for the translational control
    Eigen::Matrix<double, 3, 3> Gamma_r_tran;               // Adaptive Gains for the translational control
    Eigen::Matrix<double, NTHETA_TRAN, NTHETA_TRAN> Gamma_Theta_tran;   // Adaptive Gains for the translational control
    Eigen::Matrix<double, 6, 6> Q_tran;                     // Lyapunov weighting matrix
    Eigen::Matrix<double, 6, 6> P_tran;                     // Solution matrix to continuous Lyapunov equation
    Eigen::Matrix<double, 6, 6> A_tran;                     // Translational system matrix
    Eigen::Matrix<double, 6, 3> B_tran;                     // Translational input matrix
    Eigen::Matrix<double, 6, 6> A_ref_tran;                 // Reference model system matrix
    Eigen::Matrix<double, 6, 3> B_ref_tran;                 // Reference model input matrix
    Eigen::Matrix<double, 6, 6> Phi_ref_tran;               // Reference model transition matrix over one controller period
    Eigen::Matrix<double, 3, 1> wind_estimate;              // Wind estimate used in the drag regressor              [m/s]

    // Inner (rotational) MRAC
    Eigen::Matrix<double, 3, 3> K_omega_ref;                // Gains of the angular velocity reference model
    double k_R;                                             // Attitude error gain in the angular velocity command
    Eigen::Matrix<double, 3, 3> Gamma_x_rot;                // Adaptive gain for state feedback parameters
    Eigen::Matrix<double, 3, 3> Gamma_r_rot;                // Adaptive gain for command tracking parameters
    Eigen::Matrix<double, NTHETA_ROT, NTHETA_ROT> Gamma_Theta_rot;  // Adaptive gain for dynamic regression parameters
    Eigen::Matrix<double, 3, 3> Q_rot;                      // Lyapunov weighting matrix (rotation)
    Eigen::Matrix<double, 3, 3> P_rot;                      // Lyapunov solution matrix (rotation)
    Eigen::Matrix<double, 3, 3> B_rot;                      // Rotational input matrix
    Eigen::Matrix<double, 3, 3> A_ref_rot;                  // Rotational reference model matrix
    Eigen::Matrix<double, 3, 3> B_ref_rot;                  // Rotational reference input matrix

    // Command generator (filter on mu to get mu_dot)
    Eigen::Matrix<double, 2, 2> A_filter_mu;                // Differentiator A matrix for mu
    Eigen::Matrix<double, 2, 1> B_filter_mu;                // Differentiator B matrix for mu
    Eigen::Matrix<double, 1, 2> C_filter_mu;                // Differentiator C matrix for mu (output = filtered mu_dot)
    Eigen::Matrix<double, 1, 2> C_filter_mu_lowpass;        // Low pass C matrix for mu (output = filtered mu)

    // Hybrid MRAC (the resets act on the outer loop only)
    bool use_hybrid;                                        // Switch for the MRAC of both loops and the reference resets
    double hybrid_error_norm_threshold;                     // Position error norm that triggers a reset            [m]
    double hybrid_rho;                                      // Contraction of the tracking error at a reset         [-]
    double hybrid_dwell_time;                               // Min time between two resets                         [s]

    // Robustification (the paper uses projection only, so dead-zone and e-mod are switched off by default)
    bool use_dead_zone_emod;                                // Switch for the dead-zone and e-modification
    double dead_zone_delta_translational;                   // Translational deadzone delta radius
    double dead_zone_e0_translational;                      // Translational deadzone error tolerance
    double sigma_x_translational;                           // Translational E-mod gain for x (states)
    double sigma_r_translational;                           // Translational E-mod gain for r (commands)
    double sigma_Theta_translational;                       // Translational E-mod gain for Theta (parameters)
    double projection_x_max_x_translational;                // Translational Projection limit for Kx_hat
    double projection_epsilon_x_translational;              // Translational Projection tolerance for Kx_hat
    double projection_x_max_r_translational;                // Translational Projection limit for Kr_hat
    double projection_epsilon_r_translational;              // Translational Projection tolerance for Kr_hat
    double projection_x_max_Theta_translational;            // Translational Projection limit for Theta_hat
    double projection_epsilon_Theta_translational;          // Translational Projection tolerance for Theta_hat
    double dead_zone_delta_rotational;                      // Rotational deadzone delta radius
    double dead_zone_e0_rotational;                         // Rotational deadzone error tolerance
    double sigma_x_rotational;                              // Rotational E-mod gain for x (states)
    double sigma_r_rotational;                              // Rotational E-mod gain for r (commands)
    double sigma_Theta_rotational;                          // Rotational E-mod gain for Theta (parameters)
    double projection_x_max_x_rotational;                   // Rotational Projection limit for Kx_hat
    double projection_epsilon_x_rotational;                 // Rotational Projection tolerance for Kx_hat
    double projection_x_max_r_rotational;                   // Rotational Projection limit for Kr_hat
    double projection_epsilon_r_rotational;                 // Rotational Projection tolerance for Kr_hat
    double projection_x_max_Theta_rotational;               // Rotational Projection limit for Theta_hat
    double projection_epsilon_Theta_rotational;             // Rotational Projection tolerance for Theta_hat

    // Physical parameters
    Eigen::Matrix<double, 3, 3> J;                          // Inertia matrix                                       [kg m^2]
    Eigen::Matrix<double, 3, 3> J_inv;                      // Inverse of the inertia matrix
    Eigen::Matrix<double, 4, 4> mixer_inv;                  // Maps the motor thrusts to [thrust; mx; my; mz]
};

// Structure for all the members that are mapped to the rk4 vector AFTER integration
struct controller_integrated_state_members {
    Eigen::Matrix<double, 6, 1> x_tran_ref;                                 // Reference model in I
    Eigen::Matrix<double, 6, 3> K_hat_x_tran;                               // Translational Adaptive gains for x
    Eigen::Matrix<double, 3, 3> K_hat_r_tran;                               // Translational Adaptive gains for r
    Eigen::Matrix<double, NTHETA_TRAN, 3> Theta_hat_tran;                   // Translational Adaptive gains for Theta
    Eigen::Matrix<double, 3, 1> omega_ref;                                  // Angular Velocity Reference model
    Eigen::Matrix<double, 3, 3> K_hat_x_rot;                                // Rotational Adaptive gains for x
    Eigen::Matrix<double, 3, 3> K_hat_r_rot;                                // Rotational Adaptive gains for r
    Eigen::Matrix<double, NTHETA_ROT, 3> Theta_hat_rot;                     // Rotational Adaptive gains for Theta
    Eigen::Matrix<double, 3, 1> e_tran_pos_I;                               // Outer PID memory, integral of the position error
    Eigen::Matrix<double, 3, 1> e_R_I;                                      // Inner PID memory, integral of the attitude error
};

// Structure for all the members of the outer (translational) NMPC
struct outer_nmpc_members {
    outer_state x0;                                                         // Measured state and PID memory at this tick
    std::array<outer_state, NH_O + 1> X_ref;                                // Reference model preview over the horizon
    std::array<Eigen::Vector3d, NH_O> U_ff;                                 // Feedforward force over the horizon
    std::array<outer_state, NH_O + 1> X;                                    // Planned state over the horizon
    std::array<Eigen::Vector3d, NH_O> C;                                    // Planned correction to the PID (warm start)
    std::array<Eigen::Vector3d, NH_O> U;                                    // Planned total force (PID + correction)
    std::array<outer_state, NH_O + 1> X_new;                                // Candidate state during the line search
    std::array<Eigen::Vector3d, NH_O> C_new;                                // Candidate correction during the line search
    std::array<Eigen::Vector3d, NH_O> U_new;                                // Candidate total force during the line search
    std::array<Mat3x9, NH_O> K_fb;                                          // Feedback gain per step
    std::array<Eigen::Vector3d, NH_O> k_ff;                                 // Feed-forward correction per step
    double cost_initial;                                                    // Cost of the warm start rollout
    double cost;                                                            // Cost after the optimization
    int iterations;                                                         // Accepted Gauss-Newton iterations
    double alpha;                                                           // Last accepted line search step
    bool plan_accepted;                                                     // False if the solve failed and the PID acts alone
};

// Structure for all the members of the inner (attitude) NMPC
struct inner_nmpc_members {
    inner_state x0;                                                         // Measured state and PID memory at this tick
    std::array<inner_state, NH_I + 1> X_ref;                                // Preview [R_d; Omega_d] over the horizon
    std::array<Eigen::Vector3d, NH_I> Omega_d_dot;                          // Preview of the desired angular acceleration
    std::array<double, NH_I> thrust_preview;                                // Total thrust used for the torque limits [N]
    std::array<inner_state, NH_I + 1> X;                                    // Planned state over the horizon
    std::array<Eigen::Vector3d, NH_I> C;                                    // Planned correction to the PID (warm start)
    std::array<Eigen::Vector3d, NH_I> U;                                    // Planned total torque (PID + correction)
    std::array<inner_state, NH_I + 1> X_new;                                // Candidate state during the line search
    std::array<Eigen::Vector3d, NH_I> C_new;                                // Candidate correction during the line search
    std::array<Eigen::Vector3d, NH_I> U_new;                                // Candidate total torque during the line search
    std::array<Mat3x9, NH_I> K_fb;                                          // Feedback gain per step
    std::array<Eigen::Vector3d, NH_I> k_ff;                                 // Feed-forward correction per step
    double cost_initial;                                                    // Cost of the warm start rollout
    double cost;                                                            // Cost after the optimization
    int iterations;                                                         // Accepted Gauss-Newton iterations
    double alpha;                                                           // Last accepted line search step
    bool plan_accepted;                                                     // False if the solve failed and the PID acts alone
};

// Structure for all the internal members of the controller
struct controller_internal_members {
    double t;                                                               // Time
    bool first_run;                                                         // True until the first update
    Eigen::Quaterniond q;                                                   // Quaternion
    Eigen::Matrix<double, 3, 3> Rji;                                        // Rotation from the body to the inertial frame
    Eigen::Matrix<double, 3, 3> Rij;                                        // Rotation from the inertial to the body frame
    Eigen::Matrix<double, 3, 1> x_tran_pos;                                 // Translational position
    Eigen::Matrix<double, 3, 1> x_tran_vel;                                 // Translational velocity
    Eigen::Matrix<double, 6, 1> x_tran;                                     // Translational states [position; velocity]
    Eigen::Matrix<double, 3, 1> eta_rot;                                    // Euler Angles
    Eigen::Matrix<double, 3, 1> omega;                                      // Angular velocities
    Eigen::Matrix<double, 3, 1> r_user;                                     // Translational user position command
    Eigen::Matrix<double, 3, 1> r_dot_user;                                 // Translational user veloctiy command
    Eigen::Matrix<double, 3, 1> r_ddot_user;                                // Translational user acceleration command
    double psi_user;                                                        // User yaw command
    double psi_dot_user;                                                    // User yaw rate command

    // Outer (translational) PID and NMPC correction
    Eigen::Matrix<double, 3, 1> e_tran_pos_integrand;                       // Position error to be integrated (zero at the limit)
    Eigen::Matrix<double, 3, 1> mu_tran_pid;                                // PID with feedforward force                [N]
    Eigen::Matrix<double, 3, 1> mu_tran_correction;                         // NMPC correction to the PID force          [N]

    // Outer (translational) MRAC
    Eigen::Matrix<double, 3, 1> r_cmd_tran;                                 // Translational reference command
    Eigen::Matrix<double, 6, 1> x_tran_ref_dot;                             // Translational reference model
    Eigen::Matrix<double, 6, 1> e_tran;                                     // Translational error in states [e_pos; e_vel]
    Eigen::Matrix<double, 3, 1> e_tran_pos;                                 // Translational error in position
    Eigen::Matrix<double, 3, 1> e_tran_vel;                                 // Translational error in velocity
    Eigen::Matrix<double, 6, 3> K_hat_x_tran_dot;                           // Adaptive gain to be integrated
    Eigen::Matrix<double, 3, 3> K_hat_r_tran_dot;                           // Adaptive gain to be integrated
    Eigen::Matrix<double, NTHETA_TRAN, 3> Theta_hat_tran_dot;               // Adaptive gain to be integrated
    Eigen::Matrix<double, NPHI_TRAN, 1> outer_loop_regressor;               // Outer loop regressor
    Eigen::Matrix<double, NTHETA_TRAN, 1> augmented_outer_loop_regressor;   // Outer loop augmented regressor
    double dead_zone_value_translational;                                   // Dead zone val - OL
    bool proj_op_activated_K_hat_x_translational;                           // Projection activation boolean - OL - K_hat_x
    bool proj_op_activated_K_hat_r_translational;                           // Projection activation boolean - OL - K_hat_r
    bool proj_op_activated_Theta_hat_translational;                         // Projection activation boolean - OL - Theta_hat
    Eigen::Matrix<double, 3, 1> mu_tran_baseline;                           // Baseline control input (PID + NMPC correction)
    Eigen::Matrix<double, 3, 1> mu_tran_adaptive;                           // Adaptive control input
    Eigen::Matrix<double, 3, 1> mu_tran_I;                                  // Virtual control action in the inertial frame
    Eigen::Matrix<double, 3, 1> mu_tran_I_dot;                              // Rate of the filtered virtual control action
    Eigen::Matrix<double, 3, 1> mu_tran_I_filtered;                         // Filtered virtual control action (command generator)

    // Hybrid (outer loop only)
    bool hybrid_reset_triggered;                                            // True on the ticks with a reset
    int number_of_hybrid_resets;                                            // Number of resets since the start
    double time_of_last_hybrid_reset;                                       // Time of the last reset                [s]

    // Command generator
    _command_filters_::CommandFilter<2> filter_mu_x;                           // Command filter, input mu_tran_I(0), output mu_tran_I_dot(0)
    _command_filters_::CommandFilter<2> filter_mu_y;                           // Command filter, input mu_tran_I(1), output mu_tran_I_dot(1)
    _command_filters_::CommandFilter<2> filter_mu_z;                           // Command filter, input mu_tran_I(2), output mu_tran_I_dot(2)
    Eigen::Matrix<double, 3, 1> c1;                                         // Desired "heading" vector in the inertial frame
    Eigen::Matrix<double, 3, 1> b3d;                                        // Desired body z axis
    Eigen::Matrix<double, 3, 1> b2d;                                        // Desired body y axis
    Eigen::Matrix<double, 3, 1> b1d;                                        // Desired body x axis
    Eigen::Matrix<double, 3, 3> R_d;                                        // Desired rotation matrix
    Eigen::Matrix<double, 3, 1> c1_dot;                                     // Desired "heading rate" vector in the inertial frame
    Eigen::Matrix<double, 3, 1> n_hat;                                      // Intermediate variable to compute b2d_dot
    Eigen::Matrix<double, 3, 1> n_hat_dot;                                  // Intermediate variable to compute b2d_dot
    double sigma;                                                           // Intermediate variable to compute b2d_dot
    Eigen::Matrix<double, 3, 1> b3d_dot;                                    // Differential of Desired body z axis
    Eigen::Matrix<double, 3, 1> b2d_dot;                                    // Differential of Desired body y axis
    Eigen::Matrix<double, 3, 1> b1d_dot;                                    // Differential of Desired body x axis
    Eigen::Matrix<double, 3, 3> R_d_dot;                                    // Differential of Desired rotation matrix
    Eigen::Matrix<double, 3, 1> Omega_d;                                    // Desired angular velocity in the desired frame
    Eigen::Matrix<double, 3, 1> omega_d;                                    // Desired angular velocity in the body frame R^T R_d Omega_d

    // Inner (attitude) PID and NMPC correction
    Eigen::Matrix<double, 3, 1> e_R_integrand;                              // Attitude error to be integrated (zero at the limit)
    Eigen::Matrix<double, 3, 1> tau_rot_pid;                                // PID with feedforward torque             [N m]
    Eigen::Matrix<double, 3, 1> tau_rot_correction;                         // NMPC correction to the PID torque       [N m]

    // Inner (rotational) MRAC
    Eigen::Matrix<double, 3, 1> e_R;                                        // Attitude error
    Eigen::Matrix<double, 3, 1> omega_c;                                    // Attitude corrected angular velocity command
    Eigen::Matrix<double, 3, 1> r_cmd_rot;                                  // Rotational reference command K_omega omega_c
    Eigen::Matrix<double, 3, 1> omega_ref_dot;                              // Angular velocity reference model
    Eigen::Matrix<double, 3, 1> omega_e;                                    // Error in the angular velocities
    Eigen::Matrix<double, NPHI_ROT, 1> inner_loop_regressor;                // Inner loop regressor vector
    Eigen::Matrix<double, NTHETA_ROT, 1> augmented_inner_loop_regressor;    // Inner loop augmented regressor vector
    Eigen::Matrix<double, 3, 3> K_hat_x_rot_dot;                            // Adaptive gain to be integrated
    Eigen::Matrix<double, 3, 3> K_hat_r_rot_dot;                            // Adaptive gain to be integrated
    Eigen::Matrix<double, NTHETA_ROT, 3> Theta_hat_rot_dot;                 // Adaptive gain to be integrated
    double dead_zone_value_rotational;                                      // Dead zone val - IL
    bool proj_op_activated_K_hat_x_rotational;                              // Projection activation boolean - IL - K_hat_x
    bool proj_op_activated_K_hat_r_rotational;                              // Projection activation boolean - IL - K_hat_r
    bool proj_op_activated_Theta_hat_rotational;                            // Projection activation boolean - IL - Theta_hat
    Eigen::Matrix<double, 3, 1> tau_rot_baseline;                           // Baseline rotational control input (PID + NMPC correction)
    Eigen::Matrix<double, 3, 1> tau_rot_adaptive;                           // Adaptive rotational control input
    Eigen::Matrix<double, 3, 1> tau_rot;                                    // Rotational Control action

    // Offsets of the members in the rk4 vector (recorded in assign_from_rk4, never hard coded)
    int rk4_index_x_tran_ref;                                               // Offset of the translational reference model
    int rk4_index_omega_ref;                                                // Offset of the angular velocity reference model

    // Actuation
    Eigen::Matrix<double, 4, 1> u;                                          // [thrust; mx; my; mz]
    Eigen::Matrix<double, 4, 1> Thrust;                                     // Newtons
    Eigen::Matrix<double, 4, 1> Sat_Thrust;                                 // Saturated thrust
    double alg_duration;                                                    // Control execution duration
    std::chrono::high_resolution_clock::time_point alg_start_time;          // Algorithm Start timepoint
    std::chrono::high_resolution_clock::time_point alg_end_time;            // Algorithm End timepoint
};

} // namespace _nmpc_hybrid_
} // namespace _quadm_

#endif // CONTROLLERS_NMPC_HYBRID_TD_MEMBERS_HPP_
