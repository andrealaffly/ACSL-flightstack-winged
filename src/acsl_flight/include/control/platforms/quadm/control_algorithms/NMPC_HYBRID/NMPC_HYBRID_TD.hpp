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
 * File:        NMPC_HYBRID_TD.hpp
 * Author:      Giri Mugundan Kumar
 * Date:        November 15, 2026
 * For info:    Andrea L'Afflitto
 *              a.lafflitto@vt.edu
 *
 * Description: Interconnected NMPC and hybrid MRAC for the medium quadrotor. Inherits controller_base
 *              for the basic functionality that is to be used for all control algorithms.
 *              - Outer loop: translational NMPC baseline + hybrid MRAC (reference resets on the position error norm).
 *              - Inner loop: attitude NMPC baseline on SO(3) + MRAC on the angular velocity.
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

#ifndef CONTROLLERS_NMPC_HYBRID_TD_HPP_
#define CONTROLLERS_NMPC_HYBRID_TD_HPP_

#include "control_algorithm_base.hpp"          // Include for the base class for the basis of control algorithms
#include "NMPC_HYBRID_TD_members.hpp"          // Include for all the members of the NMPC_HYBRID_TD class
#include "NMPC_HYBRID_TD_logger.hpp"           // Include for the logging
#include "adaptive_laws.hpp"                   // Include for the adaptive laws (and the projection / dead-zone operators)
#include "control_law_helpers.hpp"             // Include for the gain checks
#include "hybrid_functions.hpp"                // Include for the error norm hybrid reset (_adaptive_laws_hybrid_error_norm_)
#include "setpoint_trajectory.hpp" // Include for the setpoint trajectory

using namespace _control_algorithm_base_;
using namespace _setpoint_trajectory_;
using namespace _adaptive_laws_;

// Define the number of states in the boost array for integration
//   mu filters (6) + x_tran_ref (6) + K_hat_x_tran (18) + K_hat_r_tran (9) + Theta_hat_tran (21)
//   + omega_ref (3) + K_hat_x_rot (9) + K_hat_r_rot (9) + Theta_hat_rot (21) + e_tran_pos_I (3) + e_R_I (3)
#define NSI 108

namespace _quadm_{
namespace _nmpc_hybrid_{

// =========================================================================================================
// Helpers of the error states and of the PID
//   - skewSymmetric, veeMap, expSO3, logSO3 live in helper_functions.hpp (namespace _utilities_, pulled in by
//     control_algorithm_base.hpp)
//   - box_minus_outer: 9 element error between two outer states [p_a - p_b; v_a - v_b; eta_a - eta_b]
//   - box_minus_inner: 9 element error between two inner states [Log(R_b^T R_a); w_a - w_b; eta_a - eta_b]
//   - attitude_error, attitude_error_jacobian: attitude error of the PID and its Jacobian
//   - limited_integrand: error integrated by the PID, with anti wind-up
// =========================================================================================================
// Error state of a relative to b for the outer NMPC
inline Vec9 box_minus_outer(const outer_state& a, const outer_state& b)
{
    Vec9 d;
    d << a.p - b.p,
         a.v - b.v,
         a.eta - b.eta;
    return d;
}

// Error state of a relative to b for the inner NMPC. The rotation part is expressed in b's body frame, which matches
// the right perturbation R = R_bar Exp(dtheta) used by the linearization.
inline Vec9 box_minus_inner(const inner_state& a, const inner_state& b)
{
    Vec9 d;
    d << logSO3(b.R.transpose() * a.R),
         a.w - b.w,
         a.eta - b.eta;
    return d;
}

// Attitude error e_R = 0.5 (Q - Q^T)^v with Q = R_d^T R
inline Eigen::Vector3d attitude_error(const Eigen::Matrix3d& Q)
{
    return 0.5 * veeMap(Q - Q.transpose());
}

// Jacobian of the attitude error: e_R_dot = 0.5 (tr(Q) I - Q^T) e_omega
inline Eigen::Matrix3d attitude_error_jacobian(const Eigen::Matrix3d& Q)
{
    return 0.5 * (Q.trace() * Eigen::Matrix3d::Identity() - Q.transpose());
}

// Error to be integrated by the PID (anti wind-up): eta_dot = e, and eta_dot = 0 on an axis that is at its limit and
// would move further out.
inline Eigen::Vector3d limited_integrand(const Eigen::Vector3d& e, const Eigen::Vector3d& eta, const Eigen::Vector3d& eta_max)
{
    Eigen::Vector3d eta_dot = e;
    for (int i = 0; i < 3; ++i)
    {
        const bool at_limit = std::abs(eta(i)) >= eta_max(i);
        const bool moving_out = eta(i) * e(i) >= 0.0;
        if (at_limit && moving_out) { eta_dot(i) = 0.0; }
    }
    return eta_dot;
}


class nmpc_hybrid: public controller_base
{
    public:
        // Constructor
        nmpc_hybrid(flight_params* p, const std::string & controller_log_dir_);

        // Destructor
        ~nmpc_hybrid();

        // Implementing functions from controller_base
        void run(const double time_step_rk4_);
        void update(double time,
                    double x,
                    double y,
                    double z,
                    double vx,
                    double vy,
                    double vz,
                    double q0,
                    double q1,
                    double q2,
                    double q3,
                    double roll,
                    double pitch,
                    double yaw,
                    double w_x,
                    double w_y,
                    double w_z);

        // Implementing getter functions from controller_base
        float get_t1() const;
        float get_t2() const;
        float get_t3() const;
        float get_t4() const;
        float get_t5() const;
        float get_t6() const;
        float get_t7() const;
        float get_t8() const;

    private:
        // Functions from controller_base, called from the constructor
        void read_params(const std::string& jsonFile);
        void init();

        // Function to check the gain conditions this controller relies on
        void validateGains() const;

        // Trajectory object (setpoint trajectory for flight, lockstep_trajectory in lockstep builds)
        setpoint_trajectory ud;

        // Logger object
        nmpc_hybrid_logger logger;

    private:
        // -------------------------------------------------------------------------
        // NON API FUNCTIONS NECESSARY FOR ALL CONTROLLERS - MUST BE IMPLEMENTED
        // -------------------------------------------------------------------------
        // Define the state vector (y) and its derivative (dy) for the rk4 integrator
        rk4_array<double, NSI> y;
        rk4_array<double, NSI> dy;

        // Define the model
        void model(const rk4_array<double, NSI> &y, rk4_array<double, NSI> &dy, double t);

        // Create a RungeKutta object for integration functionality.
        boost::numeric::odeint::runge_kutta4<rk4_array<double, NSI>> rk4;

        // Define the internal parameter members of the controller
        controller_internal_parameters cip;

        // Define the internal members of the controller
        controller_internal_members cim;

        // Define the internal integrated state members of the controller
        controller_integrated_state_members csm;

        // Define the members of the outer (translational) NMPC
        outer_nmpc_members onm;

        // Define the members of the inner (attitude) NMPC
        inner_nmpc_members inm;

    private:
        // -------------------------------------------------------------------------
        // NON API CONTROLLER SPECIFIC FUNCTIONS - WILL BE DIFF FOR DIFF CONTROLLERS
        // -------------------------------------------------------------------------
        // Function to start the reference models (first tick only)
        void initialize_reference_models();

        // Function to reset the outer reference model with the hybrid algorithm (error norm trigger)
        void compute_hybrid_reference_reset();

        // ---------------------------- Outer (translational) PID + NMPC baseline ---------------------------- //
        // Function to compute the outer baseline force (feedforward + PID + NMPC correction)
        void compute_outer_baseline();

        // Function to build the reference model preview and the feedforward force over the outer horizon
        void compute_outer_reference_horizon();

        // Function to compute the PID force with feedforward at step k
        Eigen::Vector3d outer_pid_force(const int k, const outer_state& x) const;

        // Function to propagate the outer nominal model and the PID memory by one step
        outer_state outer_predict_step(const int k, const outer_state& x, const Eigen::Vector3d& mu) const;

        // Function to linearize the outer nominal model (linear, so independent of the state)
        void outer_linearize(Mat9& A, Mat9x3& B) const;

        // Function to project the force onto the thrust magnitude and tilt limits
        Eigen::Vector3d outer_project_force(const Eigen::Vector3d& mu) const;

        // Function to compute the outer stage cost at step k
        double outer_stage_cost(const int k, const outer_state& x, const Eigen::Vector3d& mu, const Eigen::Vector3d& c) const;

        // Function to compute the outer terminal cost
        double outer_terminal_cost(const outer_state& x) const;

        // Function to simulate the outer warm start from the measured state and return its cost
        double outer_rollout();

        // Function to compute the outer feedback and feed-forward gains with a Riccati backward pass
        void outer_backward_pass();

        // Function to simulate the outer nominal model with the new gains and return the candidate cost
        double outer_forward_pass(const double alpha);

        // Function to solve the outer optimal control problem
        void outer_solve_ocp();

        // ---------------------------------- Outer (translational) MRAC ---------------------------------- //
        // Function to compute the translational control in the inertial frame (hybrid MRAC on top of the outer baseline)
        void compute_translational_control_in_I();

        // Function to compute the translational adaptive control and its adaptive laws (zero if use_hybrid is off)
        void compute_translational_adaptive_control();

        // ---------------------------------------- Command generator ---------------------------------------- //
        // Function to observe the rate of the outerloop control input
        void compute_translational_control_rate();

        // Function to compute the thrust (u1), the desired rotation matrix and the desired angular velocity
        void compute_u1_R_d();

        // Function to map a force and a heading to a desired rotation matrix
        Eigen::Matrix3d compute_R_d_from_force(const Eigen::Vector3d& mu, const double psi) const;

        // Function to propagate one axis of the mu filter (command generator model) by dt with a held input (RK4)
        Eigen::Matrix<double, 2, 1> propagate_mu_filter(const Eigen::Matrix<double, 2, 1>& state,
                                                        const double u,
                                                        const double dt) const;

        // ------------------------------- Inner (attitude) PID + NMPC baseline ------------------------------- //
        // Function to compute the inner baseline torque (feedforward + PID + NMPC correction)
        void compute_inner_baseline();

        // Function to build the inner preview [R_d; Omega_d] from the outer plan and the held adaptive force
        void compute_inner_reference_horizon();

        // Function to compute the inner feedforward torque at step k
        Eigen::Vector3d inner_feedforward_torque(const int k, const inner_state& x) const;

        // Function to compute the PID torque with feedforward at step k
        Eigen::Vector3d inner_pid_torque(const int k, const inner_state& x) const;

        // Function to compute the gains of the PID torque on the error state, linearized about the state x
        Mat3x9 inner_pid_jacobian(const inner_state& x, const inner_state& ref) const;

        // Function to propagate the inner nominal model and the PID memory by one step
        inner_state inner_predict_step(const int k, const inner_state& x, const Eigen::Vector3d& tau) const;

        // Function to linearize the inner nominal model in the error state
        void inner_linearize(const inner_state& x, const inner_state& ref, Mat9& A, Mat9x3& B) const;

        // Function to compute the inner residual [log(Q); e_omega; eta] at step k and its Jacobian E
        Vec9 inner_residual(const int k, const inner_state& x, Mat9& E) const;

        // Function to scale the torque so that every motor stays within its thrust limits
        Eigen::Vector3d inner_clamp_torque(const int k, const Eigen::Vector3d& tau) const;

        // Function to compute the inner stage cost at step k
        double inner_stage_cost(const int k, const inner_state& x, const Eigen::Vector3d& tau, const Eigen::Vector3d& c) const;

        // Function to compute the inner terminal cost
        double inner_terminal_cost(const inner_state& x) const;

        // Function to simulate the inner warm start from the measured state and return its cost
        double inner_rollout();

        // Function to compute the inner feedback and feed-forward gains with a Riccati backward pass
        void inner_backward_pass();

        // Function to simulate the inner nominal model with the new gains and return the candidate cost
        double inner_forward_pass(const double alpha);

        // Function to solve the inner optimal control problem
        void inner_solve_ocp();

        // ---------------------------------- Functions shared by both NMPCs ---------------------------------- //
        // Function to walk the cost-to-go back by one step and compute the gains of the correction
        void riccati_step(const Mat9& A, const Mat9x3& B, const Mat3x9& K_pid,
                          const Vec9& lx, const Mat9& lxx,
                          const Eigen::Vector3d& lu, const Eigen::Matrix3d& luu,
                          const Eigen::Vector3d& lc, const Eigen::Matrix3d& lcc,
                          Vec9& Vx, Mat9& Vxx, Eigen::Vector3d& k_ff, Mat3x9& K_fb) const;

        // Function to compute the infinite horizon cost of flying with the PID alone (terminal cost of both NMPCs)
        Mat9 compute_pid_terminal_cost(const Mat9& A, const Mat9x3& B, const Mat3x9& K_pid,
                                       const Mat9& Q, const Eigen::Matrix3d& R) const;

        // ----------------------------------- Inner (rotational) MRAC ----------------------------------- //
        // Function to compute the rotational control input (MRAC on omega on top of the inner baseline)
        void compute_rotational_control();

        // Function to compute the rotational adaptive control and its adaptive laws (zero if use_hybrid is off)
        void compute_rotational_adaptive_control();

        // Function to compute the normalized thrust
        void compute_normalized_thrusts();

        // Assign the values from rk4 to controller internal members
        void assign_from_rk4();
};

}   // namespace _nmpc_hybrid_
}   // namespace _quadm_

#endif  // CONTROLLERS_NMPC_HYBRID_TD_HPP_
