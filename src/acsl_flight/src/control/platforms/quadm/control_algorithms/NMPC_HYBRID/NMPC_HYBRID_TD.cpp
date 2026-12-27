/***********************************************************************************************************************
 * Copyright (c) 2025 Giri M. Kumar, Mattia Gramuglia, Andrea L'Afflitto. All rights reserved.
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
 * File:        NMPC_HYBRID_TD.cpp
 * Author:      Giri Mugundan Kumar
 * Date:        November 9, 2026
 * For info:    Andrea L'Afflitto
 *              a.lafflitto@vt.edu
 *
 * Description: PID + nonlinear MPC baseline with a hybrid MRAC for the QUADM. For reference:
 *              G. M. Kumar, X. E. Casanova Pabon, A. L'Afflitto, "Interconnected Nonlinear MPC and Hybrid MRAC with
 *              Applications to Multi-Rotor UAVs".
 *
 *              Both loops use u = u_baseline + u_adaptive, with u_baseline = feedforward + PID + NMPC correction.
 *              The PID, the NMPC and the MRAC all run once per controller period.
 *                  - use_hybrid = false: u_adaptive = 0 and the reference model is never reset
 *                  - use_hybrid = true:  the MRAC of both loops and the resets of the outer reference model are active
 *
 *              Paper notation used in the comments (the subscripts o and in are the outer and inner loops):
 *                  u = beta + u_MRAC                               beta: baseline, called u_BL in the MRAC equations
 *                  beta = kappa_0 + c                              kappa_0: PID with feedforward, c: NMPC correction
 *                  kappa_0 = nu_ff - K_P e - K_I eta - K_D d       eta: integral of e, d: rate of e
 *                  u_MRAC = K_hat' pi                              pi = [x; r; -Phi_tilde], Phi_tilde = [Phi; u_BL]
 *
 *              Every control tick (run):
 *                  1. Hybrid reset of the outer reference model if ||p - p_ref|| >= threshold
 *                  2. Outer baseline: PID force on the reference model error + NMPC correction
 *                  3. Outer MRAC: mu = mu_baseline + mu_adaptive
 *                  4. Command generator: mu -> filter -> thrust, R_d, Omega_d
 *                  5. Inner baseline: PID torque on the attitude error + NMPC correction
 *                  6. Inner MRAC on omega: tau = tau_baseline + tau_adaptive
 *                  7. Mixer -> motor thrusts -> normalized commands, then integrate the reference models, the adaptive
 *                     gains, the filters and the PID integrals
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

#include "NMPC_HYBRID_TD.hpp"

namespace _quadm_{
namespace _nmpc_hybrid_{

// -------------------------------------------------------------------------
// Constructor Implementation:
//   - Calls the base (controller_base) constructor, builds the trajectory
//     and the logger (the logger creates the log file and writes the headers)
// -------------------------------------------------------------------------
nmpc_hybrid::nmpc_hybrid(flight_params* p, const std::string & controller_log_dir_) :
                         controller_base(p), ud(p),
                         logger(&cim, &csm, &onm, &inm, &control_input, controller_log_dir_)
{
    // Reading in the parameters (path is relative to the workspace folder the flightstack runs from)
    read_params("./src/acsl_flight/params/control_algorithms/quadm/NMPC_HYBRID/gains_NMPC_HYBRID.json");

    // The PID, the NMPC and the MRAC share the controller period (controller_rate is in milliseconds)
    cip.dt = p->controller_rate * 0.001;

    // Check the gains before they are used
    validateGains();

    // Initial Conditions
    init();
}

// Destructor
nmpc_hybrid::~nmpc_hybrid() {
}

// -------------------------------------------------------------------------
// read_params Implementation:
// - Takes the hardcoded path for the gains and parameters and reads it in
// -------------------------------------------------------------------------
void nmpc_hybrid::read_params(const std::string& jsonFile)
{
    // Open and parse the gains file
    std::ifstream file(jsonFile);
    nlohmann::json j;
    file >> j;

    // Outer (translational) PID ---------------------------------------------------------------------------------------
    cip.Kp_tran = jsonToScaledMatrixXd(j["OUTER_PID"]["KP_translational"], 3, 3);
    cip.Ki_tran = jsonToScaledMatrixXd(j["OUTER_PID"]["KI_translational"], 3, 3);
    cip.Kd_tran = jsonToScaledMatrixXd(j["OUTER_PID"]["KD_translational"], 3, 3);
    cip.integral_force_max = jsonToScaledMatrixXd(j["OUTER_PID"]["integral_force_max"], 1, 3).transpose();

    // Outer (translational) NMPC --------------------------------------------------------------------------------------
    // Q is ordered as the error state [dp, dv], R and S as the force [mu_x, mu_y, mu_z]
    cip.max_iterations_outer = j["OUTER_NMPC"]["max_iterations"];
    cip.line_search_steps_outer = j["OUTER_NMPC"]["line_search_steps"];
    cip.thrust_min = j["OUTER_NMPC"]["thrust_min"];
    cip.thrust_max = j["OUTER_NMPC"]["thrust_max"];
    const double tilt_max_deg = j["OUTER_NMPC"]["tilt_max_deg"];
    cip.cos_tilt_max = std::cos(tilt_max_deg * DEG2RAD);
    Eigen::VectorXd q_outer = jsonToScaledMatrixXd(j["OUTER_NMPC"]["Q_diagonal"], 1, NX).transpose();
    Eigen::VectorXd r_outer = jsonToScaledMatrixXd(j["OUTER_NMPC"]["R_diagonal"], 1, NU).transpose();
    Eigen::VectorXd s_outer = jsonToScaledMatrixXd(j["OUTER_NMPC"]["S_diagonal"], 1, NU).transpose();
    initMat(cip.Q_outer);
    cip.Q_outer.topLeftCorner<NX, NX>() = q_outer.asDiagonal();
    cip.R_outer = r_outer.asDiagonal();
    cip.S_outer = s_outer.asDiagonal();

    // Inner (attitude) PID --------------------------------------------------------------------------------------------
    cip.Kp_rot = jsonToScaledMatrixXd(j["INNER_PID"]["KP_rotational"], 3, 3);
    cip.Ki_rot = jsonToScaledMatrixXd(j["INNER_PID"]["KI_rotational"], 3, 3);
    cip.Kd_rot = jsonToScaledMatrixXd(j["INNER_PID"]["KD_rotational"], 3, 3);
    cip.integral_torque_max = jsonToScaledMatrixXd(j["INNER_PID"]["integral_torque_max"], 1, 3).transpose();

    // Inner (attitude) NMPC -------------------------------------------------------------------------------------------
    // Q is ordered as the residual [log(Q), e_omega], R and S as the torque [tau_x, tau_y, tau_z]
    cip.max_iterations_inner = j["INNER_NMPC"]["max_iterations"];
    cip.line_search_steps_inner = j["INNER_NMPC"]["line_search_steps"];
    Eigen::VectorXd q_inner = jsonToScaledMatrixXd(j["INNER_NMPC"]["Q_diagonal"], 1, NX).transpose();
    Eigen::VectorXd r_inner = jsonToScaledMatrixXd(j["INNER_NMPC"]["R_diagonal"], 1, NU).transpose();
    Eigen::VectorXd s_inner = jsonToScaledMatrixXd(j["INNER_NMPC"]["S_diagonal"], 1, NU).transpose();
    initMat(cip.Q_inner);
    cip.Q_inner.topLeftCorner<NX, NX>() = q_inner.asDiagonal();
    cip.R_inner = r_inner.asDiagonal();
    cip.S_inner = s_inner.asDiagonal();

    // Translational (outer) MRAC ---------------------------------------------------------------------------------------
    cip.Kp_refmod_tran = jsonToScaledMatrixXd(j["TRANSLATIONAL"]["KP_refmod_translational"], 3, 3);
    cip.Kv_refmod_tran = jsonToScaledMatrixXd(j["TRANSLATIONAL"]["KV_refmod_translational"], 3, 3);
    cip.Gamma_x_tran = jsonToScaledMatrixXd(j["TRANSLATIONAL"]["Gamma_x_translational"], 6, 6);
    cip.Gamma_r_tran = jsonToScaledMatrixXd(j["TRANSLATIONAL"]["Gamma_r_translational"], 3, 3);
    cip.Gamma_Theta_tran = jsonToScaledMatrixXd(j["TRANSLATIONAL"]["Gamma_Theta_translational"], NTHETA_TRAN, NTHETA_TRAN);
    cip.Q_tran = jsonToScaledMatrixXd(j["TRANSLATIONAL"]["Q_translational"], 6, 6);
    cip.wind_estimate = jsonToScaledMatrixXd(j["TRANSLATIONAL"]["wind_estimate"], 1, 3).transpose();

    // Rotational (inner) MRAC ------------------------------------------------------------------------------------------
    cip.K_omega_ref = jsonToScaledMatrixXd(j["ROTATIONAL"]["K_omega_ref"], 3, 3);
    cip.k_R = j["ROTATIONAL"]["k_R"];
    cip.Gamma_x_rot = jsonToScaledMatrixXd(j["ROTATIONAL"]["Gamma_x_rotational"], 3, 3);
    cip.Gamma_r_rot = jsonToScaledMatrixXd(j["ROTATIONAL"]["Gamma_r_rotational"], 3, 3);
    cip.Gamma_Theta_rot = jsonToScaledMatrixXd(j["ROTATIONAL"]["Gamma_Theta_rotational"], NTHETA_ROT, NTHETA_ROT);
    cip.Q_rot = jsonToScaledMatrixXd(j["ROTATIONAL"]["Q_rotational"], 3, 3);

    // Command generator ------------------------------------------------------------------------------------------------
    cip.A_filter_mu = jsonToScaledMatrixXd(j["FILTERS"]["A_filter_mu"], 2, 2);
    cip.B_filter_mu = jsonToScaledMatrixXd(j["FILTERS"]["B_filter_mu"], 2, 1);
    cip.C_filter_mu = jsonToScaledMatrixXd(j["FILTERS"]["C_filter_mu"], 1, 2);
    cip.C_filter_mu_lowpass = jsonToScaledMatrixXd(j["FILTERS"]["C_filter_mu_lowpass"], 1, 2);

    // Hybrid -----------------------------------------------------------------------------------------------------------
    cip.use_hybrid = j["HYBRID"]["use_hybrid"];
    cip.hybrid_error_norm_threshold = j["HYBRID"]["error_norm_threshold"];
    cip.hybrid_rho = j["HYBRID"]["rho"];
    cip.hybrid_dwell_time = j["HYBRID"]["dwell_time"];

    // Robustification Parameters ---------------------------------------------------------------------------------------
    cip.use_dead_zone_emod = j["ROBUSTIFICATION"]["use_dead_zone_emod"];
    cip.dead_zone_delta_translational = j["ROBUSTIFICATION"]["dead_zone_delta_translational"];
    cip.dead_zone_e0_translational = j["ROBUSTIFICATION"]["dead_zone_e0_translational"];
    cip.sigma_x_translational = j["ROBUSTIFICATION"]["sigma_x_translational"];
    cip.sigma_r_translational = j["ROBUSTIFICATION"]["sigma_r_translational"];
    cip.sigma_Theta_translational = j["ROBUSTIFICATION"]["sigma_Theta_translational"];
    cip.projection_x_max_x_translational = j["ROBUSTIFICATION"]["projection_x_max_x_translational"];
    cip.projection_epsilon_x_translational = j["ROBUSTIFICATION"]["projection_epsilon_x_translational"];
    cip.projection_x_max_r_translational = j["ROBUSTIFICATION"]["projection_x_max_r_translational"];
    cip.projection_epsilon_r_translational = j["ROBUSTIFICATION"]["projection_epsilon_r_translational"];
    cip.projection_x_max_Theta_translational = j["ROBUSTIFICATION"]["projection_x_max_Theta_translational"];
    cip.projection_epsilon_Theta_translational = j["ROBUSTIFICATION"]["projection_epsilon_Theta_translational"];

    cip.dead_zone_delta_rotational = j["ROBUSTIFICATION"]["dead_zone_delta_rotational"];
    cip.dead_zone_e0_rotational = j["ROBUSTIFICATION"]["dead_zone_e0_rotational"];
    cip.sigma_x_rotational = j["ROBUSTIFICATION"]["sigma_x_rotational"];
    cip.sigma_r_rotational = j["ROBUSTIFICATION"]["sigma_r_rotational"];
    cip.sigma_Theta_rotational = j["ROBUSTIFICATION"]["sigma_Theta_rotational"];
    cip.projection_x_max_x_rotational = j["ROBUSTIFICATION"]["projection_x_max_x_rotational"];
    cip.projection_epsilon_x_rotational = j["ROBUSTIFICATION"]["projection_epsilon_x_rotational"];
    cip.projection_x_max_r_rotational = j["ROBUSTIFICATION"]["projection_x_max_r_rotational"];
    cip.projection_epsilon_r_rotational = j["ROBUSTIFICATION"]["projection_epsilon_r_rotational"];
    cip.projection_x_max_Theta_rotational = j["ROBUSTIFICATION"]["projection_x_max_Theta_rotational"];
    cip.projection_epsilon_Theta_rotational = j["ROBUSTIFICATION"]["projection_epsilon_Theta_rotational"];
}

// Check the gain conditions this controller relies on. Runs once at startup, before the control loop.
//   - Every failed condition is reported, then the flight stack stops.
void nmpc_hybrid::validateGains() const
{
    using namespace _gain_checks_;
    const MsgSource source = MsgSource::CONTROL;
    // Failure message prefix, printed before each failed gain condition
    const std::string failed = "NMPC_HYBRID gain check failed:";
    bool all_passed = true;

    // PID gains
    all_passed &= FLIGHTSTACK_REQUIRE(source, isRouthStable(cip.Kp_tran, cip.Ki_tran, cip.Kd_tran), failed, "translational PID gains must be diagonal with Kp, Kd > 0, Ki >= 0 and Kd * Kp > Ki");
    all_passed &= FLIGHTSTACK_REQUIRE(source, isRouthStable(cip.Kp_rot, cip.Ki_rot, cip.Kd_rot), failed, "rotational PID gains must be diagonal with Kp, Kd > 0, Ki >= 0 and Kd * Kp > Ki");
    all_passed &= FLIGHTSTACK_REQUIRE(source, cip.integral_force_max.minCoeff() >= 0.0, failed, "integral_force_max must be nonnegative");
    all_passed &= FLIGHTSTACK_REQUIRE(source, cip.integral_torque_max.minCoeff() >= 0.0, failed, "integral_torque_max must be nonnegative");

    // NMPC weights
    all_passed &= FLIGHTSTACK_REQUIRE(source, isPositiveDefinite(cip.Q_outer.topLeftCorner<NX, NX>()), failed, "outer Q_diagonal must be positive");
    all_passed &= FLIGHTSTACK_REQUIRE(source, isPositiveDefinite(cip.R_outer), failed, "outer R_diagonal must be positive");
    all_passed &= FLIGHTSTACK_REQUIRE(source, isPositiveDefinite(cip.S_outer), failed, "outer S_diagonal must be positive");
    all_passed &= FLIGHTSTACK_REQUIRE(source, isPositiveDefinite(cip.Q_inner.topLeftCorner<NX, NX>()), failed, "inner Q_diagonal must be positive");
    all_passed &= FLIGHTSTACK_REQUIRE(source, isPositiveDefinite(cip.R_inner), failed, "inner R_diagonal must be positive");
    all_passed &= FLIGHTSTACK_REQUIRE(source, isPositiveDefinite(cip.S_inner), failed, "inner S_diagonal must be positive");

    // Reference models and Lyapunov weights
    all_passed &= FLIGHTSTACK_REQUIRE(source, isSecondOrderHurwitz(cip.Kp_refmod_tran, cip.Kv_refmod_tran), failed, "translational reference model must be Hurwitz");
    all_passed &= FLIGHTSTACK_REQUIRE(source, isPositiveDefinite(cip.K_omega_ref), failed, "K_omega_ref must be positive definite");
    all_passed &= FLIGHTSTACK_REQUIRE(source, isPositiveDefinite(cip.Q_tran), failed, "Q_translational must be positive definite");
    all_passed &= FLIGHTSTACK_REQUIRE(source, isPositiveDefinite(cip.Q_rot), failed, "Q_rotational must be positive definite");

    // Adaptive rates
    all_passed &= FLIGHTSTACK_REQUIRE(source, isPositiveDefinite(cip.Gamma_x_tran), failed, "Gamma_x_tran must be positive definite");
    all_passed &= FLIGHTSTACK_REQUIRE(source, isPositiveDefinite(cip.Gamma_r_tran), failed, "Gamma_r_tran must be positive definite");
    all_passed &= FLIGHTSTACK_REQUIRE(source, isPositiveDefinite(cip.Gamma_Theta_tran), failed, "Gamma_Theta_tran must be positive definite");
    all_passed &= FLIGHTSTACK_REQUIRE(source, isPositiveDefinite(cip.Gamma_x_rot), failed, "Gamma_x_rot must be positive definite");
    all_passed &= FLIGHTSTACK_REQUIRE(source, isPositiveDefinite(cip.Gamma_r_rot), failed, "Gamma_r_rot must be positive definite");
    all_passed &= FLIGHTSTACK_REQUIRE(source, isPositiveDefinite(cip.Gamma_Theta_rot), failed, "Gamma_Theta_rot must be positive definite");

    // Hybrid resets: the error must contract at a reset
    all_passed &= FLIGHTSTACK_REQUIRE(source, cip.hybrid_rho >= 0.0 && cip.hybrid_rho < 1.0, failed, "rho must satisfy 0 <= rho < 1");
    all_passed &= FLIGHTSTACK_REQUIRE(source, cip.hybrid_error_norm_threshold > 0.0, failed, "error_norm_threshold must be positive");
    all_passed &= FLIGHTSTACK_REQUIRE(source, cip.hybrid_dwell_time > 0.0, failed, "dwell_time must be positive");

    // Projection
    all_passed &= FLIGHTSTACK_REQUIRE(source, isValidProjection(cip.projection_x_max_x_translational, cip.projection_epsilon_x_translational), failed, "x translational projection needs x_max > 0 and epsilon > 0");
    all_passed &= FLIGHTSTACK_REQUIRE(source, isValidProjection(cip.projection_x_max_r_translational, cip.projection_epsilon_r_translational), failed, "r translational projection needs x_max > 0 and epsilon > 0");
    all_passed &= FLIGHTSTACK_REQUIRE(source, isValidProjection(cip.projection_x_max_Theta_translational, cip.projection_epsilon_Theta_translational), failed, "Theta translational projection needs x_max > 0 and epsilon > 0");
    all_passed &= FLIGHTSTACK_REQUIRE(source, isValidProjection(cip.projection_x_max_x_rotational, cip.projection_epsilon_x_rotational), failed, "x rotational projection needs x_max > 0 and epsilon > 0");
    all_passed &= FLIGHTSTACK_REQUIRE(source, isValidProjection(cip.projection_x_max_r_rotational, cip.projection_epsilon_r_rotational), failed, "r rotational projection needs x_max > 0 and epsilon > 0");
    all_passed &= FLIGHTSTACK_REQUIRE(source, isValidProjection(cip.projection_x_max_Theta_rotational, cip.projection_epsilon_Theta_rotational), failed, "Theta rotational projection needs x_max > 0 and epsilon > 0");

    // Command filter: the filter computes -A^-1 B
    all_passed &= FLIGHTSTACK_REQUIRE(source, isHurwitz(cip.A_filter_mu), failed, "A_filter_mu must be Hurwitz");

    if (!all_passed) {
        FLIGHTSTACK_FATAL(source, "NMPC_HYBRID gains are invalid; see the errors above");
    }
    FLIGHTSTACK_INFO(source, "NMPC_HYBRID gain checks passed");
}

// Implementing virutal functions from controller_base
void nmpc_hybrid::init(){
    // Set the inital conditions (zero adaptive gains, the reference models are set at the first update)
    y.fill(0.0);
    dy.fill(0.0);

    // Command filters
    cim.filter_mu_x.setMatrices(cip.A_filter_mu, cip.B_filter_mu, cip.C_filter_mu);
    cim.filter_mu_y.setMatrices(cip.A_filter_mu, cip.B_filter_mu, cip.C_filter_mu);
    cim.filter_mu_z.setMatrices(cip.A_filter_mu, cip.B_filter_mu, cip.C_filter_mu);

    // Physical parameters from the quadm parameter file
    // NOTE: mixer_matrix_quadm maps [T; tau] to the motor thrusts, so its inverse maps the thrusts back to [T; tau]
    cip.J = inertia_matrix_q;
    cip.J_inv = cip.J.inverse();
    cip.mixer_inv = mixer_matrix_quadm.inverse();

    /// Translational - Initialize matrices
    // Initialize to zero the 6x6 matrix and set the top-right 3x3 block as follows
    initMat(cip.A_tran);
    cip.A_tran.block<3, 3>(0, 3) = Eigen::Matrix3d::Identity();

    // Initialize to zero the 6x3 matrix and set the bottom 3x3 block as follows
    initMat(cip.B_tran);
    cip.B_tran.block<3, 3>(3, 0) = Eigen::Matrix3d::Identity();

    // Initialize to zero the 6x6 matrix
    initMat(cip.A_ref_tran);
    // Set the top-right 3x3 block as follows
    cip.A_ref_tran.block<3, 3>(0, 3) = Eigen::Matrix3d::Identity();
    // Set the bottom-left 3x3 block as follows
    cip.A_ref_tran.block<3, 3>(3, 0) = -cip.Kp_refmod_tran;
    // Set the bottom-right 3x3 block as follows
    cip.A_ref_tran.block<3, 3>(3, 3) = -cip.Kv_refmod_tran;

    // Initialize to zero the 6x3 matrix and set the bottom 3x3 block as follows (B_ref = B_o Kp)
    initMat(cip.B_ref_tran);
    cip.B_ref_tran.block<3, 3>(3, 0) = cip.Kp_refmod_tran;

    // Inverse of Kp for the reference command
    cip.Kp_refmod_tran_inv = cip.Kp_refmod_tran.inverse();

    // Transition matrix of the reference model over one controller period (same order as the RK4 integrator)
    const Eigen::Matrix<double, 6, 6> A_dt = cip.A_ref_tran * cip.dt;
    cip.Phi_ref_tran = Eigen::Matrix<double, 6, 6>::Identity()
                     + A_dt * (Eigen::Matrix<double, 6, 6>::Identity()
                     + A_dt / 2.0 * (Eigen::Matrix<double, 6, 6>::Identity()
                     + A_dt / 3.0 * (Eigen::Matrix<double, 6, 6>::Identity()
                     + A_dt / 4.0)));

    // Solve the continuous Lyapunov equation to compute P_translational
    cip.P_tran = RealContinuousLyapunovEquation(cip.A_ref_tran, cip.Q_tran);

    /// Rotational - Initialize matrices
    // Initlize to identity the 3x3 matrix
    cip.B_rot = Eigen::Matrix3d::Identity();

    // Set the 3x3 matrix as follows (A_ref = -K_omega)
    cip.A_ref_rot << -cip.K_omega_ref;

    // Set the 3x3 matrix as follows
    cip.B_ref_rot = Eigen::Matrix3d::Identity();

    // Solve the continuous Lyapunov eequation to compute P_rotational
    cip.P_rot = RealContinuousLyapunovEquation(cip.A_ref_rot, cip.Q_rot);

    /// PID - Initialize the gains and the integral limits
    // Outer PID gains on [e_pos; e_vel; eta], as forces
    cip.K_pid_tran << MASS * cip.Kp_tran, MASS * cip.Kd_tran, MASS * cip.Ki_tran;

    // Integral states that give the largest integral force and torque (zero if the integral gain is zero)
    for (int i = 0; i < 3; ++i)
    {
        const double ki_force = MASS * cip.Ki_tran(i, i);
        const double ki_torque = cip.J(i, i) * cip.Ki_rot(i, i);
        cip.e_tran_pos_I_max(i) = (ki_force > 0.0) ? cip.integral_force_max(i) / ki_force : 0.0;
        cip.e_R_I_max(i) = (ki_torque > 0.0) ? cip.integral_torque_max(i) / ki_torque : 0.0;
    }

    /// Terminal costs: cost of flying with the PID alone after the end of the horizon
    // Zero correction is the terminal policy, so the terminal cost is the infinite horizon cost of the PID loop
    Mat9 A_outer;
    Mat9x3 B_outer;
    outer_linearize(A_outer, B_outer);
    cip.Qf_outer = compute_pid_terminal_cost(A_outer, B_outer, cip.K_pid_tran, cip.Q_outer, cip.R_outer);

    Mat9 A_inner;
    Mat9x3 B_inner;
    inner_linearize(inner_state(), inner_state(), A_inner, B_inner);        // Hover: R = I, omega = 0
    cip.Qf_inner = compute_pid_terminal_cost(A_inner, B_inner, inner_pid_jacobian(inner_state(), inner_state()),
                                             cip.Q_inner, cip.R_inner);

    /// Outer NMPC - warm start: no correction to the PID
    const Eigen::Vector3d mu_hover = -MASS * G * e3_basis;                  // Weight carried by the thrust (NED)
    onm.C.fill(Eigen::Vector3d::Zero());
    onm.U.fill(mu_hover);
    onm.U_ff.fill(mu_hover);
    for (auto& k : onm.K_fb) k.setZero();
    for (auto& k : onm.k_ff) k.setZero();
    onm.cost_initial = 0.0;
    onm.cost = 0.0;
    onm.iterations = 0;
    onm.alpha = 0.0;
    onm.plan_accepted = false;

    /// Inner NMPC - warm start: no correction to the PID
    inm.C.fill(Eigen::Vector3d::Zero());
    inm.U.fill(Eigen::Vector3d::Zero());
    for (auto& k : inm.K_fb) k.setZero();
    for (auto& k : inm.k_ff) k.setZero();
    for (auto& w : inm.Omega_d_dot) w.setZero();
    inm.thrust_preview.fill(MASS * G);
    inm.cost_initial = 0.0;
    inm.cost = 0.0;
    inm.iterations = 0;
    inm.alpha = 0.0;
    inm.plan_accepted = false;

    /// Initialize the remaining internal members
    cim.first_run = true;
    cim.e_tran_pos_integrand.setZero();
    cim.e_R_integrand.setZero();
    cim.mu_tran_pid = mu_hover;
    cim.mu_tran_correction.setZero();
    cim.mu_tran_baseline = mu_hover;
    cim.mu_tran_adaptive.setZero();
    cim.mu_tran_I = mu_hover;
    cim.mu_tran_I_dot.setZero();
    cim.mu_tran_I_filtered = mu_hover;
    cim.R_d.setIdentity();
    cim.tau_rot_pid.setZero();
    cim.tau_rot_correction.setZero();
    cim.tau_rot_baseline.setZero();
    cim.tau_rot_adaptive.setZero();
    cim.tau_rot.setZero();
    cim.dead_zone_value_translational = 1.0;
    cim.dead_zone_value_rotational = 1.0;
    cim.proj_op_activated_K_hat_x_translational = false;
    cim.proj_op_activated_K_hat_r_translational = false;
    cim.proj_op_activated_Theta_hat_translational = false;
    cim.proj_op_activated_K_hat_x_rotational = false;
    cim.proj_op_activated_K_hat_r_rotational = false;
    cim.proj_op_activated_Theta_hat_rotational = false;
    cim.hybrid_reset_triggered = false;
    cim.number_of_hybrid_resets = 0;
    cim.time_of_last_hybrid_reset = -cip.hybrid_dwell_time;     // Allows a reset from t = 0
    cim.u.setZero();
    cim.Thrust.setZero();
    cim.Sat_Thrust.setZero();
}

// Update function for the controller
//   - Called by the simulator before run() with the latest measured state.
void nmpc_hybrid::update([[maybe_unused]] double time,
                         [[maybe_unused]] double x,
                         [[maybe_unused]] double y,
                         [[maybe_unused]] double z,
                         [[maybe_unused]] double vx,
                         [[maybe_unused]] double vy,
                         [[maybe_unused]] double vz,
                         [[maybe_unused]] double q0,
                         [[maybe_unused]] double q1,
                         [[maybe_unused]] double q2,
                         [[maybe_unused]] double q3,
                         [[maybe_unused]] double roll,
                         [[maybe_unused]] double pitch,
                         [[maybe_unused]] double yaw,
                         [[maybe_unused]] double w_x,
                         [[maybe_unused]] double w_y,
                         [[maybe_unused]] double w_z)
{
    // 1. Assign all the states ----------------------------------------------------
    cim.t = time;

    // Assign the Translational States
    cim.x_tran_pos << x, y, z;
    cim.x_tran_vel << vx, vy, vz;
    cim.x_tran << cim.x_tran_pos,
                  cim.x_tran_vel;

    // Assign the quaternions and ensure it is normalized
    // q0 = w, q1 = x, q2 = y, q3 = z
    cim.q = Eigen::Quaterniond(q0, q1, q2, q3).normalized();

    // Assign the rotation matrices
    cim.Rji = cim.q.toRotationMatrix(); // rotation from the body to the inertial frame
    cim.Rij = cim.Rji.transpose();      // rotation from the inertial to the body frame

    // Assign the Euler angles and the angular velocity
    cim.eta_rot << roll, pitch, yaw;
    cim.omega << w_x, w_y, w_z;

    // 2. Get the reference trajectory ---------------------------------------------
    ud.updateUserDefinedTrajectory(time);
    cim.r_user = ud.getUserDefinedPosition();
    cim.r_dot_user = ud.getUserDefinedVelocity();
    cim.r_ddot_user = ud.getUserDefinedAcceleration();
    cim.psi_user = ud.getUserDefinedYaw();
    cim.psi_dot_user = ud.getUserDefinedYawRate();

    // 3. Capture the time before the execution of the controller ------------------
    cim.alg_start_time = std::chrono::high_resolution_clock::now();

    // 4. Assign the values from the integrator ------------------------------------
    assign_from_rk4();

    // 5. Start the reference models ------------------------------------------------
    if (cim.first_run) {
        initialize_reference_models();
        cim.first_run = false;
    }
}

// Function to assign elements from the rk4 integrator
//   - Also records the offsets of the members that are written back into y (reference models and filters).
void nmpc_hybrid::assign_from_rk4()
{
    // Running position in the rk4 array (must follow the same order as model())
    int index = 0;

    //------------ assign after integration  ------------//
    cim.filter_mu_x.linkStates(y, index);
    cim.filter_mu_y.linkStates(y, index);
    cim.filter_mu_z.linkStates(y, index);
    cim.rk4_index_x_tran_ref = index;
    assignElementsToMembers(csm.x_tran_ref, y, index);
    assignElementsToMembers(csm.K_hat_x_tran, y, index);
    assignElementsToMembers(csm.K_hat_r_tran, y, index);
    assignElementsToMembers(csm.Theta_hat_tran, y, index);
    cim.rk4_index_omega_ref = index;
    assignElementsToMembers(csm.omega_ref, y, index);
    assignElementsToMembers(csm.K_hat_x_rot, y, index);
    assignElementsToMembers(csm.K_hat_r_rot, y, index);
    assignElementsToMembers(csm.Theta_hat_rot, y, index);
    assignElementsToMembers(csm.e_tran_pos_I, y, index);
    assignElementsToMembers(csm.e_R_I, y, index);
}

// Model function for integration
void nmpc_hybrid::model([[maybe_unused]] const rk4_array<double, NSI> &y, rk4_array<double, NSI> &dy, [[maybe_unused]] const double t)
{
    // Running position in the rk4 array (must follow the same order as assign_from_rk4())
    int index = 0;

    //------------ Fill up the dy for integration  ------------//
    cim.filter_mu_x.writeStateDerivatives(dy, index);
    cim.filter_mu_y.writeStateDerivatives(dy, index);
    cim.filter_mu_z.writeStateDerivatives(dy, index);
    assignElementsToDxdt(cim.x_tran_ref_dot, dy, index);
    assignElementsToDxdt(cim.K_hat_x_tran_dot, dy, index);
    assignElementsToDxdt(cim.K_hat_r_tran_dot, dy, index);
    assignElementsToDxdt(cim.Theta_hat_tran_dot, dy, index);
    assignElementsToDxdt(cim.omega_ref_dot, dy, index);
    assignElementsToDxdt(cim.K_hat_x_rot_dot, dy, index);
    assignElementsToDxdt(cim.K_hat_r_rot_dot, dy, index);
    assignElementsToDxdt(cim.Theta_hat_rot_dot, dy, index);
    assignElementsToDxdt(cim.e_tran_pos_integrand, dy, index);
    assignElementsToDxdt(cim.e_R_integrand, dy, index);
}

// Function to start the reference models
//   - The outer model starts on the user trajectory, so it stays on it until a hybrid reset moves it.
//   - The angular velocity model starts at the measured omega, which removes the initial jump.
void nmpc_hybrid::initialize_reference_models()
{
    int index = 0;

    // Translational reference model at the user [p; v]
    csm.x_tran_ref << cim.r_user,
                      cim.r_dot_user;
    index = cim.rk4_index_x_tran_ref;
    assignElementsToDxdt(csm.x_tran_ref, this->y, index);

    // Angular velocity reference model at the measured omega
    csm.omega_ref = cim.omega;
    index = cim.rk4_index_omega_ref;
    assignElementsToDxdt(csm.omega_ref, this->y, index);
}

// Function to reset the outer reference model with the hybrid algorithm
//   - Runs at the start of the tick, where the measured state and the integrated reference model refer to the same
//     time, so the reset map x_ref(t+) = x - rho e is exact. The adaptive gains are retained.
//   - Only the outer loop is hybrid. The trigger is the position error norm, with a dwell time between resets.
void nmpc_hybrid::compute_hybrid_reference_reset()
{
    cim.hybrid_reset_triggered = false;

    // If hybrid is switched off, return
    if (!cip.use_hybrid) { return; }

    // Tracking error before the reset
    const Eigen::Matrix<double, 6, 1> e = cim.x_tran - csm.x_tran_ref;

    // Call the hybrid step on the OUTERLOOP (trigger on the position part of the error)
    std::tie(cim.hybrid_reset_triggered, cim.time_of_last_hybrid_reset)
    =
    _adaptive_laws_hybrid_error_norm_::runErrorNormHybridStep(
        cim.x_tran,
        e,
        e.head<3>(),
        cip.hybrid_error_norm_threshold,
        cip.hybrid_rho,
        cip.hybrid_dwell_time,
        cim.t,
        cim.time_of_last_hybrid_reset,
        csm.x_tran_ref
    );

    // Nothing to write back
    if (!cim.hybrid_reset_triggered) { return; }

    // Count the resets
    ++cim.number_of_hybrid_resets;

    // Assign the y's -> Use the dxdt function to reassign the y rk4 vector at the recorded offset.
    int index = cim.rk4_index_x_tran_ref;
    assignElementsToDxdt(csm.x_tran_ref, this->y, index);
}

// =====================================================================================================================
// OUTER (TRANSLATIONAL) PID + NMPC BASELINE
// =====================================================================================================================

// Function to compute the outer baseline force
//   - The PID tracks the reference model and the NMPC adds the first correction of its plan:
//     beta_o = kappa_0 + c
//   - The measured state is the first state of the plan, so mu_baseline is the first total force of the plan.
//   - If the solve fails the correction is zero and the PID flies the vehicle alone.
void nmpc_hybrid::compute_outer_baseline()
{
    // Reference model preview and feedforward force over the horizon
    compute_outer_reference_horizon();

    // Every plan starts at the measured state and at the current PID memory
    onm.x0.p = cim.x_tran_pos;
    onm.x0.v = cim.x_tran_vel;
    onm.x0.eta = csm.e_tran_pos_I;

    // Solve the optimal control problem
    outer_solve_ocp();

    // Baseline force and its two parts
    cim.mu_tran_pid = outer_pid_force(0, onm.x0);
    cim.mu_tran_correction = onm.C[0];
    cim.mu_tran_baseline = onm.U[0];

    // Position error to be integrated by the PID
    cim.e_tran_pos_integrand = limited_integrand(onm.x0.p - onm.X_ref[0].p, csm.e_tran_pos_I, cip.e_tran_pos_I_max);
}

// Function to build the reference model preview and the feedforward force over the outer horizon
//   - Reference command: r_o = p_d + K_p^-1 (K_v v_d + a_d)
//   - Feedforward force: mu_ff = m (a_ref - g e3)
//   - The deviation of the reference model from the user trajectory follows delta_dot = A_ref delta, so the preview is
//     the user trajectory plus the propagated deviation. The deviation is zero until a hybrid reset.
void nmpc_hybrid::compute_outer_reference_horizon()
{
    // Reference command that makes the reference model follow the user trajectory
    cim.r_cmd_tran = cim.r_user + cip.Kp_refmod_tran_inv * (cip.Kv_refmod_tran * cim.r_dot_user + cim.r_ddot_user);

    // Current deviation of the reference model from the user trajectory
    Eigen::Matrix<double, 6, 1> x_user;
    x_user << cim.r_user,
              cim.r_dot_user;
    Eigen::Matrix<double, 6, 1> delta = csm.x_tran_ref - x_user;

    // NOTE: The samples are taken in increasing time and the trajectory is restored to the current time afterwards.
    for (int k = 0; k <= NH_O; ++k)
    {
        ud.updateUserDefinedTrajectory(cim.t + k * cip.dt);

        // Reference model state (the reference of the integral is zero)
        onm.X_ref[k].p = ud.getUserDefinedPosition() + delta.head<3>();
        onm.X_ref[k].v = ud.getUserDefinedVelocity() + delta.tail<3>();
        onm.X_ref[k].eta.setZero();

        // Feedforward force from the nominal model a = g e3 + mu / m  ->  mu = m (a_ref - g e3)
        if (k < NH_O) {
            const Eigen::Vector3d a_ref = ud.getUserDefinedAcceleration()
                                        - cip.Kp_refmod_tran * delta.head<3>()
                                        - cip.Kv_refmod_tran * delta.tail<3>();
            onm.U_ff[k] = MASS * (a_ref - G * e3_basis);
        }

        // Propagate the deviation to the next step
        delta = cip.Phi_ref_tran * delta;
    }

    // Restore the trajectory module to the current time
    ud.updateUserDefinedTrajectory(cim.t);
}

// Function to compute the PID force with feedforward at step k
//   - kappa_0 = mu_ff - K_P e_p - K_I eta - K_D e_v, with K_P = m Kp, K_I = m Ki and K_D = m Kd
Eigen::Vector3d nmpc_hybrid::outer_pid_force(const int k, const outer_state& x) const
{
    return onm.U_ff[k] - cip.K_pid_tran * box_minus_outer(x, onm.X_ref[k]);
}

// Function to propagate the outer nominal model and the PID memory by one step
//   - p_dot = v, v_dot = g e3 + mu / m, eta_dot = e_p
//   - Exact discretization of the double integrator under a zero-order-held force.
outer_state nmpc_hybrid::outer_predict_step(const int k, const outer_state& x, const Eigen::Vector3d& mu) const
{
    const double dt = cip.dt;

    // Translational acceleration in NED
    const Eigen::Vector3d acc = G * e3_basis + mu / MASS;

    outer_state n;
    n.p = x.p + x.v * dt + 0.5 * acc * dt * dt;                             // Position
    n.v = x.v + acc * dt;                                                   // Velocity
    n.eta = x.eta + limited_integrand(x.p - onm.X_ref[k].p, x.eta, cip.e_tran_pos_I_max) * dt;  // Integral of the PID
    return n;
}

// Function to linearize the outer nominal model (the model is linear, so A and B are constant)
void nmpc_hybrid::outer_linearize(Mat9& A, Mat9x3& B) const
{
    const double dt = cip.dt;
    const Eigen::Matrix3d I3 = Eigen::Matrix3d::Identity();

    // State Jacobian
    A.setIdentity();
    A.block<3, 3>(0, 3) = I3 * dt;                                          // dp   <- dv
    A.block<3, 3>(6, 0) = I3 * dt;                                          // deta <- dp

    // Input Jacobian
    B.setZero();
    B.block<3, 3>(0, 0) = 0.5 * dt * dt / MASS * I3;                        // dp <- mu
    B.block<3, 3>(3, 0) = dt / MASS * I3;                                   // dv <- mu
}

// Function to project the force onto the thrust magnitude and tilt limits
//   - T_min <= |mu| <= T_max and -e3' mu >= |mu| cos(theta_max)
//   - The thrust direction is b3 = -mu / |mu|, and its tilt is the angle between b3 and e3 (NED down).
Eigen::Vector3d nmpc_hybrid::outer_project_force(const Eigen::Vector3d& mu) const
{
    double norm_mu = mu.norm();

    // No defined direction, fall back to the min thrust pointing up
    if (norm_mu < 1e-9) { return -cip.thrust_min * e3_basis; }

    // 1. Thrust magnitude limits
    const double norm_sat = std::min(std::max(norm_mu, cip.thrust_min), cip.thrust_max);
    Eigen::Vector3d mu_proj = mu * (norm_sat / norm_mu);
    norm_mu = norm_sat;

    // 2. Tilt limit: cos(tilt) = b3 . e3 = -mu_z / |mu|
    if (-mu_proj(2) / norm_mu < cip.cos_tilt_max)
    {
        // Keep the horizontal direction and the magnitude, and move the force onto the cone boundary
        const Eigen::Vector2d mu_h = mu_proj.head<2>();
        const double norm_h = mu_h.norm();
        const Eigen::Vector2d dir_h = (norm_h > 1e-9) ? Eigen::Vector2d(mu_h / norm_h) : Eigen::Vector2d::UnitX();
        const double sin_tilt_max = std::sqrt(std::max(0.0, 1.0 - cip.cos_tilt_max * cip.cos_tilt_max));

        mu_proj << norm_mu * sin_tilt_max * dir_h,
                   -norm_mu * cip.cos_tilt_max;
    }

    return mu_proj;
}

// Function to compute the outer stage cost at step k
//   - l = 0.5 |e_p|^2_Qp + 0.5 |e_v|^2_Qv + 0.5 |mu - mu_ff|^2_R + 0.5 |c|^2_S
//   - mu is the total force and c is its correction to the PID.
double nmpc_hybrid::outer_stage_cost(const int k, const outer_state& x, const Eigen::Vector3d& mu, const Eigen::Vector3d& c) const
{
    const Vec9 e = box_minus_outer(x, onm.X_ref[k]);
    const Eigen::Vector3d dmu = mu - onm.U_ff[k];

    // 0.5 e'Qe + 0.5 dmu'R dmu + 0.5 c'S c
    return 0.5 * e.dot(cip.Q_outer * e) + 0.5 * dmu.dot(cip.R_outer * dmu) + 0.5 * c.dot(cip.S_outer * c);
}

// Function to compute the outer terminal cost
//   - V_f = 0.5 |[e_p; e_v; eta]|^2_Qf
double nmpc_hybrid::outer_terminal_cost(const outer_state& x) const
{
    const Vec9 e = box_minus_outer(x, onm.X_ref[NH_O]);
    return 0.5 * e.dot(cip.Qf_outer * e);
}

// Function to simulate the outer warm start from the measured state
double nmpc_hybrid::outer_rollout()
{
    double cost = 0.0;
    onm.X[0] = onm.x0;      // Every plan starts at the measured state
    for (int k = 0; k < NH_O; ++k)
    {
        // Total force within the limits, and the part of it that is the correction
        const Eigen::Vector3d mu_pid = outer_pid_force(k, onm.X[k]);
        onm.U[k] = outer_project_force(mu_pid + onm.C[k]);
        onm.C[k] = onm.U[k] - mu_pid;

        // Add the cost and step the nominal model
        cost += outer_stage_cost(k, onm.X[k], onm.U[k], onm.C[k]);
        onm.X[k + 1] = outer_predict_step(k, onm.X[k], onm.U[k]);
    }
    return cost + outer_terminal_cost(onm.X[NH_O]);
}

// Function to compute the outer feedback and feed-forward gains by walking backward from the end of the horizon
//   - The gains satisfy: optimal correction change dc = k_ff + K_fb dx, for a state deviation dx from onm.X.
void nmpc_hybrid::outer_backward_pass()
{
    // Start from the terminal cost
    Vec9 Vx  = cip.Qf_outer * box_minus_outer(onm.X[NH_O], onm.X_ref[NH_O]);    // Gradient of the cost-to-go
    Mat9 Vxx = cip.Qf_outer;                                                    // Hessian of the cost-to-go

    // The model is linear, so A and B are the same at every step
    Mat9 A;
    Mat9x3 B;
    outer_linearize(A, B);

    for (int k = NH_O - 1; k >= 0; --k)
    {
        // Gradients of the stage cost with respect to the state and to the total force
        const Vec9 lx = cip.Q_outer * box_minus_outer(onm.X[k], onm.X_ref[k]);
        const Eigen::Vector3d lu = cip.R_outer * (onm.U[k] - onm.U_ff[k]);
        const Eigen::Vector3d lc = cip.S_outer * onm.C[k];

        riccati_step(A, B, cip.K_pid_tran, lx, cip.Q_outer, lu, cip.R_outer, lc, cip.S_outer,
                     Vx, Vxx, onm.k_ff[k], onm.K_fb[k]);
    }
}

// Function to simulate the outer nominal model with the new gains
//   - alpha scales only the feed-forward step; the feedback keeps the candidate close to the linearized plan.
//   - Writes the candidate into X_new/C_new/U_new; outer_solve_ocp() keeps it only if the cost went down.
double nmpc_hybrid::outer_forward_pass(const double alpha)
{
    double cost = 0.0;
    onm.X_new[0] = onm.x0;
    for (int k = 0; k < NH_O; ++k)
    {
        // Deviation from the current plan and the updated correction
        const Vec9 dx = box_minus_outer(onm.X_new[k], onm.X[k]);
        const Eigen::Vector3d c = onm.C[k] + alpha * onm.k_ff[k] + onm.K_fb[k] * dx;

        // Total force within the thrust and tilt limits, and the part of it that is the correction
        const Eigen::Vector3d mu_pid = outer_pid_force(k, onm.X_new[k]);
        onm.U_new[k] = outer_project_force(mu_pid + c);
        onm.C_new[k] = onm.U_new[k] - mu_pid;

        // Add the cost and step the nominal model
        cost += outer_stage_cost(k, onm.X_new[k], onm.U_new[k], onm.C_new[k]);
        onm.X_new[k + 1] = outer_predict_step(k, onm.X_new[k], onm.U_new[k]);
    }
    return cost + outer_terminal_cost(onm.X_new[NH_O]);
}

// Function to solve the outer optimal control problem
//   - min over C = (c_0, ..., c_N-1) of J(C) = sum of l_k + V_f, with mu_k = kappa_0,k + c_k
void nmpc_hybrid::outer_solve_ocp()
{
    // Start from the last plan shifted by one step, with zero correction (PID alone) at the end
    std::rotate(onm.C.begin(), onm.C.begin() + 1, onm.C.end());
    onm.C[NH_O - 1].setZero();

    // Rollout the warm start from the measured state and reset the per solve statistics
    onm.cost_initial = outer_rollout();
    onm.cost = onm.cost_initial;
    onm.iterations = 0;
    onm.alpha = 0.0;

    for (int it = 0; it < cip.max_iterations_outer; ++it)
    {
        // Gains about the current plan
        outer_backward_pass();

        // Line search: halve the step until the cost decreases
        bool improved = false;
        double alpha = 1.0;
        for (int ls = 0; ls < cip.line_search_steps_outer; ++ls, alpha *= 0.5)
        {
            const double cost_new = outer_forward_pass(alpha);
            if (cost_new < onm.cost)
            {
                // Accept the candidate as the new plan
                onm.X = onm.X_new;
                onm.C = onm.C_new;
                onm.U = onm.U_new;
                onm.cost = cost_new;
                onm.alpha = alpha;
                improved = true;
                break;
            }
        }

        // Nothing better was found so stop early
        if (!improved) break;
        ++onm.iterations;
    }

    // Without a valid plan, remove the correction so the PID acts alone
    onm.plan_accepted = std::isfinite(onm.cost);
    if (!onm.plan_accepted)
    {
        onm.C.fill(Eigen::Vector3d::Zero());
        outer_rollout();
    }
}

// =====================================================================================================================
// OUTER (TRANSLATIONAL) HYBRID MRAC
// =====================================================================================================================

// Function to compute the outerloop control in I
void nmpc_hybrid::compute_translational_control_in_I()
{
    // Compute the error in the states
    cim.e_tran << cim.x_tran - csm.x_tran_ref;
    cim.e_tran_pos << cim.e_tran.head<3>();
    cim.e_tran_vel << cim.e_tran.tail<3>();

    // Reference model: x_ref_dot = A_ref x_ref + B_ref r_o
    cim.x_tran_ref_dot << cip.A_ref_tran * csm.x_tran_ref
                        + cip.B_ref_tran * cim.r_cmd_tran;

    // Adaptive control (zero if use_hybrid is off)
    compute_translational_adaptive_control();

    // Compute the total baseline + adaptive control
    cim.mu_tran_I << cim.mu_tran_baseline + cim.mu_tran_adaptive;
}

// Function to compute the outerloop adaptive control and its adaptive laws
void nmpc_hybrid::compute_translational_adaptive_control()
{
    // MRAC switched off: no adaptive control and the adaptive gains stay at zero
    if (!cip.use_hybrid)
    {
        cim.mu_tran_adaptive.setZero();
        cim.K_hat_x_tran_dot.setZero();
        cim.K_hat_r_tran_dot.setZero();
        cim.Theta_hat_tran_dot.setZero();
        return;
    }

    // Outerloop regressor: Phi_o = [1; |v - w_hat| (v - w_hat)], constant term (weight) and drag
    const Eigen::Vector3d v_rel = cim.x_tran_vel - cip.wind_estimate;
    cim.outer_loop_regressor << 1.0,
                                v_rel.norm() * v_rel;

    // Compute the augmented regressor vector with the baseline: Phi_tilde = [Phi; u_BL]
    cim.augmented_outer_loop_regressor << cim.outer_loop_regressor,
                                          cim.mu_tran_baseline;

    // Cache the transpose of the tracking error * P * B
    Eigen::Matrix<double, 1, 3> e_transpose_p_b = cim.e_tran.transpose() * cip.P_tran * cip.B_tran;

    // Robustification: the paper uses projection only (dead_zone = 1, sigma = 0)
    double sigma_x = 0.0, sigma_r = 0.0, sigma_Theta = 0.0;
    cim.dead_zone_value_translational = 1.0;
    if (cip.use_dead_zone_emod)
    {
        // Computing the scalar value output from the dead-zone modification modulation function
        cim.dead_zone_value_translational = deadZoneModulationFunction(cim.e_tran.transpose(),
                                                                                                    cip.dead_zone_delta_translational,
                                                                                                    cip.dead_zone_e0_translational);
        sigma_x = cip.sigma_x_translational;
        sigma_r = cip.sigma_r_translational;
        sigma_Theta = cip.sigma_Theta_translational;
    }

    // Adaptive laws: K_hat_dot = Proj(K_hat, -Gamma pi e' P B) with pi = [x; r; -Phi_tilde]
    // K_hat is split in K_hat_x, K_hat_r and Theta_hat, which multiply x, r and -Phi_tilde
    cim.K_hat_x_tran_dot = AdaptiveLawDeadZoneEMod(-cip.Gamma_x_tran,
                                                                                cim.dead_zone_value_translational,
                                                                                cim.x_tran,
                                                                                e_transpose_p_b,
                                                                                sigma_x,
                                                                                csm.K_hat_x_tran);

    cim.K_hat_r_tran_dot = AdaptiveLawDeadZoneEMod(-cip.Gamma_r_tran,
                                                                                cim.dead_zone_value_translational,
                                                                                cim.r_cmd_tran,
                                                                                e_transpose_p_b,
                                                                                sigma_r,
                                                                                csm.K_hat_r_tran);

    cim.Theta_hat_tran_dot = AdaptiveLawDeadZoneEMod(-cip.Gamma_Theta_tran,
                                                                                  cim.dead_zone_value_translational,
                                                                                  -cim.augmented_outer_loop_regressor,
                                                                                  e_transpose_p_b,
                                                                                  sigma_Theta,
                                                                                  csm.Theta_hat_tran);

    // Projection operator - Ball
    // Projection operator K_hat_x
    MatrixProjectionOutput<decltype(csm.K_hat_x_tran)> proj_op_output_K_hat_x_translational =
        _ball_::projectionMatrix(csm.K_hat_x_tran,
                                                                    cim.K_hat_x_tran_dot,
                                                                    cip.projection_x_max_x_translational,
                                                                    cip.projection_epsilon_x_translational,
                                                                    cip.Gamma_x_tran);

    cim.K_hat_x_tran_dot = proj_op_output_K_hat_x_translational.projected_matrix;
    cim.proj_op_activated_K_hat_x_translational = proj_op_output_K_hat_x_translational.projection_operator_activated;

    // Projection operator K_hat_r
    MatrixProjectionOutput<decltype(csm.K_hat_r_tran)> proj_op_output_K_hat_r_translational =
        _ball_::projectionMatrix(csm.K_hat_r_tran,
                                                                    cim.K_hat_r_tran_dot,
                                                                    cip.projection_x_max_r_translational,
                                                                    cip.projection_epsilon_r_translational,
                                                                    cip.Gamma_r_tran);

    cim.K_hat_r_tran_dot = proj_op_output_K_hat_r_translational.projected_matrix;
    cim.proj_op_activated_K_hat_r_translational = proj_op_output_K_hat_r_translational.projection_operator_activated;

    // Projection operator Theta_hat
    MatrixProjectionOutput<decltype(csm.Theta_hat_tran)> proj_op_output_Theta_hat_translational =
        _ball_::projectionMatrix(csm.Theta_hat_tran,
                                                                    cim.Theta_hat_tran_dot,
                                                                    cip.projection_x_max_Theta_translational,
                                                                    cip.projection_epsilon_Theta_translational,
                                                                    cip.Gamma_Theta_tran);

    cim.Theta_hat_tran_dot = proj_op_output_Theta_hat_translational.projected_matrix;
    cim.proj_op_activated_Theta_hat_translational = proj_op_output_Theta_hat_translational.projection_operator_activated;

    // Adaptive control law: u_MRAC = K_hat' pi
    cim.mu_tran_adaptive << csm.K_hat_x_tran.transpose() * cim.x_tran
                          + csm.K_hat_r_tran.transpose() * cim.r_cmd_tran
                          - csm.Theta_hat_tran.transpose() * cim.augmented_outer_loop_regressor;
}

// =====================================================================================================================
// COMMAND GENERATOR
// =====================================================================================================================

// Function to compute the rate of the outerloop control input
//   - mu is held over each controller period, so the attitude command needs a smooth command generator instead of
//     differentiating the held signal.
void nmpc_hybrid::compute_translational_control_rate()
{
    // Feed mu to its command filters
    cim.filter_mu_x.update(cim.mu_tran_I(0));
    cim.filter_mu_y.update(cim.mu_tran_I(1));
    cim.filter_mu_z.update(cim.mu_tran_I(2));

    // Compute the filtered translational virtual control input (low pass output of the same filter)
    cim.mu_tran_I_filtered(0) = cip.C_filter_mu_lowpass * cim.filter_mu_x.getState();
    cim.mu_tran_I_filtered(1) = cip.C_filter_mu_lowpass * cim.filter_mu_y.getState();
    cim.mu_tran_I_filtered(2) = cip.C_filter_mu_lowpass * cim.filter_mu_z.getState();

    // Compute the rate of change of the filtered translational virtual control input
    cim.mu_tran_I_dot(0) = cim.filter_mu_x.getOutput();
    cim.mu_tran_I_dot(1) = cim.filter_mu_y.getOutput();
    cim.mu_tran_I_dot(2) = cim.filter_mu_z.getOutput();
}

// Function to propagate one axis of the mu filter by dt with a held input (RK4 on x_dot = A x + B u)
//   - This is the nominal command generator model used to build the inner NMPC preview.
Eigen::Matrix<double, 2, 1> nmpc_hybrid::propagate_mu_filter(const Eigen::Matrix<double, 2, 1>& state,
                                                             const double u,
                                                             const double dt) const
{
    const Eigen::Matrix<double, 2, 1> Bu = cip.B_filter_mu * u;
    const Eigen::Matrix<double, 2, 1> k1 = cip.A_filter_mu * state + Bu;
    const Eigen::Matrix<double, 2, 1> k2 = cip.A_filter_mu * (state + 0.5 * dt * k1) + Bu;
    const Eigen::Matrix<double, 2, 1> k3 = cip.A_filter_mu * (state + 0.5 * dt * k2) + Bu;
    const Eigen::Matrix<double, 2, 1> k4 = cip.A_filter_mu * (state + dt * k3) + Bu;
    return state + dt / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
}

// Function to map a force and a heading to a desired rotation matrix
//   - Used by compute_u1_R_d() and by the inner NMPC preview.
Eigen::Matrix3d nmpc_hybrid::compute_R_d_from_force(const Eigen::Vector3d& mu, const double psi) const
{
    // No defined thrust direction, keep the current desired attitude
    const double norm_mu = mu.norm();
    if (norm_mu < 1e-6) { return cim.R_d; }

    // Desired body z axis and heading vector
    const Eigen::Vector3d b3d = -mu / norm_mu;
    const Eigen::Vector3d c1(std::cos(psi), std::sin(psi), 0.0);

    // Construct an orthonormal triad
    const Eigen::Vector3d n_hat = b3d.cross(c1);
    const Eigen::Vector3d b2d = n_hat / n_hat.norm();
    const Eigen::Vector3d b1d = b2d.cross(b3d);

    Eigen::Matrix3d R_d;
    R_d.col(0) = b1d;
    R_d.col(1) = b2d;
    R_d.col(2) = b3d;
    return R_d;
}

// Compute the desired total thrust, the desired rotation matrix and the desired angular velocity
//   - The thrust magnitude uses the force mu directly (realized instantly by the motors).
//   - Thrust T = |mu|, desired body axis b3 = -mu / |mu| and Omega_d = (R_d' R_d_dot)^v
//   - The attitude uses the filtered force from the command generator, so R_d is smooth. R_d and Omega_d are a
//     consistent pair since mu_dot is the rate of the same filtered force.
void nmpc_hybrid::compute_u1_R_d()
{
    // Compute the desired total thrust
    cim.u(0) = cim.mu_tran_I.norm();

    // Compute the desired body frame z axis from the filtered force
    const double norm_mu_filtered = cim.mu_tran_I_filtered.norm();
    cim.b3d = -cim.mu_tran_I_filtered / norm_mu_filtered;

    // Compute the desired "heading" vector
    cim.c1 << std::cos(cim.psi_user),
              std::sin(cim.psi_user),
              0.0;

    // Construct an orthonormal triad
    cim.n_hat = cim.b3d.cross(cim.c1);
    cim.sigma = cim.n_hat.norm();
    cim.b2d = cim.n_hat / cim.sigma;

    cim.b1d = cim.b2d.cross(cim.b3d);

    // Construct the desired rotation matrix
    cim.R_d.col(0) = cim.b1d;
    cim.R_d.col(1) = cim.b2d;
    cim.R_d.col(2) = cim.b3d;

    // Compute R_d_dot
    Eigen::Matrix3d I = Eigen::Matrix3d::Identity();

    // compute b3d_dot
    cim.b3d_dot = -1.0 * (1 / norm_mu_filtered) * (I - cim.b3d * cim.b3d.transpose()) * cim.mu_tran_I_dot;

    // compute b2d_dot
    cim.c1_dot << -1.0 * cim.psi_dot_user * std::sin(cim.psi_user),
                   cim.psi_dot_user * std::cos(cim.psi_user),
                   0.0;

    cim.n_hat_dot = cim.b3d_dot.cross(cim.c1) + cim.b3d.cross(cim.c1_dot);

    cim.b2d_dot = (1 / cim.sigma) * (I - cim.b2d * cim.b2d.transpose()) * cim.n_hat_dot;

    // compute b1d_dot
    cim.b1d_dot = cim.b2d_dot.cross(cim.b3d) + cim.b2d.cross(cim.b3d_dot);

    // assign to R_d_dot
    cim.R_d_dot.col(0) = cim.b1d_dot;
    cim.R_d_dot.col(1) = cim.b2d_dot;
    cim.R_d_dot.col(2) = cim.b3d_dot;

    // Desired angular velocity in the desired frame: Omega_d = (R_d^T R_d_dot)^v
    cim.Omega_d = veeMap(cim.R_d.transpose() * cim.R_d_dot);

    // Desired angular velocity in the current body frame
    cim.omega_d = cim.Rij * cim.R_d * cim.Omega_d;
}

// =====================================================================================================================
// INNER (ATTITUDE) PID + NMPC BASELINE
// =====================================================================================================================

// Function to compute the inner baseline torque
//   - The PID tracks the desired attitude and the NMPC adds the first correction of its plan:
//     beta_in = kappa_0 + c
//   - The measured state is the first state of the plan, so tau_baseline is the first total torque of the plan.
//   - If the solve fails the correction is zero and the PID flies the vehicle alone.
void nmpc_hybrid::compute_inner_baseline()
{
    // Preview of R_d and Omega_d over the horizon
    compute_inner_reference_horizon();

    // Every plan starts at the measured state and at the current PID memory
    inm.x0.R = cim.Rji;
    inm.x0.w = cim.omega;
    inm.x0.eta = csm.e_R_I;

    // Solve the optimal control problem
    inner_solve_ocp();

    // Baseline torque and its two parts
    cim.tau_rot_pid = inner_pid_torque(0, inm.x0);
    cim.tau_rot_correction = inm.C[0];
    cim.tau_rot_baseline = inm.U[0];

    // Attitude error: e_R = 0.5 (R_d^T R - R^T R_d)^v, integrated by the PID and used by the MRAC
    cim.e_R = attitude_error(cim.R_d.transpose() * cim.Rji);
    cim.e_R_integrand = limited_integrand(cim.e_R, csm.e_R_I, cip.e_R_I_max);
}

// Function to build the inner preview [R_d; Omega_d] over the horizon
//   - Starts at the command generator state (the mu filter states) and propagates it with the planned total outer force
//     plus the current adaptive force held constant.
//   - j = 0 uses the current filter states, so the first R_d is exactly the R_d of the command generator.
//   - Omega_d and its rate are finite differences of the preview, consistent with R+ = R Exp(w dt).
void nmpc_hybrid::compute_inner_reference_horizon()
{
    const double dt = cip.dt;

    // 1. Desired attitude over the horizon from the propagated command generator ---------------------------------
    Eigen::Matrix<double, 2, 1> x_filter = cim.filter_mu_x.getState();
    Eigen::Matrix<double, 2, 1> y_filter = cim.filter_mu_y.getState();
    Eigen::Matrix<double, 2, 1> z_filter = cim.filter_mu_z.getState();

    for (int j = 0; j <= NH_I; ++j)
    {
        // Filtered force and heading at t_j
        Eigen::Vector3d mu_filtered;
        mu_filtered << (cip.C_filter_mu_lowpass * x_filter).value(),
                       (cip.C_filter_mu_lowpass * y_filter).value(),
                       (cip.C_filter_mu_lowpass * z_filter).value();
        const double psi_j = cim.psi_user + cim.psi_dot_user * j * dt;

        inm.X_ref[j].R = compute_R_d_from_force(mu_filtered, psi_j);

        // No propagation needed after the last preview point
        if (j == NH_I) { break; }

        // Force applied over [t_j, t_j + dt) and its total thrust. The last planned force is held past the outer horizon
        const Eigen::Vector3d mu_j = onm.U[std::min(j, NH_O - 1)] + cim.mu_tran_adaptive;
        inm.thrust_preview[j] = mu_j.norm();

        // Propagate the command generator model
        x_filter = propagate_mu_filter(x_filter, mu_j(0), dt);
        y_filter = propagate_mu_filter(y_filter, mu_j(1), dt);
        z_filter = propagate_mu_filter(z_filter, mu_j(2), dt);
    }

    // 2. Desired angular velocity (inverts R+ = R Exp(w dt), finite difference on SO(3)) -------------------------
    for (int j = 0; j < NH_I; ++j)
    {
        inm.X_ref[j].w = logSO3(inm.X_ref[j].R.transpose() * inm.X_ref[j + 1].R) / dt;
    }
    // No next orientation after the last step, so hold the previous angular velocity
    inm.X_ref[NH_I].w = inm.X_ref[NH_I - 1].w;

    // 3. Desired angular acceleration --------------------------------------------------------------------------------
    for (int j = 0; j < NH_I; ++j)
    {
        inm.Omega_d_dot[j] = (inm.X_ref[j + 1].w - inm.X_ref[j].w) / dt;
    }
}

// Function to compute the inner feedforward torque at step k
//   - tau_ff = Q^T (J Omega_d_dot + Omega_d x J Omega_d) with Q = R_d^T R
Eigen::Vector3d nmpc_hybrid::inner_feedforward_torque(const int k, const inner_state& x) const
{
    const inner_state& ref = inm.X_ref[k];
    return x.R.transpose() * ref.R * (cip.J * inm.Omega_d_dot[k] + ref.w.cross(cip.J * ref.w));
}

// Function to compute the PID torque with feedforward at step k
//   - kappa_0 = tau_ff - K_P e_R - K_I eta - K_D d_R, with K_P = J Kp, K_I = J Ki and K_D = J Kd
//   - e_R = 0.5 (Q - Q')^v, d_R = 0.5 (tr(Q) I - Q') e_omega and e_omega = omega - Q' Omega_d, with Q = R_d' R
Eigen::Vector3d nmpc_hybrid::inner_pid_torque(const int k, const inner_state& x) const
{
    const inner_state& ref = inm.X_ref[k];
    const Eigen::Matrix3d Q = ref.R.transpose() * x.R;                      // Attitude relative to the desired one

    // Attitude error, angular velocity error and rate of the attitude error
    const Eigen::Vector3d e_R = attitude_error(Q);
    const Eigen::Vector3d e_omega = x.w - Q.transpose() * ref.w;
    const Eigen::Vector3d d_R = attitude_error_jacobian(Q) * e_omega;

    return inner_feedforward_torque(k, x) - cip.J * (cip.Kp_rot * e_R + cip.Ki_rot * x.eta + cip.Kd_rot * d_R);
}

// Function to compute the gains of the PID torque on [dtheta; dw; deta], linearized about the state x
//   - d e_R / d dtheta = E and d d_R / d dw = E, with E the attitude error Jacobian
//   - d d_R / d dtheta ~ -E skew(v), with v the desired angular velocity in the body frame. The feedforward torque and
//     E itself are kept constant (they are re-evaluated in every rollout).
Mat3x9 nmpc_hybrid::inner_pid_jacobian(const inner_state& x, const inner_state& ref) const
{
    const Eigen::Matrix3d Q = ref.R.transpose() * x.R;
    const Eigen::Matrix3d E = attitude_error_jacobian(Q);
    const Eigen::Vector3d v = Q.transpose() * ref.w;

    Mat3x9 K;
    K << cip.J * (cip.Kp_rot * E - cip.Kd_rot * E * skewSymmetric(v)),      // dtau_pid <- dtheta
         cip.J * cip.Kd_rot * E,                                            // dtau_pid <- dw
         cip.J * cip.Ki_rot;                                                // dtau_pid <- deta
    return K;
}

// Function to propagate the inner nominal model and the PID memory by one step
//   - R+ = R exp(h omega^x), omega+ = omega + h J^-1 (tau - omega x J omega) and eta+ = eta + h e_R
inner_state nmpc_hybrid::inner_predict_step(const int k, const inner_state& x, const Eigen::Vector3d& tau) const
{
    const double dt = cip.dt;
    const Eigen::Vector3d e_R = attitude_error(inm.X_ref[k].R.transpose() * x.R);

    // Explicit Euler step (the rotation is propagated with the exponential map so it stays on SO(3))
    inner_state n;
    n.R = x.R * expSO3(x.w * dt);                                           // Attitude
    n.w = x.w + cip.J_inv * (tau - x.w.cross(cip.J * x.w)) * dt;            // Euler's rotation equation
    n.eta = x.eta + limited_integrand(e_R, x.eta, cip.e_R_I_max) * dt;    // Integral of the PID
    return n;
}

// Function to linearize the inner nominal model in the error state [dtheta, dw, deta] with R = R_bar Exp(dtheta)
void nmpc_hybrid::inner_linearize(const inner_state& x, const inner_state& ref, Mat9& A, Mat9x3& B) const
{
    const double dt = cip.dt;
    const Eigen::Matrix3d I3 = Eigen::Matrix3d::Identity();

    // State Jacobian (starts at identity: every error carries over to the next step, then the couplings are added)
    A.setIdentity();
    A.block<3, 3>(0, 0) = expSO3(x.w * dt).transpose();                                                 // dtheta <- dtheta
    A.block<3, 3>(0, 3) = I3 * dt;                                                                      // dtheta <- dw (first order)
    A.block<3, 3>(3, 3) += cip.J_inv * (skewSymmetric(cip.J * x.w) - skewSymmetric(x.w) * cip.J) * dt;  // dw     <- dw
    A.block<3, 3>(6, 0) = attitude_error_jacobian(ref.R.transpose() * x.R) * dt;                        // deta   <- dtheta

    // Input Jacobian
    B.setZero();
    B.block<3, 3>(3, 0) = cip.J_inv * dt;                                                               // dw     <- tau
}

// Function to compute the inner residual at step k and its Jacobian with respect to [dtheta; dw; deta]
//   - log(Q) with Q = R_d^T R                    -> d log(Q) / d dtheta ~ I   (first order, as in the box minus)
//   - e_omega = omega - Q^T Omega_d = w - v      -> d e_omega / d dtheta = -skew(v), d e_omega / d dw = I
//   - eta is the integral of the PID (its reference is zero)
Vec9 nmpc_hybrid::inner_residual(const int k, const inner_state& x, Mat9& E) const
{
    const inner_state& ref = inm.X_ref[k];

    // Desired angular velocity expressed in the predicted body frame
    const Eigen::Vector3d v = x.R.transpose() * ref.R * ref.w;

    Vec9 r;
    r << logSO3(ref.R.transpose() * x.R),
         x.w - v,
         x.eta;

    E.setIdentity();
    E.block<3, 3>(3, 0) = -skewSymmetric(v);

    return r;
}

// Function to scale the torque so that every motor stays within its thrust limits
//   - f_min <= f <= f_max with G f = [T; tau]
//   - Motor thrusts are f = f_T + s f_tau with f_T = mixer [T; 0] and f_tau = mixer [0; tau]. The largest s in [0, 1]
//     that keeps every motor within [MIN_THRUST, MAX_THRUST] is used, so the torque direction is preserved.
Eigen::Vector3d nmpc_hybrid::inner_clamp_torque(const int k, const Eigen::Vector3d& tau) const
{
    Eigen::Matrix<double, 4, 1> wrench_T;
    Eigen::Matrix<double, 4, 1> wrench_tau;
    wrench_T << inm.thrust_preview[k], 0.0, 0.0, 0.0;
    wrench_tau << 0.0, tau;

    const Eigen::Matrix<double, 4, 1> f_T = mixer_matrix_quadm * wrench_T;
    const Eigen::Matrix<double, 4, 1> f_tau = mixer_matrix_quadm * wrench_tau;

    // Largest admissible scaling over the four motors
    double s = 1.0;
    for (int i = 0; i < 4; ++i)
    {
        if (f_tau(i) > 1e-12) {
            s = std::min(s, (MAX_THRUST - f_T(i)) / f_tau(i));
        }
        else if (f_tau(i) < -1e-12) {
            s = std::min(s, (MIN_THRUST - f_T(i)) / f_tau(i));
        }
    }

    // If the thrust alone already violates the limits, no torque is admissible
    s = std::min(std::max(s, 0.0), 1.0);

    return s * tau;
}

// Function to compute the inner stage cost at step k
//   - l = 0.5 |log(Q)|^2_QR + 0.5 |e_omega|^2_Qw + 0.5 |tau - tau_ff|^2_R + 0.5 |c|^2_S
//   - tau is the total torque and c is its correction to the PID.
double nmpc_hybrid::inner_stage_cost(const int k, const inner_state& x, const Eigen::Vector3d& tau, const Eigen::Vector3d& c) const
{
    Mat9 E;
    const Vec9 r = inner_residual(k, x, E);
    const Eigen::Vector3d dtau = tau - inner_feedforward_torque(k, x);

    // 0.5 r'Qr + 0.5 dtau'R dtau + 0.5 c'S c
    return 0.5 * r.dot(cip.Q_inner * r) + 0.5 * dtau.dot(cip.R_inner * dtau) + 0.5 * c.dot(cip.S_inner * c);
}

// Function to compute the inner terminal cost
//   - V_f = 0.5 |[log(Q); e_omega; eta]|^2_Qf
double nmpc_hybrid::inner_terminal_cost(const inner_state& x) const
{
    Mat9 E;
    const Vec9 r = inner_residual(NH_I, x, E);
    return 0.5 * r.dot(cip.Qf_inner * r);
}

// Function to simulate the inner warm start from the measured state
double nmpc_hybrid::inner_rollout()
{
    double cost = 0.0;
    inm.X[0] = inm.x0;      // Every plan starts at the measured state
    for (int k = 0; k < NH_I; ++k)
    {
        // Total torque within the limits, and the part of it that is the correction
        const Eigen::Vector3d tau_pid = inner_pid_torque(k, inm.X[k]);
        inm.U[k] = inner_clamp_torque(k, tau_pid + inm.C[k]);
        inm.C[k] = inm.U[k] - tau_pid;

        // Add the cost and step the nominal model
        cost += inner_stage_cost(k, inm.X[k], inm.U[k], inm.C[k]);
        inm.X[k + 1] = inner_predict_step(k, inm.X[k], inm.U[k]);
    }
    return cost + inner_terminal_cost(inm.X[NH_I]);
}

// Function to compute the inner feedback and feed-forward gains by walking backward from the end of the horizon
//   - Gauss-Newton: the residual Jacobian E gives lx = E'Qr and lxx = E'QE.
void nmpc_hybrid::inner_backward_pass()
{
    Mat9 E;
    Mat9 A;
    Mat9x3 B;

    // Start from the terminal cost
    Vec9 r = inner_residual(NH_I, inm.X[NH_I], E);
    Vec9 Vx  = E.transpose() * cip.Qf_inner * r;            // Gradient of the cost-to-go
    Mat9 Vxx = E.transpose() * cip.Qf_inner * E;            // Hessian of the cost-to-go

    for (int k = NH_I - 1; k >= 0; --k)
    {
        // Linearize the model and the PID about the current plan
        inner_linearize(inm.X[k], inm.X_ref[k], A, B);
        const Mat3x9 K_pid = inner_pid_jacobian(inm.X[k], inm.X_ref[k]);

        // Gradients of the stage cost with respect to the state and to the total torque
        r = inner_residual(k, inm.X[k], E);
        const Vec9 lx = E.transpose() * cip.Q_inner * r;
        const Mat9 lxx = E.transpose() * cip.Q_inner * E;
        const Eigen::Vector3d lu = cip.R_inner * (inm.U[k] - inner_feedforward_torque(k, inm.X[k]));
        const Eigen::Vector3d lc = cip.S_inner * inm.C[k];

        riccati_step(A, B, K_pid, lx, lxx, lu, cip.R_inner, lc, cip.S_inner,
                     Vx, Vxx, inm.k_ff[k], inm.K_fb[k]);
    }
}

// Function to simulate the inner nominal model with the new gains
double nmpc_hybrid::inner_forward_pass(const double alpha)
{
    double cost = 0.0;
    inm.X_new[0] = inm.x0;
    for (int k = 0; k < NH_I; ++k)
    {
        // Deviation from the current plan and the updated correction
        const Vec9 dx = box_minus_inner(inm.X_new[k], inm.X[k]);
        const Eigen::Vector3d c = inm.C[k] + alpha * inm.k_ff[k] + inm.K_fb[k] * dx;

        // Total torque within the motor limits, and the part of it that is the correction
        const Eigen::Vector3d tau_pid = inner_pid_torque(k, inm.X_new[k]);
        inm.U_new[k] = inner_clamp_torque(k, tau_pid + c);
        inm.C_new[k] = inm.U_new[k] - tau_pid;

        // Add the cost and step the nominal model
        cost += inner_stage_cost(k, inm.X_new[k], inm.U_new[k], inm.C_new[k]);
        inm.X_new[k + 1] = inner_predict_step(k, inm.X_new[k], inm.U_new[k]);
    }
    return cost + inner_terminal_cost(inm.X_new[NH_I]);
}

// Function to solve the inner optimal control problem
//   - min over C = (c_0, ..., c_N-1) of J(C) = sum of l_k + V_f, with tau_k = kappa_0,k + c_k
void nmpc_hybrid::inner_solve_ocp()
{
    // Start from the last plan shifted by one step, with zero correction (PID alone) at the end
    std::rotate(inm.C.begin(), inm.C.begin() + 1, inm.C.end());
    inm.C[NH_I - 1].setZero();

    // Rollout the warm start from the measured state and reset the per solve statistics
    inm.cost_initial = inner_rollout();
    inm.cost = inm.cost_initial;
    inm.iterations = 0;
    inm.alpha = 0.0;

    for (int it = 0; it < cip.max_iterations_inner; ++it)
    {
        // Gains about the current plan
        inner_backward_pass();

        // Line search: halve the step until the cost decreases
        bool improved = false;
        double alpha = 1.0;
        for (int ls = 0; ls < cip.line_search_steps_inner; ++ls, alpha *= 0.5)
        {
            const double cost_new = inner_forward_pass(alpha);
            if (cost_new < inm.cost)
            {
                // Accept the candidate as the new plan
                inm.X = inm.X_new;
                inm.C = inm.C_new;
                inm.U = inm.U_new;
                inm.cost = cost_new;
                inm.alpha = alpha;
                improved = true;
                break;
            }
        }

        // Nothing better was found so stop early
        if (!improved) break;
        ++inm.iterations;
    }

    // Without a valid plan, remove the correction so the PID acts alone
    inm.plan_accepted = std::isfinite(inm.cost);
    if (!inm.plan_accepted)
    {
        inm.C.fill(Eigen::Vector3d::Zero());
        inner_rollout();
    }
}

// =====================================================================================================================
// FUNCTIONS SHARED BY BOTH NMPCS
// =====================================================================================================================

// Function to walk the cost-to-go back by one step and compute the gains of the correction c
//   - The total input is u = u_pid + c and u_pid changes with the state as -K_pid dx, so du = dc - K_pid dx.
//   - Substituting du in the model and in the cost leaves dc as the only input of the problem.
void nmpc_hybrid::riccati_step(const Mat9& A, const Mat9x3& B, const Mat3x9& K_pid,
                               const Vec9& lx, const Mat9& lxx,
                               const Eigen::Vector3d& lu, const Eigen::Matrix3d& luu,
                               const Eigen::Vector3d& lc, const Eigen::Matrix3d& lcc,
                               Vec9& Vx, Mat9& Vxx, Eigen::Vector3d& k_ff, Mat3x9& K_fb) const
{
    // Model with the PID loop closed
    const Mat9 A_pid = A - B * K_pid;

    // Expansion of the Q function (Gauss-Newton: no second order dynamics terms)
    const Vec9 Qx = lx - K_pid.transpose() * lu + A_pid.transpose() * Vx;
    const Eigen::Vector3d Qc = lc + lu + B.transpose() * Vx;
    const Mat9 Qxx = lxx + K_pid.transpose() * luu * K_pid + A_pid.transpose() * Vxx * A_pid;
    const Eigen::Matrix3d Qcc = lcc + luu + B.transpose() * Vxx * B;
    const Mat3x9 Qcx = -luu * K_pid + B.transpose() * Vxx * A_pid;

    // Solve for the gains (3x3 solve): k_ff = -Qcc^-1 Qc, K_fb = -Qcc^-1 Qcx
    const Eigen::LDLT<Eigen::Matrix3d> ldlt(Qcc);
    k_ff = -ldlt.solve(Qc);
    K_fb = -ldlt.solve(Qcx);

    // Propagate the cost-to-go and keep the Hessian symmetric
    Vx  = Qx  + Qcx.transpose() * k_ff;
    Vxx = Qxx + Qcx.transpose() * K_fb;
    Vxx = (0.5 * (Vxx + Vxx.transpose())).eval();
}

// Function to compute the infinite horizon cost of flying with the PID alone
//   - Terminal policy c = 0, so that V_f(z+) - V_f(z) = -l(z) along the PID loop
//   - Solves P = Q + K_pid' R K_pid + A_pid' P A_pid with A_pid = A - B K_pid. Every pass doubles the number of steps
//     in the sum, so 40 passes cover any stable loop.
Mat9 nmpc_hybrid::compute_pid_terminal_cost(const Mat9& A, const Mat9x3& B, const Mat3x9& K_pid,
                                            const Mat9& Q, const Eigen::Matrix3d& R) const
{
    Mat9 A_pid = A - B * K_pid;
    Mat9 P = Q + K_pid.transpose() * R * K_pid;

    for (int it = 0; it < 40; ++it)
    {
        P = (P + A_pid.transpose() * P * A_pid).eval();
        A_pid = (A_pid * A_pid).eval();
    }

    // The sum only stays finite if the PID stabilizes the nominal model at this controller period
    if (!P.allFinite() || A_pid.norm() > 1e-6) {
        FLIGHTSTACK_FATAL(MsgSource::CONTROL, "NMPC_HYBRID PID gains do not stabilize the nominal model");
    }
    return 0.5 * (P + P.transpose());
}

// =====================================================================================================================
// INNER (ROTATIONAL) MRAC
// =====================================================================================================================

// Compute the rotational control
void nmpc_hybrid::compute_rotational_control()
{
    // Compute the attitude corrected angular velocity command: omega_c = R' R_d Omega_d - k_R e_R
    cim.omega_c = cim.omega_d - cip.k_R * cim.e_R;

    // Compute the reference command and the reference model: omega_ref_dot = -K_omega omega_ref + K_omega omega_c
    cim.r_cmd_rot = cip.K_omega_ref * cim.omega_c;
    cim.omega_ref_dot << cip.A_ref_rot * csm.omega_ref + cip.B_ref_rot * cim.r_cmd_rot;

    // Compute the error in the angular velocities
    cim.omega_e << cim.omega - csm.omega_ref;

    // Adaptive control (zero if use_hybrid is off)
    compute_rotational_adaptive_control();

    // Total rotational control input
    cim.tau_rot << cim.tau_rot_baseline + cim.tau_rot_adaptive;

    // Assign the control inputs
    cim.u(1) = cim.tau_rot(0);
    cim.u(2) = cim.tau_rot(1);
    cim.u(3) = cim.tau_rot(2);
}

// Function to compute the rotational adaptive control and its adaptive laws
void nmpc_hybrid::compute_rotational_adaptive_control()
{
    // MRAC switched off: no adaptive control and the adaptive gains stay at zero
    if (!cip.use_hybrid)
    {
        cim.tau_rot_adaptive.setZero();
        cim.K_hat_x_rot_dot.setZero();
        cim.K_hat_r_rot_dot.setZero();
        cim.Theta_hat_rot_dot.setZero();
        return;
    }

    // Innerloop regressor: Phi_in = [wx wy; wx wz; wy wz; wz^2 - wx^2]
    cim.inner_loop_regressor << cim.omega(0) * cim.omega(1),
                                cim.omega(0) * cim.omega(2),
                                cim.omega(1) * cim.omega(2),
                                cim.omega(2) * cim.omega(2) - cim.omega(0) * cim.omega(0);

    // Compute the augmented regressor vector with the baseline: Phi_tilde = [Phi; u_BL]
    cim.augmented_inner_loop_regressor << cim.inner_loop_regressor,
                                          cim.tau_rot_baseline;

    // Cache the transpose of the tracking error * P * B
    Eigen::Matrix<double, 1, 3> e_transpose_p_b = cim.omega_e.transpose() * cip.P_rot * cip.B_rot;

    // Robustification: the paper uses projection only (dead_zone = 1, sigma = 0)
    double sigma_x = 0.0, sigma_r = 0.0, sigma_Theta = 0.0;
    cim.dead_zone_value_rotational = 1.0;
    if (cip.use_dead_zone_emod)
    {
        // Computing the scalar value output from the dead-zone modification modulation function
        cim.dead_zone_value_rotational = deadZoneModulationFunction(cim.omega_e.transpose(),
                                                                                                 cip.dead_zone_delta_rotational,
                                                                                                 cip.dead_zone_e0_rotational);
        sigma_x = cip.sigma_x_rotational;
        sigma_r = cip.sigma_r_rotational;
        sigma_Theta = cip.sigma_Theta_rotational;
    }

    // Adaptive laws: K_hat_dot = Proj(K_hat, -Gamma pi e' P B) with pi = [omega; r_in; -Phi_tilde]
    cim.K_hat_x_rot_dot = AdaptiveLawDeadZoneEMod(-cip.Gamma_x_rot,
                                                                               cim.dead_zone_value_rotational,
                                                                               cim.omega,
                                                                               e_transpose_p_b,
                                                                               sigma_x,
                                                                               csm.K_hat_x_rot);

    cim.K_hat_r_rot_dot = AdaptiveLawDeadZoneEMod(-cip.Gamma_r_rot,
                                                                               cim.dead_zone_value_rotational,
                                                                               cim.r_cmd_rot,
                                                                               e_transpose_p_b,
                                                                               sigma_r,
                                                                               csm.K_hat_r_rot);

    cim.Theta_hat_rot_dot = AdaptiveLawDeadZoneEMod(-cip.Gamma_Theta_rot,
                                                                                 cim.dead_zone_value_rotational,
                                                                                 -cim.augmented_inner_loop_regressor,
                                                                                 e_transpose_p_b,
                                                                                 sigma_Theta,
                                                                                 csm.Theta_hat_rot);

    // Projection operator - Ball
    // Projection operator K_hat_x
    MatrixProjectionOutput<decltype(csm.K_hat_x_rot)> proj_op_output_K_hat_x_rotational =
        _ball_::projectionMatrix(csm.K_hat_x_rot,
                                                                    cim.K_hat_x_rot_dot,
                                                                    cip.projection_x_max_x_rotational,
                                                                    cip.projection_epsilon_x_rotational,
                                                                    cip.Gamma_x_rot);

    cim.K_hat_x_rot_dot = proj_op_output_K_hat_x_rotational.projected_matrix;
    cim.proj_op_activated_K_hat_x_rotational = proj_op_output_K_hat_x_rotational.projection_operator_activated;

    // Projection operator K_hat_r
    MatrixProjectionOutput<decltype(csm.K_hat_r_rot)> proj_op_output_K_hat_r_rotational =
        _ball_::projectionMatrix(csm.K_hat_r_rot,
                                                                    cim.K_hat_r_rot_dot,
                                                                    cip.projection_x_max_r_rotational,
                                                                    cip.projection_epsilon_r_rotational,
                                                                    cip.Gamma_r_rot);

    cim.K_hat_r_rot_dot = proj_op_output_K_hat_r_rotational.projected_matrix;
    cim.proj_op_activated_K_hat_r_rotational = proj_op_output_K_hat_r_rotational.projection_operator_activated;

    // Projection operator Theta_hat
    MatrixProjectionOutput<decltype(csm.Theta_hat_rot)> proj_op_output_Theta_hat_rotational =
        _ball_::projectionMatrix(csm.Theta_hat_rot,
                                                                    cim.Theta_hat_rot_dot,
                                                                    cip.projection_x_max_Theta_rotational,
                                                                    cip.projection_epsilon_Theta_rotational,
                                                                    cip.Gamma_Theta_rot);

    cim.Theta_hat_rot_dot = proj_op_output_Theta_hat_rotational.projected_matrix;
    cim.proj_op_activated_Theta_hat_rotational = proj_op_output_Theta_hat_rotational.projection_operator_activated;

    // Adaptive control law: u_MRAC = K_hat' pi with pi = [omega; r_in; -Phi_tilde]
    cim.tau_rot_adaptive << csm.K_hat_x_rot.transpose() * cim.omega
                          + csm.K_hat_r_rot.transpose() * cim.r_cmd_rot
                          - csm.Theta_hat_rot.transpose() * cim.augmented_inner_loop_regressor;
}

// Function to compute the normalized thrusts
void nmpc_hybrid::compute_normalized_thrusts()
{
    // Compute the individual thrusts in Newtons
    cim.Thrust << mixer_matrix_quadm * cim.u;

    // Saturate each element of the Thrust vector between MIN_THRUST and MAX_THRUST
    cim.Sat_Thrust = (cim.Thrust.cwiseMin(MAX_THRUST).cwiseMax(MIN_THRUST));

    // Compute the final control inputs (thrust [N] -> normalized motor command [0-1] via the thrust curve)
    control_input(0) = evaluatePolynomial(thrust_polynomial_coeff_quadm, cim.Sat_Thrust(0));
    control_input(1) = evaluatePolynomial(thrust_polynomial_coeff_quadm, cim.Sat_Thrust(1));
    control_input(2) = evaluatePolynomial(thrust_polynomial_coeff_quadm, cim.Sat_Thrust(2));
    control_input(3) = evaluatePolynomial(thrust_polynomial_coeff_quadm, cim.Sat_Thrust(3));
}

// Function that is called in control.cpp
void nmpc_hybrid::run(const double time_step_rk4_) {

    // Process the dynamics --------------------------------------------------------
    // 1. Hybrid reset of the outer reference model (start of the tick: x and x_ref refer to the same time)
    compute_hybrid_reference_reset();

    // 2. Outer baseline: mu_baseline = feedforward + PID + NMPC correction
    compute_outer_baseline();

    // 3. Outer hybrid MRAC: mu = mu_baseline + mu_adaptive
    compute_translational_control_in_I();

    // 4. Command generator: rate of mu
    compute_translational_control_rate();

    // 5. Command generator: thrust, R_d and Omega_d
    compute_u1_R_d();

    // 6. Inner baseline: tau_baseline = feedforward + PID + NMPC correction
    compute_inner_baseline();

    // 7. Inner MRAC on omega: tau = tau_baseline + tau_adaptive
    compute_rotational_control();

    // 8. Compute the normalized thrust - Final Step
    compute_normalized_thrusts();

    // 9. Do the integration (reference models, adaptive gains, filters and PID integrals)
    rk4.do_step(boost::bind(&nmpc_hybrid::model, this, bph::_1, bph::_2, bph::_3),
                y, cim.t, time_step_rk4_);

    // Capture the time after the execution of the controller
    cim.alg_end_time = std::chrono::high_resolution_clock::now();

    // Calculate the duration of the execution
    cim.alg_duration = std::chrono::duration_cast<std::chrono::microseconds>(
                            cim.alg_end_time - cim.alg_start_time).count();

    // 10. Log the Data after all the calculataions
    logger.logLogData();

}

// Implementing getter functions from controller_base
float nmpc_hybrid::get_t1() const {
    return control_input(0);
}

float nmpc_hybrid::get_t2() const {
    return control_input(1);
}

float nmpc_hybrid::get_t3() const {
    return control_input(2);
}

float nmpc_hybrid::get_t4() const {
    return control_input(3);
}

float nmpc_hybrid::get_t5() const {
    return control_input(4);
}

float nmpc_hybrid::get_t6() const {
    return control_input(5);
}

float nmpc_hybrid::get_t7() const {
    return control_input(6);
}

float nmpc_hybrid::get_t8() const {
    return control_input(7);
}

} // namespace _nmpc_hybrid_
} // namespace _quadm_
