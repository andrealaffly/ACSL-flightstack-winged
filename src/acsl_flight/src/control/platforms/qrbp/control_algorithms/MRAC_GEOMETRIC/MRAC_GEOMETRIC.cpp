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
 * File:        MRAC_GEOMETRIC.cpp
 * Author:      Giri Mugundan Kumar
 * Date:        December 06, 2026
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 * 
 * Description: MRAC with SO(3) for the QRBP. Inherts the
 *              class controller_base for the basic functionality that 
 *              is to be used for all control algorithms.
 * 
 * GitHub:    https://github.com/andrealaffly/ACSL-flightstack-winged
 **********************************************************************************************************************/

#include "MRAC_GEOMETRIC.hpp"
#include "control_law_helpers.hpp"     // Shared control law helpers

namespace _qrbp_{
namespace _mrac_geometric_{

// Concstructor - Take care to initilaize the logger
mrac_geometric::mrac_geometric(flight_params* p, const std::string & controller_log_dir_) : 
						                   controller_base(p), ud(p), logger(&cim, &csm, &control_input, controller_log_dir_) {

	// Reading in the paramters
	read_params("./src/acsl_flight/params/control_algorithms/qrbp/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json");

	// Initial Conditions 
	init();
	
}

// Destructor 
mrac_geometric::~mrac_geometric() {
	// Destructor implementation
}

// Incrementally unwrap yaw by removing ±2*pi jumps in the difference.
double mrac_geometric::unwrapPsiSimple(double psi_wrapped, ::_qrbp_::_mrac_geometric_::SimplePsiUnwrapState &state)
{
    constexpr double pi    = M_PI;
    constexpr double twoPi = 2.0 * M_PI;

    // First sample: just pass through
    if (!state.initialized) {
        state.prevUnwrapped = psi_wrapped;
        state.initialized   = true;
        return psi_wrapped;
    }

    double dp = psi_wrapped - state.prevUnwrapped;

    // Bring the increment into [-pi, pi]
    if (dp > pi) {
        dp -= twoPi;
    } else if (dp < -pi) {
        dp += twoPi;
    }

    double psi_unwrapped = state.prevUnwrapped + dp;
    state.prevUnwrapped  = psi_unwrapped;
    return psi_unwrapped;
}

// Implementing virtual functions from controller_base
void mrac_geometric::read_params(const std::string& jsonFile) {
	
	// Read the parameter document with file-specific diagnostics.
	const nlohmann::json j = _configuration_::readFile(jsonFile);


  // Only active fields are read; inactive hybrid sections retain their own contracts.
  const auto input = [&](const std::string& path) -> const nlohmann::json& {
    return _configuration_::field(j, path, jsonFile);
  };
  // Controller matrices ----------------------------------------------------------------------------------------------
  // Select the position and attitude reference architecture during construction.
  try {
    cip.generator = _hybrid_mrac_::readGeneratorParameters(j.at("ATTITUDE_GENERATOR"));
    cip.rotation = _hybrid_mrac_::readControllerParameters<8>(j, inertia_matrix_q, false);
    if (cip.rotation.two_layer) {
      cip.translation = _hybrid_mrac_::readTranslationParameters<2>(j.at("TWO_LAYER_TRANSLATIONAL"), MASS);
    } else if (cip.rotation.variable_structure_outer) {
      cip.vs_translation = _hybrid_mrac_::readVSTranslationParameters<2>(j.at("VS_TRANSLATIONAL"), MASS);
    }
  } catch (const std::exception& error) {
    FLIGHTSTACK_FATAL(MsgSource::CONTROL, error.what());
    throw;
  }

  if (!cip.rotation.two_layer && !cip.rotation.variable_structure_outer) {
  // Translational parameters
  cip.Kp_refmod_tran = jsonToScaledMatrix<double, 3, 3>(input("/TRANSLATIONAL/KP_refmod_translational"), jsonFile + ":/TRANSLATIONAL/KP_refmod_translational");
  _configuration_::positiveDefinite(cip.Kp_refmod_tran, jsonFile + ":/TRANSLATIONAL/KP_refmod_translational");
  cip.Ki_refmod_tran = jsonToScaledMatrix<double, 3, 3>(input("/TRANSLATIONAL/KI_refmod_translational"), jsonFile + ":/TRANSLATIONAL/KI_refmod_translational");
  _configuration_::positiveSemidefinite(cip.Ki_refmod_tran, jsonFile + ":/TRANSLATIONAL/KI_refmod_translational");
  cip.Kd_refmod_tran = jsonToScaledMatrix<double, 3, 3>(input("/TRANSLATIONAL/KD_refmod_translational"), jsonFile + ":/TRANSLATIONAL/KD_refmod_translational");
  _configuration_::positiveDefinite(cip.Kd_refmod_tran, jsonFile + ":/TRANSLATIONAL/KD_refmod_translational");
  cip.Kp_tran = jsonToScaledMatrix<double, 3, 3>(input("/TRANSLATIONAL/KP_translational"), jsonFile + ":/TRANSLATIONAL/KP_translational");
  _configuration_::positiveDefinite(cip.Kp_tran, jsonFile + ":/TRANSLATIONAL/KP_translational");
  cip.Ki_tran = jsonToScaledMatrix<double, 3, 3>(input("/TRANSLATIONAL/KI_translational"), jsonFile + ":/TRANSLATIONAL/KI_translational");
  _configuration_::positiveSemidefinite(cip.Ki_tran, jsonFile + ":/TRANSLATIONAL/KI_translational");
  cip.Kd_tran = jsonToScaledMatrix<double, 3, 3>(input("/TRANSLATIONAL/KD_translational"), jsonFile + ":/TRANSLATIONAL/KD_translational");
  _configuration_::positiveDefinite(cip.Kd_tran, jsonFile + ":/TRANSLATIONAL/KD_translational");
  cip.Gamma_x_tran = jsonToScaledMatrix<double, 6, 6>(input("/TRANSLATIONAL/Gamma_x_translational"), jsonFile + ":/TRANSLATIONAL/Gamma_x_translational");
  _configuration_::positiveDefinite(cip.Gamma_x_tran, jsonFile + ":/TRANSLATIONAL/Gamma_x_translational");
  cip.Gamma_r_tran = jsonToScaledMatrix<double, 3, 3>(input("/TRANSLATIONAL/Gamma_r_translational"), jsonFile + ":/TRANSLATIONAL/Gamma_r_translational");
  _configuration_::positiveDefinite(cip.Gamma_r_tran, jsonFile + ":/TRANSLATIONAL/Gamma_r_translational");
  cip.Gamma_Theta_tran = jsonToScaledMatrix<double, 4, 4>(input("/TRANSLATIONAL/Gamma_Theta_translational"), jsonFile + ":/TRANSLATIONAL/Gamma_Theta_translational");
  _configuration_::positiveDefinite(cip.Gamma_Theta_tran, jsonFile + ":/TRANSLATIONAL/Gamma_Theta_translational");
  cip.Gamma_Theta1_tran = jsonToScaledMatrix<double, 2, 2>(input("/TRANSLATIONAL/Gamma_Theta1_translational"), jsonFile + ":/TRANSLATIONAL/Gamma_Theta1_translational");
  _configuration_::positiveDefinite(cip.Gamma_Theta1_tran, jsonFile + ":/TRANSLATIONAL/Gamma_Theta1_translational");
  cip.Q_tran = jsonToScaledMatrix<double, 6, 6>(input("/TRANSLATIONAL/Q_translational"), jsonFile + ":/TRANSLATIONAL/Q_translational");
  _configuration_::positiveDefinite(cip.Q_tran, jsonFile + ":/TRANSLATIONAL/Q_translational");

  }


  if (!cip.rotation.two_layer && !cip.rotation.variable_structure_outer) {
  // Robustification Parameters
  cip.dead_zone_delta_translational = _configuration_::deadZoneDelta(input("/ROBUSTIFICATION/dead_zone_delta_translational"), jsonFile + ":/ROBUSTIFICATION/dead_zone_delta_translational");
  cip.dead_zone_e0_translational = _configuration_::positive(input("/ROBUSTIFICATION/dead_zone_e0_translational"), jsonFile + ":/ROBUSTIFICATION/dead_zone_e0_translational");
  _configuration_::deadZonePair(cip.dead_zone_delta_translational, cip.dead_zone_e0_translational, jsonFile + ":/ROBUSTIFICATION/dead_zone_e0_translational");
  cip.sigma_x_translational = _configuration_::nonnegative(input("/ROBUSTIFICATION/sigma_x_translational"), jsonFile + ":/ROBUSTIFICATION/sigma_x_translational");
  cip.sigma_r_translational = _configuration_::nonnegative(input("/ROBUSTIFICATION/sigma_r_translational"), jsonFile + ":/ROBUSTIFICATION/sigma_r_translational");
  cip.sigma_Theta_translational = _configuration_::nonnegative(input("/ROBUSTIFICATION/sigma_Theta_translational"), jsonFile + ":/ROBUSTIFICATION/sigma_Theta_translational");
  cip.projection_x_max_x_translational = _configuration_::nonnegative(input("/ROBUSTIFICATION/projection_x_max_x_translational"), jsonFile + ":/ROBUSTIFICATION/projection_x_max_x_translational");
  cip.projection_epsilon_x_translational = _configuration_::positive(input("/ROBUSTIFICATION/projection_epsilon_x_translational"), jsonFile + ":/ROBUSTIFICATION/projection_epsilon_x_translational");
  _configuration_::projectionPair(cip.projection_x_max_x_translational, cip.projection_epsilon_x_translational, jsonFile + ":/ROBUSTIFICATION/projection_epsilon_x_translational");
  cip.projection_x_max_r_translational = _configuration_::nonnegative(input("/ROBUSTIFICATION/projection_x_max_r_translational"), jsonFile + ":/ROBUSTIFICATION/projection_x_max_r_translational");
  cip.projection_epsilon_r_translational = _configuration_::positive(input("/ROBUSTIFICATION/projection_epsilon_r_translational"), jsonFile + ":/ROBUSTIFICATION/projection_epsilon_r_translational");
  _configuration_::projectionPair(cip.projection_x_max_r_translational, cip.projection_epsilon_r_translational, jsonFile + ":/ROBUSTIFICATION/projection_epsilon_r_translational");
  cip.projection_x_max_Theta_translational = _configuration_::nonnegative(input("/ROBUSTIFICATION/projection_x_max_Theta_translational"), jsonFile + ":/ROBUSTIFICATION/projection_x_max_Theta_translational");
  cip.projection_epsilon_Theta_translational = _configuration_::positive(input("/ROBUSTIFICATION/projection_epsilon_Theta_translational"), jsonFile + ":/ROBUSTIFICATION/projection_epsilon_Theta_translational");
  _configuration_::projectionPair(cip.projection_x_max_Theta_translational, cip.projection_epsilon_Theta_translational, jsonFile + ":/ROBUSTIFICATION/projection_epsilon_Theta_translational");

  }

}

// Implementing virtual functions from controller_base
void mrac_geometric::init() {

  // Set the inital conditions
  y.fill(0.0);
  dy.fill(0.0);


  // First evaluation initializes the mission reference and each selected MRAC model.
  csm.generator = _hybrid_mrac_::GeneratorState{};
  csm.rotation = _hybrid_mrac_::State<8>{};
  csm.translation = _hybrid_mrac_::TranslationState<2>{};
  csm.vs_translation = _hybrid_mrac_::VSTranslationState<2>{};
  if (cip.rotation.two_layer || cip.rotation.variable_structure_outer) { return; }

  /// Translational - Initialize matrices
  // Initialize to zero the 6x6 matrix and set the top-right 3x3 block as follows
  initMat(cip.A_tran);
  cip.A_tran.block<3, 3>(0, 3) = Matrix3d::Identity();

  // Initialize to zero the 6x3 matrix and set the bottom 3x3 block as follows
  initMat(cip.B_tran);
  cip.B_tran.block<3, 3>(3, 0) = Matrix3d::Identity();

  // Initialize to zero the 6x6 matrix
  initMat(cip.A_ref_tran);
  // Set the top-right 3x3 block as follows
  cip.A_ref_tran.block<3, 3>(0, 3) = Matrix3d::Identity();
  // Set the bottom-left 3x3 block as follows
  cip.A_ref_tran.block<3, 3>(3, 0) = -cip.Kp_refmod_tran;
  // Set the bottom-right 3x3 block as follows
  cip.A_ref_tran.block<3, 3>(3, 3) = -cip.Kd_refmod_tran;

  // Initialize to zero the 6x3 matrix and set the bottom 3x3 block as follows
  initMat(cip.B_ref_tran);
  cip.B_ref_tran.block<3, 3>(3, 0) = (1.0 / MASS) * Matrix3d::Identity();

  // Solve the continuous Lyapunov equation to compute P_translational
  _configuration_::hurwitz(cip.A_ref_tran, "qrbp/MRAC_GEOMETRIC/cip.A_ref_tran");
  cip.P_tran = RealContinuousLyapunovEquation(cip.A_ref_tran, cip.Q_tran);
  _configuration_::positiveDefinite(cip.P_tran, "qrbp/MRAC_GEOMETRIC/cip.P_tran");



}

// Function to update all the states
void mrac_geometric::update(double time,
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
                            double w_z)
{

  // 1. Assign all the states ----------------------------------------------------
  cim.t = time;

  // Assign the Translational States
  cim.x_tran_pos << x,y,z;
  cim.x_tran_vel << vx, vy, vz;
  cim.x_tran << cim.x_tran_pos,
                cim.x_tran_vel;

  // Assign the quaternions and ensure it is normalized
  // q0 = w, q1 = x, q2 = y, q3 = z
  cim.q = Quaterniond(q0, q1, q2, q3).normalized();

  // Assign the rotation matrices
  cim.Rji = cim.q.toRotationMatrix(); // rotation from the body to the inertial frame
  cim.Rij = cim.Rji.transpose();      // rotation from the inertial to the body frame

  // Asign the angular velocity
  cim.omega << w_x, w_y, w_z;

  // Compute the aerodynamics (wings only) -----------------------------------------
  // Velocity in the body frame, airspeed and aerodynamic angles
  cim.x_tran_vel_J = cim.Rij * cim.x_tran_vel;
  cim.aero_states = computeAeroStatesNACA0012Quad(cim.x_tran_vel_J(0), cim.x_tran_vel_J(1), cim.x_tran_vel_J(2),
                                                  cim.omega(0), cim.omega(1), cim.omega(2));

  // Wind to body and wind to inertial rotation matrices
  cim.R_W_J = aeroDCMQuadNED(cim.aero_states.alpha, cim.aero_states.beta);
  cim.R_I_W = cim.Rji * cim.R_W_J;

  // Aerodynamic coefficients, forces and moments
  cim.aero_coeff = compute_aero_coefficients(cim.aero_states);
  cim.aero_dyn = compute_aero_forces_moments(cim.aero_states, cim.aero_coeff, cim.Rji, cim.R_W_J);

  // 2. Get the reference trajectory ---------------------------------------------
  ud.updateUserDefinedTrajectory(time);
  cim.r_user = ud.getUserDefinedPosition();
  cim.r_dot_user = ud.getUserDefinedVelocity();
  cim.r_ddot_user = ud.getUserDefinedAcceleration();  
  cim.psi_user = ud.getUserDefinedYaw();
  cim.psi_user_unwrapped = unwrapPsiSimple(cim.psi_user, this->psiState);
  cim.psi_dot_user = ud.getUserDefinedYawRate();

  // 3. Capture the time before the execution of the controller ------------------
  cim.alg_start_time = std::chrono::high_resolution_clock::now();

  // 4. Assign the values from the integrator ------------------------------------
  assign_from_rk4();

}

// Function to assign elements from the rk4 integrator
void mrac_geometric::assign_from_rk4()
{
  int index = 0;

  //------------ assign after integration  ------------//

  assignElementsToMembers(csm.e_tran_pos_I, y, index);
  assignElementsToMembers(csm.e_tran_pos_ref_I, y, index);
  assignElementsToMembers(csm.x_tran_ref, y, index);
  assignElementsToMembers(csm.K_hat_x_tran, y, index);
  assignElementsToMembers(csm.K_hat_r_tran, y, index);
  assignElementsToMembers(csm.Theta_hat_tran, y, index);
  assignElementsToMembers(csm.Theta1_hat_tran, y, index);

}


// Model function for integration
void mrac_geometric::model([[maybe_unused]] const rk4_array<double, NSI> &y, rk4_array<double, NSI> &dy, [[maybe_unused]] const double t)
{
  int index = 0;

  //------------ Fill up the dy for integration  ------------//

  if (cip.rotation.two_layer || cip.rotation.variable_structure_outer) {
    std::fill(dy.begin() + index, dy.end(), 0.0);
    return;
  }

  assignElementsToDxdt(cim.e_tran_pos, dy, index);
  assignElementsToDxdt(cim.e_tran_pos_ref, dy, index);
  assignElementsToDxdt(cim.x_tran_ref_dot, dy, index);
  assignElementsToDxdt(cim.K_hat_x_tran_dot, dy, index);
  assignElementsToDxdt(cim.K_hat_r_tran_dot, dy, index);
  assignElementsToDxdt(cim.Theta_hat_tran_dot, dy, index);
  assignElementsToDxdt(cim.Theta1_hat_tran_dot, dy, index);


}

// Function to compute the outerloop control in I
void mrac_geometric::compute_translational_control_in_I()
{
  if (cip.rotation.variable_structure_outer) {
    // Wind-frame drag/lift regressors; R_I_W transports compensation and adaptation consistently.
    Matrix<double, 2, 1> phi;
    phi << cim.aero_states.v_norm_sq * (cim.aero_coeff.Cd_up + cim.aero_coeff.Cd_lw),
           cim.aero_states.v_norm_sq * (cim.aero_coeff.Cl_up + cim.aero_coeff.Cl_lw);
    cim.vs_translation = _hybrid_mrac_::evaluateVSTranslation(cip.vs_translation, csm.vs_translation, cim.x_tran,
                    cim.r_user, cim.r_dot_user, cim.r_ddot_user, G * e3_basis, cim.R_I_W, phi, cim.aero_dyn.outer_loop_dynamic_inv);
    cim.e_tran = cim.vs_translation.e;
    cim.e_tran_pos = cim.e_tran.head<3>();
    cim.e_tran_vel = cim.e_tran.tail<3>();
    cim.e_tran_pos_ref = csm.vs_translation.x_m.head<3>() - cim.r_user;
    cim.x_tran_ref_dot = cim.vs_translation.x_m_dot;
    cim.r_cmd_tran = cim.vs_translation.r;
    cim.mu_tran_I = cim.vs_translation.force;
    cim.mu_tran_baseline = cim.vs_translation.nominal_force;
    cim.mu_tran_adaptive = cim.mu_tran_I - cim.mu_tran_baseline;
    csm.x_tran_ref = csm.vs_translation.x_m;
    cim.dead_zone_value_translational = 0.0;
    cim.proj_op_activated_K_hat_x_translational = false;
    cim.proj_op_activated_K_hat_r_translational = false;
    cim.proj_op_activated_Theta_hat_translational = false;
    cim.proj_op_activated_Theta1_hat_translational = false;
    return;
  }

  if (cip.rotation.two_layer) {
    // Wind-frame drag/lift regressors; R_I_W transports compensation and adaptation consistently.
    Matrix<double, 2, 1> phi;
    phi << cim.aero_states.v_norm_sq * (cim.aero_coeff.Cd_up + cim.aero_coeff.Cd_lw),
           cim.aero_states.v_norm_sq * (cim.aero_coeff.Cl_up + cim.aero_coeff.Cl_lw);
    cim.translation = _hybrid_mrac_::evaluateTranslation(cip.translation, csm.translation, cim.x_tran,
                    cim.r_user, cim.r_dot_user, cim.r_ddot_user, G * e3_basis, cim.R_I_W, phi, cim.aero_dyn.outer_loop_dynamic_inv);
    cim.e_tran = cim.translation.e;
    cim.e_tran_pos = cim.e_tran.head<3>();
    cim.e_tran_vel = cim.e_tran.tail<3>();
    cim.e_tran_pos_ref = csm.translation.x_m.head<3>() - cim.r_user;
    cim.x_tran_ref_dot = cim.translation.x_m_dot;
    cim.r_cmd_tran = cim.translation.r;
    cim.mu_tran_I = cim.translation.force;
    cim.mu_tran_baseline = cim.translation.nominal_force;
    cim.mu_tran_adaptive = cim.mu_tran_I - cim.mu_tran_baseline;
    csm.x_tran_ref = csm.translation.x_m;
    cim.dead_zone_value_translational = 0.0;
    cim.proj_op_activated_K_hat_x_translational = false;
    cim.proj_op_activated_K_hat_r_translational = false;
    cim.proj_op_activated_Theta_hat_translational = false;
    cim.proj_op_activated_Theta1_hat_translational = false;
    return;
  }

  
  // Compute the error in the states
  cim.e_tran_pos << cim.x_tran_pos - csm.x_tran_ref.head<3>();
  cim.e_tran_vel << cim.x_tran_vel - csm.x_tran_ref.tail<3>();
  cim.e_tran << cim.e_tran_pos,
                cim.e_tran_vel;

  // Compute the translational position error between the reference model and the user defined trajectory
  cim.e_tran_pos_ref << csm.x_tran_ref.head<3>() - cim.r_user;

  // Compute the refernce command input [reference model - user_defined_trajectory]
  cim.r_cmd_tran << MASS * ( - cip.Ki_refmod_tran * csm.e_tran_pos_ref_I      // Integral term
                              + cip.Kp_refmod_tran * cim.r_user                // Proportional term
                              + cip.Kd_refmod_tran * cim.r_dot_user            // Derivative term
                              + cim.r_ddot_user );                             // Feedforward term

  // Reference model
  cim.x_tran_ref_dot << cip.A_ref_tran * csm.x_tran_ref
                      + cip.B_ref_tran * cim.r_cmd_tran;

  // Compute the baseline control input
  cim.mu_tran_baseline << MASS*( - cip.Kp_tran * cim.e_tran_pos               // Proportional term
                                  - cip.Kd_tran * cim.e_tran_vel               // Derivative term
                                  - cip.Ki_tran * csm.e_tran_pos_I             // Integral term
                                  + cim.x_tran_ref_dot.tail<3>() )             // Feedforward term
                                  - MASS * G * e3_basis                        // Weight Dynamic inversion term
                                  - cim.aero_dyn.outer_loop_dynamic_inv;       // Aerodynamic inversion term

  // Outer loop regressor
  cim.outer_loop_regressor << G;

  // Outer loop regressor for the aerodynamic (DCM) terms - wings only: [drag; lift]
  cim.outer_loop_regressor_DCM << cim.aero_states.v_norm_sq * (cim.aero_coeff.Cd_up + cim.aero_coeff.Cd_lw),
                                  cim.aero_states.v_norm_sq * (cim.aero_coeff.Cl_up + cim.aero_coeff.Cl_lw);
                                  
  // Compute the augmented regressor vector
  cim.augmented_outer_loop_regressor << cim.mu_tran_baseline,
                    cim.outer_loop_regressor;

  // Cache the transpose of the tracking error * P * B
  Matrix<double, 1, 3> e_transpose_p_b = cim.e_tran.transpose() * cip.P_tran * cip.B_tran;

  // Computing the scalar value output from the dead-zone modification modulation function
  cim.dead_zone_value_translational = deadZoneModulationFunction(cim.e_tran.transpose(),
                                              cip.dead_zone_delta_translational,
                                              cip.dead_zone_e0_translational);

  // Adaptive laws
  cim.K_hat_x_tran_dot = AdaptiveLawDeadZoneEMod(-cip.Gamma_x_tran,
                                                cim.dead_zone_value_translational,
                                                cim.x_tran,
                                                e_transpose_p_b,
                                                cip.sigma_x_translational,
                                                csm.K_hat_x_tran);

  cim.K_hat_r_tran_dot = AdaptiveLawDeadZoneEMod(-cip.Gamma_r_tran,
                                                cim.dead_zone_value_translational,
                                                cim.r_cmd_tran,
                                                e_transpose_p_b,
                                                cip.sigma_r_translational,
                                                csm.K_hat_r_tran);

  cim.Theta_hat_tran_dot = AdaptiveLawDeadZoneEMod(-cip.Gamma_Theta_tran,
                                                  cim.dead_zone_value_translational,
                                                  -cim.augmented_outer_loop_regressor,
                                                  e_transpose_p_b,
                                                  cip.sigma_Theta_translational,
                                                  csm.Theta_hat_tran);

  // Projection operator - Ball
  // Projection operator K_hat_x
  MatrixProjectionOutput<decltype(csm.K_hat_x_tran)> proj_op_output_K_hat_x_translational = 
      _ball_::projectionMatrix(csm.K_hat_x_tran, 
                              cim.K_hat_x_tran_dot,
                              cip.projection_x_max_x_translational,
                              cip.projection_epsilon_x_translational);

  cim.K_hat_x_tran_dot = proj_op_output_K_hat_x_translational.projected_matrix;
  cim.proj_op_activated_K_hat_x_translational = proj_op_output_K_hat_x_translational.projection_operator_activated;

  // Projection operator K_hat_r
  MatrixProjectionOutput<decltype(csm.K_hat_r_tran)> proj_op_output_K_hat_r_translational = 
      _ball_::projectionMatrix(csm.K_hat_r_tran,
                              cim.K_hat_r_tran_dot,
                              cip.projection_x_max_r_translational,
                              cip.projection_epsilon_r_translational);

  cim.K_hat_r_tran_dot = proj_op_output_K_hat_r_translational.projected_matrix;
  cim.proj_op_activated_K_hat_r_translational = proj_op_output_K_hat_r_translational.projection_operator_activated;															 

  // Projection operator Theta_hat
  MatrixProjectionOutput<decltype(csm.Theta_hat_tran)> proj_op_output_Theta_hat_translational =
      _ball_::projectionMatrix(csm.Theta_hat_tran,
                              cim.Theta_hat_tran_dot,
                              cip.projection_x_max_Theta_translational,
                              cip.projection_epsilon_Theta_translational);

  cim.Theta_hat_tran_dot = proj_op_output_Theta_hat_translational.projected_matrix;
  cim.proj_op_activated_Theta_hat_translational = proj_op_output_Theta_hat_translational.projection_operator_activated;

  // Adaptive law for the aerodynamic (DCM) terms: the uncertainty is R_I_W * Lambda^T * regressor_DCM
  cim.Theta1_hat_tran_dot = AdaptiveLawDCMDeadZone(cip.Gamma_Theta1_tran,
                                                   cim.dead_zone_value_translational,
                                                   cim.outer_loop_regressor_DCM,
                                                   e_transpose_p_b,
                                                   cim.R_I_W);

  // Projection operator Theta1_hat (uses the Theta_hat projection parameters)
  MatrixProjectionOutput<decltype(csm.Theta1_hat_tran)> proj_op_output_Theta1_hat_translational =
      _ball_::projectionMatrix(csm.Theta1_hat_tran,
                              cim.Theta1_hat_tran_dot,
                              cip.projection_x_max_Theta_translational,
                              cip.projection_epsilon_Theta_translational);

  cim.Theta1_hat_tran_dot = proj_op_output_Theta1_hat_translational.projected_matrix;
  cim.proj_op_activated_Theta1_hat_translational = proj_op_output_Theta1_hat_translational.projection_operator_activated;

  // Adaptive control law
  cim.mu_tran_adaptive << csm.K_hat_x_tran.transpose() * cim.x_tran
                        + csm.K_hat_r_tran.transpose() * cim.r_cmd_tran
                        - csm.Theta_hat_tran.transpose() * cim.augmented_outer_loop_regressor
                        - cim.R_I_W * csm.Theta1_hat_tran.transpose() * cim.outer_loop_regressor_DCM;

  // Compute with the dynamic inversion without aerodynamics
  cim.mu_tran_I << cim.mu_tran_baseline + cim.mu_tran_adaptive;

}

// Compute the orientation commands and the desired total thrust
void mrac_geometric::compute_u1_R_d()
{
  // Input force is inertial (N); generated rate/acceleration use the desired body frame.
  cim.generator = _hybrid_mrac_::evaluateGenerator(cip.generator, csm.generator, cim.mu_tran_I, cim.psi_user);
  cim.u(0) = cim.generator.thrust;
  cim.R_d = cim.generator.R;
  cim.R_d_dot = cim.generator.R_dot;
  cim.omega_d = cim.generator.omega;
  cim.omega_d_in_K = cim.omega_d;
  cim.alpha_d = cim.generator.alpha;
}

// Compute the rotational control
void mrac_geometric::compute_rotational_control()
{
  Matrix<double, 8, 1> phi;
  // Independent body-rate products occupy the first five regressor entries.
  phi.head<5>() = _hybrid_mrac_::gyroscopicRegressor(cim.omega);
  const double v_norm_sq = cim.aero_states.v_norm_sq;
  const double sa = std::sin(cim.aero_states.alpha), ca = std::cos(cim.aero_states.alpha);
  const double sb = std::sin(cim.aero_states.beta), cb = std::cos(cim.aero_states.beta);
  const double cl_w = cim.aero_coeff.Cl_up + cim.aero_coeff.Cl_lw;
  const double cd_w = cim.aero_coeff.Cd_up + cim.aero_coeff.Cd_lw;
  const double cm_w = cim.aero_coeff.Cm_up + cim.aero_coeff.Cm_lw;
  // The final three entries capture the platform aerodynamic moment functions.
  phi.tail<3>() << v_norm_sq*cm_w, v_norm_sq*sb*cd_w,
                   v_norm_sq*(ca*cl_w+cb*sa*cd_w);
  cim.rotation = _hybrid_mrac_::evaluate(cip.rotation, csm.rotation, cim.Rji, cim.omega,
                                        cim.R_d, cim.omega_d, cim.alpha_d, phi, cim.aero_dyn.inner_loop_dynamic_inv);
  cim.tau_rot_baseline = cim.rotation.nominal_torque;
  cim.tau_rot = cim.rotation.torque;
  // Baseline/adaptive split is diagnostic; the allocator receives the full MRAC torque.
  cim.tau_rot_adaptive = cim.tau_rot - cim.tau_rot_baseline;
  cim.u.tail<3>() = cim.tau_rot;
}

// Function to compute the normalized thrusts
void mrac_geometric::compute_normalized_thrusts()
{
	// Compute the individual thrusts in Newtons
  cim.Thrust << mixer_matrix_qrbp * cim.u;

	// Saturate each element of the Thrust vector between MIN_THRUST and MAX_THRUST
	cim.Sat_Thrust = (cim.Thrust.cwiseMin(MAX_THRUST).cwiseMax(MIN_THRUST));

	// Compute the final control inputs
	control_input(0) = evaluatePolynomial(thrust_polynomial_coeff_qrbp, cim.Sat_Thrust(0));
	control_input(1) = evaluatePolynomial(thrust_polynomial_coeff_qrbp, cim.Sat_Thrust(1));
	control_input(2) = evaluatePolynomial(thrust_polynomial_coeff_qrbp, cim.Sat_Thrust(2));
	control_input(3) = evaluatePolynomial(thrust_polynomial_coeff_qrbp, cim.Sat_Thrust(3));
}

// Function that is called in control.cpp
void mrac_geometric::run(const double time_step_rk4_) {
  // Advance each initialized kernel once using its previous sample, then evaluate current commands.
  if (csm.generator.initialized) {
    _hybrid_mrac_::advanceGenerator(csm.generator, cim.generator, time_step_rk4_);
  }
  if (csm.vs_translation.initialized) {
    _hybrid_mrac_::advanceVSTranslation(cip.vs_translation, csm.vs_translation, cim.vs_translation, time_step_rk4_);
  }
  if (csm.translation.initialized) {
    _hybrid_mrac_::advanceTranslation(csm.translation, cim.translation, time_step_rk4_);
  }

  // Advance the preceding sample once before computing the current torque.
  if (csm.rotation.initialized) {
    _hybrid_mrac_::advance(csm.rotation, cim.rotation, time_step_rk4_);
  }


	// Process the dynamics --------------------------------------------------------
	// 1. The aerodynamics are computed in update()

  // 2. Compute the translational control input
  compute_translational_control_in_I();


  // 4. Compute the thrust needed and the desired rotaion matrix
  compute_u1_R_d();

  // 5. Compute the rotational control input
  compute_rotational_control();

  // 6. Compute the normalized thrust - Final Step
  compute_normalized_thrusts();

  // 7. Do the integration
  rk4.do_step(boost::bind(&mrac_geometric::model, this, bph::_1, bph::_2, bph::_3),
              y, cim.t, time_step_rk4_);

  // Capture the time after the execution of the controller
  cim.alg_end_time = std::chrono::high_resolution_clock::now();

  // Calculate the duration of the execution 
  cim.alg_duration = std::chrono::duration_cast<std::chrono::microseconds>(
                          cim.alg_end_time - cim.alg_start_time).count();

	// 9. Log the Data after all the calculataions
	logger.logLogData();
}

// Implementing getter functions from controller_base
float mrac_geometric::get_t1() const {
	return control_input(0);
}

float mrac_geometric::get_t2() const {
	return control_input(1);
}

float mrac_geometric::get_t3() const {
	return control_input(2);
}

float mrac_geometric::get_t4() const {
	return control_input(3);
}

float mrac_geometric::get_t5() const {
	return control_input(4);
}

float mrac_geometric::get_t6() const {
	return control_input(5);
}

float mrac_geometric::get_t7() const {
	return control_input(6);
}

float mrac_geometric::get_t8() const {
	return control_input(7);
}

} // namesapce _mrac_geometric_
} // namespace _qrbp_