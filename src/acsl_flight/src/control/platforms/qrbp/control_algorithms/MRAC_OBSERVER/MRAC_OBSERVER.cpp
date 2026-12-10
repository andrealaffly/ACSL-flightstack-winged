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
 * File:        MRAC_OBSERVER.cpp
 * Author:      Giri Mugundan Kumar
 * Date:        August 07, 2024
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 * 
 * Description: MRAC with angular velocities for the QRBP. Inherts the
 *              class controller_base for the basic functionality that 
 *              is to be used for all control algorithms. Runs, alongside
 *              the controller, the adaptive observers (MRAO, VS MRAO,
 *              2L MRAO, VS 2L MRAO) that estimate the position and velocity
 *              from the measured velocity, and the adaptive differentiators
 *              (MRAD, VS MRAD, 2L MRAD, VS 2L MRAD) that estimate the Euler
 *              angle rates from the measured Euler angles. Their estimates
 *              are logged and do not enter the control law.
 * 
 * GitHub:    https://github.com/andrealaffly/ACSL-flightstack-winged
 **********************************************************************************************************************/

/*
________/\\\__________/\\\\\\\\\______/\\\\\\\\\\\\\____/\\\\\\\\\\\\\___        
 _____/\\\\/\\\\_____/\\\///////\\\___\/\\\/////////\\\_\/\\\/////////\\\_       
  ___/\\\//\////\\\__\/\\\_____\/\\\___\/\\\_______\/\\\_\/\\\_______\/\\\_      
   __/\\\______\//\\\_\/\\\\\\\\\\\/____\/\\\\\\\\\\\\\\__\/\\\\\\\\\\\\\/__     
    _\//\\\______/\\\__\/\\\//////\\\____\/\\\/////////\\\_\/\\\/////////____    
     __\///\\\\/\\\\/___\/\\\____\//\\\___\/\\\_______\/\\\_\/\\\_____________   
      ____\////\\\//_____\/\\\_____\//\\\__\/\\\_______\/\\\_\/\\\_____________  
       _______\///\\\\\\__\/\\\______\//\\\_\/\\\\\\\\\\\\\/__\/\\\_____________ 
        _________\//////___\///________\///__\/////////////____\///______________
*/

#include "MRAC_OBSERVER.hpp"
#include "control_law_helpers.hpp"     // Shared control law helpers

namespace _qrbp_{
namespace _mrac_observer_{

namespace {

// Ball projection of an adaptive gain derivative, recording whether the projection was active
template <typename Gain, typename GainDot>
inline void projectGainDerivative(const Gain& gain, GainDot& gain_dot, const double x_max, const double epsilon,
                                  bool& activated)
{
	const auto output = _projection_operator_::_ball_::projectionMatrix(gain, gain_dot, x_max, epsilon);
	gain_dot = output.projected_matrix;
	activated = output.projection_operator_activated;
}

} // namespace

// Constructor - Take care to initilaize the logger
mrac_observer::mrac_observer(flight_params* p, const std::string & controller_log_dir_) : 
                             controller_base(p), ud(p), logger(&cim, &csm, &oim, &osm, &dim, &dsm, &control_input, controller_log_dir_) {

    // Reading in the paramters
    read_params("./src/acsl_flight/params/control_algorithms/qrbp/MRAC_OBSERVER/gains_MRAC_OBSERVER.json");

    // Initial Conditions
    init();
}

// Destructor
mrac_observer::~mrac_observer() {
    // Destructor implementation
}

// Implementing virtual functions from controller_base
void mrac_observer::read_params(const std::string& jsonFile) {
    
    // Read the parameter document with file-specific diagnostics.
	const nlohmann::json j = _configuration_::readFile(jsonFile);

  // Only active fields are read; inactive hybrid sections retain their own contracts.
  const auto input = [&](const std::string& path) -> const nlohmann::json& {
    return _configuration_::field(j, path, jsonFile);
  };

	// Translational Parameters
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
	cip.Gamma_Theta_tran = jsonToScaledMatrix<double, 30, 30>(input("/TRANSLATIONAL/Gamma_Theta_translational"), jsonFile + ":/TRANSLATIONAL/Gamma_Theta_translational");
	_configuration_::positiveDefinite(cip.Gamma_Theta_tran, jsonFile + ":/TRANSLATIONAL/Gamma_Theta_translational");
	cip.Q_tran = jsonToScaledMatrix<double, 6, 6>(input("/TRANSLATIONAL/Q_translational"), jsonFile + ":/TRANSLATIONAL/Q_translational");
	_configuration_::positiveDefinite(cip.Q_tran, jsonFile + ":/TRANSLATIONAL/Q_translational");

	// Rotational Parameters
	cip.Kp_omega_ref = jsonToScaledMatrix<double, 3, 3>(input("/ROTATIONAL/KP_omega_ref"), jsonFile + ":/ROTATIONAL/KP_omega_ref");
	_configuration_::positiveDefinite(cip.Kp_omega_ref, jsonFile + ":/ROTATIONAL/KP_omega_ref");
	cip.Ki_omega_ref = jsonToScaledMatrix<double, 3, 3>(input("/ROTATIONAL/KI_omega_ref"), jsonFile + ":/ROTATIONAL/KI_omega_ref");
	_configuration_::positiveSemidefinite(cip.Ki_omega_ref, jsonFile + ":/ROTATIONAL/KI_omega_ref");
	cip.Kp_rot = jsonToScaledMatrix<double, 3, 3>(input("/ROTATIONAL/KP_rotational"), jsonFile + ":/ROTATIONAL/KP_rotational");
	_configuration_::positiveDefinite(cip.Kp_rot, jsonFile + ":/ROTATIONAL/KP_rotational");
	cip.Ki_rot = jsonToScaledMatrix<double, 3, 3>(input("/ROTATIONAL/KI_rotational"), jsonFile + ":/ROTATIONAL/KI_rotational");
	_configuration_::positiveSemidefinite(cip.Ki_rot, jsonFile + ":/ROTATIONAL/KI_rotational");
	cip.Kd_rot = jsonToScaledMatrix<double, 3, 3>(input("/ROTATIONAL/KD_rotational"), jsonFile + ":/ROTATIONAL/KD_rotational");
	_configuration_::positiveDefinite(cip.Kd_rot, jsonFile + ":/ROTATIONAL/KD_rotational");
	cip.Gamma_x_rot = jsonToScaledMatrix<double, 3, 3>(input("/ROTATIONAL/Gamma_x_rotational"), jsonFile + ":/ROTATIONAL/Gamma_x_rotational");
	_configuration_::positiveDefinite(cip.Gamma_x_rot, jsonFile + ":/ROTATIONAL/Gamma_x_rotational");
	cip.Gamma_r_rot = jsonToScaledMatrix<double, 3, 3>(input("/ROTATIONAL/Gamma_r_rotational"), jsonFile + ":/ROTATIONAL/Gamma_r_rotational");
	_configuration_::positiveDefinite(cip.Gamma_r_rot, jsonFile + ":/ROTATIONAL/Gamma_r_rotational");
	cip.Gamma_Theta_rot = jsonToScaledMatrix<double, 12, 12>(input("/ROTATIONAL/Gamma_Theta_rotational"), jsonFile + ":/ROTATIONAL/Gamma_Theta_rotational");
	_configuration_::positiveDefinite(cip.Gamma_Theta_rot, jsonFile + ":/ROTATIONAL/Gamma_Theta_rotational");
	cip.Q_rot = jsonToScaledMatrix<double, 3, 3>(input("/ROTATIONAL/Q_rotational"), jsonFile + ":/ROTATIONAL/Q_rotational");
	_configuration_::positiveDefinite(cip.Q_rot, jsonFile + ":/ROTATIONAL/Q_rotational");

	// Robustification Parameters
	cip.dead_zone_delta_translational = _configuration_::deadZoneDelta(input("/ROBUSTIFICATION/dead_zone_delta_translational"), jsonFile + ":/ROBUSTIFICATION/dead_zone_delta_translational");
	cip.dead_zone_e0_translational = _configuration_::positive(input("/ROBUSTIFICATION/dead_zone_e0_translational"), jsonFile + ":/ROBUSTIFICATION/dead_zone_e0_translational");
	_configuration_::deadZonePair(cip.dead_zone_delta_translational, cip.dead_zone_e0_translational, jsonFile + ":/ROBUSTIFICATION/dead_zone_e0_translational");
	cip.dead_zone_delta_rotational = _configuration_::deadZoneDelta(input("/ROBUSTIFICATION/dead_zone_delta_rotational"), jsonFile + ":/ROBUSTIFICATION/dead_zone_delta_rotational");
	cip.dead_zone_e0_rotational = _configuration_::positive(input("/ROBUSTIFICATION/dead_zone_e0_rotational"), jsonFile + ":/ROBUSTIFICATION/dead_zone_e0_rotational");
	_configuration_::deadZonePair(cip.dead_zone_delta_rotational, cip.dead_zone_e0_rotational, jsonFile + ":/ROBUSTIFICATION/dead_zone_e0_rotational");

	cip.sigma_x_translational = _configuration_::nonnegative(input("/ROBUSTIFICATION/sigma_x_translational"), jsonFile + ":/ROBUSTIFICATION/sigma_x_translational");
	cip.sigma_r_translational = _configuration_::nonnegative(input("/ROBUSTIFICATION/sigma_r_translational"), jsonFile + ":/ROBUSTIFICATION/sigma_r_translational");
	cip.sigma_Theta_translational = _configuration_::nonnegative(input("/ROBUSTIFICATION/sigma_Theta_translational"), jsonFile + ":/ROBUSTIFICATION/sigma_Theta_translational");
	cip.sigma_x_rotational = _configuration_::nonnegative(input("/ROBUSTIFICATION/sigma_x_rotational"), jsonFile + ":/ROBUSTIFICATION/sigma_x_rotational");
	cip.sigma_r_rotational = _configuration_::nonnegative(input("/ROBUSTIFICATION/sigma_r_rotational"), jsonFile + ":/ROBUSTIFICATION/sigma_r_rotational");
	cip.sigma_Theta_rotational = _configuration_::nonnegative(input("/ROBUSTIFICATION/sigma_Theta_rotational"), jsonFile + ":/ROBUSTIFICATION/sigma_Theta_rotational");

	cip.projection_x_max_x_translational = _configuration_::nonnegative(input("/ROBUSTIFICATION/projection_x_max_x_translational"), jsonFile + ":/ROBUSTIFICATION/projection_x_max_x_translational");
	cip.projection_epsilon_x_translational = _configuration_::positive(input("/ROBUSTIFICATION/projection_epsilon_x_translational"), jsonFile + ":/ROBUSTIFICATION/projection_epsilon_x_translational");
	_configuration_::projectionPair(cip.projection_x_max_x_translational, cip.projection_epsilon_x_translational, jsonFile + ":/ROBUSTIFICATION/projection_epsilon_x_translational");

	cip.projection_x_max_r_translational = _configuration_::nonnegative(input("/ROBUSTIFICATION/projection_x_max_r_translational"), jsonFile + ":/ROBUSTIFICATION/projection_x_max_r_translational");
	cip.projection_epsilon_r_translational = _configuration_::positive(input("/ROBUSTIFICATION/projection_epsilon_r_translational"), jsonFile + ":/ROBUSTIFICATION/projection_epsilon_r_translational");
	_configuration_::projectionPair(cip.projection_x_max_r_translational, cip.projection_epsilon_r_translational, jsonFile + ":/ROBUSTIFICATION/projection_epsilon_r_translational");

	cip.projection_x_max_Theta_translational = _configuration_::nonnegative(input("/ROBUSTIFICATION/projection_x_max_Theta_translational"), jsonFile + ":/ROBUSTIFICATION/projection_x_max_Theta_translational");
	cip.projection_epsilon_Theta_translational = _configuration_::positive(input("/ROBUSTIFICATION/projection_epsilon_Theta_translational"), jsonFile + ":/ROBUSTIFICATION/projection_epsilon_Theta_translational");
	_configuration_::projectionPair(cip.projection_x_max_Theta_translational, cip.projection_epsilon_Theta_translational, jsonFile + ":/ROBUSTIFICATION/projection_epsilon_Theta_translational");

	cip.projection_x_max_x_rotational = _configuration_::nonnegative(input("/ROBUSTIFICATION/projection_x_max_x_rotational"), jsonFile + ":/ROBUSTIFICATION/projection_x_max_x_rotational");
	cip.projection_epsilon_x_rotational = _configuration_::positive(input("/ROBUSTIFICATION/projection_epsilon_x_rotational"), jsonFile + ":/ROBUSTIFICATION/projection_epsilon_x_rotational");
	_configuration_::projectionPair(cip.projection_x_max_x_rotational, cip.projection_epsilon_x_rotational, jsonFile + ":/ROBUSTIFICATION/projection_epsilon_x_rotational");

	cip.projection_x_max_r_rotational = _configuration_::nonnegative(input("/ROBUSTIFICATION/projection_x_max_r_rotational"), jsonFile + ":/ROBUSTIFICATION/projection_x_max_r_rotational");
	cip.projection_epsilon_r_rotational = _configuration_::positive(input("/ROBUSTIFICATION/projection_epsilon_r_rotational"), jsonFile + ":/ROBUSTIFICATION/projection_epsilon_r_rotational");
	_configuration_::projectionPair(cip.projection_x_max_r_rotational, cip.projection_epsilon_r_rotational, jsonFile + ":/ROBUSTIFICATION/projection_epsilon_r_rotational");

	cip.projection_x_max_Theta_rotational = _configuration_::nonnegative(input("/ROBUSTIFICATION/projection_x_max_Theta_rotational"), jsonFile + ":/ROBUSTIFICATION/projection_x_max_Theta_rotational");
	cip.projection_epsilon_Theta_rotational = _configuration_::positive(input("/ROBUSTIFICATION/projection_epsilon_Theta_rotational"), jsonFile + ":/ROBUSTIFICATION/projection_epsilon_Theta_rotational");
	_configuration_::projectionPair(cip.projection_x_max_Theta_rotational, cip.projection_epsilon_Theta_rotational, jsonFile + ":/ROBUSTIFICATION/projection_epsilon_Theta_rotational");

	// Adaptive observer parameters
	oip.C_observer = jsonToScaledMatrix<double, 3, 6>(input("/OBSERVER/C_observer"), jsonFile + ":/OBSERVER/C_observer");
	oip.B_observer = jsonToScaledMatrix<double, 6, 3>(input("/OBSERVER/B_observer"), jsonFile + ":/OBSERVER/B_observer");
	oip.L_observer = jsonToScaledMatrix<double, 6, 3>(input("/OBSERVER/L_observer"), jsonFile + ":/OBSERVER/L_observer");
	oip.A_ref_y_observer = jsonToScaledMatrix<double, 6, 6>(input("/OBSERVER/A_ref_y_observer"), jsonFile + ":/OBSERVER/A_ref_y_observer");
	_configuration_::hurwitz(oip.A_ref_y_observer, jsonFile + ":/OBSERVER/A_ref_y_observer");
	oip.A_tran_y_observer = jsonToScaledMatrix<double, 6, 6>(input("/OBSERVER/A_tran_y_observer"), jsonFile + ":/OBSERVER/A_tran_y_observer");
	_configuration_::hurwitz(oip.A_tran_y_observer, jsonFile + ":/OBSERVER/A_tran_y_observer");
	oip.Gamma_y_observer = jsonToScaledMatrix<double, 3, 3>(input("/OBSERVER/Gamma_y_observer"), jsonFile + ":/OBSERVER/Gamma_y_observer");
	_configuration_::positiveSemidefinite(oip.Gamma_y_observer, jsonFile + ":/OBSERVER/Gamma_y_observer");
	oip.Gamma_Theta_observer = jsonToScaledMatrix<double, 4, 4>(input("/OBSERVER/Gamma_Theta_observer"), jsonFile + ":/OBSERVER/Gamma_Theta_observer");
	_configuration_::positiveSemidefinite(oip.Gamma_Theta_observer, jsonFile + ":/OBSERVER/Gamma_Theta_observer");
	oip.Gamma_g_y_observer = jsonToScaledMatrix<double, 3, 3>(input("/OBSERVER/Gamma_g_y_observer"), jsonFile + ":/OBSERVER/Gamma_g_y_observer");
	_configuration_::positiveSemidefinite(oip.Gamma_g_y_observer, jsonFile + ":/OBSERVER/Gamma_g_y_observer");

	oip.projection_x_max_K_hat_y_observer = _configuration_::nonnegative(input("/OBSERVER/projection_x_max_K_hat_y_observer"), jsonFile + ":/OBSERVER/projection_x_max_K_hat_y_observer");
	oip.projection_epsilon_K_hat_y_observer = _configuration_::positive(input("/OBSERVER/projection_epsilon_K_hat_y_observer"), jsonFile + ":/OBSERVER/projection_epsilon_K_hat_y_observer");
	_configuration_::projectionPair(oip.projection_x_max_K_hat_y_observer, oip.projection_epsilon_K_hat_y_observer, jsonFile + ":/OBSERVER/projection_epsilon_K_hat_y_observer");

	oip.projection_x_max_Theta_hat_observer = _configuration_::nonnegative(input("/OBSERVER/projection_x_max_Theta_hat_observer"), jsonFile + ":/OBSERVER/projection_x_max_Theta_hat_observer");
	oip.projection_epsilon_Theta_hat_observer = _configuration_::positive(input("/OBSERVER/projection_epsilon_Theta_hat_observer"), jsonFile + ":/OBSERVER/projection_epsilon_Theta_hat_observer");
	_configuration_::projectionPair(oip.projection_x_max_Theta_hat_observer, oip.projection_epsilon_Theta_hat_observer, jsonFile + ":/OBSERVER/projection_epsilon_Theta_hat_observer");

	oip.projection_x_max_K_hat_g_y_observer = _configuration_::nonnegative(input("/OBSERVER/projection_x_max_K_hat_g_y_observer"), jsonFile + ":/OBSERVER/projection_x_max_K_hat_g_y_observer");
	oip.projection_epsilon_K_hat_g_y_observer = _configuration_::positive(input("/OBSERVER/projection_epsilon_K_hat_g_y_observer"), jsonFile + ":/OBSERVER/projection_epsilon_K_hat_g_y_observer");
	_configuration_::projectionPair(oip.projection_x_max_K_hat_g_y_observer, oip.projection_epsilon_K_hat_g_y_observer, jsonFile + ":/OBSERVER/projection_epsilon_K_hat_g_y_observer");

	oip.lambda_bar_observer = _configuration_::positive(input("/OBSERVER/lambda_bar_observer"), jsonFile + ":/OBSERVER/lambda_bar_observer");
	oip.theta_bar_observer = _configuration_::nonnegative(input("/OBSERVER/theta_bar_observer"), jsonFile + ":/OBSERVER/theta_bar_observer");

	oip.K_ye_observer = jsonToScaledMatrix<double, 3, 3>(input("/OBSERVER/K_ye_observer"), jsonFile + ":/OBSERVER/K_ye_observer");
	oip.Theta_e_observer = jsonToScaledMatrix<double, 4, 3>(input("/OBSERVER/Theta_e_observer"), jsonFile + ":/OBSERVER/Theta_e_observer");
	oip.K_gye_observer = jsonToScaledMatrix<double, 3, 3>(input("/OBSERVER/K_gye_observer"), jsonFile + ":/OBSERVER/K_gye_observer");

	// Adaptive differentiator parameters
	dip.C_diff = jsonToScaledMatrix<double, 3, 6>(input("/DIFFERENTIATOR/C_differentiator"), jsonFile + ":/DIFFERENTIATOR/C_differentiator");
	dip.B_diff = jsonToScaledMatrix<double, 6, 3>(input("/DIFFERENTIATOR/B_differentiator"), jsonFile + ":/DIFFERENTIATOR/B_differentiator");
	dip.L_diff = jsonToScaledMatrix<double, 6, 3>(input("/DIFFERENTIATOR/L_differentiator"), jsonFile + ":/DIFFERENTIATOR/L_differentiator");
	dip.A_ref_y_diff = jsonToScaledMatrix<double, 6, 6>(input("/DIFFERENTIATOR/A_ref_y_differentiator"), jsonFile + ":/DIFFERENTIATOR/A_ref_y_differentiator");
	_configuration_::hurwitz(dip.A_ref_y_diff, jsonFile + ":/DIFFERENTIATOR/A_ref_y_differentiator");
	dip.A_tran_y_diff = jsonToScaledMatrix<double, 6, 6>(input("/DIFFERENTIATOR/A_tran_y_differentiator"), jsonFile + ":/DIFFERENTIATOR/A_tran_y_differentiator");
	_configuration_::hurwitz(dip.A_tran_y_diff, jsonFile + ":/DIFFERENTIATOR/A_tran_y_differentiator");
	dip.Gamma_y_diff = jsonToScaledMatrix<double, 3, 3>(input("/DIFFERENTIATOR/Gamma_y_differentiator"), jsonFile + ":/DIFFERENTIATOR/Gamma_y_differentiator");
	_configuration_::positiveSemidefinite(dip.Gamma_y_diff, jsonFile + ":/DIFFERENTIATOR/Gamma_y_differentiator");
	dip.Gamma_Theta_diff = jsonToScaledMatrix<double, 3, 3>(input("/DIFFERENTIATOR/Gamma_Theta_differentiator"), jsonFile + ":/DIFFERENTIATOR/Gamma_Theta_differentiator");
	_configuration_::positiveSemidefinite(dip.Gamma_Theta_diff, jsonFile + ":/DIFFERENTIATOR/Gamma_Theta_differentiator");
	dip.Gamma_g_y_diff = jsonToScaledMatrix<double, 3, 3>(input("/DIFFERENTIATOR/Gamma_g_y_differentiator"), jsonFile + ":/DIFFERENTIATOR/Gamma_g_y_differentiator");
	_configuration_::positiveSemidefinite(dip.Gamma_g_y_diff, jsonFile + ":/DIFFERENTIATOR/Gamma_g_y_differentiator");

	dip.projection_x_max_K_hat_y_diff = _configuration_::nonnegative(input("/DIFFERENTIATOR/projection_x_max_K_hat_y_differentiator"), jsonFile + ":/DIFFERENTIATOR/projection_x_max_K_hat_y_differentiator");
	dip.projection_epsilon_K_hat_y_diff = _configuration_::positive(input("/DIFFERENTIATOR/projection_epsilon_K_hat_y_differentiator"), jsonFile + ":/DIFFERENTIATOR/projection_epsilon_K_hat_y_differentiator");
	_configuration_::projectionPair(dip.projection_x_max_K_hat_y_diff, dip.projection_epsilon_K_hat_y_diff, jsonFile + ":/DIFFERENTIATOR/projection_epsilon_K_hat_y_differentiator");

	dip.projection_x_max_Theta_hat_diff = _configuration_::nonnegative(input("/DIFFERENTIATOR/projection_x_max_Theta_hat_differentiator"), jsonFile + ":/DIFFERENTIATOR/projection_x_max_Theta_hat_differentiator");
	dip.projection_epsilon_Theta_hat_diff = _configuration_::positive(input("/DIFFERENTIATOR/projection_epsilon_Theta_hat_differentiator"), jsonFile + ":/DIFFERENTIATOR/projection_epsilon_Theta_hat_differentiator");
	_configuration_::projectionPair(dip.projection_x_max_Theta_hat_diff, dip.projection_epsilon_Theta_hat_diff, jsonFile + ":/DIFFERENTIATOR/projection_epsilon_Theta_hat_differentiator");

	dip.projection_x_max_K_hat_g_y_diff = _configuration_::nonnegative(input("/DIFFERENTIATOR/projection_x_max_K_hat_g_y_differentiator"), jsonFile + ":/DIFFERENTIATOR/projection_x_max_K_hat_g_y_differentiator");
	dip.projection_epsilon_K_hat_g_y_diff = _configuration_::positive(input("/DIFFERENTIATOR/projection_epsilon_K_hat_g_y_differentiator"), jsonFile + ":/DIFFERENTIATOR/projection_epsilon_K_hat_g_y_differentiator");
	_configuration_::projectionPair(dip.projection_x_max_K_hat_g_y_diff, dip.projection_epsilon_K_hat_g_y_diff, jsonFile + ":/DIFFERENTIATOR/projection_epsilon_K_hat_g_y_differentiator");

	dip.lambda_bar_diff = _configuration_::positive(input("/DIFFERENTIATOR/lambda_bar_differentiator"), jsonFile + ":/DIFFERENTIATOR/lambda_bar_differentiator");
	dip.theta_bar_diff = _configuration_::nonnegative(input("/DIFFERENTIATOR/theta_bar_differentiator"), jsonFile + ":/DIFFERENTIATOR/theta_bar_differentiator");

	dip.K_ye_diff = jsonToScaledMatrix<double, 3, 3>(input("/DIFFERENTIATOR/K_ye_differentiator"), jsonFile + ":/DIFFERENTIATOR/K_ye_differentiator");
	dip.Theta_e_diff = jsonToScaledMatrix<double, 3, 3>(input("/DIFFERENTIATOR/Theta_e_differentiator"), jsonFile + ":/DIFFERENTIATOR/Theta_e_differentiator");
	dip.K_gye_diff = jsonToScaledMatrix<double, 3, 3>(input("/DIFFERENTIATOR/K_gye_differentiator"), jsonFile + ":/DIFFERENTIATOR/K_gye_differentiator");
}

// Implementing virtual functions from controller_base
void mrac_observer::init() {
    // Desired attitude starts at zero so forceToEuler has a defined fallback on the first call
    cim.eta_rot_d.setZero();

    // Initial conditions for rk4 integrator
    y.fill(0.0);
    dy.fill(0.0);
    y_est.fill(0.0);

    // Command filters
    cim.filter_roll_d.setMatrices(A_filter_roll_ref, B_filter_roll_ref, C_filter_roll_ref);
    cim.filter_pitch_d.setMatrices(A_filter_pitch_ref, B_filter_pitch_ref, C_filter_pitch_ref);
    cim.filter_omega_x_d.setMatrices(A_filter_roll_dot_ref, B_filter_roll_dot_ref, C_filter_roll_dot_ref);
    cim.filter_omega_y_d.setMatrices(A_filter_pitch_dot_ref, B_filter_pitch_dot_ref, C_filter_pitch_dot_ref);
    cim.filter_omega_z_d.setMatrices(A_filter_yaw_dot_ref, B_filter_yaw_dot_ref, C_filter_yaw_dot_ref);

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
	_configuration_::hurwitz(cip.A_ref_tran, "qrbp/MRAC_OBSERVER/cip.A_ref_tran");
	cip.P_tran = RealContinuousLyapunovEquation(cip.A_ref_tran, cip.Q_tran);
	_configuration_::positiveDefinite(cip.P_tran, "qrbp/MRAC_OBSERVER/cip.P_tran");

	/// Rotational - Initialize matrices
	// Intialize to zero the 3x3 matrix
	initMat(cip.A_rot);

	// Initlize to identity the 3x3 matrix 
	cip.B_rot = Matrix3d::Identity();
	
	// Set the 3x3 matrix as follows
	cip.A_ref_rot << -cip.Kp_omega_ref;

	// Set the 3x3 matrix as follows
	cip.B_ref_rot = Matrix3d::Identity();

	// Solve the continuous Lyapunov eequation to compute P_rotational
	_configuration_::hurwitz(cip.A_ref_rot, "qrbp/MRAC_OBSERVER/cip.A_ref_rot");
	cip.P_rot = RealContinuousLyapunovEquation(cip.A_ref_rot, cip.Q_rot);
	_configuration_::positiveDefinite(cip.P_rot, "qrbp/MRAC_OBSERVER/cip.P_rot");
}

// Function to update all the states
void mrac_observer::update(double time,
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
	cim.x_tran.head<3>() << x,y,z;
	cim.x_tran.tail<3>() << vx,vy,vz;

	// Assign the Rotational States
	cim.eta_rot << roll,pitch,yaw;
	cim.omega_rot << w_x, w_y, w_z;

	// Assign the quaternions
    // Eigen's constructor takes (w, x, y, z); q0 is the scalar part
    cim.q = Eigen::Quaterniond(q0, q1, q2, q3);  

	// 2. Get the reference trajectory ---------------------------------------------
	ud.updateUserDefinedTrajectory(time);
	cim.r_user = ud.getUserDefinedPosition();
	cim.r_dot_user = ud.getUserDefinedVelocity();
	cim.r_ddot_user = ud.getUserDefinedAcceleration();  

	// 3. Capture the time before the execution of the controller ------------------
	cim.alg_start_time = std::chrono::high_resolution_clock::now();

	// 4. Compute the rotation matrices
	cim.R_J_I = rotationMatrix321LocalToGlobal(cim.eta_rot(0), cim.eta_rot(1), cim.eta_rot(2));
	cim.R_I_J = rotationMatrix321GlobalToLocal(cim.eta_rot(0), cim.eta_rot(1), cim.eta_rot(2));

	// 5. Compute the body velocities from the inertial velocities
	cim.x_tran_vel_J = cim.R_I_J * cim.x_tran.tail<3>();

	// 6. Compute the square of the norm of velocity in the body frame and the aerodynamic angles
	cim.aero.states = computeAeroStatesNACA0012Quad(cim.x_tran_vel_J(0), cim.x_tran_vel_J(1), cim.x_tran_vel_J(2),
													cim.omega_rot(0), cim.omega_rot(1), cim.omega_rot(2));

	// 7. Compute the Direction Cosine Matrix at the center of gravity
	cim.R_W_J = aeroDCMQuadNED(cim.aero.states.alpha, cim.aero.states.beta);

	// 8. Compute the aerodynamic coefficients
	cim.aero.coeff = compute_aero_coefficients(cim.aero.states);

	// 9. Compute the Euler angle rates from the angular velocity, logged as the reference for the differentiators
	cim.Jacobian_inv = jacobianMatrixInverse(cim.eta_rot(0), cim.eta_rot(1));
	cim.eta_rot_rate = cim.Jacobian_inv * cim.omega_rot;

	// 10. Unwrap the yaw, so that the differentiator estimates do not jump at +-pi
	cim.eta_rot_unwrapped << cim.eta_rot(0), cim.eta_rot(1), unwrapPsiSimple(cim.eta_rot(2), psiState);

	// 11. Assign the values from the integrators ------------------------------------
	assign_from_rk4();
	unpack_estimator_states(y_est, osm, dsm);

	// 12. On the first update, start the observers and differentiators at the measured states
	if (!estimators_initialized) {
		initialize_estimators();
	}
}

// Function to assign elements from the rk4 integrator
void mrac_observer::assign_from_rk4()
{
    //------------ assign after integration  ------------//
	int index = 0;
	cim.filter_roll_d.linkStates(y, index);
	cim.filter_pitch_d.linkStates(y, index);
	cim.filter_omega_x_d.linkStates(y, index);
	cim.filter_omega_y_d.linkStates(y, index);
	cim.filter_omega_z_d.linkStates(y, index);
	assignElementsToMembers(csm.e_tran_pos_I, y, index);
	assignElementsToMembers(csm.e_tran_pos_ref_I, y, index);
	assignElementsToMembers(csm.x_tran_ref, y, index);
	assignElementsToMembers(csm.K_hat_x_tran, y, index);
	assignElementsToMembers(csm.K_hat_r_tran, y, index);
	assignElementsToMembers(csm.Theta_hat_tran, y, index);
	assignElementsToMembers(csm.e_rot_omega_ref_I, y, index);
	assignElementsToMembers(csm.e_rot_eta_I, y, index);
	assignElementsToMembers(csm.omega_rot_ref, y, index);
	assignElementsToMembers(csm.K_hat_x_rot, y, index);
	assignElementsToMembers(csm.K_hat_r_rot, y, index);
	assignElementsToMembers(csm.Theta_hat_rot, y, index);

}

// Function to start the observers and differentiators, once, on the first update
void mrac_observer::initialize_estimators()
{
	// Observers start at the measured position and velocity, with the initial gains
	osm.x_hat_mrao = cim.x_tran;
	osm.x_hat_2l_mrao = cim.x_tran;
	osm.x_hat_vs_mrao = cim.x_tran;
	osm.x_hat_vs_2l_mrao = cim.x_tran;
	osm.eta_2l_mrao.setZero();
	osm.eta_vs_2l_mrao.setZero();
	osm.K_hat_y_mrao = oip.K_ye_observer;
	osm.K_hat_y_2l_mrao = oip.K_ye_observer;
	osm.K_hat_y_vs_mrao = oip.K_ye_observer;
	osm.K_hat_y_vs_2l_mrao = oip.K_ye_observer;
	osm.Theta_hat_mrao = oip.Theta_e_observer;
	osm.Theta_hat_2l_mrao = oip.Theta_e_observer;
	osm.Theta_hat_vs_mrao = oip.Theta_e_observer;
	osm.Theta_hat_vs_2l_mrao = oip.Theta_e_observer;
	osm.K_hat_g_y_2l_mrao = oip.K_gye_observer;
	osm.K_hat_g_y_vs_2l_mrao = oip.K_gye_observer;

	// Differentiators start at the measured states [int eta; eta], whose integral is zero at the start
	Matrix<double, 6, 1> z_initial;
	z_initial << Vector3d::Zero(), cim.eta_rot;

	dsm.int_euler_angles.setZero();
	dsm.x_hat_mrad = z_initial;
	dsm.x_hat_2l_mrad = z_initial;
	dsm.x_hat_vs_mrad = z_initial;
	dsm.x_hat_vs_2l_mrad = z_initial;
	dsm.eta_2l_mrad.setZero();
	dsm.eta_vs_2l_mrad.setZero();
	dsm.K_hat_y_mrad = dip.K_ye_diff;
	dsm.K_hat_y_2l_mrad = dip.K_ye_diff;
	dsm.K_hat_y_vs_mrad = dip.K_ye_diff;
	dsm.K_hat_y_vs_2l_mrad = dip.K_ye_diff;
	dsm.Theta_hat_mrad = dip.Theta_e_diff;
	dsm.Theta_hat_2l_mrad = dip.Theta_e_diff;
	dsm.Theta_hat_vs_mrad = dip.Theta_e_diff;
	dsm.Theta_hat_vs_2l_mrad = dip.Theta_e_diff;
	dsm.K_hat_g_y_2l_mrad = dip.K_gye_diff;
	dsm.K_hat_g_y_vs_2l_mrad = dip.K_gye_diff;

	// Write the initial states into the observer and differentiator state vector
	pack_estimator_states(osm, dsm, y_est);

	estimators_initialized = true;
}

// Function to read the observer and differentiator states from their state vector
void mrac_observer::unpack_estimator_states(rk4_array<double, NSE>& y, observer_integrated_state_members& o,
                                            differentiator_integrated_state_members& d)
{
	int index = 0;
	assignElementsToMembers(o.x_hat_mrao, y, index);
	assignElementsToMembers(o.x_hat_2l_mrao, y, index);
	assignElementsToMembers(o.x_hat_vs_mrao, y, index);
	assignElementsToMembers(o.x_hat_vs_2l_mrao, y, index);
	assignElementsToMembers(o.eta_2l_mrao, y, index);
	assignElementsToMembers(o.eta_vs_2l_mrao, y, index);
	assignElementsToMembers(o.K_hat_y_mrao, y, index);
	assignElementsToMembers(o.K_hat_y_2l_mrao, y, index);
	assignElementsToMembers(o.K_hat_y_vs_mrao, y, index);
	assignElementsToMembers(o.K_hat_y_vs_2l_mrao, y, index);
	assignElementsToMembers(o.Theta_hat_mrao, y, index);
	assignElementsToMembers(o.Theta_hat_2l_mrao, y, index);
	assignElementsToMembers(o.Theta_hat_vs_mrao, y, index);
	assignElementsToMembers(o.Theta_hat_vs_2l_mrao, y, index);
	assignElementsToMembers(o.K_hat_g_y_2l_mrao, y, index);
	assignElementsToMembers(o.K_hat_g_y_vs_2l_mrao, y, index);
	assignElementsToMembers(d.int_euler_angles, y, index);
	assignElementsToMembers(d.x_hat_mrad, y, index);
	assignElementsToMembers(d.x_hat_2l_mrad, y, index);
	assignElementsToMembers(d.x_hat_vs_mrad, y, index);
	assignElementsToMembers(d.x_hat_vs_2l_mrad, y, index);
	assignElementsToMembers(d.eta_2l_mrad, y, index);
	assignElementsToMembers(d.eta_vs_2l_mrad, y, index);
	assignElementsToMembers(d.K_hat_y_mrad, y, index);
	assignElementsToMembers(d.K_hat_y_2l_mrad, y, index);
	assignElementsToMembers(d.K_hat_y_vs_mrad, y, index);
	assignElementsToMembers(d.K_hat_y_vs_2l_mrad, y, index);
	assignElementsToMembers(d.Theta_hat_mrad, y, index);
	assignElementsToMembers(d.Theta_hat_2l_mrad, y, index);
	assignElementsToMembers(d.Theta_hat_vs_mrad, y, index);
	assignElementsToMembers(d.Theta_hat_vs_2l_mrad, y, index);
	assignElementsToMembers(d.K_hat_g_y_2l_mrad, y, index);
	assignElementsToMembers(d.K_hat_g_y_vs_2l_mrad, y, index);
}

// Function to write the observer and differentiator states into their state vector, in the order unpack reads them
void mrac_observer::pack_estimator_states(observer_integrated_state_members& o,
                                          differentiator_integrated_state_members& d, rk4_array<double, NSE>& y)
{
	int index = 0;
	assignElementsToDxdt(o.x_hat_mrao, y, index);
	assignElementsToDxdt(o.x_hat_2l_mrao, y, index);
	assignElementsToDxdt(o.x_hat_vs_mrao, y, index);
	assignElementsToDxdt(o.x_hat_vs_2l_mrao, y, index);
	assignElementsToDxdt(o.eta_2l_mrao, y, index);
	assignElementsToDxdt(o.eta_vs_2l_mrao, y, index);
	assignElementsToDxdt(o.K_hat_y_mrao, y, index);
	assignElementsToDxdt(o.K_hat_y_2l_mrao, y, index);
	assignElementsToDxdt(o.K_hat_y_vs_mrao, y, index);
	assignElementsToDxdt(o.K_hat_y_vs_2l_mrao, y, index);
	assignElementsToDxdt(o.Theta_hat_mrao, y, index);
	assignElementsToDxdt(o.Theta_hat_2l_mrao, y, index);
	assignElementsToDxdt(o.Theta_hat_vs_mrao, y, index);
	assignElementsToDxdt(o.Theta_hat_vs_2l_mrao, y, index);
	assignElementsToDxdt(o.K_hat_g_y_2l_mrao, y, index);
	assignElementsToDxdt(o.K_hat_g_y_vs_2l_mrao, y, index);
	assignElementsToDxdt(d.int_euler_angles, y, index);
	assignElementsToDxdt(d.x_hat_mrad, y, index);
	assignElementsToDxdt(d.x_hat_2l_mrad, y, index);
	assignElementsToDxdt(d.x_hat_vs_mrad, y, index);
	assignElementsToDxdt(d.x_hat_vs_2l_mrad, y, index);
	assignElementsToDxdt(d.eta_2l_mrad, y, index);
	assignElementsToDxdt(d.eta_vs_2l_mrad, y, index);
	assignElementsToDxdt(d.K_hat_y_mrad, y, index);
	assignElementsToDxdt(d.K_hat_y_2l_mrad, y, index);
	assignElementsToDxdt(d.K_hat_y_vs_mrad, y, index);
	assignElementsToDxdt(d.K_hat_y_vs_2l_mrad, y, index);
	assignElementsToDxdt(d.Theta_hat_mrad, y, index);
	assignElementsToDxdt(d.Theta_hat_2l_mrad, y, index);
	assignElementsToDxdt(d.Theta_hat_vs_mrad, y, index);
	assignElementsToDxdt(d.Theta_hat_vs_2l_mrad, y, index);
	assignElementsToDxdt(d.K_hat_g_y_2l_mrad, y, index);
	assignElementsToDxdt(d.K_hat_g_y_vs_2l_mrad, y, index);
}

// Observer and differentiator model. Unlike the controller model, the derivatives are evaluated at each Runge-Kutta
// stage from the stage states; the measurements and the control input are held over the step
void mrac_observer::estimator_model(const rk4_array<double, NSE> &y, rk4_array<double, NSE> &dy,
                                    [[maybe_unused]] const double t)
{
	// States at this stage
	rk4_array<double, NSE> y_stage = y;
	observer_integrated_state_members osm_stage;
	differentiator_integrated_state_members dsm_stage;
	unpack_estimator_states(y_stage, osm_stage, dsm_stage);

	// Derivatives at this stage
	observer_internal_members oim_stage;
	differentiator_internal_members dim_stage;
	observe_outerloop(osm_stage, oim_stage);
	differentiate_innerloop(dsm_stage, dim_stage);

	//------------ Fill up the dy for integration, in the order unpack reads the states  ------------//
	int index = 0;
	assignElementsToDxdt(oim_stage.x_hat_mrao_dot, dy, index);
	assignElementsToDxdt(oim_stage.x_hat_2l_mrao_dot, dy, index);
	assignElementsToDxdt(oim_stage.x_hat_vs_mrao_dot, dy, index);
	assignElementsToDxdt(oim_stage.x_hat_vs_2l_mrao_dot, dy, index);
	assignElementsToDxdt(oim_stage.eta_2l_mrao_dot, dy, index);
	assignElementsToDxdt(oim_stage.eta_vs_2l_mrao_dot, dy, index);
	assignElementsToDxdt(oim_stage.K_hat_y_mrao_dot, dy, index);
	assignElementsToDxdt(oim_stage.K_hat_y_2l_mrao_dot, dy, index);
	assignElementsToDxdt(oim_stage.K_hat_y_vs_mrao_dot, dy, index);
	assignElementsToDxdt(oim_stage.K_hat_y_vs_2l_mrao_dot, dy, index);
	assignElementsToDxdt(oim_stage.Theta_hat_mrao_dot, dy, index);
	assignElementsToDxdt(oim_stage.Theta_hat_2l_mrao_dot, dy, index);
	assignElementsToDxdt(oim_stage.Theta_hat_vs_mrao_dot, dy, index);
	assignElementsToDxdt(oim_stage.Theta_hat_vs_2l_mrao_dot, dy, index);
	assignElementsToDxdt(oim_stage.K_hat_g_y_2l_mrao_dot, dy, index);
	assignElementsToDxdt(oim_stage.K_hat_g_y_vs_2l_mrao_dot, dy, index);
	assignElementsToDxdt(cim.eta_rot_unwrapped, dy, index);
	assignElementsToDxdt(dim_stage.x_hat_mrad_dot, dy, index);
	assignElementsToDxdt(dim_stage.x_hat_2l_mrad_dot, dy, index);
	assignElementsToDxdt(dim_stage.x_hat_vs_mrad_dot, dy, index);
	assignElementsToDxdt(dim_stage.x_hat_vs_2l_mrad_dot, dy, index);
	assignElementsToDxdt(dim_stage.eta_2l_mrad_dot, dy, index);
	assignElementsToDxdt(dim_stage.eta_vs_2l_mrad_dot, dy, index);
	assignElementsToDxdt(dim_stage.K_hat_y_mrad_dot, dy, index);
	assignElementsToDxdt(dim_stage.K_hat_y_2l_mrad_dot, dy, index);
	assignElementsToDxdt(dim_stage.K_hat_y_vs_mrad_dot, dy, index);
	assignElementsToDxdt(dim_stage.K_hat_y_vs_2l_mrad_dot, dy, index);
	assignElementsToDxdt(dim_stage.Theta_hat_mrad_dot, dy, index);
	assignElementsToDxdt(dim_stage.Theta_hat_2l_mrad_dot, dy, index);
	assignElementsToDxdt(dim_stage.Theta_hat_vs_mrad_dot, dy, index);
	assignElementsToDxdt(dim_stage.Theta_hat_vs_2l_mrad_dot, dy, index);
	assignElementsToDxdt(dim_stage.K_hat_g_y_2l_mrad_dot, dy, index);
	assignElementsToDxdt(dim_stage.K_hat_g_y_vs_2l_mrad_dot, dy, index);
}

// Function to integrate the observers and differentiators over one controller step, in sub-steps no longer than
// ESTIMATOR_MAX_STEP so that their fastest modes stay stable at any controller rate
void mrac_observer::integrate_estimators(const double time_step)
{
	const int n_sub_steps = static_cast<int>(std::ceil(time_step / ESTIMATOR_MAX_STEP));
	const double sub_step = time_step / n_sub_steps;

	for (int k = 0; k < n_sub_steps; ++k) {
		rk4_est.do_step(boost::bind(&mrac_observer::estimator_model, this, bph::_1, bph::_2, bph::_3),
		                y_est, cim.t + k * sub_step, sub_step);
	}
}

// Model function for integration
void mrac_observer::model([[maybe_unused]] const rk4_array<double, NSI> &y, rk4_array<double, NSI> &dy, [[maybe_unused]] const double t)
{
	//------------ Fill up the dy for integration  ------------//
	int index = 0;
	cim.filter_roll_d.writeStateDerivatives(dy, index);
	cim.filter_pitch_d.writeStateDerivatives(dy, index);
	cim.filter_omega_x_d.writeStateDerivatives(dy, index);
	cim.filter_omega_y_d.writeStateDerivatives(dy, index);
	cim.filter_omega_z_d.writeStateDerivatives(dy, index);
	assignElementsToDxdt(cim.e_tran_pos, dy, index);
	assignElementsToDxdt(cim.e_tran_pos_ref, dy, index);
	assignElementsToDxdt(cim.x_tran_ref_dot, dy, index);
	assignElementsToDxdt(cim.K_hat_x_tran_dot, dy, index);
	assignElementsToDxdt(cim.K_hat_r_tran_dot, dy, index);
	assignElementsToDxdt(cim.Theta_hat_tran_dot, dy, index);
	assignElementsToDxdt(cim.e_rot_omega_ref, dy, index);
	assignElementsToDxdt(cim.e_rot_eta, dy, index);
	assignElementsToDxdt(cim.omega_rot_ref_dot, dy, index);
	assignElementsToDxdt(cim.K_hat_x_rot_dot, dy, index);
	assignElementsToDxdt(cim.K_hat_r_rot_dot, dy, index);
	assignElementsToDxdt(cim.Theta_hat_rot_dot, dy, index);

}

// Function to compute the outerloop regressor vector
void mrac_observer::compute_outer_loop_regressor()
{
    // cache the variables
    double sph = sin(cim.eta_rot(0));
    double cph = cos(cim.eta_rot(0));
    double sth = sin(cim.eta_rot(1));
    double cth = cos(cim.eta_rot(1));
    double sps = sin(cim.eta_rot(2));
    double cps = cos(cim.eta_rot(2));
    double sa = sin(cim.aero.states.alpha);
    double ca = cos(cim.aero.states.alpha);
    double sb = sin(cim.aero.states.beta);
    double cb = cos(cim.aero.states.beta);
    double v_norm_sq = cim.aero.states.v_norm_sq;

    cim.outer_loop_regressor << -v_norm_sq*(sb*(cph*sps - cps*sph*sth) - ca*cb*(sph*sps + cph*cps*sth) + cb*cps*sa*cth),
                                -v_norm_sq*(ca*cb*(cps*sph - cph*sps*sth) - sb*(cph*cps + sph*sps*sth) + cb*sa*cth*sps),
                                                                     v_norm_sq*(cb*sa*sth + sb*cth*sph + ca*cb*cph*cth),
                                -v_norm_sq*(cb*(cph*sps - cps*sph*sth) + ca*sb*(sph*sps + cph*cps*sth) - cb*cps*sa*cth),
                                 v_norm_sq*(cb*(cph*cps + sph*sps*sth) + ca*sb*(cps*sph - cph*sps*sth) + cb*sa*cth*sps),
                                                                    -v_norm_sq*(cb*sa*sth - cb*cth*sph + ca*cph*sb*cth),
                                                                   -v_norm_sq*(sa*(sph*sps + cph*cps*sth) + ca*cps*cth),
                                                                    v_norm_sq*(sa*(cps*sph - cph*sps*sth) - ca*cth*sps),
                                                                                        v_norm_sq*(ca*sth - cph*sa*cth),
                                -v_norm_sq*(sb*(cph*sps - cps*sph*sth) - ca*cb*(sph*sps + cph*cps*sth) + cb*cps*sa*cth),
                                -v_norm_sq*(ca*cb*(cps*sph - cph*sps*sth) - sb*(cph*cps + sph*sps*sth) + cb*sa*cth*sps),
                                                                     v_norm_sq*(cb*sa*sth + sb*cth*sph + ca*cb*cph*cth),
                                -v_norm_sq*(cb*(cph*sps - cps*sph*sth) + ca*sb*(sph*sps + cph*cps*sth) - cb*cps*sa*cth),
                                 v_norm_sq*(cb*(cph*cps + sph*sps*sth) + ca*sb*(cps*sph - cph*sps*sth) + cb*sa*cth*sps),
                                                                    -v_norm_sq*(cb*sa*sth - cb*cth*sph + ca*cph*sb*cth),
                                                                   -v_norm_sq*(sa*(sph*sps + cph*cps*sth) + ca*cps*cth),
                                                                    v_norm_sq*(sa*(cps*sph - cph*sps*sth) - ca*cth*sps),
                                                                                        v_norm_sq*(ca*sth - cph*sa*cth),
                                -v_norm_sq*(sb*(cph*sps - cps*sph*sth) - ca*cb*(sph*sps + cph*cps*sth) + cb*cps*sa*cth),
                                -v_norm_sq*(ca*cb*(cps*sph - cph*sps*sth) - sb*(cph*cps + sph*sps*sth) + cb*sa*cth*sps),
                                                                     v_norm_sq*(cb*sa*sth + sb*cth*sph + ca*cb*cph*cth),
                                -v_norm_sq*(cb*(cph*sps - cps*sph*sth) + ca*sb*(sph*sps + cph*cps*sth) - cb*cps*sa*cth),
                                 v_norm_sq*(cb*(cph*cps + sph*sps*sth) + ca*sb*(cps*sph - cph*sps*sth) + cb*sa*cth*sps),
                                                                    -v_norm_sq*(cb*sa*sth - cb*cth*sph + ca*cph*sb*cth),
                                                                   -v_norm_sq*(sa*(sph*sps + cph*cps*sth) + ca*cps*cth),
                                                                    v_norm_sq*(sa*(cps*sph - cph*sps*sth) - ca*cth*sps),
                                                                                        v_norm_sq*(ca*sth - cph*sa*cth);
}

// Function to compute the inner loop regressor vector
void mrac_observer::compute_innner_loop_regressor()
{
    // cache the variables
    double sa = sin(cim.aero.states.alpha);
    double ca = cos(cim.aero.states.alpha);
    double sb = sin(cim.aero.states.beta);
    double cb = cos(cim.aero.states.beta);
    double wx = cim.omega_rot(0);
    double wy = cim.omega_rot(1);
    double wz = cim.omega_rot(2);

    cim.inner_loop_regressor << wy*wz,
                                wx*wz,
                                wx*wy,
                                cim.aero.states.v_norm_sq,
                                cim.aero.states.v_norm_sq*ca,
                                cim.aero.states.v_norm_sq*sb,
                                cim.aero.states.v_norm_sq*cb,
                                cim.aero.states.v_norm_sq*sa*sb,
                                cim.aero.states.v_norm_sq*sa*cb;
}

// Function to compute the outerloop control in I
void mrac_observer::compute_translational_control_in_I()
{
	// Compute the error in the states
	cim.e_tran << cim.x_tran - csm.x_tran_ref;
	cim.e_tran_pos << cim.e_tran.head<3>();
	cim.e_tran_vel << cim.e_tran.tail<3>();

	// Compute the translational position error between the reference model and the user defined trajectory
	cim.e_tran_pos_ref << csm.x_tran_ref.head<3>() - cim.r_user;

	// Compute the reference command input [reference model - user_defined_trajectory]
	cim.r_cmd_tran << MASS * (- cip.Ki_refmod_tran * csm.e_tran_pos_ref_I		// Integral term
							  + cip.Kp_refmod_tran * cim.r_user                 // Proportional term
							  + cip.Kd_refmod_tran * cim.r_dot_user				// Derivative term
							  + cim.r_ddot_user);								// Feedforward term

	// Reference model
	cim.x_tran_ref_dot << cip.A_ref_tran * csm.x_tran_ref + cip.B_ref_tran * cim.r_cmd_tran;

	// Compute the baseline control input
	cim.mu_tran_baseline << MASS * (- cip.Kp_tran * cim.e_tran_pos				// Proportional term
									- cip.Kd_tran * cim.e_tran_vel				// Derivative term
									- cip.Ki_tran * csm.e_tran_pos_I			// Integral term
									+ cim.x_tran_ref_dot.tail<3>()				// Feedforward term
									- G * e3_basis)								// Weight inversion term
									- cim.aero.dyn.outer_loop_dynamic_inv;		// Aerodynamic inverstion term

	// Compute the augemented regressor vector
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
	if constexpr (_config_param_::USE_PROJECTION_OPERATOR)
	{
		using namespace _projection_operator_;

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

	}

	// Adaptive control law
	cim.mu_tran_adaptive << csm.K_hat_x_tran.transpose() * cim.x_tran
                            + csm.K_hat_r_tran.transpose() * cim.r_cmd_tran
                            - csm.Theta_hat_tran.transpose() * cim.augmented_outer_loop_regressor;

	// Compute the total baseline + adaptive control
	cim.mu_tran_I << cim.mu_tran_baseline + cim.mu_tran_adaptive;

}

// Compute the orientation commands and the desired total thrust
void mrac_observer::compute_u1_eta_d()
{
	// Compute the virtual forces in J (body frame), for logging
	cim.mu_tran_J << cim.R_I_J * cim.mu_tran_I;

	// Retrieve the desired yaw and yaw rate (used by forceToEuler below)
	cim.eta_rot_d(2) = ud.getUserDefinedYaw();
	cim.eta_rot_rate_d(2) = ud.getUserDefinedYawRate();

	// Compute u1 - Total Thrust, and the desired roll and pitch from the force in I and the desired yaw
	const auto command = _attitude_commands_::forceToEuler(cim.mu_tran_I,
	                                                       cim.eta_rot_d(2),
	                                                       cim.eta_rot_d(0),
	                                                       cim.eta_rot_d(1));
	cim.u(0) = command.thrust;
	cim.eta_rot_d(0) = command.roll;
	cim.eta_rot_d(1) = command.pitch;

	// Feed the desired roll and pitch to their command filters
	cim.filter_roll_d.update(cim.eta_rot_d(0));
	cim.filter_pitch_d.update(cim.eta_rot_d(1));

	// Compute the desired roll and pitch rates
	cim.eta_rot_rate_d(0) = cim.filter_roll_d.getOutput();
	cim.eta_rot_rate_d(1) = cim.filter_pitch_d.getOutput();

	// Compute the Jacobian with the current orientation
	cim.Jacobian = jacobianMatrix(cim.eta_rot(0), cim.eta_rot(1));

	// Compute the desired angular velocities
	cim.omega_rot_d << cim.Jacobian * cim.eta_rot_rate_d;
	
	// Feed the desired angular velocity to its command filters
	cim.filter_omega_x_d.update(cim.omega_rot_d(0));
	cim.filter_omega_y_d.update(cim.omega_rot_d(1));
	cim.filter_omega_z_d.update(cim.omega_rot_d(2));

	// Compute the desired angular acceleration
	cim.alpha_rot_d(0) = cim.filter_omega_x_d.getOutput();
	cim.alpha_rot_d(1) = cim.filter_omega_y_d.getOutput();
	cim.alpha_rot_d(2) = cim.filter_omega_z_d.getOutput();
}

// Compute the rotational control
void mrac_observer::compute_rotational_control()
{
	// Compute the error in the orientation [actual - desired]
	cim.e_rot_eta(0) = cim.eta_rot(0) - cim.eta_rot_d(0);
	cim.e_rot_eta(1) = cim.eta_rot(1) - cim.eta_rot_d(1);
	cim.e_rot_eta(2) = makeYawAngularErrorContinuous<double>(cim.eta_rot(2), cim.eta_rot_d(2));

	// Compute the error in the angular velocity
	cim.e_rot_omega << cim.omega_rot - csm.omega_rot_ref;

	// Compute the error between the angular velocity reference model and the desired angular velocity
	cim.e_rot_omega_ref << csm.omega_rot_ref - cim.omega_rot_d;

	// Compute the command angular velocity
	cim.omega_cmd << cip.Kp_omega_ref * cim.omega_rot_d - cip.Ki_omega_ref * csm.e_rot_omega_ref_I + cim.alpha_rot_d;

	// Compute the derivative of the reference angular velocity
	cim.omega_rot_ref_dot << cip.A_ref_rot * csm.omega_rot_ref + cip.B_ref_rot * cim.omega_cmd;

	// Baseline PID controller
	cim.tau_rot_baseline << inertia_matrix_q * ( -cip.Kp_rot * cim.e_rot_eta                                    // Proportional term
													-cip.Kd_rot * cim.e_rot_omega                               // Derivative term
												 	-cip.Ki_rot * csm.e_rot_eta_I                               // Integral term
												 	+ cim.omega_rot_ref_dot)                                    // Feedforward term
													+ cim.omega_rot.cross(inertia_matrix_q * cim.omega_rot)     // Coriolis term
													- cim.aero.dyn.inner_loop_dynamic_inv;                		// Aero inversion term

	// Compute the augmented regressor vector
	cim.augmented_inner_loop_regressor << cim.tau_rot_baseline, cim.inner_loop_regressor;

	// Cache the tranpose of the tracking error * P * B
	Eigen::Matrix<double, 1, 3> e_transpose_p_b = cim.e_rot_omega.transpose() * cip.P_rot * cip.B_rot;

	// Computing the scalar value output from the dead-zone modification modulation function
	cim.dead_zone_value_rotational = deadZoneModulationFunction(cim.e_rot_omega.transpose(),
                                                                cip.dead_zone_delta_rotational,
                                                                cip.dead_zone_e0_rotational);

	// Adaptive laws
	cim.K_hat_x_rot_dot = AdaptiveLawDeadZoneEMod(-cip.Gamma_x_rot,
                                                    cim.dead_zone_value_rotational,
                                                    cim.omega_rot,
                                                    e_transpose_p_b,
                                                    cip.sigma_x_rotational,
                                                    csm.K_hat_x_rot);

	cim.K_hat_r_rot_dot = AdaptiveLawDeadZoneEMod(-cip.Gamma_r_rot,
                                                    cim.dead_zone_value_rotational,
                                                    cim.omega_cmd,
                                                    e_transpose_p_b,
                                                    cip.sigma_r_rotational,
                                                    csm.K_hat_r_rot);

	cim.Theta_hat_rot_dot = AdaptiveLawDeadZoneEMod(-cip.Gamma_Theta_rot,
                                                    cim.dead_zone_value_rotational,
                                                    -cim.augmented_inner_loop_regressor,
                                                    e_transpose_p_b,
                                                    cip.sigma_Theta_rotational,
                                                    csm.Theta_hat_rot);	

	// Projection operator - Ball
	if constexpr (_config_param_::USE_PROJECTION_OPERATOR)
	{
		using namespace _projection_operator_;

		// Projection operator K_hat_x
		MatrixProjectionOutput<decltype(csm.K_hat_x_rot)> proj_op_output_K_hat_x_rotational = 
			_ball_::projectionMatrix(csm.K_hat_x_rot,
                                    cim.K_hat_x_rot_dot,
                                    cip.projection_x_max_x_rotational,
                                    cip.projection_epsilon_x_rotational);

		cim.K_hat_x_rot_dot = proj_op_output_K_hat_x_rotational.projected_matrix;
		cim.proj_op_activated_K_hat_x_rotational = proj_op_output_K_hat_x_rotational.projection_operator_activated;

		// Projection operator K_hat_r
		MatrixProjectionOutput<decltype(csm.K_hat_r_rot)> proj_op_output_K_hat_r_rotational = 
			_ball_::projectionMatrix(csm.K_hat_r_rot,
                                    cim.K_hat_r_rot_dot,
                                    cip.projection_x_max_r_rotational,
                                    cip.projection_epsilon_r_rotational);
						
		cim.K_hat_r_rot_dot = proj_op_output_K_hat_r_rotational.projected_matrix;
		cim.proj_op_activated_K_hat_r_rotational = proj_op_output_K_hat_r_rotational.projection_operator_activated;

		// Projection operator Theta_hat
		MatrixProjectionOutput<decltype(csm.Theta_hat_rot)> proj_op_output_Theta_hat_rotational = 
			_ball_::projectionMatrix(csm.Theta_hat_rot,
                                    cim.Theta_hat_rot_dot,
                                    cip.projection_x_max_Theta_rotational,
                                    cip.projection_epsilon_Theta_rotational);

		cim.Theta_hat_rot_dot = proj_op_output_Theta_hat_rotational.projected_matrix;
		cim.proj_op_activated_Theta_hat_rotational = proj_op_output_Theta_hat_rotational.projection_operator_activated;
	}													

	// Adaptive control law
	cim.tau_rot_adaptive << csm.K_hat_x_rot.transpose() * cim.omega_rot
												+ csm.K_hat_r_rot.transpose() * cim.omega_cmd
												- csm.Theta_hat_rot.transpose() * cim.augmented_inner_loop_regressor;			

	// Total rotational control input
	cim.tau_rot << cim.tau_rot_baseline + cim.tau_rot_adaptive;							

	// Assign the control inputs
	cim.u(1) = cim.tau_rot(0);
	cim.u(2) = cim.tau_rot(1);
	cim.u(3) = cim.tau_rot(2);												
}

// Function to compute the normalized thrusts
void mrac_observer::compute_normalized_thrusts()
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

// Function to compute the adaptive observer dynamics. The observers estimate the position and velocity from the
// measured velocity (y = C x) and the translational control input; their estimates do not enter the control law.
void mrac_observer::observe_outerloop(const observer_integrated_state_members& s, observer_internal_members& m)
{
	// Regressor vector, shared by all the observers
	m.Phi_y_mrao << cim.mu_tran_I(0),			// Translational control input in I, x
	                  cim.mu_tran_I(1),			// Translational control input in I, y
	                  cim.mu_tran_I(2),			// Translational control input in I, z
	                  -G;						// Gravitational acceleration

	// ----------------------------------------------------------------------------- MRAO
	// Measured output and output error
	m.y_measured_mrao << oip.C_observer * cim.x_tran;
	m.obs_error_mrao << m.y_measured_mrao - oip.C_observer * s.x_hat_mrao;

	// Virtual control input of the observer
	m.u_mrao << cim.mu_tran_I - s.K_hat_y_mrao.transpose() * m.y_measured_mrao
	              + s.Theta_hat_mrao.transpose() * m.Phi_y_mrao;

	// Estimated state dynamics
	m.x_hat_mrao_dot << oip.A_ref_y_observer * s.x_hat_mrao + oip.B_observer * m.u_mrao
	                      + oip.L_observer * m.obs_error_mrao;

	// Adaptive laws
	m.K_hat_y_mrao_dot << -oip.Gamma_y_observer * m.y_measured_mrao * m.obs_error_mrao.transpose();
	m.Theta_hat_mrao_dot << -oip.Gamma_Theta_observer * m.Phi_y_mrao * m.obs_error_mrao.transpose();

	// Projection operator - Ball, always on
	projectGainDerivative(s.K_hat_y_mrao, m.K_hat_y_mrao_dot,
	                      oip.projection_x_max_K_hat_y_observer, oip.projection_epsilon_K_hat_y_observer,
	                      m.proj_op_activated_K_hat_y_mrao);
	projectGainDerivative(s.Theta_hat_mrao, m.Theta_hat_mrao_dot,
	                      oip.projection_x_max_Theta_hat_observer, oip.projection_epsilon_Theta_hat_observer,
	                      m.proj_op_activated_Theta_hat_mrao);

	// ----------------------------------------------------------------------------- VARIABLE STRUCTURE MRAO
	// Measured output and output error
	m.y_measured_vs_mrao << oip.C_observer * cim.x_tran;
	m.obs_error_vs_mrao << m.y_measured_vs_mrao - oip.C_observer * s.x_hat_vs_mrao;

	// Regressor vector
	m.Phi_y_vs_mrao << m.Phi_y_mrao;

	// Variable structure term: rho, Eq. (38), and beta along the output error, Eq. (40)
	m.rho_vs_mrao = oip.lambda_bar_observer * oip.theta_bar_observer * m.Phi_y_vs_mrao.norm();
	const double error_norm_vs_mrao = m.obs_error_vs_mrao.norm();
	if (error_norm_vs_mrao <= 1e-6) {
		m.beta_vs_mrao.setZero();
	} else {
		m.beta_vs_mrao = 0.01 * m.rho_vs_mrao * (m.obs_error_vs_mrao / error_norm_vs_mrao);
	}

	// Virtual control input of the observer
	m.u_vs_mrao << cim.mu_tran_I - s.K_hat_y_vs_mrao.transpose() * m.y_measured_vs_mrao
	                 + s.Theta_hat_vs_mrao.transpose() * m.Phi_y_vs_mrao
	                 + m.beta_vs_mrao;

	// Estimated state dynamics
	m.x_hat_vs_mrao_dot << oip.A_ref_y_observer * s.x_hat_vs_mrao + oip.B_observer * m.u_vs_mrao
	                         + oip.L_observer * m.obs_error_vs_mrao;

	// Adaptive laws
	m.K_hat_y_vs_mrao_dot << -oip.Gamma_y_observer * m.y_measured_vs_mrao * m.obs_error_vs_mrao.transpose();
	m.Theta_hat_vs_mrao_dot << -oip.Gamma_Theta_observer * m.Phi_y_vs_mrao * m.obs_error_vs_mrao.transpose();

	// Projection operator - Ball, always on
	projectGainDerivative(s.K_hat_y_vs_mrao, m.K_hat_y_vs_mrao_dot,
	                      oip.projection_x_max_K_hat_y_observer, oip.projection_epsilon_K_hat_y_observer,
	                      m.proj_op_activated_K_hat_y_vs_mrao);
	projectGainDerivative(s.Theta_hat_vs_mrao, m.Theta_hat_vs_mrao_dot,
	                      oip.projection_x_max_Theta_hat_observer, oip.projection_epsilon_Theta_hat_observer,
	                      m.proj_op_activated_Theta_hat_vs_mrao);

	// ----------------------------------------------------------------------------- 2L MRAO
	// Measured output and output error
	m.y_measured_2l_mrao << oip.C_observer * cim.x_tran;
	m.obs_error_2l_mrao << m.y_measured_2l_mrao - oip.C_observer * s.x_hat_2l_mrao;

	// Transient error
	m.nu_2l_mrao << cim.x_tran - s.x_hat_2l_mrao - s.eta_2l_mrao;

	// Regressor vector
	m.Phi_y_2l_mrao << m.Phi_y_mrao;

	// Virtual control input of the observer
	m.u_2l_mrao << cim.mu_tran_I - s.K_hat_y_2l_mrao.transpose() * m.y_measured_2l_mrao
	                 + s.Theta_hat_2l_mrao.transpose() * m.Phi_y_2l_mrao
	                 - s.K_hat_g_y_2l_mrao.transpose() * m.obs_error_2l_mrao;

	// Estimated state dynamics and transient error model
	m.x_hat_2l_mrao_dot << oip.A_ref_y_observer * s.x_hat_2l_mrao + oip.B_observer * m.u_2l_mrao
	                         + oip.L_observer * oip.C_observer * m.nu_2l_mrao;
	m.eta_2l_mrao_dot << oip.A_tran_y_observer * s.eta_2l_mrao;

	// Adaptive laws
	m.K_hat_y_2l_mrao_dot << -oip.Gamma_y_observer * m.y_measured_2l_mrao
	                           * m.nu_2l_mrao.transpose() * oip.C_observer.transpose();
	m.Theta_hat_2l_mrao_dot << -oip.Gamma_Theta_observer * m.Phi_y_2l_mrao
	                             * m.nu_2l_mrao.transpose() * oip.C_observer.transpose();
	m.K_hat_g_y_2l_mrao_dot << -oip.Gamma_g_y_observer * m.obs_error_2l_mrao
	                             * m.nu_2l_mrao.transpose() * oip.C_observer.transpose();

	// Projection operator - Ball, always on
	projectGainDerivative(s.K_hat_y_2l_mrao, m.K_hat_y_2l_mrao_dot,
	                      oip.projection_x_max_K_hat_y_observer, oip.projection_epsilon_K_hat_y_observer,
	                      m.proj_op_activated_K_hat_y_2l_mrao);
	projectGainDerivative(s.Theta_hat_2l_mrao, m.Theta_hat_2l_mrao_dot,
	                      oip.projection_x_max_Theta_hat_observer, oip.projection_epsilon_Theta_hat_observer,
	                      m.proj_op_activated_Theta_hat_2l_mrao);
	projectGainDerivative(s.K_hat_g_y_2l_mrao, m.K_hat_g_y_2l_mrao_dot,
	                      oip.projection_x_max_K_hat_g_y_observer, oip.projection_epsilon_K_hat_g_y_observer,
	                      m.proj_op_activated_K_hat_g_y_2l_mrao);

	// ----------------------------------------------------------------------------- VARIABLE STRUCTURE 2L MRAO
	// Measured output and output error
	m.y_measured_vs_2l_mrao << oip.C_observer * cim.x_tran;
	m.obs_error_vs_2l_mrao << m.y_measured_vs_2l_mrao - oip.C_observer * s.x_hat_vs_2l_mrao;

	// Transient error
	m.nu_vs_2l_mrao << cim.x_tran - s.x_hat_vs_2l_mrao - s.eta_vs_2l_mrao;

	// Regressor vector
	m.Phi_y_vs_2l_mrao << m.Phi_y_mrao;

	// Variable structure term: rho, Eq. (38), and beta along the output error, Eq. (40)
	m.rho_vs_2l_mrao = oip.lambda_bar_observer * oip.theta_bar_observer * m.Phi_y_vs_2l_mrao.norm();
	const double error_norm_vs_2l_mrao = m.obs_error_vs_2l_mrao.norm();
	if (error_norm_vs_2l_mrao <= 1e-6) {
		m.beta_vs_2l_mrao.setZero();
	} else {
		m.beta_vs_2l_mrao = 0.01 * m.rho_vs_2l_mrao * (m.obs_error_vs_2l_mrao / error_norm_vs_2l_mrao);
	}

	// Virtual control input of the observer
	m.u_vs_2l_mrao << cim.mu_tran_I - s.K_hat_y_vs_2l_mrao.transpose() * m.y_measured_vs_2l_mrao
	                    + s.Theta_hat_vs_2l_mrao.transpose() * m.Phi_y_vs_2l_mrao
	                    - s.K_hat_g_y_vs_2l_mrao.transpose() * m.obs_error_vs_2l_mrao
	                    + m.beta_vs_2l_mrao;

	// Estimated state dynamics and transient error model
	m.x_hat_vs_2l_mrao_dot << oip.A_ref_y_observer * s.x_hat_vs_2l_mrao + oip.B_observer * m.u_vs_2l_mrao
	                            + oip.L_observer * oip.C_observer * m.nu_vs_2l_mrao;
	m.eta_vs_2l_mrao_dot << oip.A_tran_y_observer * s.eta_vs_2l_mrao;

	// Adaptive laws
	m.K_hat_y_vs_2l_mrao_dot << -oip.Gamma_y_observer * m.y_measured_vs_2l_mrao
	                              * m.nu_vs_2l_mrao.transpose() * oip.C_observer.transpose();
	m.Theta_hat_vs_2l_mrao_dot << -oip.Gamma_Theta_observer * m.Phi_y_vs_2l_mrao
	                                * m.nu_vs_2l_mrao.transpose() * oip.C_observer.transpose();
	m.K_hat_g_y_vs_2l_mrao_dot << -oip.Gamma_g_y_observer * m.obs_error_vs_2l_mrao
	                                * m.nu_vs_2l_mrao.transpose() * oip.C_observer.transpose();

	// Projection operator - Ball, always on
	projectGainDerivative(s.K_hat_y_vs_2l_mrao, m.K_hat_y_vs_2l_mrao_dot,
	                      oip.projection_x_max_K_hat_y_observer, oip.projection_epsilon_K_hat_y_observer,
	                      m.proj_op_activated_K_hat_y_vs_2l_mrao);
	projectGainDerivative(s.Theta_hat_vs_2l_mrao, m.Theta_hat_vs_2l_mrao_dot,
	                      oip.projection_x_max_Theta_hat_observer, oip.projection_epsilon_Theta_hat_observer,
	                      m.proj_op_activated_Theta_hat_vs_2l_mrao);
	projectGainDerivative(s.K_hat_g_y_vs_2l_mrao, m.K_hat_g_y_vs_2l_mrao_dot,
	                      oip.projection_x_max_K_hat_g_y_observer, oip.projection_epsilon_K_hat_g_y_observer,
	                      m.proj_op_activated_K_hat_g_y_vs_2l_mrao);
}

// Function to compute the adaptive differentiator dynamics. The differentiators estimate z = [int eta; eta] from the
// measured output y = C z, so that the derivative of the estimate gives the Euler angle rates; their estimates do not
// enter the control law.
void mrac_observer::differentiate_innerloop(const differentiator_integrated_state_members& s,
                                            differentiator_internal_members& m)
{
	// Measured states [int eta; eta], shared by all the differentiators
	m.z_measured_mrad << s.int_euler_angles, cim.eta_rot_unwrapped;

	// Regressor vector, shared by all the differentiators: the measured signal itself
	m.Phi_y_mrad << cim.eta_rot_unwrapped;

	// ----------------------------------------------------------------------------- MRAD
	// Measured output and output error
	m.y_measured_mrad << dip.C_diff * m.z_measured_mrad;
	m.obs_error_mrad << m.y_measured_mrad - dip.C_diff * s.x_hat_mrad;

	// Virtual control input of the differentiator
	m.u_mrad << cim.eta_rot_unwrapped - s.K_hat_y_mrad.transpose() * m.y_measured_mrad
	              + s.Theta_hat_mrad.transpose() * m.Phi_y_mrad;

	// Estimated state dynamics
	m.x_hat_mrad_dot << dip.A_ref_y_diff * s.x_hat_mrad + dip.B_diff * m.u_mrad
	                      + dip.L_diff * m.obs_error_mrad;

	// Adaptive laws
	m.K_hat_y_mrad_dot << -dip.Gamma_y_diff * m.y_measured_mrad * m.obs_error_mrad.transpose();
	m.Theta_hat_mrad_dot << -dip.Gamma_Theta_diff * m.Phi_y_mrad * m.obs_error_mrad.transpose();

	// Projection operator - Ball, always on
	projectGainDerivative(s.K_hat_y_mrad, m.K_hat_y_mrad_dot,
	                      dip.projection_x_max_K_hat_y_diff, dip.projection_epsilon_K_hat_y_diff,
	                      m.proj_op_activated_K_hat_y_mrad);
	projectGainDerivative(s.Theta_hat_mrad, m.Theta_hat_mrad_dot,
	                      dip.projection_x_max_Theta_hat_diff, dip.projection_epsilon_Theta_hat_diff,
	                      m.proj_op_activated_Theta_hat_mrad);

	// ----------------------------------------------------------------------------- VARIABLE STRUCTURE MRAD
	// Measured states, measured output and output error
	m.z_measured_vs_mrad << m.z_measured_mrad;
	m.y_measured_vs_mrad << dip.C_diff * m.z_measured_vs_mrad;
	m.obs_error_vs_mrad << m.y_measured_vs_mrad - dip.C_diff * s.x_hat_vs_mrad;

	// Regressor vector
	m.Phi_y_vs_mrad << m.Phi_y_mrad;

	// Variable structure term: rho, Eq. (38), and beta along the output error, Eq. (40)
	m.rho_vs_mrad = dip.lambda_bar_diff * dip.theta_bar_diff * m.Phi_y_vs_mrad.norm();
	const double error_norm_vs_mrad = m.obs_error_vs_mrad.norm();
	if (error_norm_vs_mrad <= 1e-6) {
		m.beta_vs_mrad.setZero();
	} else {
		m.beta_vs_mrad = 0.002 * m.rho_vs_mrad * (m.obs_error_vs_mrad / error_norm_vs_mrad);
	}

	// Virtual control input of the differentiator
	m.u_vs_mrad << cim.eta_rot_unwrapped - s.K_hat_y_vs_mrad.transpose() * m.y_measured_vs_mrad
	                 + s.Theta_hat_vs_mrad.transpose() * m.Phi_y_vs_mrad
	                 + m.beta_vs_mrad;

	// Estimated state dynamics
	m.x_hat_vs_mrad_dot << dip.A_ref_y_diff * s.x_hat_vs_mrad + dip.B_diff * m.u_vs_mrad
	                         + dip.L_diff * m.obs_error_vs_mrad;

	// Adaptive laws
	m.K_hat_y_vs_mrad_dot << -dip.Gamma_y_diff * m.y_measured_vs_mrad * m.obs_error_vs_mrad.transpose();
	m.Theta_hat_vs_mrad_dot << -dip.Gamma_Theta_diff * m.Phi_y_vs_mrad * m.obs_error_vs_mrad.transpose();

	// Projection operator - Ball, always on
	projectGainDerivative(s.K_hat_y_vs_mrad, m.K_hat_y_vs_mrad_dot,
	                      dip.projection_x_max_K_hat_y_diff, dip.projection_epsilon_K_hat_y_diff,
	                      m.proj_op_activated_K_hat_y_vs_mrad);
	projectGainDerivative(s.Theta_hat_vs_mrad, m.Theta_hat_vs_mrad_dot,
	                      dip.projection_x_max_Theta_hat_diff, dip.projection_epsilon_Theta_hat_diff,
	                      m.proj_op_activated_Theta_hat_vs_mrad);

	// ----------------------------------------------------------------------------- 2L MRAD
	// Measured states, measured output and output error
	m.z_measured_2l_mrad << m.z_measured_mrad;
	m.y_measured_2l_mrad << dip.C_diff * m.z_measured_2l_mrad;
	m.obs_error_2l_mrad << m.y_measured_2l_mrad - dip.C_diff * s.x_hat_2l_mrad;

	// Transient error
	m.nu_2l_mrad << m.z_measured_2l_mrad - s.x_hat_2l_mrad - s.eta_2l_mrad;

	// Regressor vector
	m.Phi_y_2l_mrad << m.Phi_y_mrad;

	// Virtual control input of the differentiator
	m.u_2l_mrad << cim.eta_rot_unwrapped - s.K_hat_y_2l_mrad.transpose() * m.y_measured_2l_mrad
	                 + s.Theta_hat_2l_mrad.transpose() * m.Phi_y_2l_mrad
	                 - s.K_hat_g_y_2l_mrad.transpose() * m.obs_error_2l_mrad;

	// Estimated state dynamics and transient error model
	m.x_hat_2l_mrad_dot << dip.A_ref_y_diff * s.x_hat_2l_mrad + dip.B_diff * m.u_2l_mrad
	                         + dip.L_diff * dip.C_diff * m.nu_2l_mrad;
	m.eta_2l_mrad_dot << dip.A_tran_y_diff * s.eta_2l_mrad;

	// Adaptive laws
	m.K_hat_y_2l_mrad_dot << -dip.Gamma_y_diff * m.y_measured_2l_mrad
	                           * m.nu_2l_mrad.transpose() * dip.C_diff.transpose();
	m.Theta_hat_2l_mrad_dot << -dip.Gamma_Theta_diff * m.Phi_y_2l_mrad
	                             * m.nu_2l_mrad.transpose() * dip.C_diff.transpose();
	m.K_hat_g_y_2l_mrad_dot << -dip.Gamma_g_y_diff * m.obs_error_2l_mrad
	                             * m.nu_2l_mrad.transpose() * dip.C_diff.transpose();

	// Projection operator - Ball, always on
	projectGainDerivative(s.K_hat_y_2l_mrad, m.K_hat_y_2l_mrad_dot,
	                      dip.projection_x_max_K_hat_y_diff, dip.projection_epsilon_K_hat_y_diff,
	                      m.proj_op_activated_K_hat_y_2l_mrad);
	projectGainDerivative(s.Theta_hat_2l_mrad, m.Theta_hat_2l_mrad_dot,
	                      dip.projection_x_max_Theta_hat_diff, dip.projection_epsilon_Theta_hat_diff,
	                      m.proj_op_activated_Theta_hat_2l_mrad);
	projectGainDerivative(s.K_hat_g_y_2l_mrad, m.K_hat_g_y_2l_mrad_dot,
	                      dip.projection_x_max_K_hat_g_y_diff, dip.projection_epsilon_K_hat_g_y_diff,
	                      m.proj_op_activated_K_hat_g_y_2l_mrad);

	// ----------------------------------------------------------------------------- VARIABLE STRUCTURE 2L MRAD
	// Measured states, measured output and output error
	m.z_measured_vs_2l_mrad << m.z_measured_mrad;
	m.y_measured_vs_2l_mrad << dip.C_diff * m.z_measured_vs_2l_mrad;
	m.obs_error_vs_2l_mrad << m.y_measured_vs_2l_mrad - dip.C_diff * s.x_hat_vs_2l_mrad;

	// Transient error
	m.nu_vs_2l_mrad << m.z_measured_vs_2l_mrad - s.x_hat_vs_2l_mrad - s.eta_vs_2l_mrad;

	// Regressor vector
	m.Phi_y_vs_2l_mrad << m.Phi_y_mrad;

	// Variable structure term: rho, Eq. (38), and beta along the output transient error, Eq. (40)
	m.rho_vs_2l_mrad = dip.lambda_bar_diff * dip.theta_bar_diff * m.Phi_y_vs_2l_mrad.norm();
	const Vector3d nu_y_vs_2l_mrad = dip.C_diff * m.nu_vs_2l_mrad;
	const double nu_y_norm_vs_2l_mrad = nu_y_vs_2l_mrad.norm();
	if (nu_y_norm_vs_2l_mrad <= 1e-6) {
		m.beta_vs_2l_mrad.setZero();
	} else {
		m.beta_vs_2l_mrad = 0.002 * m.rho_vs_2l_mrad * (nu_y_vs_2l_mrad / nu_y_norm_vs_2l_mrad);
	}

	// Virtual control input of the differentiator
	m.u_vs_2l_mrad << cim.eta_rot_unwrapped - s.K_hat_y_vs_2l_mrad.transpose() * m.y_measured_vs_2l_mrad
	                    + s.Theta_hat_vs_2l_mrad.transpose() * m.Phi_y_vs_2l_mrad
	                    - s.K_hat_g_y_vs_2l_mrad.transpose() * m.obs_error_vs_2l_mrad
	                    + m.beta_vs_2l_mrad;

	// Estimated state dynamics and transient error model
	m.x_hat_vs_2l_mrad_dot << dip.A_ref_y_diff * s.x_hat_vs_2l_mrad + dip.B_diff * m.u_vs_2l_mrad
	                            + dip.L_diff * dip.C_diff * m.nu_vs_2l_mrad;
	m.eta_vs_2l_mrad_dot << dip.A_tran_y_diff * s.eta_vs_2l_mrad;

	// Adaptive laws
	m.K_hat_y_vs_2l_mrad_dot << -dip.Gamma_y_diff * m.y_measured_vs_2l_mrad
	                              * m.nu_vs_2l_mrad.transpose() * dip.C_diff.transpose();
	m.Theta_hat_vs_2l_mrad_dot << -dip.Gamma_Theta_diff * m.Phi_y_vs_2l_mrad
	                                * m.nu_vs_2l_mrad.transpose() * dip.C_diff.transpose();
	m.K_hat_g_y_vs_2l_mrad_dot << -dip.Gamma_g_y_diff * m.obs_error_vs_2l_mrad
	                                * m.nu_vs_2l_mrad.transpose() * dip.C_diff.transpose();

	// Projection operator - Ball, always on
	projectGainDerivative(s.K_hat_y_vs_2l_mrad, m.K_hat_y_vs_2l_mrad_dot,
	                      dip.projection_x_max_K_hat_y_diff, dip.projection_epsilon_K_hat_y_diff,
	                      m.proj_op_activated_K_hat_y_vs_2l_mrad);
	projectGainDerivative(s.Theta_hat_vs_2l_mrad, m.Theta_hat_vs_2l_mrad_dot,
	                      dip.projection_x_max_Theta_hat_diff, dip.projection_epsilon_Theta_hat_diff,
	                      m.proj_op_activated_Theta_hat_vs_2l_mrad);
	projectGainDerivative(s.K_hat_g_y_vs_2l_mrad, m.K_hat_g_y_vs_2l_mrad_dot,
	                      dip.projection_x_max_K_hat_g_y_diff, dip.projection_epsilon_K_hat_g_y_diff,
	                      m.proj_op_activated_K_hat_g_y_vs_2l_mrad);
}

// Function to unwrap the yaw angle incrementally: each step adds the wrapped increment to the previous unwrapped yaw
double mrac_observer::unwrapPsiSimple(double psi_wrapped, SimplePsiUnwrapState &state)
{
	// First sample: pass it through
	if (!state.initialized) {
		state.prevUnwrapped = psi_wrapped;
		state.initialized = true;
		return psi_wrapped;
	}

	// Bring the increment into [-pi, pi]
	double dp = psi_wrapped - state.prevUnwrapped;
	if (dp > M_PI) {
		dp -= 2.0 * M_PI;
	} else if (dp < -M_PI) {
		dp += 2.0 * M_PI;
	}

	state.prevUnwrapped += dp;
	return state.prevUnwrapped;
}

// Function to print to terminal during runtime
void mrac_observer::debug2terminal()
{
	// FLIGHTSTACK_INFO_THROTTLE(MsgSource::CONTROL, 1000, "Execution Time:", cim.alg_duration); 	
}

// Function that is called in control.cpp
void mrac_observer::run(const double time_step_rk4_) {

	// Process the dynamics --------------------------------------------------------
	// 1. Compute the aerodynamics 
	cim.aero.dyn = compute_aero_forces_moments(cim.aero.states, cim.aero.coeff, cim.R_J_I, cim.R_W_J);

	// 2. Compute the regressor vector for the outer loop
	compute_outer_loop_regressor();

	// 3. Compute the translational control input
	compute_translational_control_in_I();

	// 4. Compute the thrust needed and the desired angles
	compute_u1_eta_d();
   
	// 5. Compute the regressor vector for the inner loop
	compute_innner_loop_regressor();
	
	// 6. Compute the rotational control input
	compute_rotational_control();

	// 7. Compute the normalized thrust - Final Step
	compute_normalized_thrusts();

	// 8. Do the integration of the controller
	rk54.do_step(boost::bind(&mrac_observer::model, this, bph::_1, bph::_2, bph::_3),
							y, cim.t, time_step_rk4_);

	// 9. Compute the observer and differentiator dynamics at the start of the step, for logging
	observe_outerloop(osm, oim);
	differentiate_innerloop(dsm, dim);

	// 10. Integrate the observers and differentiators
	integrate_estimators(time_step_rk4_);
	
	// Capture the time after the execution of the controller
	cim.alg_end_time = std::chrono::high_resolution_clock::now();
	
	// Calculate the duration of the execution 
	cim.alg_duration = std::chrono::duration_cast<std::chrono::microseconds>(
													cim.alg_end_time - cim.alg_start_time).count();

	// 11. Log the Data after all the calculataions
	logger.logLogData();

	// optional debug
	debug2terminal();
}

// Implementing getter functions from controller_base
float mrac_observer::get_t1() const {
	return control_input(0);
}

float mrac_observer::get_t2() const {
	return control_input(1);
}

float mrac_observer::get_t3() const {
	return control_input(2);
}

float mrac_observer::get_t4() const {
	return control_input(3);
}

float mrac_observer::get_t5() const {
	return control_input(4);
}

float mrac_observer::get_t6() const {
	return control_input(5);
}

float mrac_observer::get_t7() const {
	return control_input(6);
}

float mrac_observer::get_t8() const {
	return control_input(7);
}

    
}   // namespace _mrac_observer_
}   // namespace _qrbp_