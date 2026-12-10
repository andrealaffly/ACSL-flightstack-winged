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
 * File:        MRAC_GEOMETRIC_2L_TD.cpp
 * Author:      Giri Mugundan Kumar
 * Date:        December 06, 2026
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 * 
 * Description: Two-layer MRAC with SO(3) for the medium quadrotor. Inherts the
 *              class controller_base for the basic functionality that 
 *              is to be used for all control algorithms.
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

#include "MRAC_GEOMETRIC_2L_TD.hpp"
#include "control_law_helpers.hpp"     // Shared control law helpers

namespace _quadm_{
namespace _mrac_geometric_2l_{

// Concstructor - Take care to initilaize the logger
mrac_geometric_2l::mrac_geometric_2l(flight_params* p, const std::string & controller_log_dir_) : 
						                   controller_base(p), ud(p), logger(&cim, &csm, &control_input, controller_log_dir_) {

	// Reading in the paramters
	read_params("./src/acsl_flight/params/control_algorithms/quadm/MRAC_GEOMETRIC_2L/gains_MRAC_GEOMETRIC_2L.json");

	// Initial Conditions 
	init();
	
}

// Destructor 
mrac_geometric_2l::~mrac_geometric_2l() {
	// Destructor implementation
}

// Incrementally unwrap yaw by removing ±2*pi jumps in the difference.
double mrac_geometric_2l::unwrapPsiSimple(double psi_wrapped, ::_quadm_::_mrac_geometric_2l_::SimplePsiUnwrapState &state)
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
void mrac_geometric_2l::read_params(const std::string& jsonFile) {
	
	// Read the parameter document with file-specific diagnostics.
	const nlohmann::json j = _configuration_::readFile(jsonFile);

  // Controller matrices ----------------------------------------------------------------------------------------------
  // Select the position and attitude reference architecture during construction.
  try {
    cip.generator = _hybrid_mrac_::readGeneratorParameters(j.at("ATTITUDE_GENERATOR"));
    cip.rotation = _hybrid_mrac_::readControllerParameters<5>(j, inertia_matrix_q, true);
    if (cip.rotation.two_layer) {
      cip.translation = _hybrid_mrac_::readTranslationParameters<3>(j.at("TWO_LAYER_TRANSLATIONAL"), MASS);
    }
  } catch (const std::exception& error) {
    FLIGHTSTACK_FATAL(MsgSource::CONTROL, error.what());
    throw;
  }



}

// Implementing virtual functions from controller_base
void mrac_geometric_2l::init() {



  // First evaluation initializes the mission reference and each selected MRAC model.
  csm.generator = _hybrid_mrac_::GeneratorState{};
  csm.rotation = _hybrid_mrac_::State<5>{};
  csm.translation = _hybrid_mrac_::TranslationState<3>{};
}


// Function to update all the states
void mrac_geometric_2l::update(double time,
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


}








// Function to compute the outerloop control in I
void mrac_geometric_2l::compute_translational_control_in_I()
{
  Matrix<double, 3, 1> phi;
  // Body drag uses body velocity; Rji maps its compensation and adaptive multiplier to/from inertial.
  const Vector3d body_velocity = cim.Rij * cim.x_tran_vel;
  phi = -0.5 * body_velocity.norm() * body_velocity;
  cim.translation = _hybrid_mrac_::evaluateTranslation(cip.translation, csm.translation, cim.x_tran,
                  cim.r_user, cim.r_dot_user, cim.r_ddot_user, G * e3_basis, cim.Rji, phi, Vector3d::Zero());
  cim.e_tran = cim.translation.e;
  cim.e_tran_pos = cim.e_tran.head<3>();
  cim.e_tran_vel = cim.e_tran.tail<3>();
  cim.e_tran_pos_ref = csm.translation.x_m.head<3>() - cim.r_user;
  cim.x_tran_ref_dot = cim.translation.x_m_dot;
  cim.r_cmd_tran = cim.translation.r;
  cim.mu_tran_I = cim.translation.force;
  cim.mu_tran_baseline = cim.translation.nominal_force;
  cim.mu_tran_adaptive = cim.mu_tran_I - cim.mu_tran_baseline;
}

// Compute the orientation commands and the desired total thrust
void mrac_geometric_2l::compute_u1_R_d()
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
void mrac_geometric_2l::compute_rotational_control()
{
  Matrix<double, 5, 1> phi;
  // Independent body-rate products occupy the first five regressor entries.
  phi.head<5>() = _hybrid_mrac_::gyroscopicRegressor(cim.omega);
  cim.rotation = _hybrid_mrac_::evaluate(cip.rotation, csm.rotation, cim.Rji, cim.omega,
                                        cim.R_d, cim.omega_d, cim.alpha_d, phi, Vector3d::Zero());
  cim.tau_rot_baseline = cim.rotation.nominal_torque;
  cim.tau_rot = cim.rotation.torque;
  // Baseline/adaptive split is diagnostic; the allocator receives the full MRAC torque.
  cim.tau_rot_adaptive = cim.tau_rot - cim.tau_rot_baseline;
  cim.u.tail<3>() = cim.tau_rot;
}

// Function to compute the normalized thrusts
void mrac_geometric_2l::compute_normalized_thrusts()
{
	// Compute the individual thrusts in Newtons
  cim.Thrust << mixer_matrix_quadm * cim.u;

	// Saturate each element of the Thrust vector between MIN_THRUST and MAX_THRUST
	cim.Sat_Thrust = (cim.Thrust.cwiseMin(MAX_THRUST).cwiseMax(MIN_THRUST));

	// Compute the final control inputs
	control_input(0) = evaluatePolynomial(thrust_polynomial_coeff_quadm, cim.Sat_Thrust(0));
	control_input(1) = evaluatePolynomial(thrust_polynomial_coeff_quadm, cim.Sat_Thrust(1));
	control_input(2) = evaluatePolynomial(thrust_polynomial_coeff_quadm, cim.Sat_Thrust(2));
	control_input(3) = evaluatePolynomial(thrust_polynomial_coeff_quadm, cim.Sat_Thrust(3));
}

// Function that is called in control.cpp
void mrac_geometric_2l::run(const double time_step_rk4_) {
  // Advance each initialized kernel once using its previous sample, then evaluate current commands.
  if (csm.generator.initialized) {
    _hybrid_mrac_::advanceGenerator(csm.generator, cim.generator, time_step_rk4_);
  }
  if (csm.translation.initialized) {
    _hybrid_mrac_::advanceTranslation(csm.translation, cim.translation, time_step_rk4_);
  }

  // Advance the preceding sample once before computing the current torque.
  if (csm.rotation.initialized) {
    _hybrid_mrac_::advance(csm.rotation, cim.rotation, time_step_rk4_);
  }


	// Process the dynamics --------------------------------------------------------
	// 1. Compute the aerodynamics 
	
  // 2. Compute the translational control input
  compute_translational_control_in_I();


  // 4. Compute the thrust needed and the desired rotaion matrix
  compute_u1_R_d();

  // 5. Compute the rotational control input
  compute_rotational_control();

  // 6. Compute the normalized thrust - Final Step
  compute_normalized_thrusts();


  // Capture the time after the execution of the controller
  cim.alg_end_time = std::chrono::high_resolution_clock::now();

  // Calculate the duration of the execution 
  cim.alg_duration = std::chrono::duration_cast<std::chrono::microseconds>(
                          cim.alg_end_time - cim.alg_start_time).count();

	// 9. Log the Data after all the calculataions
	logger.logLogData();
}

// Implementing getter functions from controller_base
float mrac_geometric_2l::get_t1() const {
	return control_input(0);
}

float mrac_geometric_2l::get_t2() const {
	return control_input(1);
}

float mrac_geometric_2l::get_t3() const {
	return control_input(2);
}

float mrac_geometric_2l::get_t4() const {
	return control_input(3);
}

float mrac_geometric_2l::get_t5() const {
	return control_input(4);
}

float mrac_geometric_2l::get_t6() const {
	return control_input(5);
}

float mrac_geometric_2l::get_t7() const {
	return control_input(6);
}

float mrac_geometric_2l::get_t8() const {
	return control_input(7);
}

} // namesapce _mrac_geometric_2l_
} // namespace _qrbp_