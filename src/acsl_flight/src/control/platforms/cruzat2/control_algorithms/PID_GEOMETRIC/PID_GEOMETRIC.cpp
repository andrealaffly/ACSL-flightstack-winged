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
 * File:        PID_GEOMETRIC.cpp
 * Author:      Xavier Casanova, Giri Mugundan Kumar
 * Date:        December 19, 2026
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 * 
 * Description: PID with SO(3) for the Cruza T2 tiltrotor. Inherts the
 *              class controller_base for the basic functionality that 
 *              is to be used for all control algorithms.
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

#include "PID_GEOMETRIC.hpp"
#include "control_law_helpers.hpp"     // Shared control law helpers

namespace _cruzat2_{
namespace _pid_geometric_{

// Concstructor - Take care to initilaize the logger
pid_geometric::pid_geometric(flight_params* p, const std::string & controller_log_dir_) : 
						                   controller_base(p), ud(p), logger(&cip, &cim, &csm, &control_input, &servo_input, controller_log_dir_) {

	// Reading in the paramters
	read_params("./src/acsl_flight/params/control_algorithms/cruzat2/PID_GEOMETRIC/gains_PID_GEOMETRIC.json");

	// Check the gain conditions this controller relies on, before init() uses them
	validateGains();

	// Initial Conditions 
	init();
	
}

// Destructor 
pid_geometric::~pid_geometric() {
	// Destructor implementation
}

// Implementing virtual functions from controller_base
void pid_geometric::read_params(const std::string& jsonFile) {
	
	// Create the file stream
	std::ifstream file(jsonFile);
	nlohmann::json j;
	file >> j;

  // Controller matrices ----------------------------------------------------------------------------------------------
  // Translational parameters
  cip.Kp_tran = jsonToScaledMatrix<double, 3, 3>(j["TRANSLATIONAL"]["KP_translational"]);
  cip.Ki_tran = jsonToScaledMatrix<double, 3, 3>(j["TRANSLATIONAL"]["KI_translational"]);
  cip.Kd_tran = jsonToScaledMatrix<double, 3, 3>(j["TRANSLATIONAL"]["KD_translational"]);

  // Rotational parameters
  cip.Kp_att = jsonToScaledMatrix<double, 3, 3>(j["ROTATIONAL"]["KP_rotational"]);
  cip.Ki_att = jsonToScaledMatrix<double, 3, 3>(j["ROTATIONAL"]["KI_rotational"]);
  cip.Kd_att = jsonToScaledMatrix<double, 3, 3>(j["ROTATIONAL"]["KD_rotational"]);
  cip.Ka_att = jsonToScaledMatrix<double, 3, 1>(j["ROTATIONAL"]["Ka_rotational"]);

  // Differentiator matrices
  cip.A_filter_mu = jsonToScaledMatrix<double, 3, 3>(j["FILTERS"]["A_filter_mu"]);
  cip.B_filter_mu = jsonToScaledMatrix<double, 3, 1>(j["FILTERS"]["B_filter_mu"]);
  cip.C_filter_mu = jsonToScaledMatrix<double, 1, 3>(j["FILTERS"]["C_filter_mu"]);

}

// Implementing virtual functions from controller_base
void pid_geometric::init() {

  // Set the inital conditions
  y.fill(0.0);
  dy.fill(0.0);

  // Command filters
  cim.filter_mu_x.setMatrices(cip.A_filter_mu, cip.B_filter_mu, cip.C_filter_mu);
  cim.filter_mu_y.setMatrices(cip.A_filter_mu, cip.B_filter_mu, cip.C_filter_mu);
  cim.filter_mu_z.setMatrices(cip.A_filter_mu, cip.B_filter_mu, cip.C_filter_mu);

}

/*
  Check the gain conditions this controller relies on. Runs once at startup, before the control loop.
  Every failed condition is reported, then the flight stack stops.
*/
void pid_geometric::validateGains() const
{
  using namespace _gain_checks_;
  const MsgSource source = MsgSource::CONTROL;
  // Failure message prefix, printed before each failed gain condition
  const std::string failed = "PID_GEOMETRIC gain check failed:";
  bool all_passed = true;

  // Translational loop
  all_passed &= FLIGHTSTACK_REQUIRE(source, isRouthStable(cip.Kp_tran, cip.Ki_tran, cip.Kd_tran), failed, "translational PID gains must be diagonal with Kp, Kd > 0, Ki >= 0 and Kd * Kp > Ki");

  // Rotational loop
  all_passed &= FLIGHTSTACK_REQUIRE(source, isRouthStable(cip.Kp_att, cip.Ki_att, cip.Kd_att), failed, "rotational PID gains must be diagonal with Kp, Kd > 0, Ki >= 0 and Kd * Kp > Ki");
  // The attitude error function needs positive, distinct weights (four isolated equilibria)
  all_passed &= FLIGHTSTACK_REQUIRE(source, cip.Ka_att.minCoeff() > 0.0 && cip.Ka_att(0) != cip.Ka_att(1) && cip.Ka_att(0) != cip.Ka_att(2) && cip.Ka_att(1) != cip.Ka_att(2), failed, "Ka_rotational must be positive and distinct");

  // Pitch from the setpoints of the trajectory file: the tilts cannot go far enough toward the tail to hold a
  // nose-down hover. The pitch of the start is held in the takeoff, the pitch of the last setpoint in the landing
  const auto& setpoints = flight_params_ptr->setpoint_traj_params.setpoints;
  if (flight_params_ptr->setpoint_traj_params.uses_pitch)
  {
    bool pitch_in_range = true;
    for (const auto& setpoint : setpoints) {
      pitch_in_range = pitch_in_range && setpoint.pitch >= 0.0 && setpoint.pitch <= 30.0 * DEG2RAD;
    }
    all_passed &= FLIGHTSTACK_REQUIRE(source, pitch_in_range, failed, "every pitch_deg must be between 0 and 30");
    all_passed &= FLIGHTSTACK_REQUIRE(source, setpoints.front().pitch <= 20.0 * DEG2RAD && setpoints.back().pitch <= 20.0 * DEG2RAD, failed, "the pitch of the first and the last setpoint must be at most 20");
    all_passed &= FLIGHTSTACK_REQUIRE(source, setpoints[1].pitch == setpoints[0].pitch, failed, "the pitch must not change in the takeoff (first to second setpoint)");
  }

  // Command filters: the filter computes -A^-1 B
  all_passed &= FLIGHTSTACK_REQUIRE(source, isHurwitz(cip.A_filter_mu), failed, "A_filter_mu must be Hurwitz");

  if (!all_passed) {
    FLIGHTSTACK_FATAL(source, "PID_GEOMETRIC gains are invalid; see the errors above");
  }
  FLIGHTSTACK_INFO(source, "PID_GEOMETRIC gain checks passed");
}

// Function to update all the states
void pid_geometric::update([[maybe_unused]] double time,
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
  cim.psi_dot_user = ud.getUserDefinedYawRate();
  cim.psi_ddot_user = ud.getUserDefinedYawRateDot();
  cim.theta_user = ud.getUserDefinedPitch();
  cim.theta_dot_user = ud.getUserDefinedPitchRate();
  cim.theta_ddot_user = ud.getUserDefinedPitchRateDot();

  // 3. Capture the time before the execution of the controller ------------------
  cim.alg_start_time = std::chrono::high_resolution_clock::now();

  // 4. Assign the values from the integrator ------------------------------------
  assign_from_rk4();

}

// Function to assign elements from the rk4 integrator
void pid_geometric::assign_from_rk4()
{
  int index = 0;

  //------------ assign after integration  ------------//
  cim.filter_mu_x.linkStates(y, index);
  cim.filter_mu_y.linkStates(y, index);
  cim.filter_mu_z.linkStates(y, index);

  assignElementsToMembers(csm.e_tran_pos_I, y, index);
  assignElementsToMembers(csm.Xi_e_I, y, index);
}


// Model function for integration
void pid_geometric::model([[maybe_unused]] const rk4_array<double, NSI> &y, rk4_array<double, NSI> &dy, [[maybe_unused]] const double t)
{
  int index = 0;

  //------------ Fill up the dy for integration  ------------//
  cim.filter_mu_x.writeStateDerivatives(dy, index);
  cim.filter_mu_y.writeStateDerivatives(dy, index);
  cim.filter_mu_z.writeStateDerivatives(dy, index);

  assignElementsToDxdt(cim.e_tran_pos, dy, index);
  assignElementsToDxdt(cim.Xi_e, dy, index);

}

// Function to compute the outerloop control in I
void pid_geometric::compute_translational_control_in_I()
{
  
  // Compute the error in the states
  cim.e_tran_pos << cim.x_tran_pos - cim.r_user;
  cim.e_tran_vel << cim.x_tran_vel - cim.r_dot_user;
  cim.e_tran << cim.e_tran_pos,
                cim.e_tran_vel;

  // Compute the control input without the weight
  cim.mu_tran_raw << MASS*( - cip.Kp_tran * cim.e_tran_pos               // Proportional term
                             - cip.Kd_tran * cim.e_tran_vel               // Derivative term
                             - cip.Ki_tran * csm.e_tran_pos_I             // Integral term
                             + cim.r_ddot_user );                         // Feedforward term

  // Limit the control input with the safety mechanism
  cim.mu_tran_limited << limitOuterLoop(cim.mu_tran_raw, cim.psi_user, cim.theta_user);

  // Compute with the weight dynamic inversion without aerodynamics
  cim.mu_tran_I << cim.mu_tran_limited - MASS * G * e3_basis;

}

// Function to compute the outerloop translational control rate in I using the differentiator
void pid_geometric::compute_translational_control_rate()
{

  // Feed mu to its command filters
  cim.filter_mu_x.update(cim.mu_tran_I(0));
  cim.filter_mu_y.update(cim.mu_tran_I(1));
  cim.filter_mu_z.update(cim.mu_tran_I(2));

  // Compute the rate of change of the translational virtual control input
  cim.mu_tran_I_dot(0) = cim.filter_mu_x.getOutput();
  cim.mu_tran_I_dot(1) = cim.filter_mu_y.getOutput();
  cim.mu_tran_I_dot(2) = cim.filter_mu_z.getOutput();

  // Compute the second rate of change of the translational virtual control input: the rate of the filter output
  cim.mu_tran_I_ddot(0) = cim.filter_mu_x.getOutputRate();
  cim.mu_tran_I_ddot(1) = cim.filter_mu_y.getOutputRate();
  cim.mu_tran_I_ddot(2) = cim.filter_mu_z.getOutputRate();

}

// Compute the orientation commands, the desired thrust and the desired forward force
void pid_geometric::compute_u1_R_d()
{

  // Compute the desired body frame x axis from the desired yaw and pitch
  cim.b1d << std::cos(cim.theta_user) * std::cos(cim.psi_user),
             std::cos(cim.theta_user) * std::sin(cim.psi_user),
             -std::sin(cim.theta_user);

  // Compute the desired forward force
  cim.u(4) = cim.b1d.dot(cim.mu_tran_I);

  // Compute the remaining force, perpendicular to the desired body frame x axis
  cim.f_perp = cim.mu_tran_I - cim.u(4) * cim.b1d;

  // Compute the desired thrust
  cim.u(0) = cim.f_perp.norm();

  // Compute the desired body frame z axis
  cim.b3d = -cim.f_perp / cim.u(0);

  // Complete the orthonormal triad
  cim.b2d = cim.b3d.cross(cim.b1d);

  // Construct the desired rotation matrix
  cim.R_d.col(0) = cim.b1d;
  cim.R_d.col(1) = cim.b2d;
  cim.R_d.col(2) = cim.b3d;

  // Compute R_d_dot
  Matrix3d I = Matrix3d::Identity();

  // compute b1d_dot from the desired yaw rate and the desired pitch rate
  cim.b1d_dot << -1.0 * cim.psi_dot_user * std::cos(cim.theta_user) * std::sin(cim.psi_user)
                  - cim.theta_dot_user * std::sin(cim.theta_user) * std::cos(cim.psi_user),
                  cim.psi_dot_user * std::cos(cim.theta_user) * std::cos(cim.psi_user)
                  - cim.theta_dot_user * std::sin(cim.theta_user) * std::sin(cim.psi_user),
                  -1.0 * cim.theta_dot_user * std::cos(cim.theta_user);

  // compute b3d_dot
  cim.f_perp_dot = cim.mu_tran_I_dot
                   - (cim.b1d_dot.dot(cim.mu_tran_I) + cim.b1d.dot(cim.mu_tran_I_dot)) * cim.b1d
                   - cim.u(4) * cim.b1d_dot;

  cim.b3d_dot = -1.0 * (1/cim.u(0)) * (I - cim.b3d * cim.b3d.transpose()) * cim.f_perp_dot;

  // compute b2d_dot
  cim.b2d_dot = cim.b3d_dot.cross(cim.b1d) + cim.b3d.cross(cim.b1d_dot);

  // assign to R_d_dot
  cim.R_d_dot.col(0) = cim.b1d_dot;
  cim.R_d_dot.col(1) = cim.b2d_dot;
  cim.R_d_dot.col(2) = cim.b3d_dot;

  Matrix3d omega_d_K_skew;
  omega_d_K_skew = cim.R_d.transpose() * cim.R_d_dot;

  // build the desired angular velocity in the desired frame R_d from the skew symmetric matric omega_d_K_skew
  // omega_d_K_skew = [   0 -wd3  wd2]
  //                  [ wd3    0 -wd1]
  //                  [-wd2  wd1    0]
  cim.omega_d_in_K(0) = omega_d_K_skew(2, 1);
  cim.omega_d_in_K(1) = omega_d_K_skew(0, 2);
  cim.omega_d_in_K(2) = omega_d_K_skew(1, 0);

  // transform the desired angular velocity in the desired frame R_d to the current body frame J
  cim.omega_d = cim.Rji.transpose() * cim.R_d * cim.omega_d_in_K;

  // compute b1d_ddot from the desired yaw and pitch, their rates and their accelerations
  const double c_theta = std::cos(cim.theta_user);
  const double s_theta = std::sin(cim.theta_user);
  const double c_psi = std::cos(cim.psi_user);
  const double s_psi = std::sin(cim.psi_user);
  const double rates_squared = cim.psi_dot_user * cim.psi_dot_user + cim.theta_dot_user * cim.theta_dot_user;
  cim.b1d_ddot << -1.0 * cim.psi_ddot_user * c_theta * s_psi - cim.theta_ddot_user * s_theta * c_psi
                  + 2.0 * cim.psi_dot_user * cim.theta_dot_user * s_theta * s_psi - rates_squared * c_theta * c_psi,
                  cim.psi_ddot_user * c_theta * c_psi - cim.theta_ddot_user * s_theta * s_psi
                  - 2.0 * cim.psi_dot_user * cim.theta_dot_user * s_theta * c_psi - rates_squared * c_theta * s_psi,
                  -1.0 * cim.theta_ddot_user * c_theta + cim.theta_dot_user * cim.theta_dot_user * s_theta;

  // compute the rates of the desired forward force and of the desired thrust
  const double u5_dot = cim.b1d_dot.dot(cim.mu_tran_I) + cim.b1d.dot(cim.mu_tran_I_dot);
  const double u1_dot = -1.0 * cim.b3d.dot(cim.f_perp_dot);

  // compute the desired angular acceleration in the desired frame R_d, row by row
  // the roll row needs mu_ddot, the pitch and yaw rows only need b1d_ddot
  const Vector3d& w_K = cim.omega_d_in_K;
  cim.alpha_d_in_K(0) = (cim.b2d.dot(cim.mu_tran_I_ddot) - 2.0 * u5_dot * w_K(2) - cim.u(4) * cim.b2d.dot(cim.b1d_ddot)
                         - 2.0 * u1_dot * w_K(0)) / cim.u(0) + w_K(1) * w_K(2);
  cim.alpha_d_in_K(1) = w_K(0) * w_K(2) - cim.b3d.dot(cim.b1d_ddot);
  cim.alpha_d_in_K(2) = -1.0 * w_K(0) * w_K(1) + cim.b2d.dot(cim.b1d_ddot);

  // transform to the current body frame J: alpha_d = R^T R_d alpha_K - omega x omega_d
  cim.alpha_d = cim.Rji.transpose() * cim.R_d * cim.alpha_d_in_K - cim.omega.cross(cim.omega_d);
}

// Compute the rotational control
void pid_geometric::compute_rotational_control()
{

  // Compute the error in the attitude
  Matrix3d I = Matrix3d::Identity();
  Matrix<double, 3, 1> e1 = I.col(0);
  Matrix<double, 3, 1> e2 = I.col(1);
  Matrix<double, 3, 1> e3 = I.col(2);
  Vector3d a1e1 = cip.Ka_att(0) * e1;
  Vector3d a2e2 = cip.Ka_att(1) * e2;
  Vector3d a3e3 = cip.Ka_att(2) * e3;
  Vector3d r1 = cim.R_d.transpose() * cim.Rji * e1;
  Vector3d r2 = cim.R_d.transpose() * cim.Rji * e2;
  Vector3d r3 = cim.R_d.transpose() * cim.Rji * e3;

  cim.Xi_e = a1e1.cross(r1) + a2e2.cross(r2) + a3e3.cross(r3);

  // Compute the error in the angular velocities
  cim.omega_e << cim.omega - cim.omega_d;

  // Cache the feedforward term: omega x (J * omega) + J * alpha_d
  const Vector3d fft = _attitude_commands_::bodyRateFeedforward(inertia_matrix_fw, cim.omega, cim.alpha_d);

  // Compute the rotational control input
  cim.tau_rot << inertia_matrix_fw * ( - cip.Kp_att * cim.Xi_e        // Proportional term
                                        - cip.Kd_att * cim.omega_e     // Derivative term
                                        - cip.Ki_att * csm.Xi_e_I )    // Integral term
                                        + fft;                         // Feedforward term

  // Assing the control inputs
  cim.u(1) = cim.tau_rot(0);
  cim.u(2) = cim.tau_rot(1);
  cim.u(3) = cim.tau_rot(2);

}

// Function to compute the normalized thrusts
void pid_geometric::compute_normalized_thrusts()
{
  // Compute the motor forces in the body frame
  cim.motor_forces << mixer_matrix_cruzat2 * cim.u;

	// Compute the individual thrusts in Newtons: right, left, tail
  cim.Thrust << std::hypot(cim.motor_forces(0), cim.motor_forces(1)),
                std::hypot(cim.motor_forces(2), cim.motor_forces(3)),
                cim.motor_forces(4);

	// Saturate each element of the Thrust vector between MIN_THRUST and MAX_THRUST
	cim.Sat_Thrust = (cim.Thrust.cwiseMin(MAX_THRUST).cwiseMax(MIN_THRUST));

	// Compute the final control inputs
	control_input(MOTOR_RIGHT) = evaluatePolynomial(thrust_polynomial_coeff_cruzat2, cim.Sat_Thrust(0));
	control_input(MOTOR_LEFT) = evaluatePolynomial(thrust_polynomial_coeff_cruzat2, cim.Sat_Thrust(1));
	control_input(MOTOR_TAIL) = evaluatePolynomial(thrust_polynomial_coeff_cruzat2, cim.Sat_Thrust(2));
}

// Function to compute the normalized servo positions
void pid_geometric::compute_normalized_servos()
{
	// Compute the tilt angles in degrees: right, left. 0 is up, -90 is forward
  cim.tilt << std::atan2(-cim.motor_forces(0), -cim.motor_forces(1)) * RAD2DEG,
              std::atan2(-cim.motor_forces(2), -cim.motor_forces(3)) * RAD2DEG;

	// Saturate each element of the tilt vector between MIN_TILT and MAX_TILT
	cim.Sat_tilt = (cim.tilt.cwiseMin(MAX_TILT).cwiseMax(MIN_TILT));

	// Hold the aero surfaces at their center
	servo_input(SERVO_AILERON) = 0.0;
	servo_input(SERVO_ELEVATOR) = 0.0;
	servo_input(SERVO_RUDDER) = 0.0;

	// Compute the final servo inputs
	servo_input(SERVO_TILT_RIGHT) = evaluatePolynomial(tilt_polynomial_coeff_cruzat2, cim.Sat_tilt(0));
	servo_input(SERVO_TILT_LEFT) = evaluatePolynomial(tilt_polynomial_coeff_cruzat2, cim.Sat_tilt(1));
}

// Function that is called in control.cpp
void pid_geometric::run(const double time_step_rk4_) {

	// Process the dynamics --------------------------------------------------------
	// 1. Compute the aerodynamics 
	
  // 2. Compute the translational control input
  compute_translational_control_in_I();

  // 3. Compute the rate of change of the translational control input
  compute_translational_control_rate();

  // 4. Compute the thrust and forward force needed and the desired rotaion matrix
  compute_u1_R_d();

  // 5. Compute the rotational control input
  compute_rotational_control();

  // 6. Compute the normalized thrust
  compute_normalized_thrusts();

  // 7. Compute the normalized servo positions - Final Step
  compute_normalized_servos();

  // 8. Do the integration
  rk4.do_step(boost::bind(&pid_geometric::model, this, bph::_1, bph::_2, bph::_3),
              y, cim.t, time_step_rk4_);

  // Capture the time after the execution of the controller
  cim.alg_end_time = std::chrono::high_resolution_clock::now();

  // Calculate the duration of the execution 
  cim.alg_duration = std::chrono::duration_cast<std::chrono::microseconds>(
                          cim.alg_end_time - cim.alg_start_time).count();

	// 9. Log the Data after all the calculataions
	logger.logLogData();
}

} // namespace _pid_geometric_
} // namespace _cruzat2_
