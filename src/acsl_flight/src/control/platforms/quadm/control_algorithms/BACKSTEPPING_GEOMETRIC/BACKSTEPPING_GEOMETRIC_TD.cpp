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
 * File:        BACKSTEPPING_GEOMETRIC_TD.cpp
 * Author:      Giri Mugundan Kumar
 * Date:        December 06, 2026
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 * 
 * Description: Adaptive backstepping on SO(3) (inner loop) with MRAC outer loop for the medium quadrotor. Inherts the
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

#include "BACKSTEPPING_GEOMETRIC_TD.hpp"
#include "BACKSTEPPING_GEOMETRIC_TD_validation.hpp"

namespace _quadm_{
namespace _backstepping_geometric_{

// SO(3) helpers used by the adaptive backstepping inner loop
namespace
{

Eigen::Matrix3d skew(const Eigen::Vector3d& v)
{
    Eigen::Matrix3d S;
    S << 0.0, -v(2), v(1),
         v(2), 0.0, -v(0),
        -v(1), v(0), 0.0;
    return S;
}

Eigen::Vector3d vee(const Eigen::Matrix3d& S)
{
    return Eigen::Vector3d(S(2, 1), S(0, 2), S(1, 0));
}

Eigen::Vector3d so3LogVee(const Eigen::Matrix3d& R)
{
    // R must be a rotation matrix. Select the principal quaternion hemisphere.
    Eigen::Quaterniond q(R);
    if (q.w() < 0.0) {
        q.coeffs() *= -1.0;
    }
    const double vector_norm = q.vec().norm();
    // Near identity, use the finite small-angle limit instead of dividing by the vector norm.
    if (vector_norm < 1e-8) {
        return (2.0 / q.w()) * q.vec();
    }
    // atan2 remains finite at pi; the principal axis is still nonunique at an exact half-turn.
    const double theta = 2.0 * std::atan2(vector_norm, q.w());
    return (theta / vector_norm) * q.vec();
}

// Inverse of the right Jacobian of SO(3). Q_dot = Q * skew(w), so d/dt Log(Q) = Jr^-1(Log(Q)) * w.
Eigen::Matrix3d so3RightJacobianInv(const Eigen::Vector3d& phi)
{
    const double theta = phi.norm();
    const Eigen::Matrix3d S = skew(phi);

    if (theta < 1e-8) {
        return Eigen::Matrix3d::Identity() + 0.5 * S + (1.0 / 12.0) * S * S;
    }

    const double a = 1.0 / (theta * theta)
                   - (1.0 + std::cos(theta)) / (2.0 * theta * std::sin(theta));
    return Eigen::Matrix3d::Identity() + 0.5 * S + a * S * S;
}

} // namespace

// Concstructor - Take care to initilaize the logger
backstepping_geometric::backstepping_geometric(flight_params* p, const std::string & controller_log_dir_) : 
						                   controller_base(p), ud(p), logger(&cim, &csm, &cip, &control_input, controller_log_dir_) {

	// Reading in the paramters
	read_params("./src/acsl_flight/params/control_algorithms/quadm/BACKSTEPPING_GEOMETRIC/gains_BACKSTEPPING_GEOMETRIC.json");

	// Initial Conditions 
	init();
	
}

// Destructor 
backstepping_geometric::~backstepping_geometric() {
	// Destructor implementation
}

// Incrementally unwrap yaw by removing ±2*pi jumps in the difference.
double backstepping_geometric::unwrapPsiSimple(double psi_wrapped, ::_quadm_::_backstepping_geometric_::SimplePsiUnwrapState &state)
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
void backstepping_geometric::read_params(const std::string& jsonFile) {
	
	// Read the parameter document with file-specific diagnostics.
  nlohmann::json j;
  try {
    j = _configuration_::readFile(jsonFile);
    const auto report = _backstepping_validation_::validate(j, MASS, inertia_matrix_q);
    report.requireCleared();
    FLIGHTSTACK_INFO(MsgSource::CONTROL, "Backstepping parameter sanity check cleared for declared bounds.");
  } catch (const std::exception& error) {
    FLIGHTSTACK_ERROR(MsgSource::CONTROL, "Backstepping initialization blocked: ", error.what());
    throw;
  }


  // Only active fields are read; inactive hybrid sections retain their own contracts.
  const auto input = [&](const std::string& path) -> const nlohmann::json& {
    return _configuration_::field(j, path, jsonFile);
  };
  // Controller matrices ----------------------------------------------------------------------------------------------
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
  cip.Gamma_Theta_tran = jsonToScaledMatrix<double, 6, 6>(input("/TRANSLATIONAL/Gamma_Theta_translational"), jsonFile + ":/TRANSLATIONAL/Gamma_Theta_translational");
  _configuration_::positiveDefinite(cip.Gamma_Theta_tran, jsonFile + ":/TRANSLATIONAL/Gamma_Theta_translational");
  cip.Q_tran = jsonToScaledMatrix<double, 6, 6>(input("/TRANSLATIONAL/Q_translational"), jsonFile + ":/TRANSLATIONAL/Q_translational");
  _configuration_::positiveDefinite(cip.Q_tran, jsonFile + ":/TRANSLATIONAL/Q_translational");

  // Rotational parameters
  cip.Kp_att = jsonToScaledMatrix<double, 3, 3>(input("/ROTATIONAL/KP_rotational"), jsonFile + ":/ROTATIONAL/KP_rotational");
  _configuration_::positiveDefinite(cip.Kp_att, jsonFile + ":/ROTATIONAL/KP_rotational");
  cip.Kd_att = jsonToScaledMatrix<double, 3, 3>(input("/ROTATIONAL/KD_rotational"), jsonFile + ":/ROTATIONAL/KD_rotational");
  _configuration_::positiveDefinite(cip.Kd_att, jsonFile + ":/ROTATIONAL/KD_rotational");

  // Differentiator matrices
  cip.A_filter_mu = jsonToScaledMatrix<double, 2, 2>(input("/FILTERS/A_filter_mu"), jsonFile + ":/FILTERS/A_filter_mu");
  cip.B_filter_mu = jsonToScaledMatrix<double, 2, 1>(input("/FILTERS/B_filter_mu"), jsonFile + ":/FILTERS/B_filter_mu");
  cip.C_filter_mu = jsonToScaledMatrix<double, 1, 2>(input("/FILTERS/C_filter_mu"), jsonFile + ":/FILTERS/C_filter_mu");
  cip.A_filter_omega_d = jsonToScaledMatrix<double, 2, 2>(input("/FILTERS/A_filter_omega_d"), jsonFile + ":/FILTERS/A_filter_omega_d");
  cip.B_filter_omega_d = jsonToScaledMatrix<double, 2, 1>(input("/FILTERS/B_filter_omega_d"), jsonFile + ":/FILTERS/B_filter_omega_d");
  cip.C_filter_omega_d = jsonToScaledMatrix<double, 1, 2>(input("/FILTERS/C_filter_omega_d"), jsonFile + ":/FILTERS/C_filter_omega_d");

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

  cip.projection_x_max_Theta_rotational = _configuration_::nonnegative(input("/ROBUSTIFICATION/projection_x_max_Theta_rotational"), jsonFile + ":/ROBUSTIFICATION/projection_x_max_Theta_rotational");
  cip.projection_epsilon_Theta_rotational = _configuration_::positive(input("/ROBUSTIFICATION/projection_epsilon_Theta_rotational"), jsonFile + ":/ROBUSTIFICATION/projection_epsilon_Theta_rotational");
  _configuration_::projectionPair(cip.projection_x_max_Theta_rotational, cip.projection_epsilon_Theta_rotational, jsonFile + ":/ROBUSTIFICATION/projection_epsilon_Theta_rotational");

  // Adaptive backstepping parameters
  cip.K_backstepping = jsonToScaledMatrix<double, 3, 3>(input("/BACKSTEPPING/K"), jsonFile + ":/BACKSTEPPING/K");
  _configuration_::positiveDefinite(cip.K_backstepping, jsonFile + ":/BACKSTEPPING/K");
  cip.kappa_backstepping = _configuration_::positive(input("/BACKSTEPPING/kappa"), jsonFile + ":/BACKSTEPPING/kappa");
  cip.Gamma_adap = jsonToScaledMatrix<double, 9, 9>(input("/BACKSTEPPING/Gamma_adap"), jsonFile + ":/BACKSTEPPING/Gamma_adap");
  _configuration_::positiveDefinite(cip.Gamma_adap, jsonFile + ":/BACKSTEPPING/Gamma_adap");
  cip.use_constraint = _configuration_::boolean(input("/BACKSTEPPING/use_constraint"), jsonFile + ":/BACKSTEPPING/use_constraint");
  cip.robust_mu = _configuration_::nonnegative(input("/BACKSTEPPING/robust_mu"), jsonFile + ":/BACKSTEPPING/robust_mu");
  cip.s_max = _configuration_::positive(input("/BACKSTEPPING/s_max"), jsonFile + ":/BACKSTEPPING/s_max");
  cip.M_constraint = jsonToScaledMatrix<double, 3, 3>(input("/BACKSTEPPING/M_constraint"), jsonFile + ":/BACKSTEPPING/M_constraint");
  _configuration_::positiveDefinite(cip.M_constraint, jsonFile + ":/BACKSTEPPING/M_constraint");

  if (cip.robust_mu < 0.0) {
    throw std::invalid_argument("BACKSTEPPING.robust_mu must be nonnegative.");
  }
  if (cip.projection_x_max_Theta_rotational < 0.0
      || cip.projection_epsilon_Theta_rotational <= 0.0) {
    throw std::invalid_argument(
        "The rotational robust projection requires x_max >= 0 and epsilon > 0.");
  }
  if (cip.use_constraint) {
    if (cip.s_max <= 0.0
        || !cip.M_constraint.isDiagonal()
        || (cip.M_constraint.diagonal().array() <= 0.0).any()) {
      throw std::invalid_argument(
          "The backstepping constraint requires s_max > 0 and diagonal M > 0.");
    }
  }

}

// Implementing virtual functions from controller_base
void backstepping_geometric::init() {

  // Set the inital conditions
  y.fill(0.0);
  dy.fill(0.0);

  // Prepare the metrics for finite-step parameter containment.
  cip.discrete_projection_x_tran.initialize(cip.Gamma_x_tran,
      cip.projection_x_max_x_translational, cip.projection_epsilon_x_translational);
  cip.discrete_projection_r_tran.initialize(cip.Gamma_r_tran,
      cip.projection_x_max_r_translational, cip.projection_epsilon_r_translational);
  cip.discrete_projection_Theta_tran.initialize(cip.Gamma_Theta_tran,
      cip.projection_x_max_Theta_translational, cip.projection_epsilon_Theta_translational);
  cip.discrete_projection_Theta_rot.initialize(cip.Gamma_adap,
      cip.projection_x_max_Theta_rotational, cip.projection_epsilon_Theta_rotational);

  // Command filters
  cim.filter_mu_x.setMatrices(cip.A_filter_mu, cip.B_filter_mu, cip.C_filter_mu);
  cim.filter_mu_y.setMatrices(cip.A_filter_mu, cip.B_filter_mu, cip.C_filter_mu);
  cim.filter_mu_z.setMatrices(cip.A_filter_mu, cip.B_filter_mu, cip.C_filter_mu);
  cim.filter_omega_x_d.setMatrices(cip.A_filter_omega_d, cip.B_filter_omega_d, cip.C_filter_omega_d);
  cim.filter_omega_y_d.setMatrices(cip.A_filter_omega_d, cip.B_filter_omega_d, cip.C_filter_omega_d);
  cim.filter_omega_z_d.setMatrices(cip.A_filter_omega_d, cip.B_filter_omega_d, cip.C_filter_omega_d);

  /// Translational - Initialize matrices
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
  _configuration_::hurwitz(cip.A_ref_tran, "quadm/BACKSTEPPING_GEOMETRIC/cip.A_ref_tran");
  cip.P_tran = RealContinuousLyapunovEquation(cip.A_ref_tran, cip.Q_tran);
  _configuration_::positiveDefinite(cip.P_tran, "quadm/BACKSTEPPING_GEOMETRIC/cip.P_tran");

}

// Function to update all the states
void backstepping_geometric::update(double time,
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

  // 4. Assign the values from the integrator ------------------------------------
  assign_from_rk4();

}

// Function to assign elements from the rk4 integrator
void backstepping_geometric::assign_from_rk4()
{
  int index = 0;

  //------------ assign after integration  ------------//
  cim.filter_mu_x.linkStates(y, index);
  cim.filter_mu_y.linkStates(y, index);
  cim.filter_mu_z.linkStates(y, index);
  cim.filter_omega_x_d.linkStates(y, index);
  cim.filter_omega_y_d.linkStates(y, index);
  cim.filter_omega_z_d.linkStates(y, index);

  assignElementsToMembers(csm.e_tran_pos_I, y, index);
  assignElementsToMembers(csm.e_tran_pos_ref_I, y, index);
  assignElementsToMembers(csm.x_tran_ref, y, index);
  assignElementsToMembers(csm.K_hat_x_tran, y, index);
  assignElementsToMembers(csm.K_hat_r_tran, y, index);
  assignElementsToMembers(csm.Theta_hat_tran, y, index);

  assignElementsToMembers(csm.Theta_hat_rot, y, index);
}


// Model function for integration
void backstepping_geometric::model([[maybe_unused]] const rk4_array<double, NSI> &y, rk4_array<double, NSI> &dy, [[maybe_unused]] const double t)
{
  int index = 0;

  //------------ Fill up the dy for integration  ------------//
  cim.filter_mu_x.writeStateDerivatives(dy, index);
  cim.filter_mu_y.writeStateDerivatives(dy, index);
  cim.filter_mu_z.writeStateDerivatives(dy, index);
  cim.filter_omega_x_d.writeStateDerivatives(dy, index);
  cim.filter_omega_y_d.writeStateDerivatives(dy, index);
  cim.filter_omega_z_d.writeStateDerivatives(dy, index);

  assignElementsToDxdt(cim.e_tran_pos, dy, index);
  assignElementsToDxdt(cim.e_tran_pos_ref, dy, index);
  assignElementsToDxdt(cim.x_tran_ref_dot, dy, index);
  assignElementsToDxdt(cim.K_hat_x_tran_dot, dy, index);
  assignElementsToDxdt(cim.K_hat_r_tran_dot, dy, index);
  assignElementsToDxdt(cim.Theta_hat_tran_dot, dy, index);

  assignElementsToDxdt(cim.Theta_hat_rot_dot, dy, index);

}

// Function to compute the outerloop control in I
void backstepping_geometric::compute_translational_control_in_I()
{
  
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
                                  - MASS * G * e3_basis;                       // Weight Dynamic inversion term

  // Outer loop regressor (aerodynamic drag term)
  // Compute velocity in body frame J: v_J = R_ij * v_I
  Matrix<double, 3, 1> v_J = cim.Rij * cim.x_tran_vel;
  double v_J_norm = v_J.norm();
  cim.outer_loop_regressor << -0.5 * v_J * v_J_norm;
                                  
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
                              cip.projection_epsilon_Theta_translational);

  cim.Theta_hat_tran_dot = proj_op_output_Theta_hat_translational.projected_matrix;
  cim.proj_op_activated_Theta_hat_translational = proj_op_output_Theta_hat_translational.projection_operator_activated;

  // Adaptive control law
  cim.mu_tran_adaptive << csm.K_hat_x_tran.transpose() * cim.x_tran
                        + csm.K_hat_r_tran.transpose() * cim.r_cmd_tran
                        - csm.Theta_hat_tran.transpose() * cim.augmented_outer_loop_regressor;

  // Compute with the dynamic inversion without aerodynamics
  cim.mu_tran_I << cim.mu_tran_baseline + cim.mu_tran_adaptive;

}

// Function to compute the outerloop translational control rate in I using the differentiator
void backstepping_geometric::compute_translational_control_rate()
{

  // Feed mu to its command filters
  cim.filter_mu_x.update(cim.mu_tran_I(0));
  cim.filter_mu_y.update(cim.mu_tran_I(1));
  cim.filter_mu_z.update(cim.mu_tran_I(2));

  // Compute the rate of change of the translational virtual control input
  cim.mu_tran_I_dot(0) = cim.filter_mu_x.getOutput();
  cim.mu_tran_I_dot(1) = cim.filter_mu_y.getOutput();
  cim.mu_tran_I_dot(2) = cim.filter_mu_z.getOutput();

}

// Compute the orientation commands and the desired total thrust
void backstepping_geometric::compute_u1_R_d()
{

  // Compute the desired total thrust
  cim.u(0) = cim.mu_tran_I.norm();

  // Compute the desired body frame z axis
  cim.b3d = -cim.mu_tran_I / cim.u(0);

  // Compute the desired "heading" vector 
  cim.c1 << std::cos(cim.psi_user),
            std::sin(cim.psi_user),
              0.0;

  // Construct an orthonormal triad
  cim.n_hat = cim.b3d.cross(cim.c1);
  cim.sigma = cim.n_hat.norm();
  cim.b2d =  cim.n_hat / cim.sigma;

  cim.b1d = cim.b2d.cross(cim.b3d);

  // Construct the desired rotation matrix
  cim.R_d.col(0) = cim.b1d;
  cim.R_d.col(1) = cim.b2d;
  cim.R_d.col(2) = cim.b3d;

  // Compute R_d_dot
  Matrix3d I = Matrix3d::Identity();

  // compute b3d_dot
  cim.b3d_dot = -1.0 * (1/cim.mu_tran_I.norm()) * (I - cim.b3d * cim.b3d.transpose()) * cim.mu_tran_I_dot;

  // compute b2d_dot
  cim.c1_dot << -1.0 * cim.psi_dot_user * std::sin(cim.psi_user),
                  cim.psi_dot_user * std::cos(cim.psi_user),
                  0.0;

  cim.n_hat_dot = cim.b3d_dot.cross(cim.c1) + cim.b3d.cross(cim.c1_dot);

  cim.b2d_dot = (1/cim.sigma) * (I - cim.b2d * cim.b2d.transpose()) * cim.n_hat_dot;

  // compute b1d_dot
  cim.b1d_dot = cim.b2d_dot.cross(cim.b3d) + cim.b2d.cross(cim.b3d_dot);

  // assign to R_d_dot
  cim.R_d_dot.col(0) = cim.b1d_dot;
  cim.R_d_dot.col(1) = cim.b2d_dot;
  cim.R_d_dot.col(2) = cim.b3d_dot;

  // Desired angular velocity in the desired frame: vee(R_d^T * R_d_dot)
  cim.omega_d_in_K = vee(cim.R_d.transpose() * cim.R_d_dot);

  // Compute a filtered derivative of Omega_d in the desired frame.
  cim.filter_omega_x_d.update(cim.omega_d_in_K(0));
  cim.filter_omega_y_d.update(cim.omega_d_in_K(1));
  cim.filter_omega_z_d.update(cim.omega_d_in_K(2));

  cim.omega_d_dot_in_K(0) = cim.filter_omega_x_d.getOutput();
  cim.omega_d_dot_in_K(1) = cim.filter_omega_y_d.getOutput();
  cim.omega_d_dot_in_K(2) = cim.filter_omega_z_d.getOutput();
}

// Compute the rotational control
void backstepping_geometric::compute_rotational_control()
{
    cim.proj_op_activated_Theta_hat_rotational = false;

    // Attitude error Q = R_d^T R and its logarithm phi = Log(Q)
    // Virtual angular velocity alpha = Q^T Omega_d - kappa * phi, and angular velocity error s = omega - alpha
    cim.Q_backstepping = cim.R_d.transpose() * cim.Rji;
    cim.log_Q_vee = so3LogVee(cim.Q_backstepping);
    cim.q_transpose_omega_d = cim.Q_backstepping.transpose() * cim.omega_d_in_K;
    cim.alpha_backstepping = cim.q_transpose_omega_d - cip.kappa_backstepping * cim.log_Q_vee;
    cim.s_backstepping = cim.omega - cim.alpha_backstepping;

    // Time derivative of alpha in the body frame
    //   Omega_d_dot comes from the filter in the desired frame and is transported to the body frame by Q^T
    //   phi_dot = Jr^-1(phi) * (omega - Q^T Omega_d)
    const Eigen::Vector3d relative_rate = cim.omega - cim.q_transpose_omega_d;
    const Eigen::Matrix3d Jr_inv = so3RightJacobianInv(cim.log_Q_vee);
    const Eigen::Vector3d alpha_dot = cim.Q_backstepping.transpose() * cim.omega_d_dot_in_K
                                    + cim.q_transpose_omega_d.cross(cim.omega)
                                    - cip.kappa_backstepping * Jr_inv * relative_rate;

    // Attitude coupling: body-frame gradient of the attitude potential 0.5 * phi^T Kp phi
    Eigen::Vector3d attitude_coupling = Jr_inv.transpose() * (cip.Kp_att * cim.log_Q_vee);

    if (cip.use_constraint) {
        // Barrier constraint, equations (14)--(16): h = s_max^2 - s^T M s must stay positive.
        cim.constraint_alpha = (cim.s_backstepping.transpose() * cip.M_constraint * cim.s_backstepping);
        cim.barrier_h = cip.s_max * cip.s_max - cim.constraint_alpha;
        if (cim.barrier_h <= 0.0) {
            // Outside the barrier: hold the previous torque command and freeze the adaptation for this step
            cim.Theta_hat_rot_dot.setZero();
            FLIGHTSTACK_WARNING_THROTTLE(MsgSource::CONTROL, 1000,
                "Backstepping constraint violated, holding the previous torque command. Barrier h =", cim.barrier_h);
            return;
        }
        cim.V_s = cim.s_backstepping.squaredNorm() / (2.0 * cim.barrier_h);
        cim.adaptive_scale = 1.0 / cim.barrier_h;

        // Gradient of V_s = s^T s / (2 h) is (1 / h) * (I + 2 V_s M) * s
        cim.adaptive_metric = Eigen::Matrix3d::Identity() + 2.0 * cim.V_s * cip.M_constraint;

        // Attitude coupling seen through the barrier metric, scaled by h / s_max^2 so that the gain for small errors
        // is unchanged. M is diagonal, so the metric is inverted componentwise.
        attitude_coupling = (cim.barrier_h / (cip.s_max * cip.s_max))
                          * attitude_coupling.cwiseQuotient(cim.adaptive_metric.diagonal());
    }
    else {
        // Unconstrained
        cim.constraint_alpha = (cim.s_backstepping.transpose() * cim.s_backstepping);
        cim.barrier_h = 0.0;
        cim.V_s = 0.5 * cim.s_backstepping.squaredNorm();
        cim.adaptive_scale = 1.0;
        cim.adaptive_metric = Eigen::Matrix3d::Identity();
    }

    // Angular acceleration command, shared by the nominal torque and the inertia regressor
    cim.h_backstepping = attitude_coupling + cip.Kd_att * cim.s_backstepping - alpha_dot;

    // Regressor: residual gyroscopic terms, linear body moments and residual inertia
    cim.gyro_regressor << cim.omega(1) * cim.omega(2),
                          cim.omega(0) * cim.omega(2),
                          cim.omega(0) * cim.omega(1);

    cim.augmented_inner_loop_regressor << cim.gyro_regressor,
                                          cim.omega,
                                          cim.h_backstepping;

    // Baseline: nominal gyroscopic moment and nominal inertia times the acceleration command
    cim.tau_rot_baseline = cim.omega.cross(inertia_matrix_q * cim.omega)
                         - inertia_matrix_q * cim.h_backstepping;

    cim.tau_rot_adaptive = -cip.K_backstepping * cim.s_backstepping
                           - csm.Theta_hat_rot.transpose()
                                 * cim.augmented_inner_loop_regressor;
    cim.tau_rot = cim.tau_rot_baseline + cim.tau_rot_adaptive;

    // Adaptive law for Theta_aug_hat
    cim.Theta_hat_rot_dot = cim.adaptive_scale
                             * cip.Gamma_adap
                             * (cim.augmented_inner_loop_regressor * cim.s_backstepping.transpose())
                             * cim.adaptive_metric;

    // Robust projection of the adaptive update
    const auto projection_output =
        _column_ball_::projectionMatrixColumnsBall(
            csm.Theta_hat_rot,
            cim.Theta_hat_rot_dot,
            cim.log_Q_vee,
            cip.robust_mu,
            cip.projection_x_max_Theta_rotational,
            cip.projection_epsilon_Theta_rotational,
            cip.Gamma_adap);

    cim.Theta_hat_rot_dot = projection_output.projected_matrix;
    cim.proj_op_activated_Theta_hat_rotational = projection_output.projection_operator_activated;

    // Assign the control inputs.
    cim.u(1) = cim.tau_rot(0);
    cim.u(2) = cim.tau_rot(1);
    cim.u(3) = cim.tau_rot(2);
}

// Function to compute the normalized thrusts
void backstepping_geometric::compute_normalized_thrusts()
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
void backstepping_geometric::run(const double time_step_rk4_) {

	// Process the dynamics --------------------------------------------------------
	// 1. Compute the aerodynamics 
	
  // 2. Compute the translational control input
  compute_translational_control_in_I();

  // 3. Compute the rate of change of the translational control input
  compute_translational_control_rate();

  // 4. Compute the thrust needed and the desired rotaion matrix
  compute_u1_R_d();

  // 5. Compute the rotational control input
  compute_rotational_control();

  // 6. Compute the normalized thrust - Final Step
  compute_normalized_thrusts();

  // 7. Do the integration
  rk4.do_step(boost::bind(&backstepping_geometric::model, this, bph::_1, bph::_2, bph::_3),
              y, cim.t, time_step_rk4_);

  // Project the adaptive tail of y before these estimates are used on the next tick.
  int index = NSI - csm.K_hat_x_tran.size() - csm.K_hat_r_tran.size()
                  - csm.Theta_hat_tran.size() - csm.Theta_hat_rot.size();
  Eigen::Map<decltype(csm.K_hat_x_tran)> K_hat_x_next(y.data() + index);
  index += csm.K_hat_x_tran.size();
  Eigen::Map<decltype(csm.K_hat_r_tran)> K_hat_r_next(y.data() + index);
  index += csm.K_hat_r_tran.size();
  Eigen::Map<decltype(csm.Theta_hat_tran)> Theta_hat_tran_next(y.data() + index);
  index += csm.Theta_hat_tran.size();
  Eigen::Map<decltype(csm.Theta_hat_rot)> Theta_hat_rot_next(y.data() + index);

  cim.proj_op_activated_K_hat_x_translational = cip.discrete_projection_x_tran.project(K_hat_x_next)
      || cim.proj_op_activated_K_hat_x_translational;
  cim.proj_op_activated_K_hat_r_translational = cip.discrete_projection_r_tran.project(K_hat_r_next)
      || cim.proj_op_activated_K_hat_r_translational;
  cim.proj_op_activated_Theta_hat_translational = cip.discrete_projection_Theta_tran.project(Theta_hat_tran_next)
      || cim.proj_op_activated_Theta_hat_translational;
  for (int column = 0; column < Theta_hat_rot_next.cols(); ++column) {
    auto theta_next = Theta_hat_rot_next.col(column);
    cim.proj_op_activated_Theta_hat_rotational = cip.discrete_projection_Theta_rot.project(theta_next)
        || cim.proj_op_activated_Theta_hat_rotational;
  }

  // Capture the time after the execution of the controller
  cim.alg_end_time = std::chrono::high_resolution_clock::now();

  // Calculate the duration of the execution 
  cim.alg_duration = std::chrono::duration_cast<std::chrono::microseconds>(
                          cim.alg_end_time - cim.alg_start_time).count();

	// 9. Log the Data after all the calculataions
	logger.logLogData();
}

// Implementing getter functions from controller_base
float backstepping_geometric::get_t1() const {
	return control_input(0);
}

float backstepping_geometric::get_t2() const {
	return control_input(1);
}

float backstepping_geometric::get_t3() const {
	return control_input(2);
}

float backstepping_geometric::get_t4() const {
	return control_input(3);
}

float backstepping_geometric::get_t5() const {
	return control_input(4);
}

float backstepping_geometric::get_t6() const {
	return control_input(5);
}

float backstepping_geometric::get_t7() const {
	return control_input(6);
}

float backstepping_geometric::get_t8() const {
	return control_input(7);
}

} // namesapce _backstepping_geometric_
} // namespace _qrbp_