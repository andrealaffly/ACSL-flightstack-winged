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
 * File:        MRAC_GEOMETRIC_logger.cpp
 * Author:      Giri Mugundan Kumar
 * Date:        December 06, 2026
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 * 
 * Description: logging for the MRAC GEOMETRIC controller. Inherits the Blackbox class
 *              for logging and takes in the internal members for the MRAC GEOMETRIC.
 * 
 * GitHub:    https://github.com/andrealaffly/ACSL-flightstack-winged
 **********************************************************************************************************************/

#include "MRAC_GEOMETRIC_logger.hpp"

namespace _qrbp_{
namespace _mrac_geometric_{

mrac_geometric_logger::mrac_geometric_logger(controller_internal_members* cim, 
                                             controller_integrated_state_members* csm, 
                                             Eigen::Vector<float, 8>* control_input, 
                                             const std::string & controller_log_dir_) : 
                                            CIM(cim), CSM(csm), cntrl_input(control_input),
                                            flight_run_log_directory(controller_log_dir_)
{
    // Initilize the logging from blackbox class.
    if(logInitLogging()) {FLIGHTSTACK_INFO(MsgSource::LOGGER, "qrbp MRAC_GEOMETRIC Logger Created");};
}

// Implementing virtual functions from Blackbox
void mrac_geometric_logger::logInitHeaders() {
    std::ostringstream oss;

    oss << ", "
        << "Controller Time [s], "
        << "Algorithm Execution Time [us], "
        << "Position x [m], "
        << "Position y [m], "
        << "Position z [m], "
        << "Velocity x [m/s], "
        << "Velocity y [m/s], "
        << "Velocity z [m/s], "
        << "Reference Position x [m], "
        << "Reference Position y [m], "
        << "Reference Position z [m], "
        << "Reference Velocity x [m/s], "
        << "Reference Velocity y [m/s], "
        << "Reference Velocity z [m/s], "
        << "Reference Acceleration x [m/s^2], "
        << "Reference Acceleration y [m/s^2], "
        << "Reference Acceleration z [m/s^2], "
        << "User Position x [m], "
        << "User Position y [m], "
        << "User Position z [m], "
        << "User Velocity x [m/s], "
        << "User Velocity y [m/s], "
        << "User Velocity z [m/s], "
        << "User Acceleration x [m/s^2], "
        << "User Acceleration y [m/s^2], "
        << "User Acceleration z [m/s^2], "
        << "Error in x [m], "
        << "Error in y [m], "
        << "Error in z [m], "
        << "Error in vx [m/s], "
        << "Error in vy [m/s], "
        << "Error in vz [m/s], "
        << "Integral Error in x [m], "
        << "Integral Error in y [m], "
        << "Integral Error in z [m], "
        << "Reference Error in x [m], "
        << "Reference Error in y [m], "
        << "Reference Error in z [m], "
        << "Integral Reference Error in x [m], "
        << "Integral Reference Error in y [m], "
        << "Integral Reference Error in z [m], "
        << "Reference Command in x [-], "
        << "Reference Command in y [-], "
        << "Reference Command in z [-], "
        << "mu_baseline x [N], " 
        << "mu_baseline y [N], " 
        << "mu_baseline z [N], " 
        << "mu_adaptive x [N], "
        << "mu_adaptive y [N], "
        << "mu_adaptive z [N], "
        << "mu_I x [N], "
        << "mu_I y [N], "
        << "mu_I z [N], "
        << "Desired frame w_x [rad/s], "
        << "Desired frame w_y [rad/s], "
        << "Desired frame w_z [rad/s], "
        << "Desired frame w_x_dot [rad/s^2], "
        << "Desired frame w_y_dot [rad/s^2], "
        << "Desired frame w_z_dot [rad/s^2], "
        << "w_x [rad/s], "
        << "w_y [rad/s], "
        << "w_z [rad/s], "
        << "Model regressor r_x [rad/s^2], "
        << "Model regressor r_y [rad/s^2], "
        << "Model regressor r_z [rad/s^2], "
        << "Reference frame w_x [rad/s], "
        << "Reference frame w_y [rad/s], "
        << "Reference frame w_z [rad/s], "
        << "Reference frame alpha_x [rad/s^2], "
        << "Reference frame alpha_y [rad/s^2], "
        << "Reference frame alpha_z [rad/s^2], "
        << "Reference error in w_x [rad/s], "
        << "Reference error in w_y [rad/s], "
        << "Reference error in w_z [rad/s], "
        << "Target quaternion epsilon x [-], "
        << "Target quaternion epsilon y [-], "
        << "Target quaternion epsilon z [-], "
        << "Error in w_x [rad/s], "
        << "Error in w_y [rad/s], "
        << "Error in w_z [rad/s], "
        << "Filtered target error s_x [rad/s], "
        << "Filtered target error s_y [rad/s], "
        << "Filtered target error s_z [rad/s], "
        << "Tau x baseline [Nm], "
        << "Tau y baseline [Nm], "
        << "Tau z baseline [Nm], "
        << "Tau x adaptive [Nm], "
        << "Tau y adaptive [Nm], "
        << "Tau z adaptive [Nm], "
        << "Control input 1 [N], "
        << "Control input 2 [N], "
        << "Control input 3 [N], "
        << "Control input 4 [N], "
        << "Thrust Motor 1 [N], "
        << "Thrust Motor 2 [N], "
        << "Thrust Motor 3 [N], "
        << "Thrust Motor 4 [N], "
        << "Normalized Thrust 1 [-], "
        << "Normalized Thrust 2 [-], "
        << "Normalized Thrust 3 [-], "
        << "Normalized Thrust 4 [-], "
        << "dead_zone_value_translational [-], "
        << "proj_op_activated_K_hat_x_translational [-], "
        << "proj_op_activated_K_hat_r_translational [-], "
        << "proj_op_activated_Theta_hat_translational [-], "
        << "proj_op_activated_Theta1_hat_translational [-], "
        << "Coefficient of Lift Upper wing [-], "
        << "Coefficient of Lift Lower wing [-], "
        << "Coefficient of Drag Upper wing [-], "
        << "Coefficient of Drag Lower wing [-], "
        << "Coefficient of Aero Moment Upper wing [-], "
        << "Coefficient of Aero Moment Lower wing [-], "
        << "Squared Norm of Velocity [m^2/s^2], "
        << "Angle of attack COG [rad], "
        << "Angle of attack Upper wing [rad], "
        << "Angle of attack Lower wing [rad], "
        << "Sideslip angle COG [rad], "
        << "Aero Drag (W) [N], "
        << "Aero Sideforce (W) [N], "
        << "Aero Lift (W) [N], "
        << "Aero M_x [Nm], "
        << "Aero M_y [Nm], "
        << "Aero M_z [Nm], "
        << "outer_loop_dyn_inv F_x [N], "
        << "outer_loop_dyn_inv F_y [N], "
        << "outer_loop_dyn_inv F_z [N], "
        ;     

        oss << "MRAC law version [-], " << "Tracking branch h [-], " << "Reference branch h_m [-], "
            << "Transient branch h_t [-], " << "Target error eta [-], " << "Switching function g [-], "
            << "Transient switching function g_t [-], " << "Tracking jump [-], " << "Reference jump [-], " << "Transient jump [-], "
            << "Tracking storage [rad^2/s^2], " << "Reference storage [rad^2/s^2], " << "Transient storage [rad^2/s^2], "
            << "Tracking jump storage change [rad^2/s^2], " << "Reference jump storage change [rad^2/s^2], " << "Transient jump storage change [rad^2/s^2], ";
        generateMatrixHeaders(oss, "Reference quaternion xyzw", CSM->rotation.q_m.coeffs(), "[-]");
        generateMatrixHeaders(oss, "Reference error quaternion xyzw", CIM->rotation.q_reference_error.coeffs(), "[-]");
        generateMatrixHeaders(oss, "Transient quaternion xyzw", CSM->rotation.q_t.coeffs(), "[-]");
        generateMatrixHeaders(oss, "Transient rate error", CSM->rotation.e_t, "[rad/s]");
        generateMatrixHeaders(oss, "Transient filtered error", CIM->rotation.s_t, "[rad/s]");
        generateMatrixHeaders(oss, "Transient rate derivative", CIM->rotation.e_t_dot, "[rad/s^2]");
        generateMatrixHeaders(oss, "Target quaternion xyzw", CIM->rotation.q_target.coeffs(), "[-]");
        generateMatrixHeaders(oss, "Target angular velocity", CIM->rotation.target_omega, "[rad/s]");
        generateMatrixHeaders(oss, "Target angular acceleration", CIM->rotation.target_alpha, "[rad/s^2]");
        generateMatrixHeaders(oss, "Rotational regressor phi", CIM->rotation.phi, "[mixed SI]");

        oss << "Position deviation storage [-], " << "Position transient storage [-], ";
        oss << "VS clamp factor [-], " << "VS error storage [mixed SI], ";
        generateMatrixHeaders(oss, "VS position reference", CSM->vs_translation.x_m, "[m; m/s]");
        generateMatrixHeaders(oss, "VS position error", CIM->vs_translation.e, "[m; m/s]");
        generateMatrixHeaders(oss, "VS switching variable", CIM->vs_translation.s, "[mixed SI]");
        generateMatrixHeaders(oss, "VS clamping force", CIM->vs_translation.psi, "[N]");
        generateMatrixHeaders(oss, "VS force regressor", CIM->vs_translation.phi, "[mixed SI]");
        generateMatrixHeaders(oss, "VS direct gains", CSM->vs_translation.K, "[mixed SI]");
        generateMatrixHeaders(oss, "VS projection h", CIM->vs_translation.projection_h, "[-]");
        generateMatrixHeaders(oss, "VS continuous projection", CIM->vs_translation.projected, "[-]");
        generateMatrixHeaders(oss, "VS sampled projection", CSM->vs_translation.step_projected, "[-]");
        generateMatrixHeaders(oss, "Two-layer position reference", CSM->translation.x_m, "[m; m/s]");
        generateMatrixHeaders(oss, "Two-layer position transient", CSM->translation.e_t, "[m; m/s]");
        generateMatrixHeaders(oss, "Two-layer position deviation", CIM->translation.epsilon, "[m; m/s]");
        generateMatrixHeaders(oss, "Two-layer position regressor", CIM->translation.phi, "[mixed SI]");
        generateMatrixHeaders(oss, "Two-layer K_x", CSM->translation.K_x, "[mixed SI]");
        generateMatrixHeaders(oss, "Two-layer K_r", CSM->translation.K_r, "[kg]");
        generateMatrixHeaders(oss, "Two-layer K_g", CSM->translation.K_g, "[mixed SI]");
        generateMatrixHeaders(oss, "Two-layer force Theta", CSM->translation.Theta, "[mixed SI]");

        // Use the helper function to create the header for the matrix data
        generateMatrixHeaders(oss, "R_d", CIM->R_d, "[-]");
        oss << "Attitude generator version [-], " << "Generator force active [-], " << "Generator heading active [-], "
            << "Generator force branch [-], " << "Generator heading branch [-], " << "Generator bridge chart [-], "
            << "Generator force weight [-], " << "Generator heading weight [-], " << "Generator heading projection [-], "
            << "Generator force restarted [-], " << "Generator heading restarted [-], "
            << "Generator force jumped [-], " << "Generator heading jumped [-], "
            << "Generator spin rate [rad/s], " << "Generator spin acceleration [rad/s^2], ";
        generateMatrixHeaders(oss, "Generator force frame quaternion", CSM->generator.q_H.coeffs(), "[-]");
        generateMatrixHeaders(oss, "Generator transport quaternion", CSM->generator.q_M.coeffs(), "[-]");
        generateMatrixHeaders(oss, "Generator heading half angle", CSM->generator.z, "[-]");
        generateMatrixHeaders(oss, "Generator force rate", CSM->generator.omega_F, "[rad/s]");
        generateMatrixHeaders(oss, "Generator force acceleration", CIM->generator.alpha_F, "[rad/s^2]");
        generateMatrixHeaders(oss, "Generator force residual", CIM->generator.force_residual, "[N]");
        generateMatrixHeaders(oss, "Total force realization residual", CIM->generator.force_residual, "[N]");
        generateMatrixHeaders(oss, "R_d_dot", CIM->R_d_dot, "[-]" );
        generateMatrixHeaders(oss, "R_ji", CIM->Rji, "[-]");
        generateMatrixHeaders(oss, "Legacy K_hat_x_translational", CSM->K_hat_x_tran, "[-]");
        generateMatrixHeaders(oss, "Legacy K_hat_r_translational", CSM->K_hat_r_tran, "[-]");
        generateMatrixHeaders(oss, "Legacy Theta_hat_translational", CSM->Theta_hat_tran, "[-]");
        generateMatrixHeaders(oss, "Theta1_hat_translational", CSM->Theta1_hat_tran, "[-]");
        generateMatrixHeaders(oss, "K_s_rotational", CSM->rotation.K_s, "[-]");
        generateMatrixHeaders(oss, "K_r_rotational", CSM->rotation.K_r, "[-]");
        generateMatrixHeaders(oss, "Theta_rotational", CSM->rotation.Theta, "[-]");

    BOOST_LOG(logger_logdata) << oss.str();
}

// Implementing virtual functions from Blackbox
bool mrac_geometric_logger::logInitLogging() {
    try {
        // Create the directory path for the controller specific flight run logs
        std::string flight_run_controller_specific_directory = flight_run_log_directory + "/" + "MRAC_GEOMETRIC";

        // Check if the directory exits, and create it if it doesn't
        if (!std::filesystem::exists(flight_run_controller_specific_directory))
        {
            std::filesystem::create_directories(flight_run_controller_specific_directory);
        }

        // Generate the log file name with a timestamp
        std::stringstream log_ss;
        log_ss << flight_run_controller_specific_directory << "/controller_log" << ".log";
        std::string log_filename = log_ss.str();

        // Add the "Tag" attribute with a constant value of "LogDataTag" to the logger
        logger_logdata.add_attribute("Tag", attrs::constant<std::string>("LogDataTag"));

        // Define a synchronous sink with a text ostream backend
        typedef sinks::synchronous_sink<sinks::text_ostream_backend> text_sink;
        boost::shared_ptr<text_sink> logdata_sink = boost::make_shared<text_sink>();

        // Add a stream to the backend (in this case, a file stream)
        logdata_sink->locked_backend()->add_stream(boost::make_shared<std::ofstream>(log_filename));

        // Set the formatter for the sink
        logdata_sink->set_formatter(
            expr::stream
            << "[" << expr::format_date_time<boost::posix_time::ptime>("TimeStamp", "%Y-%m-%d %H:%M:%S.%f") << "] " // Format date and time
            << "[" << expr::attr<boost::log::attributes::current_thread_id::value_type>("ThreadID") << "] " // Current thread ID
            << "[" << expr::attr<std::string>("Tag") << "] " // Tag attribute value
            << "[" << expr::attr<boost::log::attributes::current_process_id::value_type>("ProcessID") << "] " // Current process ID
            << "[" << expr::attr<unsigned int>("LineID") << "] " // Line ID
            << expr::smessage // Log message
        );

        // Add the sink to the logging core
        logging::core::get()->add_sink(logdata_sink);

        // Set a filter for the sink
        logdata_sink->set_filter(expr::has_attr("Tag") && expr::attr<std::string>("Tag") == "LogDataTag");

        logging::add_common_attributes(); // Add attributes like timestamp

        // Initilaize the logging headers
        logInitHeaders();

        // Create the directory path for the controller specific flight run for parameters and gains used
        std::string flight_run_controller_specific_parameter_directory = flight_run_controller_specific_directory + "/" + "params";

        // Check if the direcotry exits, and create it if it doesn't
        if (!std::filesystem::exists(flight_run_controller_specific_parameter_directory))
        {
            std::filesystem::create_directories(flight_run_controller_specific_parameter_directory);
        }

        // Copy the flight parameters over
        std::string params_source_file = "./src/acsl_flight/params/flight_params/flight_main_params.json";
        std::stringstream params_target_ss;
        params_target_ss << flight_run_controller_specific_parameter_directory << "/flight_main_params.json" ;
        std::string params_target_file = params_target_ss.str();

        if (!std::filesystem::exists(params_source_file)) {
            FLIGHTSTACK_FATAL(MsgSource::LOGGER, "MAIN PARAMS FILE NOT PRESENT");
        }

        if (std::filesystem::exists(params_source_file)) {
            std::filesystem::copy(params_source_file, params_target_file);
        }

        // Copy the gains parameters over
        std::string gains_source_file = "./src/acsl_flight/params/control_algorithms/qrbp/MRAC_GEOMETRIC/gains_MRAC_GEOMETRIC.json";
        std::stringstream gains_target_ss;
        gains_target_ss << flight_run_controller_specific_parameter_directory << "/gains_MRAC_GEOMETRIC.json" ;
        std::string gains_target_file = gains_target_ss.str();

        if (!std::filesystem::exists(gains_source_file)) {
            FLIGHTSTACK_FATAL(MsgSource::LOGGER, "GAINS FILE NOT PRESENT");
        }

        if (std::filesystem::exists(gains_source_file)) {
            std::filesystem::copy(gains_source_file, gains_target_file);
        }

        // Return true if all successful
        return true;       

    } catch (const std::filesystem::filesystem_error& e) {
        FLIGHTSTACK_FATAL(MsgSource::LOGGER, "Filesystem error:", e.what());
    } catch (const std::exception& e) {
        FLIGHTSTACK_FATAL(MsgSource::LOGGER, "Exeption:", e.what());
    }

    return false; // IF there are errors
}

// Implementing virtual functions from Blackbox
void mrac_geometric_logger::logLogData() {
    // Log the data
    std::ostringstream oss;

    oss << ", "
        << CIM->t << ", "
        << CIM->alg_duration << ", "
        << CIM->x_tran(0) << ", "
        << CIM->x_tran(1) << ", "
        << CIM->x_tran(2) << ", "
        << CIM->x_tran(3) << ", "
        << CIM->x_tran(4) << ", "
        << CIM->x_tran(5) << ", "
        << CSM->x_tran_ref(0) << ", "
        << CSM->x_tran_ref(1) << ", "
        << CSM->x_tran_ref(2) << ", "
        << CSM->x_tran_ref(3) << ", "
        << CSM->x_tran_ref(4) << ", "
        << CSM->x_tran_ref(5) << ", "
        << CIM->x_tran_ref_dot(3) << ", "
        << CIM->x_tran_ref_dot(4) << ", "
        << CIM->x_tran_ref_dot(5) << ", "
        << CIM->r_user(0) << ", "
        << CIM->r_user(1) << ", "
        << CIM->r_user(2) << ", "
        << CIM->r_dot_user(0) << ", "
        << CIM->r_dot_user(1) << ", "
        << CIM->r_dot_user(2) << ", "
        << CIM->r_ddot_user(0) << ", "
        << CIM->r_ddot_user(1) << ", "
        << CIM->r_ddot_user(2) << ", "
        << CIM->e_tran(0) << ", "
        << CIM->e_tran(1) << ", "
        << CIM->e_tran(2) << ", "
        << CIM->e_tran(3) << ", "
        << CIM->e_tran(4) << ", "
        << CIM->e_tran(5) << ", "
        << CSM->e_tran_pos_I(0) << ", "
        << CSM->e_tran_pos_I(1) << ", "
        << CSM->e_tran_pos_I(2) << ", "
        << CIM->e_tran_pos_ref(0) << ", "
        << CIM->e_tran_pos_ref(1) << ", "
        << CIM->e_tran_pos_ref(2) << ", "
        << CSM->e_tran_pos_ref_I(0) << ", "
        << CSM->e_tran_pos_ref_I(1) << ", "
        << CSM->e_tran_pos_ref_I(2) << ", "
        << CIM->r_cmd_tran(0) << ", "
        << CIM->r_cmd_tran(1) << ", "
        << CIM->r_cmd_tran(2) << ", "
        << CIM->mu_tran_baseline(0) << ", "
        << CIM->mu_tran_baseline(1) << ", "
        << CIM->mu_tran_baseline(2) << ", "
        << CIM->mu_tran_adaptive(0) << ", "
        << CIM->mu_tran_adaptive(1) << ", "
        << CIM->mu_tran_adaptive(2) << ", "
        << CIM->mu_tran_I(0) << ", "
        << CIM->mu_tran_I(1) << ", "
        << CIM->mu_tran_I(2) << ", "
        << CIM->omega_d(0) << ", "
        << CIM->omega_d(1) << ", "
        << CIM->omega_d(2) << ", "
        << CIM->alpha_d(0) << ", "
        << CIM->alpha_d(1) << ", "
        << CIM->alpha_d(2) << ", "
        << CIM->omega(0) << ", "
        << CIM->omega(1) << ", "
        << CIM->omega(2) << ", "
        << CIM->rotation.r(0) << ", "
        << CIM->rotation.r(1) << ", "
        << CIM->rotation.r(2) << ", "
        << CSM->rotation.omega_m(0) << ", "
        << CSM->rotation.omega_m(1) << ", "
        << CSM->rotation.omega_m(2) << ", "
        << CIM->rotation.a_m(0) << ", "
        << CIM->rotation.a_m(1) << ", "
        << CIM->rotation.a_m(2) << ", "
        << CIM->rotation.e_m(0) << ", "
        << CIM->rotation.e_m(1) << ", "
        << CIM->rotation.e_m(2) << ", "
        << CIM->rotation.q_error.vec()(0) << ", "
        << CIM->rotation.q_error.vec()(1) << ", "
        << CIM->rotation.q_error.vec()(2) << ", "
        << CIM->rotation.e_omega(0) << ", "
        << CIM->rotation.e_omega(1) << ", "
        << CIM->rotation.e_omega(2) << ", "
        << CIM->rotation.s(0) << ", "
        << CIM->rotation.s(1) << ", "
        << CIM->rotation.s(2) << ", "
        << CIM->tau_rot_baseline(0) << ", "
        << CIM->tau_rot_baseline(1) << ", "
        << CIM->tau_rot_baseline(2) << ", "
        << CIM->tau_rot_adaptive(0) << ", "
        << CIM->tau_rot_adaptive(1) << ", "
        << CIM->tau_rot_adaptive(2) << ", "
        << CIM->u(0) << ", "
        << CIM->u(1) << ", "
        << CIM->u(2) << ", "
        << CIM->u(3) << ", "
        << CIM->Sat_Thrust(0) << ", "
        << CIM->Sat_Thrust(1) << ", "
        << CIM->Sat_Thrust(2) << ", "
        << CIM->Sat_Thrust(3) << ", "
        << (*cntrl_input)(0) << ", "
        << (*cntrl_input)(1) << ", "
        << (*cntrl_input)(2) << ", "
        << (*cntrl_input)(3) << ", "
        << CIM->dead_zone_value_translational << ", "
        << CIM->proj_op_activated_K_hat_x_translational << ", "
        << CIM->proj_op_activated_K_hat_r_translational << ", "
        << CIM->proj_op_activated_Theta_hat_translational << ", "
        << CIM->proj_op_activated_Theta1_hat_translational << ", "
        << CIM->aero_coeff.Cl_up << ", "
        << CIM->aero_coeff.Cl_lw << ", "
        << CIM->aero_coeff.Cd_up << ", "
        << CIM->aero_coeff.Cd_lw << ", "
        << CIM->aero_coeff.Cm_up << ", "
        << CIM->aero_coeff.Cm_lw << ", "
        << CIM->aero_states.v_norm_sq << ", "
        << CIM->aero_states.alpha << ", "
        << CIM->aero_states.alpha_up << ", "
        << CIM->aero_states.alpha_lw << ", "
        << CIM->aero_states.beta << ", "
        << CIM->aero_dyn.F_aero(0) << ", "
        << CIM->aero_dyn.F_aero(1) << ", "
        << CIM->aero_dyn.F_aero(2) << ", "
        << CIM->aero_dyn.M_aero(0) << ", "
        << CIM->aero_dyn.M_aero(1) << ", "
        << CIM->aero_dyn.M_aero(2) << ", "
        << CIM->aero_dyn.outer_loop_dynamic_inv(0) << ", "
        << CIM->aero_dyn.outer_loop_dynamic_inv(1) << ", "
        << CIM->aero_dyn.outer_loop_dynamic_inv(2) << ", "
        ;

        oss << (CIM->rotation.variable_structure_outer ? 4 : (CIM->rotation.two_layer ? 3 : 2)) << ", " << CSM->rotation.h << ", " << CSM->rotation.h_m << ", "
            << CSM->rotation.h_t << ", " << CIM->rotation.q_error.w() << ", " << CIM->rotation.g << ", " << CIM->rotation.g_t << ", "
            << CIM->rotation.jumped << ", " << CIM->rotation.reference_jumped << ", " << CIM->rotation.transient_jumped << ", "
            << CIM->rotation.state_storage << ", " << CIM->rotation.reference_storage << ", " << CIM->rotation.transient_storage << ", "
            << CIM->rotation.jump_storage_change << ", " << CIM->rotation.reference_jump_storage_change << ", " << CIM->rotation.transient_jump_storage_change << ", ";
        appendEigenData(oss, CSM->rotation.q_m.coeffs());
        appendEigenData(oss, CIM->rotation.q_reference_error.coeffs());
        appendEigenData(oss, CSM->rotation.q_t.coeffs());
        appendEigenData(oss, CSM->rotation.e_t);
        appendEigenData(oss, CIM->rotation.s_t);
        appendEigenData(oss, CIM->rotation.e_t_dot);
        appendEigenData(oss, CIM->rotation.q_target.coeffs());
        appendEigenData(oss, CIM->rotation.target_omega);
        appendEigenData(oss, CIM->rotation.target_alpha);
        appendEigenData(oss, CIM->rotation.phi);

        oss << CIM->translation.error_storage << ", " << CIM->translation.transient_storage << ", ";
        oss << CIM->vs_translation.clamp << ", " << CIM->vs_translation.error_storage << ", ";
        appendEigenData(oss, CSM->vs_translation.x_m);
        appendEigenData(oss, CIM->vs_translation.e);
        appendEigenData(oss, CIM->vs_translation.s);
        appendEigenData(oss, CIM->vs_translation.psi);
        appendEigenData(oss, CIM->vs_translation.phi);
        appendEigenData(oss, CSM->vs_translation.K);
        appendEigenData(oss, CIM->vs_translation.projection_h);
        appendEigenData(oss, CIM->vs_translation.projected);
        appendEigenData(oss, CSM->vs_translation.step_projected);
        appendEigenData(oss, CSM->translation.x_m);
        appendEigenData(oss, CSM->translation.e_t);
        appendEigenData(oss, CIM->translation.epsilon);
        appendEigenData(oss, CIM->translation.phi);
        appendEigenData(oss, CSM->translation.K_x);
        appendEigenData(oss, CSM->translation.K_r);
        appendEigenData(oss, CSM->translation.K_g);
        appendEigenData(oss, CSM->translation.Theta);

        // User helper functions to output the matrix data
        appendEigenData(oss, CIM->R_d);
        oss << 1 << ", " << CSM->generator.force_active << ", " << CSM->generator.heading_active << ", "
            << CSM->generator.h_F << ", " << CSM->generator.h_heading << ", " << CSM->generator.bridge << ", "
            << CIM->generator.rho_F << ", " << CIM->generator.rho_heading << ", " << CIM->generator.sigma << ", "
            << CIM->generator.force_restarted << ", " << CIM->generator.heading_restarted << ", "
            << CIM->generator.force_jumped << ", " << CIM->generator.heading_jumped << ", "
            << CSM->generator.nu << ", " << CIM->generator.nu_dot << ", ";
        // Eigen quaternion coeffs are logged as x,y,z,w; startup JSON uses w,x,y,z.
        appendEigenData(oss, CSM->generator.q_H.coeffs());
        appendEigenData(oss, CSM->generator.q_M.coeffs());
        appendEigenData(oss, CSM->generator.z);
        appendEigenData(oss, CSM->generator.omega_F);
        appendEigenData(oss, CIM->generator.alpha_F);
        appendEigenData(oss, CIM->generator.force_residual);
        // Total geometric mismatch in inertial N; actuator/allocation errors are separate.
        appendEigenData(oss, -CIM->u(0)*CIM->Rji.col(2)-CIM->mu_tran_I);
        appendEigenData(oss, CIM->R_d_dot);
        appendEigenData(oss, CIM->Rji);
        appendEigenData(oss, CSM->K_hat_x_tran);
        appendEigenData(oss, CSM->K_hat_r_tran);
        appendEigenData(oss, CSM->Theta_hat_tran);
        appendEigenData(oss, CSM->Theta1_hat_tran);
        appendEigenData(oss, CSM->rotation.K_s);
        appendEigenData(oss, CSM->rotation.K_r);
        appendEigenData(oss, CSM->rotation.Theta);

    BOOST_LOG(logger_logdata) << oss.str();
}

} // namespace _mrac_geometric_
} // namespace _qrbp_  