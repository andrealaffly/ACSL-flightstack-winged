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
 * File:        PID_GEOMETRIC_logger.cpp
 * Author:      Xavier Casanova, Giri Mugundan Kumar
 * Date:        December 19, 2026
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 * 
 * Description: logging for the PID GEOMETRIC controller. Inherits the Blackbox class
 *              for logging and takes in the internal members for the PID GEOMETRIC.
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

#include "PID_GEOMETRIC_logger.hpp"

namespace _cruzat2_{
namespace _pid_geometric_{

pid_geometric_logger::pid_geometric_logger(controller_internal_parameters* cip, 
                                             controller_internal_members* cim, 
                                             controller_integrated_state_members* csm, 
                                             Eigen::Vector<float, 8>* control_input, 
                                             Eigen::Vector<float, 8>* servo_input, 
                                             const std::string & controller_log_dir_) : 
                                            CIP(cip), CIM(cim), CSM(csm), cntrl_input(control_input), srv_input(servo_input),
                                            flight_run_log_directory(controller_log_dir_)
{
    // Initilize the logging from blackbox class.
    if(logInitLogging()) {FLIGHTSTACK_INFO(MsgSource::LOGGER, "cruzat2 PID_GEOMETRIC Logger Created");};
}

// Implementing virtual functions from Blackbox
void pid_geometric_logger::logInitHeaders() {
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
        << "User Position x [m], "
        << "User Position y [m], "
        << "User Position z [m], "
        << "User Velocity x [m/s], "
        << "User Velocity y [m/s], "
        << "User Velocity z [m/s], "
        << "User Acceleration x [m/s^2], "
        << "User Acceleration y [m/s^2], "
        << "User Acceleration z [m/s^2], "
        << "User Yaw [rad], "
        << "User Yaw Rate [rad/s], "
        << "User Pitch [rad], "
        << "User Pitch Rate [rad/s], "
        << "Error in x [m], "
        << "Error in y [m], "
        << "Error in z [m], "
        << "Error in vx [m/s], "
        << "Error in vy [m/s], "
        << "Error in vz [m/s], "
        << "Integral Error in x [m s], "
        << "Integral Error in y [m s], "
        << "Integral Error in z [m s], "
        << "mu_raw x [N], "
        << "mu_raw y [N], "
        << "mu_raw z [N], "
        << "mu_limited x [N], "
        << "mu_limited y [N], "
        << "mu_limited z [N], "
        << "mu_I x [N], "
        << "mu_I y [N], "
        << "mu_I z [N], "
        << "mu_I_dot x [N/s], "
        << "mu_I_dot y [N/s], "
        << "mu_I_dot z [N/s], "
        << "Desired w_x [rad/s], "
        << "Desired w_y [rad/s], "
        << "Desired w_z [rad/s], "
        << "Desired w_x_dot [rad/s^2], "
        << "Desired w_y_dot [rad/s^2], "
        << "Desired w_z_dot [rad/s^2], "
        << "w_x [rad/s], "
        << "w_y [rad/s], "
        << "w_z [rad/s], "
        << "Xi_e x [-], "
        << "Xi_e y [-], "
        << "Xi_e z [-], "
        << "Error in w_x [rad/s], "
        << "Error in w_y [rad/s], "
        << "Error in w_z [rad/s], "
        << "Integral Xi_e x [s], "
        << "Integral Xi_e y [s], "
        << "Integral Xi_e z [s], "
        << "Tau x [Nm], "
        << "Tau y [Nm], "
        << "Tau z [Nm], "
        << "Control input 1 [N], "
        << "Control input 2 [Nm], "
        << "Control input 3 [Nm], "
        << "Control input 4 [Nm], "
        << "Control input 5 [N], "
        << "Force x Motor Right [N], "
        << "Force z Motor Right [N], "
        << "Force x Motor Left [N], "
        << "Force z Motor Left [N], "
        << "Force Motor Tail [N], "
        << "Thrust Motor Right [N], "
        << "Thrust Motor Left [N], "
        << "Thrust Motor Tail [N], "
        << "Saturated Thrust Motor Right [N], "
        << "Saturated Thrust Motor Left [N], "
        << "Saturated Thrust Motor Tail [N], "
        << "Tilt Right [deg], "
        << "Tilt Left [deg], "
        << "Saturated Tilt Right [deg], "
        << "Saturated Tilt Left [deg], "
        << "Normalized Thrust Right [-], "
        << "Normalized Thrust Left [-], "
        << "Normalized Thrust Tail [-], "
        << "Normalized Servo Aileron [-], "
        << "Normalized Servo Elevator [-], "
        << "Normalized Servo Rudder [-], "
        << "Normalized Servo Tilt Right [-], "
        << "Normalized Servo Tilt Left [-], "
        ;     

        // Use the helper function to create the header for the matrix data
        generateMatrixHeaders(oss, "R_d", CIM->R_d, "[-]");
        generateMatrixHeaders(oss, "R_d_dot", CIM->R_d_dot, "[-]" );
        generateMatrixHeaders(oss, "R_ji", CIM->Rji, "[-]");

    BOOST_LOG(logger_logdata) << oss.str();
}

// Implementing virtual functions from Blackbox
bool pid_geometric_logger::logInitLogging() {
    try {
        // Create the directory path for the controller specific flight run logs
        std::string flight_run_controller_specific_directory = flight_run_log_directory + "/" + "PID_GEOMETRIC";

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
        std::string gains_source_file = "./src/acsl_flight/params/control_algorithms/cruzat2/PID_GEOMETRIC/gains_PID_GEOMETRIC.json";
        std::stringstream gains_target_ss;
        gains_target_ss << flight_run_controller_specific_parameter_directory << "/gains_PID_GEOMETRIC.json" ;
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
void pid_geometric_logger::logLogData() {
    // Log the data
    std::ostringstream oss;

    oss << ", "
        << CIM->t << ", "
        << CIM->alg_duration << ", "
        << CIM->x_tran_pos(0) << ", "
        << CIM->x_tran_pos(1) << ", "
        << CIM->x_tran_pos(2) << ", "
        << CIM->x_tran_vel(0) << ", "
        << CIM->x_tran_vel(1) << ", "
        << CIM->x_tran_vel(2) << ", "
        << CIM->r_user(0) << ", "
        << CIM->r_user(1) << ", "
        << CIM->r_user(2) << ", "
        << CIM->r_dot_user(0) << ", "
        << CIM->r_dot_user(1) << ", "
        << CIM->r_dot_user(2) << ", "
        << CIM->r_ddot_user(0) << ", "
        << CIM->r_ddot_user(1) << ", "
        << CIM->r_ddot_user(2) << ", "
        << CIM->psi_user << ", "
        << CIM->psi_dot_user << ", "
        << CIM->theta_user << ", "
        << CIM->theta_dot_user << ", "
        << CIM->e_tran_pos(0) << ", "
        << CIM->e_tran_pos(1) << ", "
        << CIM->e_tran_pos(2) << ", "
        << CIM->e_tran_vel(0) << ", "
        << CIM->e_tran_vel(1) << ", "
        << CIM->e_tran_vel(2) << ", "
        << CSM->e_tran_pos_I(0) << ", "
        << CSM->e_tran_pos_I(1) << ", "
        << CSM->e_tran_pos_I(2) << ", "
        << CIM->mu_tran_raw(0) << ", "
        << CIM->mu_tran_raw(1) << ", "
        << CIM->mu_tran_raw(2) << ", "
        << CIM->mu_tran_limited(0) << ", "
        << CIM->mu_tran_limited(1) << ", "
        << CIM->mu_tran_limited(2) << ", "
        << CIM->mu_tran_I(0) << ", "
        << CIM->mu_tran_I(1) << ", "
        << CIM->mu_tran_I(2) << ", "
        << CIM->mu_tran_I_dot(0) << ", "
        << CIM->mu_tran_I_dot(1) << ", "
        << CIM->mu_tran_I_dot(2) << ", "
        << CIM->omega_d(0) << ", "
        << CIM->omega_d(1) << ", "
        << CIM->omega_d(2) << ", "
        << CIM->alpha_d(0) << ", "
        << CIM->alpha_d(1) << ", "
        << CIM->alpha_d(2) << ", "
        << CIM->omega(0) << ", "
        << CIM->omega(1) << ", "
        << CIM->omega(2) << ", "
        << CIM->Xi_e(0) << ", "
        << CIM->Xi_e(1) << ", "
        << CIM->Xi_e(2) << ", "
        << CIM->omega_e(0) << ", "
        << CIM->omega_e(1) << ", "
        << CIM->omega_e(2) << ", "
        << CSM->Xi_e_I(0) << ", "
        << CSM->Xi_e_I(1) << ", "
        << CSM->Xi_e_I(2) << ", "
        << CIM->tau_rot(0) << ", "
        << CIM->tau_rot(1) << ", "
        << CIM->tau_rot(2) << ", "
        << CIM->u(0) << ", "
        << CIM->u(1) << ", "
        << CIM->u(2) << ", "
        << CIM->u(3) << ", "
        << CIM->u(4) << ", "
        << CIM->motor_forces(0) << ", "
        << CIM->motor_forces(1) << ", "
        << CIM->motor_forces(2) << ", "
        << CIM->motor_forces(3) << ", "
        << CIM->motor_forces(4) << ", "
        << CIM->Thrust(0) << ", "
        << CIM->Thrust(1) << ", "
        << CIM->Thrust(2) << ", "
        << CIM->Sat_Thrust(0) << ", "
        << CIM->Sat_Thrust(1) << ", "
        << CIM->Sat_Thrust(2) << ", "
        << CIM->tilt(0) << ", "
        << CIM->tilt(1) << ", "
        << CIM->Sat_tilt(0) << ", "
        << CIM->Sat_tilt(1) << ", "
        << (*cntrl_input)(MOTOR_RIGHT) << ", "
        << (*cntrl_input)(MOTOR_LEFT) << ", "
        << (*cntrl_input)(MOTOR_TAIL) << ", "
        << (*srv_input)(SERVO_AILERON) << ", "
        << (*srv_input)(SERVO_ELEVATOR) << ", "
        << (*srv_input)(SERVO_RUDDER) << ", "
        << (*srv_input)(SERVO_TILT_RIGHT) << ", "
        << (*srv_input)(SERVO_TILT_LEFT) << ", "
        ;

        // User helper functions to output the matrix data
        appendEigenData(oss, CIM->R_d);
        appendEigenData(oss, CIM->R_d_dot);
        appendEigenData(oss, CIM->Rji);

    BOOST_LOG(logger_logdata) << oss.str();
}

} // namespace _pid_geometric_
} // namespace _cruzat2_  