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
 * File:        PID_GEOMETRIC_logger.hpp
 * Author:      Xavier Casanova, Giri Mugundan Kumar
 * Date:        December 19, 2026
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 * 
 * Description: logging for the PID with SO(3) inner-loop controller. 
 *              Inherits the Blackbox class for logging and takes in the
 *              internal members for the PID_GEOMETRIC.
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

#ifndef CONTROLLERS_PID_GEOMETRIC_LOGGER_HPP_
#define CONTROLLERS_PID_GEOMETRIC_LOGGER_HPP_

#include "PID_GEOMETRIC_members.hpp"     // Include for all the members of the PID_GEOMETRIC class
#include "flight_log.hpp"                    // Include for the virtual class for logging
#include "message_helpers.hpp"                // Include for the logging functionality

using namespace _flightstack_;

using namespace _flight_log_;

namespace _cruzat2_{
namespace _pid_geometric_{

class pid_geometric_logger : public blackbox
{
    public:
        // Constructor
        pid_geometric_logger(controller_internal_parameters* cip, 
                          controller_internal_members* cim, 
                          controller_integrated_state_members* csm,
                          Eigen::Vector<float, 8>* control_input,
                          Eigen::Vector<float, 8>* servo_input,
                          const std::string & controller_log_dir_);

        // Implementing functions from blackbox
        void logInitHeaders();
        bool logInitLogging();
        void logLogData();

    private:
        // Pointers to store the address of internal parameters of the controller
        controller_internal_parameters* CIP;

        // Pointers to store the address of internal members of the controller
        controller_internal_members* CIM;   

        // Pointers to store the address of internal integrated state members of the controller
        controller_integrated_state_members* CSM; 

        // Control input vector
        Eigen::Vector<float, 8>* cntrl_input;

        // Servo input vector
        Eigen::Vector<float, 8>* srv_input;

        // Global Log directory
        std::string flight_run_log_directory;
};

} // namespace _pid_geometric_
} // namespace _cruzat2_

#endif  // CONTROLLERS_PID_GEOMETRIC_LOGGER_HPP_