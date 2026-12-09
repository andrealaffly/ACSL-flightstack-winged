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
 * File:        MRAC_GEOMETRIC_NA_EBCI_TD_logger.hpp
 * Author:      Giri Mugundan Kumar
 * Date:        December 06, 2026
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 * 
 * Description: logging for the MRAC with SO(3) inner-loop controller. 
 *              Inherits the Blackbox class for logging and takes in the
 *              internal members for the MRAC_GEOMETRIC_NA_EBCI_TD.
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

#ifndef CONTROLLERS_MRAC_GEOMETRIC_NA_EBCI_TD_LOGGER_HPP_
#define CONTROLLERS_MRAC_GEOMETRIC_NA_EBCI_TD_LOGGER_HPP_

#include "MRAC_GEOMETRIC_NA_EBCI_TD_members.hpp"     // Include for all the members of the MRAC_GEOMETRIC_NA_EBCI_TD class
#include "flight_log.hpp"                    // Include for the virtual class for logging
#include "message_helpers.hpp"                // Include for the logging functionality

using namespace _flightstack_;

using namespace _flight_log_;

namespace _quadm_{
namespace _mrac_geometric_na_ebci_{

class mrac_geometric_na_ebci_logger : public blackbox
{
    public:
        // Constructor
        mrac_geometric_na_ebci_logger(controller_internal_members* cim, 
                          controller_integrated_state_members* csm,
                          Eigen::Vector<float, 8>* control_input,
                          const std::string & controller_log_dir_);

        // Implementing functions from blackbox
        void logInitHeaders();
        bool logInitLogging();
        void logLogData();

    private:
        // Pointers to store the address of internal members of the controller
        controller_internal_members* CIM;   

        // Pointers to store the address of internal integrated state members of the controller
        controller_integrated_state_members* CSM; 

        // Control input vector
        Eigen::Vector<float, 8>* cntrl_input;

        // Global Log directory
        std::string flight_run_log_directory;
};

} // namespace _mrac_geometric_na_ebci_
} // namespace _quadm_

#endif  // CONTROLLERS_MRAC_GEOMETRIC_NA_EBCI_TD_LOGGER_HPP_