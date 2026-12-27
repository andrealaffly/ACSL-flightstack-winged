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
 * File:        setpoint_trajectory.hpp
 * Author:      Giri Mugundan Kumar
 * Date:        December 21, 2026
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 * Description: Header file for the setpoint trajectory. The trajectory file gives the setpoints and the limits,
 *              setpoint_planner plans the legs before the flight (flight_params.cpp), and this class evaluates
 *              them at the controller time: position, velocity, acceleration, yaw and pitch with their rates.
 *              Holds and the landing are legs of the plan too.
 * GitHub:    https://github.com/andrealaffly/ACSL-flightstack-winged
 **********************************************************************************************************************/

#ifndef SETPOINT_TRAJECTORY_HPP_
#define SETPOINT_TRAJECTORY_HPP_

#include "user_defined_trajectory_base.hpp" // Include for the base trajectory class
#include "flight_params.hpp"                // Include for the flight params
#include "message_helpers.hpp"              // Include for the flightstack global functions
#include "global_config.hpp"                // Include for the SIMULATION_LOCKSTEP switch

// SIMULATION_LOCKSTEP: pull in the lockstep trajectroy only when the switch is on.
// See global_config.hpp and lockstep_trajectory.hpp for details.
#if SIMULATION_LOCKSTEP
#include "lockstep_trajectory.hpp"          // Include for the lockstep trajectory class
#endif

using namespace _user_defined_trajectory_base_;

// Use the namespace _flightstack_ for the global functions
using namespace _flightstack_;

namespace _setpoint_trajectory_{

#if !SIMULATION_LOCKSTEP // Normal flight build: the real class (evaluates the trajectory planned from the setpoints)

class setpoint_trajectory : public trajectory_base
{
    public:
        // Constructor
        setpoint_trajectory(flight_params* p);

        // Function to update the user defined trajectory according to the controller time
        void updateUserDefinedTrajectory(double controller_time);

    private: 
        /// Instance of the flight_params_ptr to point to the flight_parameter object in
        /// flight_main.cpp
        flight_params* flight_params_ptr;

        // Function that updates the user-defined yaw, yaw_dot, and yaw_dot_dot based on the time at which 
        // it is requested to be evaluated
        void updateUserDefinedYaw();

        // Function that updates the user-defined pitch, pitch_dot, and pitch_dot_dot
        void updateUserDefinedPitch();

        // Function to extract and set the polynomial coefficient matrices
        void setPolynomialCoefficientMatrices();

        // Function to adjust the time to be fed to the various polynomials and identify the leg of the trajectory
        std::pair<double, int> polynomialTimeAdjusted(double time);

        // Internal time for the setpoint trajectory
        double internal_time;

        // current time adjusted with respect to the trajectory leg
        double internal_time_adjusted; 

        // leg of the trajectory in which I am
        int segment_; 

        // Polynomial coefficients, one row per leg
        MatrixXd position_coef_x_;
        MatrixXd position_coef_y_;
        MatrixXd position_coef_z_;
        MatrixXd velocity_coef_x_;
        MatrixXd velocity_coef_y_;
        MatrixXd velocity_coef_z_;
        MatrixXd acceleration_coef_x_;
        MatrixXd acceleration_coef_y_;
        MatrixXd acceleration_coef_z_;
        MatrixXd yaw_coef_;
        MatrixXd yaw_rate_coef_;
        MatrixXd yaw_rate_dot_coef_;
        MatrixXd pitch_coef_;
        MatrixXd pitch_rate_coef_;
        MatrixXd pitch_rate_dot_coef_;
};

#else  // SIMULATION_LOCKSTEP build: same name, simulator-fed implementation
// Every controller declares "setpoint_trajectory ud;". This alias makes it a lockstep_trajectory,
// which ignores the controller time and returns the reference the simulator sent this step.
// No controller code changes.
using setpoint_trajectory = lockstep_trajectory;
#endif // SIMULATION_LOCKSTEP


} // namespace _setpoint_trajectory_

#endif // SETPOINT_TRAJECTORY_HPP_
