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
 * File:        flight_params.cpp
 * Author:      Giri Mugundan Kumar
 * Date:        April 30, 2024
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 * 
 * Description: Define file for the main flight parameters that will be
 *              used for the entire controller.
 * 
 * GitHub:    https://github.com/andrealaffly/ACSL-flightstack-winged
 **********************************************************************************************************************/

#include "flight_params.hpp"
#include <algorithm>   // For std::find in the trajectory file key check

namespace _flight_params_
{
    // Define the parameter reader function
    flight_params FlightConfigReader::readFlightConfig(const std::string& jsonFile)
    {
        std::ifstream file(jsonFile);
        json j;
        file >> j;

        flight_params read;
        read.arm_time = j["FlightMainParams"]["arm_time"];
        read.min_thrust_after_arm = j["FlightMainParams"]["min_thrust_after_arm"];
        read.start_time = j["FlightMainParams"]["start_time"];
        read.user_defined_trajectory_file = j["FlightMainParams"]["user_defined_trajectory_file"].get<std::string>();
        read.mocap = j["FlightMainParams"]["mocap"];
        read.vio = j["FlightMainParams"]["vio"];
        read.weatherApp = j["FlightMainParams"]["weatherApp"];
        read.controller_rate = j["FlightMainParams"]["controller_rate"];

        // The mission arms first, then starts the trajectory
        if (read.arm_time < MIN_TIME_BEFORE_ARM) {
            FLIGHTSTACK_FATAL(MsgSource::PARAMS, "FlightMainParams: arm_time must be at least", MIN_TIME_BEFORE_ARM, "s");
        }
        if (read.start_time - read.arm_time < MIN_ARM_TO_START_TIME) {
            FLIGHTSTACK_FATAL(MsgSource::PARAMS, "FlightMainParams: start_time must be at least", MIN_ARM_TO_START_TIME, "s after arm_time");
        }

        // Motor failure emulation (optional section: disabled if it is missing)
        if (j.contains("MotorFailureParams")) {
            const auto& mf = j["MotorFailureParams"];
            read.motor_failure.enabled                    = mf["enabled"];
            read.motor_failure.motor_id                   = mf["motor_id"];
            read.motor_failure.failure_time_after_takeoff = mf["failure_time_after_takeoff"];
            read.motor_failure.total_efficiency           = mf["total_efficiency"];

            if (read.motor_failure.motor_id < 1 || read.motor_failure.motor_id > 8 ||
                read.motor_failure.failure_time_after_takeoff < 0.0 ||
                read.motor_failure.total_efficiency < 0.0 || read.motor_failure.total_efficiency > 1.0) {
                FLIGHTSTACK_FATAL(MsgSource::PARAMS, "MotorFailureParams: motor_id must be 1..8, failure_time_after_takeoff >= 0 and "
                                  "total_efficiency 0..1");
                std::exit(EXIT_FAILURE);
            }
        }

        // Read in the setpoint trajectory from the trajectory file and plan it.
        read.setpoint_traj_params = readSetpointTrajectoryConfig(read.user_defined_trajectory_file);

        // Set the landing start and end times from the planned trajectory (holds and landing are part of it)
        read.landing_start_time = read.start_time + read.setpoint_traj_params.landing_start_time;
        read.landing_end_time = read.start_time + read.setpoint_traj_params.leg_times_.back();

        // Define the end time 
        // Disarm after the flight ends. this will be a second after landing.
        read.end_time = read.landing_end_time + DISARM_AFTER_LANDING_BUFFER_TIME;

        // If you are running with no vision fusion - send out a warning.
        if (!read.vio && !read.mocap)
        {
            FLIGHTSTACK_WARNING(MsgSource::PARAMS, "NO VIO and NO Mocap threads active. Make sure your GPS is functional.");

            // sleep for 4s so that the user can see the warning message
            // Countdown loop till flight start
            for (int i = COUNTDOWN_TO_FLIGHT_NO_VISION; i > 0; --i) { 
                std::cout << COLOR_ORANGE << "\r" << "FLIGHT STARTS IN: " << i << COLOR_RESET << std::flush;   // Overwrite the line
                usleep(1000000); // Sleep for 1,000,000 microseconds (1 second)
            }
        }

        return read;
    }

    // Define the paramter print table function
    void FlightConfigReader::printParameterTable(const flight_params& run_params)
    {
        // Set table formatting
        std::cout << "\n" << std::endl;                 // Go to newline 
        std::cout << std::left << std::setw(COL_WIDTH); // Set column width for alignment

        // Print the table with color coding
        // PARAMETERS: 
        // 1. Arm Time
        // 2. Minimum Thrust After Arm
        // 3. Flight Start time
        // 4. Trajectory to be used, its setpoints, yaw and pitch
        // 5. Mocap for Fusion
        // 6. VIO for Fusion
        // 7. Controller Period
        // 8. Landing Start Time
        // 9. Landing End Time
        // 10. Total Flight time
        std::cout << COLOR_ORANGE << "FLIGHT PARAMETERS IN USE:" << COLOR_RESET << std::endl;

        std::cout << std::setw(COL_WIDTH) << COLOR_BLUE << "VEHICLE ARM TIME:" << COLOR_RESET
                  << COLOR_GREEN << run_params.arm_time << "s" COLOR_RESET << std::endl;

        std::cout << std::setw(COL_WIDTH) << COLOR_BLUE << "THRUST AFTER ARM:" << COLOR_RESET
                  << COLOR_GREEN << run_params.min_thrust_after_arm << COLOR_RESET << std::endl;                  

        std::cout << std::setw(COL_WIDTH) << COLOR_BLUE << "FLIGHT START TIME:" << COLOR_RESET
                  << COLOR_GREEN << run_params.start_time << "s" COLOR_RESET << std::endl;

        std::cout << std::setw(COL_WIDTH) << COLOR_BLUE << "TRAJECTORY FILE:" << COLOR_RESET
                  << COLOR_GREEN << run_params.user_defined_trajectory_file << COLOR_RESET << std::endl;

        std::cout << std::setw(COL_WIDTH) << COLOR_BLUE << "SETPOINTS:" << COLOR_RESET
                  << COLOR_GREEN << run_params.setpoint_traj_params.setpoints.size() << " ("
                  << run_params.setpoint_traj_params.num_legs << " legs, holds and landing included)"
                  << COLOR_RESET << std::endl;

        std::cout << std::setw(COL_WIDTH) << COLOR_BLUE << "YAW:" << COLOR_RESET
                  << COLOR_GREEN << (run_params.setpoint_traj_params.yaw_path_tangent ? "PATH TANGENT" : "SETPOINTS")
                  << COLOR_RESET << std::endl;

        std::cout << std::setw(COL_WIDTH) << COLOR_BLUE << "PITCH:" << COLOR_RESET
                  << COLOR_GREEN << (run_params.setpoint_traj_params.uses_pitch ? "SETPOINTS" : "NO")
                  << COLOR_RESET << std::endl;

        std::cout << std::setw(COL_WIDTH) << COLOR_BLUE << "MOCAP:" << COLOR_RESET
                  << (run_params.mocap ? COLOR_GREEN : COLOR_RED)
                  << (run_params.mocap ? "YES" : "NO") << COLOR_RESET << std::endl;

        std::cout << std::setw(COL_WIDTH) << COLOR_BLUE << "VIO:" << COLOR_RESET
                  << (run_params.vio ? COLOR_GREEN : COLOR_RED)
                  << (run_params.vio ? "YES" : "NO") << COLOR_RESET << std::endl;
        
        std::cout << std::setw(COL_WIDTH) << COLOR_BLUE << "WeatherAPP:" << COLOR_RESET
                  << (run_params.weatherApp ? COLOR_GREEN : COLOR_RED)
                  << (run_params.weatherApp ? "YES" : "NO") << COLOR_RESET << std::endl;

        std::cout << std::setw(COL_WIDTH) << COLOR_BLUE << "CONTROLLER PERIOD:" << COLOR_RESET
                  << COLOR_GREEN << run_params.controller_rate << "ms" << COLOR_RESET << std::endl;

        std::cout << std::setw(COL_WIDTH) << COLOR_BLUE << "LANDING START TIME:" << COLOR_RESET
                  << COLOR_GREEN << run_params.landing_start_time << "s" COLOR_RESET << std::endl;

        std::cout << std::setw(COL_WIDTH) << COLOR_BLUE << "LANDING END TIME:" << COLOR_RESET
                  << COLOR_GREEN << run_params.landing_end_time << "s" COLOR_RESET << std::endl;

        std::cout << std::setw(COL_WIDTH) << COLOR_BLUE << "TOTAL FLIGHT TIME:" << COLOR_RESET
                  << COLOR_GREEN << run_params.end_time << "s" COLOR_RESET << std::endl;

        std::cout << std::setw(COL_WIDTH) << COLOR_BLUE << "MOTOR FAILURE:" << COLOR_RESET;
        if (run_params.motor_failure.enabled) {
            std::cout << COLOR_RED << "MOTOR " << run_params.motor_failure.motor_id << " -> "
                      << run_params.motor_failure.total_efficiency * 100.0 << "% AT "
                      << run_params.motor_failure.failure_time_after_takeoff << "s AFTER TAKEOFF (FLIGHT TIME "
                      << run_params.start_time + run_params.motor_failure.failure_time_after_takeoff << "s)"
                      << COLOR_RESET << std::endl;
        } else {
            std::cout << COLOR_GREEN << "NO" << COLOR_RESET << std::endl;
        }

    }

    // Define the user defined setpoint trajectory reader function: reads the setpoints and the limits, checks
    // them and plans the trajectory. Any mistake stops the program with a message, before the flight.
    //
    // Pseudocode:
    //   read the JSON file; refuse any unknown key
    //   yaw_mode: "path_tangent" or "setpoints"
    //   limits: max_velocity_xyz, max_acceleration_xyz, max_jerk_xyz, 3 positive numbers each
    //   setpoints (at least 2), for each one:
    //     xyz (3 numbers); hold_s (>= 0) makes it a stop
    //     yaw_deg (yaw_mode "setpoints" only), else the yaw before is kept
    //     yaw_turn_deg: only with hold_s, and not on the first setpoint
    //     pitch_deg, else the pitch before is kept
    //   yaw_limits (always), pitch_limits with min_deg, max_deg (when a pitch is given; every pitch within them)
    //   geofence (optional): every setpoint inside
    //   planSetpointTrajectory
    //   refuse if nothing moves, a coefficient is not finite, or the planned trajectory leaves the geofence
    _setpoint_trajectory_::SetpointTrajectoryInfo FlightConfigReader::readSetpointTrajectoryConfig(const std::string& fileName)
    {
        using namespace _setpoint_trajectory_;

        // Define the path where the user-defined trajectory JSON files are located
        const std::string path = "./src/acsl_flight/params/user_defined_trajectory/";

        // Concatenate the path with the file name
        std::string jsonFile = path + fileName;

        // Create object to return
        SetpointTrajectoryInfo info;

        std::ifstream file(jsonFile);
        if (!file.is_open()) {
            throw std::runtime_error("Could not open file: " + jsonFile);
        }

        nlohmann::json j;
        file >> j;

        const double deg2rad = M_PI / 180.0;

        // Stops the program with a message about the trajectory file
        auto refuse = [&fileName](const std::string& message) {
            FLIGHTSTACK_FATAL(MsgSource::PARAMS, "Trajectory file " + fileName + ": " + message);
        };

        // Checks that object only has the allowed keys (a misspelled key would be ignored otherwise)
        auto checkKeys = [&refuse](const nlohmann::json& object, const std::vector<std::string>& allowed,
                                   const std::string& name) {
            if (!object.is_object()) {
                refuse(name + " must be a JSON object");
            }
            for (const auto& item : object.items()) {
                if (std::find(allowed.begin(), allowed.end(), item.key()) == allowed.end()) {
                    refuse(name + " has an unknown key: " + item.key());
                }
            }
        };

        // Reads object[key] as a finite number
        auto readNumber = [&refuse](const nlohmann::json& object, const std::string& key) {
            if (!object.contains(key) || !object[key].is_number() || !std::isfinite(object[key].get<double>())) {
                refuse(key + " must be a number");
            }
            return object[key].get<double>();
        };

        // Reads object[key] as a positive number
        auto readPositive = [&refuse, &readNumber](const nlohmann::json& object, const std::string& key) {
            const double value = readNumber(object, key);
            if (value <= 0.0) {
                refuse(key + " must be positive");
            }
            return value;
        };

        // Reads object[key] as 3 finite numbers
        auto readVector3 = [&refuse](const nlohmann::json& object, const std::string& key) {
            if (!object.contains(key) || !object[key].is_array() || object[key].size() != 3) {
                refuse(key + " must be 3 numbers");
            }
            Eigen::Vector3d vector;
            for (int axis = 0; axis < 3; ++axis) {
                if (!object[key][axis].is_number() || !std::isfinite(object[key][axis].get<double>())) {
                    refuse(key + " must be 3 numbers");
                }
                vector(axis) = object[key][axis].get<double>();
            }
            return vector;
        };

        checkKeys(j, {"yaw_mode", "limits", "yaw_limits", "pitch_limits", "geofence", "setpoints"}, "the file");

        // Yaw mode
        if (!j.contains("yaw_mode") || !j["yaw_mode"].is_string() ||
            (j["yaw_mode"] != "path_tangent" && j["yaw_mode"] != "setpoints")) {
            refuse("yaw_mode must be \"path_tangent\" or \"setpoints\"");
        }
        info.yaw_path_tangent = (j["yaw_mode"] == "path_tangent");

        // Position limits per axis
        if (!j.contains("limits")) {
            refuse("limits is missing");
        }
        const nlohmann::json& limits = j["limits"];
        checkKeys(limits, {"max_velocity_xyz", "max_acceleration_xyz", "max_jerk_xyz"}, "limits");
        info.max_velocity = readVector3(limits, "max_velocity_xyz");
        info.max_acceleration = readVector3(limits, "max_acceleration_xyz");
        info.max_jerk = readVector3(limits, "max_jerk_xyz");
        if (info.max_velocity.minCoeff() <= 0.0 || info.max_acceleration.minCoeff() <= 0.0 ||
            info.max_jerk.minCoeff() <= 0.0) {
            refuse("the limits must be positive");
        }

        // Setpoints
        const nlohmann::json& setpoints = j["setpoints"];
        if (!setpoints.is_array() || setpoints.size() < 2) {
            refuse("setpoints must be a list of at least 2 setpoints: the start and one more");
        }
        double pitch = 0.0;
        for (const auto& item : setpoints)
        {
            checkKeys(item, {"xyz", "hold_s", "yaw_deg", "yaw_turn_deg", "pitch_deg"}, "a setpoint");

            TrajectorySetpoint setpoint;
            setpoint.position = readVector3(item, "xyz");

            // A setpoint with a hold time stops there, the others are flown through
            setpoint.stop = item.contains("hold_s");
            setpoint.hold_time = setpoint.stop ? readNumber(item, "hold_s") : 0.0;
            if (setpoint.hold_time < 0.0) {
                refuse("hold_s must be at least 0");
            }

            // Yaw: the yaw before is kept when a setpoint does not give one (the start yaw is 0)
            setpoint.yaw = 0.0;
            setpoint.keep_yaw = !item.contains("yaw_deg");
            if (item.contains("yaw_deg")) {
                if (info.yaw_path_tangent) {
                    refuse("yaw_deg needs yaw_mode \"setpoints\"");
                }
                setpoint.yaw = readNumber(item, "yaw_deg") * deg2rad;
            }

            // Turn in place at a stop, before its hold: needs hold_s, and not at the start (on the ground)
            if (item.contains("yaw_turn_deg")) {
                if (!setpoint.stop || info.setpoints.empty()) {
                    refuse("yaw_turn_deg is a turn in place at a stop: it needs hold_s, and not on the first setpoint");
                }
                setpoint.yaw_turn = readNumber(item, "yaw_turn_deg") * deg2rad;
            }

            // Pitch: the last value is kept when a setpoint does not give one
            if (item.contains("pitch_deg")) {
                pitch = readNumber(item, "pitch_deg") * deg2rad;
                info.uses_pitch = true;
            }
            setpoint.pitch = pitch;

            info.setpoints.push_back(setpoint);
        }

        // Yaw limits (the yaw is planned in both yaw modes)
        if (!j.contains("yaw_limits")) {
            refuse("yaw_limits is missing");
        }
        checkKeys(j["yaw_limits"], {"max_rate_deg_s", "max_acceleration_deg_s2", "max_jerk_deg_s3"}, "yaw_limits");
        info.yaw_limits = {readPositive(j["yaw_limits"], "max_rate_deg_s") * deg2rad,
                           readPositive(j["yaw_limits"], "max_acceleration_deg_s2") * deg2rad,
                           readPositive(j["yaw_limits"], "max_jerk_deg_s3") * deg2rad};

        // Pitch limits and bounds, needed when the setpoints give a pitch
        if (info.uses_pitch) {
            if (!j.contains("pitch_limits")) {
                refuse("pitch_limits is missing (the setpoints give a pitch)");
            }
            const nlohmann::json& pitch_limits = j["pitch_limits"];
            checkKeys(pitch_limits, {"min_deg", "max_deg", "max_rate_deg_s", "max_acceleration_deg_s2",
                                     "max_jerk_deg_s3"}, "pitch_limits");
            info.pitch_limits = {readPositive(pitch_limits, "max_rate_deg_s") * deg2rad,
                                 readPositive(pitch_limits, "max_acceleration_deg_s2") * deg2rad,
                                 readPositive(pitch_limits, "max_jerk_deg_s3") * deg2rad};
            const double pitch_min = readNumber(pitch_limits, "min_deg") * deg2rad;
            const double pitch_max = readNumber(pitch_limits, "max_deg") * deg2rad;
            for (const TrajectorySetpoint& setpoint : info.setpoints) {
                if (setpoint.pitch < pitch_min || setpoint.pitch > pitch_max) {
                    refuse("every pitch must be between min_deg and max_deg of pitch_limits");
                }
            }
        }

        // Geofence (optional): every setpoint must be inside, and the planned trajectory is checked below
        if (j.contains("geofence")) {
            checkKeys(j["geofence"], {"min_xyz", "max_xyz"}, "geofence");
            info.geofence = true;
            info.geofence_min = readVector3(j["geofence"], "min_xyz");
            info.geofence_max = readVector3(j["geofence"], "max_xyz");
            for (const TrajectorySetpoint& setpoint : info.setpoints) {
                if ((setpoint.position.array() < info.geofence_min.array()).any() ||
                    (setpoint.position.array() > info.geofence_max.array()).any()) {
                    refuse("every setpoint must be inside the geofence");
                }
            }
        }

        // Plan the trajectory
        planSetpointTrajectory(info);

        // The planned trajectory must move, be finite, and stay inside the geofence
        if (info.num_legs == 0) {
            refuse("the setpoints do not move the vehicle");
        }
        for (const auto& coefficients : info.polynomial_coefficients_) {
            for (const double coefficient : coefficients) {
                if (!std::isfinite(coefficient)) {
                    refuse("the planned trajectory is not finite");
                }
            }
        }
        if (info.geofence && !trajectoryInsideGeofence(info)) {
            refuse("the planned trajectory leaves the geofence between the setpoints");
        }

        return info;
    }

}