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
 * File:        setpoint_planner.hpp
 * Author:      Giri Mugundan Kumar
 * Date:        December 21, 2026
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 * Description: Planner of the setpoint trajectory. Before the flight it turns a list of setpoints (position, hold
 *              time, yaw and pitch) and the limits (velocity, acceleration and jerk) into the trajectory flown by
 *              the controllers:
 *              - between two stops the position is the minimum jerk spline through the setpoints: 7th order
 *                polynomials, continuous up to the jerk, at rest at both stops. It is the same spline as the Matlab
 *                minimum jerk trajectories;
 *              - the time of each leg is chosen so the trajectory is as short as possible while the velocity,
 *                acceleration and jerk stay within the limits;
 *              - yaw is a fourth axis of the same spline, within the yaw limits. Its value at each setpoint is the
 *                given yaw (yaw_mode "setpoints") or the direction of the planned path (yaw_mode "path_tangent");
 *              - pitch goes from one setpoint to the next with a rest-to-rest quintic;
 *              - a setpoint with a hold time stops there, can turn the yaw in place, and holds; after the last
 *                setpoint the vehicle lands straight down, with the limits of the landing used so far.
 *              The setpoints come from the trajectory file (flight_params.cpp). A path planner can fill the same
 *              SetpointTrajectoryInfo instead and call planSetpointTrajectory.
 * GitHub:    https://github.com/andrealaffly/ACSL-flightstack-winged
 **********************************************************************************************************************/

#ifndef SETPOINT_PLANNER_HPP_
#define SETPOINT_PLANNER_HPP_

#include <vector>        // For the setpoints, the leg times and the leg coefficients
#include <Eigen/Dense>   // Include the Eigen library

namespace _setpoint_trajectory_{

// Landing limits: the peaks of the landing flown so far (7th order polynomial, 1 m in 4 s).
// With these limits a 1 m landing is the same as before, and a landing from any height keeps the same peaks.
inline constexpr double LANDING_MAX_VELOCITY = 0.546875;              // [m/s]
inline constexpr double LANDING_MAX_ACCELERATION = 0.469574275274958; // [m/s^2]
inline constexpr double LANDING_MAX_JERK = 0.8203125;                 // [m/s^3]

// One setpoint of the trajectory
struct TrajectorySetpoint {
    // x, y, z in the inertial frame [m]
    Eigen::Vector3d position;

    // true: the vehicle stops at this setpoint, false: it flies through it
    bool stop;

    // Time held at this setpoint once stopped [s]
    double hold_time;

    // Yaw reached at this setpoint, given with yaw_mode "setpoints" [rad].
    // planSetpointTrajectory replaces it with the planned yaw (after the turn in place, see yaw_turn)
    double yaw;

    // Pitch reached at this setpoint [rad]
    double pitch;

    // true: no yaw is given, the yaw before is kept (yaw_mode "setpoints")
    bool keep_yaw = false;

    // Turn in place at this stop (a setpoint with a hold time), before the hold: 4 pi turns twice, the sign gives
    // the direction [rad]
    double yaw_turn = 0.0;
};

// Limits of an angle: rate, acceleration and jerk
struct AngleLimits {
    double max_rate;            // [rad/s]
    double max_acceleration;    // [rad/s^2]
    double max_jerk;            // [rad/s^3]
};

// Struct containing the setpoint trajectory: the setpoints and limits it is planned from, and the planned legs
struct SetpointTrajectoryInfo {
    // Setpoints. The first one is the start, on the ground; the landing goes back down to its height
    std::vector<TrajectorySetpoint> setpoints;

    // true: yaw follows the direction of the path in the XY plane, false: yaw follows the yaw setpoints.
    // In both cases the yaw is planned like a fourth axis of the spline, within yaw_limits
    bool yaw_path_tangent = true;

    // true if the setpoints give a pitch (only for a platform with platform_has_free_pitch, control_config.hpp)
    bool uses_pitch = false;

    // Position limits per axis x, y, z
    Eigen::Vector3d max_velocity = Eigen::Vector3d::Zero();       // [m/s]
    Eigen::Vector3d max_acceleration = Eigen::Vector3d::Zero();   // [m/s^2]
    Eigen::Vector3d max_jerk = Eigen::Vector3d::Zero();           // [m/s^3]

    // Yaw limits and pitch limits
    AngleLimits yaw_limits = {0.0, 0.0, 0.0};
    AngleLimits pitch_limits = {0.0, 0.0, 0.0};

    // Geofence: the whole trajectory must stay inside this box (optional)
    bool geofence = false;
    Eigen::Vector3d geofence_min = Eigen::Vector3d::Zero();   // [m]
    Eigen::Vector3d geofence_max = Eigen::Vector3d::Zero();   // [m]

    // ---- Planned trajectory, written by planSetpointTrajectory ----

    // Start time of each leg from the start of the trajectory, the last entry is the end of the landing [s]
    std::vector<double> leg_times_;

    // 5 rows per leg (x, y, z, yaw, pitch) of 8 polynomial coefficients: highest power first, time in seconds
    // from the start of the leg
    std::vector<std::vector<double>> polynomial_coefficients_;

    // Number of legs, holds and landing included
    int num_legs = 0;

    // Start of the landing from the start of the trajectory [s]
    double landing_start_time = 0.0;
};

// Plans the trajectory of info.setpoints within the limits of info, and writes the legs in info
void planSetpointTrajectory(SetpointTrajectoryInfo& info);

// Returns true if every point of the planned trajectory is inside the geofence of info
bool trajectoryInsideGeofence(const SetpointTrajectoryInfo& info);

} // namespace _setpoint_trajectory_

#endif // SETPOINT_PLANNER_HPP_
