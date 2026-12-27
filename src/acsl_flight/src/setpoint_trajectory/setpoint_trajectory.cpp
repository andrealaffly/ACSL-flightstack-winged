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
 * File:        setpoint_trajectory.cpp
 * Author:      Giri Mugundan Kumar
 * Date:        December 21, 2026
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 * Description: Setpoint trajectory: evaluates the legs planned by setpoint_planner at the controller time.
 *              Yaw is planned like the position (both yaw modes), so it is evaluated from its polynomials too.
 * GitHub:    https://github.com/andrealaffly/ACSL-flightstack-winged
 **********************************************************************************************************************/

#include "setpoint_trajectory.hpp"

// SIMULATION LOCKSTEP: in lockstep builds setpoint_trajectory is an alias of lockstep_trajectory (see the header),
// so these member definitions must not be compiled. Lockstep's implementation is in lockstep_trajectory.cpp.
#if !SIMULATION_LOCKSTEP
#include <algorithm>   // For std::clamp

namespace _setpoint_trajectory_{

// Constructor: the legs were planned when the trajectory file was read (flight_params.cpp), here they are only
// split into the coefficient matrices
setpoint_trajectory::setpoint_trajectory(flight_params* p) : 
flight_params_ptr(p),
internal_time(0.0),
internal_time_adjusted(0.0),
segment_(0)
{
    // Setup the polynomial coefficeient matrices
    setPolynomialCoefficientMatrices();   
}

// Function to extract and set the polynomial coefficient matrices
//
//   polynomial_coefficients_: 5 rows per leg (x, y, z, yaw, pitch), highest power first, t in seconds from the
//   start of the leg.  Velocity, acceleration, rate and rate dot are the derivatives of these polynomials
//
// Pseudocode:
//   for each leg i:  row i of position_coef_x_, _y_, _z_, yaw_coef_, pitch_coef_ = rows 5 i .. 5 i + 4
//   velocity = d/dt position,  acceleration = d/dt velocity               (polyDerMatrix)
//   yaw rate = d/dt yaw,  yaw rate dot = d/dt yaw rate,  the same for the pitch
void setpoint_trajectory::setPolynomialCoefficientMatrices()
{
    const auto& coefficients = flight_params_ptr->setpoint_traj_params.polynomial_coefficients_;
    const int num_legs = flight_params_ptr->setpoint_traj_params.num_legs;
    const int num_coefficients = coefficients[0].size();

    // Five rows per leg: x, y, z, yaw and pitch
    position_coef_x_.resize(num_legs, num_coefficients);
    position_coef_y_.resize(num_legs, num_coefficients);
    position_coef_z_.resize(num_legs, num_coefficients);
    yaw_coef_.resize(num_legs, num_coefficients);
    pitch_coef_.resize(num_legs, num_coefficients);
    for (int i = 0; i < num_legs; ++i) {
        for (int j = 0; j < num_coefficients; ++j) {
            position_coef_x_(i, j) = coefficients[5 * i][j];
            position_coef_y_(i, j) = coefficients[5 * i + 1][j];
            position_coef_z_(i, j) = coefficients[5 * i + 2][j];
            yaw_coef_(i, j) = coefficients[5 * i + 3][j];
            pitch_coef_(i, j) = coefficients[5 * i + 4][j];
        }
    }

    // Compute velocity coefficients
    velocity_coef_x_ = polyDerMatrix(position_coef_x_);
    velocity_coef_y_ = polyDerMatrix(position_coef_y_);
    velocity_coef_z_ = polyDerMatrix(position_coef_z_);

    // Compute acceleration coefficients
    acceleration_coef_x_ = polyDerMatrix(velocity_coef_x_);
    acceleration_coef_y_ = polyDerMatrix(velocity_coef_y_);
    acceleration_coef_z_ = polyDerMatrix(velocity_coef_z_);

    // Compute the yaw and pitch rate and rate dot coefficients
    yaw_rate_coef_ = polyDerMatrix(yaw_coef_);
    yaw_rate_dot_coef_ = polyDerMatrix(yaw_rate_coef_);
    pitch_rate_coef_ = polyDerMatrix(pitch_coef_);
    pitch_rate_dot_coef_ = polyDerMatrix(pitch_rate_coef_);
}

// Adjusts the time to be fed to the various polynomials and identifies the leg of the trajectory
//
//   t clamped to [0, end of the last leg],  leg i with leg_times_[i] <= t <= leg_times_[i + 1],
//   time in the leg = t - leg_times_[i]
//
// Pseudocode:
//   t = clamp(time, 0, leg_times_.back())
//   for i = 0 .. num_legs - 2:  if t <= leg_times_[i + 1]:  return (t - leg_times_[i], i)
//   return (t - leg_times_[num_legs - 1], num_legs - 1)
std::pair<double, int> setpoint_trajectory::polynomialTimeAdjusted(double time)
{
    const std::vector<double>& leg_times = flight_params_ptr->setpoint_traj_params.leg_times_;
    const int num_legs = flight_params_ptr->setpoint_traj_params.num_legs;

    // Before the start: the start of the first leg. After the landing: the end of the last leg
    time = std::clamp(time, 0.0, leg_times.back());

    for (int i = 0; i < num_legs - 1; ++i)
    {
        if (time <= leg_times[i + 1])
        {
            return {time - leg_times[i], i};
        }
    }

    return {time - leg_times[num_legs - 1], num_legs - 1};
}

// Function that updates the user-defined trajectory based on the time at which it is requested to be evaluated
//
//   t = controller_time - start_time,  (t_leg, leg) = polynomialTimeAdjusted(t)
//   position = P_leg(t_leg),  velocity = P'_leg(t_leg),  acceleration = P''_leg(t_leg)       (x, y, z)
//
// Pseudocode:
//   t = controller_time - start_time
//   (t_leg, leg) = polynomialTimeAdjusted(t)
//   set position, velocity, acceleration from the polynomials of the leg at t_leg
//   updateUserDefinedYaw, updateUserDefinedPitch
void setpoint_trajectory::updateUserDefinedTrajectory(double controller_time)
{
    // Adjust the current controller time so that the trajectory starts at 0s
    internal_time = controller_time - flight_params_ptr->start_time;

    // Adjust time and identify the leg
    std::tie(internal_time_adjusted, segment_) = polynomialTimeAdjusted(internal_time);

    // Evaluate and update user_defined_position_
    setUserDefinedPosition(Vector3d(
    evaluatePolynomial(position_coef_x_.row(segment_), internal_time_adjusted),
    evaluatePolynomial(position_coef_y_.row(segment_), internal_time_adjusted),
    evaluatePolynomial(position_coef_z_.row(segment_), internal_time_adjusted)));

    // Evaluate and update user_defined_velocity_
    setUserDefinedVelocity(Vector3d(
    evaluatePolynomial(velocity_coef_x_.row(segment_), internal_time_adjusted),
    evaluatePolynomial(velocity_coef_y_.row(segment_), internal_time_adjusted),
    evaluatePolynomial(velocity_coef_z_.row(segment_), internal_time_adjusted)));

    // Evaluate and update user_defined_acceleration_
    setUserDefinedAcceleration(Vector3d(
    evaluatePolynomial(acceleration_coef_x_.row(segment_), internal_time_adjusted),
    evaluatePolynomial(acceleration_coef_y_.row(segment_), internal_time_adjusted),
    evaluatePolynomial(acceleration_coef_z_.row(segment_), internal_time_adjusted)));

    // Update the user defined yaw and pitch
    updateUserDefinedYaw();
    updateUserDefinedPitch();
}

// Function that updates the user-defined yaw, yaw_dot, and yaw_dot_dot based on the time at which it is requested 
// to be evaluated
//
//   yaw = wrapAngleToMinusPiAndPi(Y_leg(t_leg)),  yaw_dot = Y'_leg(t_leg),  yaw_dot_dot = Y''_leg(t_leg)
//   (the planned yaw does not wrap, for turns in place; only the yaw sent to the controller is wrapped)
void setpoint_trajectory::updateUserDefinedYaw()
{
    // The yaw polynomials of the legs, wrapped to [-pi, pi]
    setUserDefinedYaw(wrapAngleToMinusPiAndPi(evaluatePolynomial(yaw_coef_.row(segment_), internal_time_adjusted)));
    setUserDefinedYawRate(evaluatePolynomial(yaw_rate_coef_.row(segment_), internal_time_adjusted));
    setUserDefinedYawRateDot(evaluatePolynomial(yaw_rate_dot_coef_.row(segment_), internal_time_adjusted));
}

// Function that updates the user-defined pitch, pitch_dot, and pitch_dot_dot from the pitch polynomials of the legs
// (zero when the setpoints give no pitch)
//
//   pitch = Q_leg(t_leg),  pitch_dot = Q'_leg(t_leg),  pitch_dot_dot = Q''_leg(t_leg)
void setpoint_trajectory::updateUserDefinedPitch()
{
    setUserDefinedPitch(evaluatePolynomial(pitch_coef_.row(segment_), internal_time_adjusted));
    setUserDefinedPitchRate(evaluatePolynomial(pitch_rate_coef_.row(segment_), internal_time_adjusted));
    setUserDefinedPitchRateDot(evaluatePolynomial(pitch_rate_dot_coef_.row(segment_), internal_time_adjusted));
}

} // namespace _setpoint_trajectory_

#endif // !SIMULATION_LOCKSTEP
