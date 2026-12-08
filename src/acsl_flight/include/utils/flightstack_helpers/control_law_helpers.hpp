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
 * File:        control_law_helpers.hpp
 * Author:      Giri Mugundan Kumar
 * Date:        December 08, 2026
 * For info:    Andrea L'Afflitto
 *              a.lafflitto@vt.edu
 *
 * Description: Helper functions shared by the control laws of all platforms.
 *
 *              _attitude_commands_::forceToEuler
 *                Converts the commanded translational force into the total thrust and the desired roll and pitch for
 *                the Euler-angle controllers (PID, PID_OMEGA, MRAC_OMEGA, MRAC_OBSERVER). Only the DESIRED yaw is
 *                used, never the measured attitude (audit YAW-07).
 *
 * GitHub:    https://github.com/andrealaffly/ACSL-flightstack-winged
 **********************************************************************************************************************/

#ifndef CONTROL_LAW_HELPERS_HPP_
#define CONTROL_LAW_HELPERS_HPP_

#include <Eigen/Dense>                   // Include the Eigen library
#include <cmath>                         // std::atan2, std::hypot, std::isfinite, std::cos, std::sin

namespace _attitude_commands_ {

// Output of forceToEuler: total thrust and the desired roll and pitch angles
struct EulerThrustCommand {
    double thrust;      // Total thrust u1 = ||force||            [N]
    double roll;        // Desired roll angle phi_d              [rad]
    double pitch;       // Desired pitch angle theta_d           [rad]
};

/**
 * @brief Inverts the commanded force into total thrust, desired roll and desired pitch.
 *
 * The thrust acts along -z of the FRD body frame, so the commanded force in the inertial frame I is
 *
 *      force = -T * Rz(yaw_d) * Ry(pitch_d) * Rx(roll_d) * e3
 *
 * Rotating the unit force direction by Rz(-yaw_d) gives h = [h_x, h_y, h_z], and then
 *
 *      roll_d  = atan2( h_y, sqrt(h_x^2 + h_z^2) )
 *      pitch_d = atan2( -h_x, -h_z )
 *
 * The previous implementation rotated the force with the MEASURED roll, pitch and yaw (R_I_J). That gives the tilt
 * relative to the current body attitude, which was then used as an absolute command: a vehicle already at the
 * correct pitch was commanded back toward level. Only the desired yaw belongs in this inversion.
 *
 * Degenerate cases (these avoid division by zero; they do not make a command physically feasible):
 *  - Zero thrust: the force direction is undefined, so the previous roll and pitch are held.
 *  - Purely lateral force: roll is +/- 90 deg and pitch is undefined, so the previous pitch is held.
 *
 * @param force           Commanded translational force in the inertial frame I (mu_tran_I) [N]
 * @param yaw_d           Desired yaw angle [rad]
 * @param previous_roll   Desired roll from the previous step, held when the thrust is zero [rad]
 * @param previous_pitch  Desired pitch from the previous step, held when the thrust is zero or the force is lateral [rad]
 * @return EulerThrustCommand with the total thrust and the desired roll and pitch
 */
inline EulerThrustCommand forceToEuler(const Eigen::Vector3d& force,
                                       double yaw_d,
                                       double previous_roll,
                                       double previous_pitch)
{
    // Total thrust (stableNorm avoids overflow/underflow in the squared terms)
    const double thrust = force.stableNorm();

    // Previous attitude to fall back on (zero if it was never set)
    const double held_roll  = std::isfinite(previous_roll)  ? previous_roll  : 0.0;
    const double held_pitch = std::isfinite(previous_pitch) ? previous_pitch : 0.0;

    // Zero thrust: the force direction is undefined, keep the previous tilt
    if (thrust <= 1.e-9)
    {
        return {thrust, held_roll, held_pitch};
    }

    // Unit force direction rotated by Rz(-yaw_d), i.e. expressed in the desired-heading frame
    const Eigen::Vector3d direction = force / thrust;
    const double c = std::cos(yaw_d);
    const double s = std::sin(yaw_d);
    const double h_x =  c * direction.x() + s * direction.y();
    const double h_y = -s * direction.x() + c * direction.y();
    const double h_z =  direction.z();

    // Compute the desired roll (hypot avoids sqrt(1 - r1^2) turning into NaN from roundoff near |r1| = 1)
    const double h_xz = std::hypot(h_x, h_z);
    const double roll = std::atan2(h_y, h_xz);

    // Compute the desired pitch (undefined for a purely lateral force, keep the previous pitch)
    const double pitch = (h_xz > 1.e-12) ? std::atan2(-h_x, -h_z) : held_pitch;

    return {thrust, roll, pitch};
}

}   // namespace _attitude_commands_

#endif  // CONTROL_LAW_HELPERS_HPP_
