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
 *                the Euler-angle controllers (PID, PID_OMEGA, MRAC_OMEGA, MRAC_OBSERVER). Only the desired yaw is
 *                used, never the measured attitude.
 * 
 *              _attitude_commands_::bodyRateFeedforward
 *                Rotational feedforward torque for the geometric MRAC controllers. Cancels the gyroscopic torque and
 *                adds the torque needed to follow the angular velocity reference model.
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
 * Only the desired yaw enters this inversion; the measured attitude does not.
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

/**
 * @brief Rotational feedforward torque for the geometric controllers.
 * 
 * Rigid-body rotational dynamics in the FRD body frame:
 * 
 *      J * omega_dot + omega x (J * omega) = tau
 * 
 * The angular velocity error is omega_e = omega - omega_ref. Cancelling the dynamics with
 * 
 *      tau_ff = omega x (J * omega) + J * omega_ref_dot
 * 
 * and adding the baseline J * (-Kp * Xi_e - Kd * omega_e) gives, for nominal inertia,
 * 
 *      omega_e_dot = -Kp * Xi_e - Kd * omega_e
 * 
 * @param inertia        Inertia matrix J in the body frame [kg m^2]
 * @param omega          Measured angular velocity in the body frame [rad/s]
 * @param omega_ref_dot  Time derivative of the angular velocity reference model, body frame [rad/s^2]
 * @return Feedforward torque in the body frame [N m]
 */
inline Eigen::Vector3d bodyRateFeedforward(const Eigen::Matrix3d& inertia,
                                           const Eigen::Vector3d& omega,
                                           const Eigen::Vector3d& omega_ref_dot)
{
    return omega.cross(inertia * omega) + inertia * omega_ref_dot;
}

}   // namespace _attitude_commands_

namespace _gain_checks_ {

// True if M is symmetric positive definite: symmetric, with a Cholesky factorization
template <typename Derived>
inline bool isPositiveDefinite(const Eigen::MatrixBase<Derived>& M)
{
    return M.isApprox(M.transpose())
        && Eigen::LLT<typename Derived::PlainObject>(M).info() == Eigen::Success;
}

// True if A is Hurwitz: every eigenvalue has a negative real part
template <typename Derived>
inline bool isHurwitz(const Eigen::MatrixBase<Derived>& A)
{
    return (Eigen::EigenSolver<typename Derived::PlainObject>(A).eigenvalues().real().array() < 0.0).all();
}

// True if the diagonal PID gains make s^3 + Kd s^2 + Kp s + Ki Hurwitz on every axis:
// Kp > 0, Kd > 0, Ki >= 0 and Kd * Kp > Ki (Routh-Hurwitz)
inline bool isRouthStable(const Eigen::Matrix3d& Kp, const Eigen::Matrix3d& Ki, const Eigen::Matrix3d& Kd)
{
    if (!Kp.isDiagonal() || !Ki.isDiagonal() || !Kd.isDiagonal()) {
        return false;
    }
    for (int i = 0; i < 3; ++i) {
        const double kp = Kp(i, i), ki = Ki(i, i), kd = Kd(i, i);
        if (!(kp > 0.0 && kd > 0.0 && ki >= 0.0 && kd * kp > ki)) {
            return false;
        }
    }
    return true;
}

// True if the second-order error model A = [0 I; -Kp -Kd] is Hurwitz
inline bool isSecondOrderHurwitz(const Eigen::Matrix3d& Kp, const Eigen::Matrix3d& Kd)
{
    Eigen::Matrix<double, 6, 6> A = Eigen::Matrix<double, 6, 6>::Zero();
    A.block<3, 3>(0, 3) = Eigen::Matrix3d::Identity();
    A.block<3, 3>(3, 0) = -Kp;
    A.block<3, 3>(3, 3) = -Kd;
    return isHurwitz(A);
}

// True if the dead-zone modulation is well defined: it divides by (1 - delta) * e0
inline bool isValidDeadZone(const double delta, const double e0)
{
    return delta > 0.0 && delta < 1.0 && e0 > 0.0;
}

// True if the projection ball and its boundary layer are well defined: it divides by epsilon
inline bool isValidProjection(const double x_max, const double epsilon)
{
    return x_max > 0.0 && epsilon > 0.0;
}

}   // namespace _gain_checks_

#endif  // CONTROL_LAW_HELPERS_HPP_
