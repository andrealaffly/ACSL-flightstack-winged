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
 * File:        cruzat2.hpp
 * Author:      Xavier Casanova, Giri Mugundan Kumar
 * Date:        December 19, 2026
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 * 
 * Description: Vehicle Information of the HEEWING Cruza T2 tiltrotor with the HEEWING
 *              FX-3110 680Kv motors used in all the control algorithms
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

#ifndef CRUZAT2_HPP_
#define CRUZAT2_HPP_

#include <Eigen/Dense>           // Include the Eigen library
#include <algorithm>
#include <array>
#include <cmath>
#include <math.h>

namespace _cruzat2_{
        
    // Constants
    inline constexpr double G = 9.81;
    inline constexpr double RHO_HAT = 1.225;
    inline constexpr double PI = M_PI;
    inline constexpr double PIHALF = (PI/2);
    inline constexpr double DEG2RAD = (PI/180);
    inline constexpr double RAD2DEG = (180/PI);

    // Vehicle and Environment Defines
    inline constexpr double MASS = 2.58816918;      // mass of vehicle                                  [Kg]
    inline constexpr double LX = 0.18765530;        // dist to front tilt axes along x^J                [m]
    inline constexpr double LX_TAIL = 0.40684760;   // dist to tail motor along -x^J                    [m]
    inline constexpr double LY_RIGHT = 0.21804020;  // dist to right motor along y^J                    [m]
    inline constexpr double LY_LEFT = 0.21738462;   // dist to left motor along -y^J                    [m]
    inline constexpr double LZ = 0.00623428;        // dist to front tilt axes along -z^J               [m]

    // Motor spin directions seen from above: +1 for CCW, -1 for CW
    inline constexpr double SPIN_RIGHT =  1.0;      // right motor                                      [-]
    inline constexpr double SPIN_LEFT  = -1.0;      // left motor                                       [-]
    inline constexpr double SPIN_TAIL  = -1.0;      // tail motor                                       [-]

    // Thrust Normalizeing polynomials are hardcoded!
    // Take care coding this from matlab. check the documentation for the polyval function.
    // The polynomails are reversed!.
    inline constexpr double CT_MOTOR = 0.018;       // motor torque per unit of thrust                  [m]
    inline constexpr double MAX_THRUST = 17.7;      // max allowed thrust per motor (0.9 normalized)    [N]
    inline constexpr double MIN_THRUST = 0.3;       // min allowed thrust per motor                     [N]

    // Tilt angle limits: 0 is up, -90 is forward, positive is toward the tail
    inline constexpr double MAX_TILT = 7.8;         // max allowed tilt angle                           [deg]
    inline constexpr double MIN_TILT = -103.4;      // min allowed tilt angle                           [deg]

    // Limits of the outer loop safety mechanism
    // With a large forward force the two front motors carry almost everything, so the total is limited to both of them.
    inline constexpr double MAX_TOTAL_THRUST = 2 * MAX_THRUST;  // max total force                      [N]
    inline constexpr double MAX_ROLL = 10.0;        // max desired roll angle                           [deg]
    inline constexpr double MAX_BACKWARD = 2.5;     // max angle of the force behind the thrust axis    [deg]
    inline constexpr double ALPHA_PLANE = 0.441;    // largest fraction of the weight given up          [-]

    // Motor order in control_input
    inline constexpr int MOTOR_RIGHT = 0;
    inline constexpr int MOTOR_LEFT  = 1;
    inline constexpr int MOTOR_TAIL  = 2;

    // Servo order in servo_input
    inline constexpr int SERVO_AILERON    = 0;
    inline constexpr int SERVO_ELEVATOR   = 1;
    inline constexpr int SERVO_RUDDER     = 2;
    inline constexpr int SERVO_TILT_RIGHT = 3;
    inline constexpr int SERVO_TILT_LEFT  = 4;

    // Servo commands sent whenever the controller is not running: surfaces centered, tilts at 0 deg (up)
    inline constexpr std::array<float, 8> servo_neutral_cruzat2 = {0.0f, 0.0f, 0.0f, -0.8593308f, -0.8593308f};

    // Roll Rate Filter ------------------------------------------------------------------------------------------------
    // A matrix of the roll_ref filter
    const Eigen::Matrix2d A_filter_roll_ref = (Eigen::Matrix2d() << 
                                                    -72.0, -1600.0, 
                                                      1.0,    0.0 
                                                ).finished(); 

    // B matrix of the roll_ref filter
    const Eigen::Vector2d B_filter_roll_ref = Eigen::Vector2d(1.0, 0); 

    // C matrix of the roll_ref filter
    const Eigen::RowVector2d C_filter_roll_ref = Eigen::RowVector2d(1600.0, 0); 

    // D matrix of the roll_ref filter
    const double D_filter_roll_ref = 0.0; 

    // Pitch Rate Filter -----------------------------------------------------------------------------------------------
    // A matrix of the pitch_ref filter
    const Eigen::Matrix2d A_filter_pitch_ref = (Eigen::Matrix2d() << 
                                                    -72.0, -1600.0, 
                                                      1.0,    0.0
                                                ).finished(); 

    // B matrix of the pitch_ref filter
    const Eigen::Vector2d B_filter_pitch_ref = Eigen::Vector2d(1.0, 0); 

    // C matrix of the pitch_ref filter
    const Eigen::RowVector2d C_filter_pitch_ref = Eigen::RowVector2d(1600.0, 0); 

    // D matrix of the pitch_ref filter
    const double D_filter_pitch_ref = 0.0; 
    
    // Yaw Rate Filter -------------------------------------------------------------------------------------------------
    // A matrix of the yaw_ref filter
    const Eigen::Matrix2d A_filter_yaw_ref = (Eigen::Matrix2d() << 
                                                    -72.0, -1600.0, 
                                                      1.0,    0.0
                                                ).finished(); 

    // B matrix of the yaw_ref filter
    const Eigen::Vector2d B_filter_yaw_ref = Eigen::Vector2d(1.0, 0); 

    // C matrix of the yaw_ref filter
    const Eigen::RowVector2d C_filter_yaw_ref = Eigen::RowVector2d(1600.0, 0); 

    // D matrix of the yaw_ref filter
    const double D_filter_yaw_ref = 0.0; 

    // Roll Acceleration Filter ----------------------------------------------------------------------------------------
    // A matrix of the roll_dot_ref filter
    const Eigen::Matrix2d A_filter_roll_dot_ref = (Eigen::Matrix2d() << 
                                                    -50.0, -2500.0, 
                                                      1.0,    0.0 
                                                ).finished(); 

    // B matrix of the roll_dot_ref filter
    const Eigen::Vector2d B_filter_roll_dot_ref = Eigen::Vector2d(1.0, 0); 

    // C matrix of the roll_dot_ref filter
    const Eigen::RowVector2d C_filter_roll_dot_ref = Eigen::RowVector2d(0.15*2500.0, 0); 

    // D matrix of the roll_dot_ref filter
    const double D_filter_roll_dot_ref = 0.0; 

    // Pitch Acceleration Filter ---------------------------------------------------------------------------------------
    // A matrix of the pitch_ref filter
    const Eigen::Matrix2d A_filter_pitch_dot_ref = (Eigen::Matrix2d() << 
                                                    -50.0, -2500.0, 
                                                      1.0,    0.0
                                                ).finished(); 

    // B matrix of the pitch_ref filter
    const Eigen::Vector2d B_filter_pitch_dot_ref = Eigen::Vector2d(1.0, 0); 

    // C matrix of the pitch_ref filter
    const Eigen::RowVector2d C_filter_pitch_dot_ref = Eigen::RowVector2d(0.15*2500.0, 0); 

    // D matrix of the pitch_ref filter
    const double D_filter_pitch_dot_ref = 0.0; 

    // Yaw Acceleration Filter -----------------------------------------------------------------------------------------
    // A matrix of the yaw_ref filter
    const Eigen::Matrix2d A_filter_yaw_dot_ref = (Eigen::Matrix2d() << 
                                                    -50.0, -2500.0, 
                                                      1.0,    0.0
                                                ).finished(); 

    // B matrix of the yaw_ref filter
    const Eigen::Vector2d B_filter_yaw_dot_ref = Eigen::Vector2d(1.0, 0); 

    // C matrix of the yaw_ref filter
    const Eigen::RowVector2d C_filter_yaw_dot_ref = Eigen::RowVector2d(0.15*2500.0, 0); 

    // D matrix of the yaw_ref filter
    const double D_filter_yaw_dot_ref = 0.0; 
    
    // Thrust Polynomial -----------------------------------------------------------------------------------------------
    // Polynomial coefficients vector to evaluate the Commanded Thrust [-] based on the Thrust in Newton
    // HEEWING FX-3110 680Kv - HUNTER 1060 two-bladed, from the manufacturer data sheet
    const Eigen::VectorXd thrust_polynomial_coeff_cruzat2 = (Eigen::VectorXd(8) << 
                                                            0.000000046770931890960357,
                                                           -0.0000036274509466851041,
                                                            0.00011365445239832713,
                                                           -0.0018407807100544087,
                                                            0.016354452090612554,
                                                           -0.078272638067191147,
                                                            0.22412956277706417,
                                                            0.078130290068441965
                                                        ).finished();

    // Tilt Polynomial -------------------------------------------------------------------------------------------------
    // Polynomial coefficients vector to evaluate the Commanded Servo Position [-] based on the tilt angle in degrees
    const Eigen::VectorXd tilt_polynomial_coeff_cruzat2 = (Eigen::VectorXd(2) << 
                                                           -0.0179737680,
                                                           -0.8593308227
                                                        ).finished();

    // Weight vector of the cruzat2
    static inline const Eigen::Vector3d e3_basis = Eigen::Vector3d(0.0, 0.0, 1.0);

    // Mixer Matrix ----------------------------------------------------------------------------------------------------
    // This captures the necessary constants within the lambda function and initializes the
    // mixer_matrix_cruzat2 with the resulting matrix.
    // The allocation matrix below maps the motor forces to the control inputs, the mixer matrix is its inverse.
    // Control inputs: [u1 (thrust along -z^J), u2 (roll), u3 (pitch), u4 (yaw), u5 (force along x^J)]
    // Motor forces:   [x_r, z_r, x_l, z_l, T_t], forces of the right and left motors along x^J and z^J, tail thrust
    // [      0,       -1,       0,       -1,        1]
    // [-s_r*c_t,    l_yr, -s_l*c_t,   -l_yl,        0]
    // [   -l_z,     -l_x,    -l_z,     -l_x,    -l_xt]
    // [  -l_yr, -s_r*c_t,    l_yl, -s_l*c_t,  s_t*c_t]
    // [      1,        0,       1,        0,        0]
    const Eigen::Matrix<double, 5, 5> mixer_matrix_cruzat2 = []() {
        Eigen::Matrix<double, 5, 5> mat; // 5 rows, 5 columns

        // Assign values element-by-element
        mat(0, 0) =  0.0;
        mat(0, 1) = -1.0;
        mat(0, 2) =  0.0;
        mat(0, 3) = -1.0;
        mat(0, 4) =  1.0;

        mat(1, 0) = -SPIN_RIGHT * CT_MOTOR;
        mat(1, 1) =  LY_RIGHT;
        mat(1, 2) = -SPIN_LEFT * CT_MOTOR;
        mat(1, 3) = -LY_LEFT;
        mat(1, 4) =  0.0;

        mat(2, 0) = -LZ;
        mat(2, 1) = -LX;
        mat(2, 2) = -LZ;
        mat(2, 3) = -LX;
        mat(2, 4) = -LX_TAIL;

        mat(3, 0) = -LY_RIGHT;
        mat(3, 1) = -SPIN_RIGHT * CT_MOTOR;
        mat(3, 2) =  LY_LEFT;
        mat(3, 3) = -SPIN_LEFT * CT_MOTOR;
        mat(3, 4) =  SPIN_TAIL * CT_MOTOR;

        mat(4, 0) =  1.0;
        mat(4, 1) =  0.0;
        mat(4, 2) =  1.0;
        mat(4, 3) =  0.0;
        mat(4, 4) =  0.0;

        return Eigen::Matrix<double, 5, 5>(mat.inverse());
    }();

    // Matrix of inertia of the vehicle --------------------------------------------------------------------------------
    // [kg*m^2] inertia matrix of the vehicle system (drone frame + box + propellers) expressed in
    // Pixhawk coordinate system (FRD - x-Front, y-Right, z-Down), computed at the vehicle center of mass
    const Eigen::Matrix3d inertia_matrix_fw = (Eigen::Matrix3d() << 
                                                 0.06039211, -0.00002139, -0.00162885,
                                                -0.00002139,  0.13472016, -0.00003333,
                                                -0.00162885, -0.00003333,  0.19058787).finished();

    // Safety Mechanism ------------------------------------------------------------------------------------------------
    // Limits the commanded force before it goes to the inner loop, so that the total force, the desired roll, the loss
    // of lift and the backward force stay within the limits above. A command inside the limits is returned unchanged.
    // mu is the commanded force in the inertial frame I without the weight [N], yaw_d and pitch_d are in [rad].
    inline Eigen::Vector3d limitOuterLoop(const Eigen::Vector3d& mu, const double yaw_d, const double pitch_d)
    {
        const double weight = MASS * G;

        // Axes of the desired heading and pitch, before the roll
        const Eigen::Vector3d nose(std::cos(pitch_d) * std::cos(yaw_d),
                                   std::cos(pitch_d) * std::sin(yaw_d),
                                   -std::sin(pitch_d));
        const Eigen::Vector3d right(-std::sin(yaw_d), std::cos(yaw_d), 0.0);
        const Eigen::Vector3d down = nose.cross(right);

        // Scale mu until the first three limits hold.
        // Each one only acts when it is exceeded, so no denominator is zero.
        double scale = 1.0;

        // Maximum total force: || scale * mu - weight * e3 || = MAX_TOTAL_THRUST
        const Eigen::Vector3d force = mu - weight * Eigen::Vector3d::UnitZ();
        if (force.norm() > MAX_TOTAL_THRUST)
        {
            const double a = mu.squaredNorm();
            const double b = mu.z() * weight;
            const double c = MAX_TOTAL_THRUST * MAX_TOTAL_THRUST - weight * weight;
            scale = std::min(scale, (b + std::sqrt(b * b + a * c)) / a);
        }

        // Maximum desired roll: two planes, one on each side
        const double tan_roll = std::tan(MAX_ROLL * DEG2RAD);
        const double side = std::abs(mu.dot(right));
        if (side > tan_roll * (weight * std::cos(pitch_d) - mu.dot(down)))
        {
            scale = std::min(scale, weight * std::cos(pitch_d) * tan_roll
                                    / (side + tan_roll * mu.dot(down)));
        }

        // Free fall prevention: keep at least (1 - ALPHA_PLANE) of the weight
        if (mu.z() > ALPHA_PLANE * weight)
        {
            scale = std::min(scale, ALPHA_PLANE * weight / mu.z());
        }

        Eigen::Vector3d mu_limited = scale * mu;

        // Backward force: only the part along the nose is reduced
        const double lift = weight * std::cos(pitch_d) - mu_limited.dot(down);
        const double forward = weight * std::sin(pitch_d) + mu_limited.dot(nose);
        const double forward_min = -std::tan(MAX_BACKWARD * DEG2RAD) * lift;
        if (forward < forward_min)
        {
            mu_limited += (forward_min - forward) * nose;
        }

        return mu_limited;
    }

} // namespace _cruzat2_

#endif  // CRUZAT2_HPP_
