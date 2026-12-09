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
 * File:        vehicle_class.hpp
 * Author:      Giri Mugundan Kumar
 * Date:        April 12, 2024
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 * 
 * Description: Header for the vehicle class object. This stores all the data of the states for any vehicle.
 * 
 * GitHub:    https://github.com/andrealaffly/ACSL-flightstack-winged
 **********************************************************************************************************************/

#ifndef VEHICLE_CLASS_HPP_
#define VEHICLE_CLASS_HPP_

#include <atomic>
#include <cstdint>

// One complete vehicle state sample. The odometry thread writes it with set_state() and readers take it with
// get_state(), so a reader never mixes fields from two different odometry messages.
struct vehicle_state_struct {
    uint64_t pixhawktime = 0;           // Timestamp of the odometry message [us]
    double x = 0.0;                     // position along x-axis in I - NED earth-fixed frame [m]
    double y = 0.0;                     // position along y-axis in I - NED earth-fixed frame [m]
    double z = 0.0;                     // position along z-axis in I - NED earth-fixed frame [m]
    double q0 = 1.0;                    // in I - NED earth-fixed frame [-]
    double q1 = 0.0;                    // in I - NED earth-fixed frame [-]
    double q2 = 0.0;                    // in I - NED earth-fixed frame [-]
    double q3 = 0.0;                    // in I - NED earth-fixed frame [-]
    double vx = 0.0;                    // speed along x-axis in I - NED earth-fixed frame [m/s]
    double vy = 0.0;                    // speed along y-axis in I - NED earth-fixed frame [m/s]
    double vz = 0.0;                    // speed along z-axis in I - NED earth-fixed frame [m/s]
    double rollspeed = 0.0;             // angular velocity about the x-axis in J - FRD body-fixed frame [rad/s]
    double pitchspeed = 0.0;            // angular velocity about the y-axis in J - FRD body-fixed frame [rad/s]
    double yawspeed = 0.0;              // angular velocity about the z-axis in J - FRD body-fixed frame [rad/s]
    double roll = 0.0;                  // Euler Roll  [rad]
    double pitch = 0.0;                 // Euler Pitch [rad]
    double yaw = 0.0;                   // Euler Yaw   [rad]
};

class vehicle_states {
public:
    // Complete state sample, lock-free (sequence lock over the private atomic fields below).
    //  - set_state(): ONE writer only, the odometry thread. It never waits.
    //  - get_state(): any number of readers (control loop, slower planners). Returns one consistent sample;
    //                 if a write lands during the read, the read is simply repeated.
    void set_state(const vehicle_state_struct& state);
    vehicle_state_struct get_state() const;

    // Getter and setter function for contol node time
    double get_controltime() const;
    void set_controltime(double value);

private:
    // Sequence lock counter: odd while set_state() is writing, even when the fields are consistent.
    // 64 bits: at two increments per odometry message it does not wrap in any realistic flight time.
    std::atomic<uint64_t> state_sequence{0};

    // Time in the control node [s]
    std::atomic<double> control_time{0.0};

    // State fields. Only set_state() and get_state() access them. They are atomic so that a read overlapping a
    // write is well defined; the sequence lock then discards that read.
    std::atomic<uint64_t> pixtime{0};       // Timestamp of the odometry message [us]
    std::atomic<double> x{0.0};             // position along x-axis in I - NED earth-fixed frame [m]
    std::atomic<double> y{0.0};             // position along y-axis in I - NED earth-fixed frame [m]
    std::atomic<double> z{0.0};             // position along z-axis in I - NED earth-fixed frame [m]
    std::atomic<double> q0{1.0};            // in I - NED earth-fixed frame [-]
    std::atomic<double> q1{0.0};            // in I - NED earth-fixed frame [-]
    std::atomic<double> q2{0.0};            // in I - NED earth-fixed frame [-]
    std::atomic<double> q3{0.0};            // in I - NED earth-fixed frame [-]
    std::atomic<double> vx{0.0};            // speed along x-axis in I - NED earth-fixed frame [m/s]
    std::atomic<double> vy{0.0};            // speed along y-axis in I - NED earth-fixed frame [m/s]
    std::atomic<double> vz{0.0};            // speed along z-axis in I - NED earth-fixed frame [m/s]
    std::atomic<double> rollspeed{0.0};     // angular velocity about the x-axis in J - FRD body-fixed frame [rad/s]
    std::atomic<double> pitchspeed{0.0};    // angular velocity about the y-axis in J - FRD body-fixed frame [rad/s]
    std::atomic<double> yawspeed{0.0};      // angular velocity about the z-axis in J - FRD body-fixed frame [rad/s]
    std::atomic<double> roll{0.0};          // Euler Roll  [rad]
    std::atomic<double> pitch{0.0};         // Euler Pitch [rad]
    std::atomic<double> yaw{0.0};           // Euler Yaw   [rad]
};

#endif  // VEHICLE_CLASS_HPP_