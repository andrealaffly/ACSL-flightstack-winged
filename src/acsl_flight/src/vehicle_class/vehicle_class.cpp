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
 * File:        vehicle_class.cpp
 * Author:      Giri Mugundan Kumar
 * Date:        April 12, 2024
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 * 
 * Description: Lock-free state sample and control-time accessors for the vehicle class object.
 * 
 * GitHub:    https://github.com/andrealaffly/ACSL-flightstack-winged
 **********************************************************************************************************************/

#include "vehicle_class.hpp"

// Write one complete state sample (odometry thread only)
void vehicle_states::set_state(const vehicle_state_struct& state)
{
    // Mark the write as in progress (odd counter) before touching any field
    const uint64_t sequence = state_sequence.load(std::memory_order_relaxed);
    state_sequence.store(sequence + 1, std::memory_order_relaxed);
    std::atomic_thread_fence(std::memory_order_release);

    // Store all the fields
    pixtime.store(state.pixhawktime, std::memory_order_relaxed);
    x.store(state.x, std::memory_order_relaxed);
    y.store(state.y, std::memory_order_relaxed);
    z.store(state.z, std::memory_order_relaxed);
    q0.store(state.q0, std::memory_order_relaxed);
    q1.store(state.q1, std::memory_order_relaxed);
    q2.store(state.q2, std::memory_order_relaxed);
    q3.store(state.q3, std::memory_order_relaxed);
    vx.store(state.vx, std::memory_order_relaxed);
    vy.store(state.vy, std::memory_order_relaxed);
    vz.store(state.vz, std::memory_order_relaxed);
    rollspeed.store(state.rollspeed, std::memory_order_relaxed);
    pitchspeed.store(state.pitchspeed, std::memory_order_relaxed);
    yawspeed.store(state.yawspeed, std::memory_order_relaxed);
    roll.store(state.roll, std::memory_order_relaxed);
    pitch.store(state.pitch, std::memory_order_relaxed);
    yaw.store(state.yaw, std::memory_order_relaxed);

    // Mark the write as complete (even counter); readers that see this value also see all the fields above
    state_sequence.store(sequence + 2, std::memory_order_release);
}

// Read one complete state sample (any thread)
vehicle_state_struct vehicle_states::get_state() const
{
    vehicle_state_struct state;
    uint64_t sequence_before;
    uint64_t sequence_after;

    do
    {
        // Counter before reading. Odd means a write is in progress and the read is repeated.
        sequence_before = state_sequence.load(std::memory_order_acquire);

        // Read all the fields
        state.pixhawktime = pixtime.load(std::memory_order_relaxed);
        state.x = x.load(std::memory_order_relaxed);
        state.y = y.load(std::memory_order_relaxed);
        state.z = z.load(std::memory_order_relaxed);
        state.q0 = q0.load(std::memory_order_relaxed);
        state.q1 = q1.load(std::memory_order_relaxed);
        state.q2 = q2.load(std::memory_order_relaxed);
        state.q3 = q3.load(std::memory_order_relaxed);
        state.vx = vx.load(std::memory_order_relaxed);
        state.vy = vy.load(std::memory_order_relaxed);
        state.vz = vz.load(std::memory_order_relaxed);
        state.rollspeed = rollspeed.load(std::memory_order_relaxed);
        state.pitchspeed = pitchspeed.load(std::memory_order_relaxed);
        state.yawspeed = yawspeed.load(std::memory_order_relaxed);
        state.roll = roll.load(std::memory_order_relaxed);
        state.pitch = pitch.load(std::memory_order_relaxed);
        state.yaw = yaw.load(std::memory_order_relaxed);

        // Counter after reading. If it changed, a write overlapped this read and it is repeated.
        std::atomic_thread_fence(std::memory_order_acquire);
        sequence_after = state_sequence.load(std::memory_order_relaxed);
    }
    while ((sequence_before & 1U) != 0U || sequence_before != sequence_after);

    return state;
}

// Getter and setter functions for control Node time
double vehicle_states::get_controltime() const { return control_time.load(std::memory_order_acquire); }
void vehicle_states::set_controltime(double value) { control_time.store(value, std::memory_order_release); }
