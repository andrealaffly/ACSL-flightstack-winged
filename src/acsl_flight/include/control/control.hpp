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
 * File:        control.hpp
 * Author:      Giri Mugundan Kumar
 * Date:        April 12, 2024
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 * 
 * Description: Class declaration for computing and publishing the control. Adds as a hub for all the control actions.
 * 
 * GitHub:    https://github.com/andrealaffly/ACSL-flightstack-winged
 **********************************************************************************************************************/

#ifndef CONTROL_HPP_
#define CONTROL_HPP_

#include "rclcpp/rclcpp.hpp"   // ROS2 Client Library C++ header
#include "vehicle_class.hpp"
#include "px4_defines.hpp"     // Include for the PX4_define terms in a central location
#include <iomanip>             // For std::flush
#include <px4_msgs/msg/actuator_motors.hpp>
#include <px4_msgs/msg/actuator_servos.hpp>
#include "px4_msgs/msg/offboard_control_mode.hpp"
#include "px4_msgs/msg/vehicle_command.hpp"
#include "px4_msgs/msg/vehicle_status.hpp"
#include <px4_msgs/msg/vehicle_control_mode.hpp>
#include <bit>
#include <cstdint>             // For uint8_t
#include "message_helpers.hpp"

#include "flight_bridge.hpp"
#include "flight_params.hpp"
#include "global_config.hpp"
#include "control_config.hpp"



/// ------------- USER DEFINED ------------- ///
// -> Zero Thrust define for motors
inline constexpr float MOTOR_ZERO_THRUST = 0.0;

// Use the namespace _flightstack_ for the global functions
using namespace _flightstack_;

namespace _control_
{

class controlNode : public rclcpp::Node
{
public:
  /// rclcpp::Node needs a default constructor. 
  /// Therefore we implement passing of the vehicle states like so
  controlNode(vehicle_states* d, flight_params* p, const std::string & global_log_dir);

  virtual ~controlNode() = default;

private: 
  void control_timer_callback_();

  double get_rk4_timestep();

  float get_min_thrust();

  float get_zero_thrust();

  /// Common synced initial timestamp - synced with controlNode
  std::atomic<uint64_t> timestamp_initial_;   

  /// Current time
  std::atomic<double> time_current_; 

  /// Update function for the current time
  void updateCurrentTime();

  /// Timer for running the control node at a fixed rate
  rclcpp::TimerBase::SharedPtr control_timer_;

  /// Publisher definitions
  // -> Publisher for actuator motor commands
  rclcpp::Publisher<px4_msgs::msg::ActuatorMotors>::SharedPtr publisher_actuator_motors_;
  // -> Publisher for actuator servo commands (only created on the platforms with servos)
  rclcpp::Publisher<px4_msgs::msg::ActuatorServos>::SharedPtr publisher_actuator_servos_;
  // -> Publisher for vehicle commands
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr publisher_vehicle_command_;
  // -> Publisher for switching to offboard control mode
  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr publisher_offboard_control_mode_;

  /// ------------------------------------- MISSION STATE MACHINE ------------------------------------- ///
  /// The mission is time based, with the times set in flight_main_params.json:
  ///
  ///   PREARM         0 s -> arm_time         Offboard heartbeat and zero motors. EKF2 converges on the
  ///                                          mocap data meanwhile.
  ///   SET_OFFBOARD   after arm_time          Zero motors. Set offboard mode until PX4 reports it.
  ///   ARMING         after offboard mode     Zero motors. Arm until PX4 reports armed.
  ///   IDLE           armed -> start_time     Minimum thrust on the motors in use. EKF2 adjusts to the
  ///                                          motor vibrations meanwhile.
  ///   FLIGHT         start_time -> end_time  Controller output (takeoff, trajectory, landing).
  ///   DISARMING      after end_time          Zero motors. Disarm until PX4 reports disarmed.
  ///   RETURN_MANUAL  after disarming         Set manual mode until PX4 reports manual mode.
  ///   DONE                                   Stops the flight stack.
  ///
  /// SET_OFFBOARD and ARMING have ARMING_STEP_TIMEOUT_S each. If one of them times out, or PX4 leaves
  /// armed offboard mode during IDLE, the mission goes to DISARMING and FLIGHT is never reached.
  ///
  /// On the platforms with servos, the servos are held at neutral in every state except FLIGHT.
  ///
  /// The heartbeat streams from startup because PX4 only accepts the switch to offboard mode when it is
  /// already receiving offboard messages.
  ///
  /// ASSUMPTION: the pilot does not flip the RC mode switch during the flight. The RC switch is only the
  /// fallback if something goes wrong. Once the pilot takes over, the vehicle is landed manually and is
  /// not switched back to offboard: the flight stack keeps running and would resume publishing the
  /// controller output immediately.
  enum class MissionState : uint8_t
  {
    PREARM,
    SET_OFFBOARD,
    ARMING,
    IDLE,
    FLIGHT,
    DISARMING,
    RETURN_MANUAL,
    DONE
  };

  /// Current state of the mission
  MissionState mission_state_ = MissionState::PREARM;

  /// Move to the next mission state and print the transition
  void setMissionState(MissionState next_state);

  /// Name of a mission state, for the terminal and the log file
  static const char* missionStateName(MissionState state);

  /// Retry period of the offboard, arm, disarm and manual mode commands [s]
  static constexpr double COMMAND_RETRY_PERIOD_S = 0.1;

  /// Time allowed for PX4 to switch to offboard mode, and then to arm [s]
  static constexpr double ARMING_STEP_TIMEOUT_S = 1.0;

  /// Mission time at which the current state was entered [s]
  double state_start_time_ = 0.0;

  /// Mission time at which the last offboard, arm, disarm or manual mode command was sent [s]
  double last_command_time_ = 0.0;

  /// True when an offboard, arm, disarm or manual mode command should be sent now (immediately on entering a state,
  /// then once every COMMAND_RETRY_PERIOD_S)
  bool commandRetryDue();

  /// ------------------------------------------ PX4 STATUS ------------------------------------------- ///
  /// Subscriber to the PX4 vehicle status (arming state and flight mode)
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr subscription_vehicle_status_;

  /// Stores the last arming state and flight mode reported by PX4. The callback runs on the control
  /// executor thread, the same thread as run(), so no synchronization is needed.
  void vehicle_status_callback(const px4_msgs::msg::VehicleStatus::UniquePtr msg);

  bool px4_status_received_ = false;  // True once the first vehicle status message has arrived
  uint8_t px4_arming_state_ = 0;      // Last VehicleStatus::arming_state
  uint8_t px4_nav_state_ = 0;         // Last VehicleStatus::nav_state (active flight mode)

  /// Age after which the last vehicle status is no longer trusted [s]
  static constexpr double PX4_STATUS_TIMEOUT_S = 1.5;
  double last_status_time_ = 0.0;     // Mission time of the last vehicle status message [s]

  /// PX4 status checks. All of them are false without a recent vehicle status message.
  bool px4StatusValid() const;
  bool px4ArmedInOffboard() const;
  bool px4Disarmed() const;
  bool px4InOffboardMode() const;
  bool px4InManualMode() const;

  /// Function that runs the control loop
  void run();

  /// Function that computes the control from the control algorithms and publishes them
  void compute_and_publish_control();

  /// Function to arm the vehicle
  void arm();

  /// Function to disarm the vehicle
  void disarm();

  /// Function to publish offboard control mode
  void publish_offboard_control_mode();

  /// Function to publish vehicle command 
  // -> switches to offboard mode and arms the vehicle
  void publish_vehicle_command(uint16_t command, float param1 = 0.0, float param2 = 0.0);

  /// Publish zero thrust on all the motors
  void publish_zero_motors();

  /// Publish the minimum thrust after arming on the motors in use (zero on the others)
  void publish_idle_motors();

  /// Function to publish motor thrust commands
  void publish_actuator_motors(const float t1,
                               const float t2,
                               const float t3,
                               const float t4,
                               const float t5,
                               const float t6,
                               const float t7,
                               const float t8);

  /// Publish the neutral position on all the servos (servo_neutral, control_config.hpp)
  void publish_neutral_servos();

  /// Function to publish servo commands. Does nothing on the platforms without servos.
  void publish_actuator_servos(const float s1,
                               const float s2,
                               const float s3,
                               const float s4,
                               const float s5,
                               const float s6,
                               const float s7,
                               const float s8);

  /// Instance of the vehicle_ptr to point to the vehicle state object in
  /// flight_bridge.cpp
  vehicle_states* vehicle_ptr;

  /// Instance of the flight_params_ptr to point to the flight_parameter object in
  /// flight_main.cpp
  flight_params* flight_params_ptr;

  /// True once the emulated motor failure has been reported (printed once)
  bool motor_failure_reported_ = false;

  /// ------- CREATE CONTROLLER OBJECT -------- ///
  _picked_controller_ controller_;

};
}    // namespace _control_



#endif  // CONTROL_HPP_