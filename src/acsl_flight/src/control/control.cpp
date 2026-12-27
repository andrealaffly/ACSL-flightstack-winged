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
 * File:        control.cpp
 * Author:      Giri Mugundan Kumar
 * Date:        April 12, 2024
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 * 
 * Description: Contorl node definition. Runs all the control algorithms. Adds as a hub for all the control actions.
 * 
 * GitHub:    https://github.com/andrealaffly/ACSL-flightstack-winged
 **********************************************************************************************************************/

#include "control.hpp"

namespace _control_
{
    /***********************************************************************************************/
    /*                                  NODE CONSTRUCTOR                                           */
    /***********************************************************************************************/
    controlNode::controlNode(vehicle_states* d, flight_params* p, const std::string & global_log_dir)
    : rclcpp::Node("control_node"), vehicle_ptr(d), flight_params_ptr(p), controller_(p, global_log_dir)
    {
        using std::placeholders::_1;

        /// Only a platform that can follow a pitch reference of its own may get one from the trajectory file
        /// (platform_has_free_pitch, control_config.hpp)
        if (flight_params_ptr->setpoint_traj_params.uses_pitch && !platform_has_free_pitch)
        {
            FLIGHTSTACK_FATAL(MsgSource::CONTROL, "The trajectory file gives a pitch (pitch_deg), but this platform "
                              "cannot follow a pitch reference of its own. Remove pitch_deg from the setpoints.");
        }

        /// Declare the parameter for the control period in milliseconds
        // -> Read in the flight_main.cpp functon and passed to this file throught the flight_bridge.
        std::chrono::milliseconds duration(flight_params_ptr->controller_rate);
        /// Create the timer for the controller and declare it to run at the CONTROL_RATE specified in
        /// flight_main_params.json
        control_timer_ = this->create_wall_timer(duration, std::bind(&controlNode::run, this));

        /// Creation of the actuator motors publisher
        publisher_actuator_motors_ = create_publisher<px4_msgs::msg::ActuatorMotors>(
            "/fmu/in/actuator_motors",
            10);

        /// Creation of the actuator servos publisher
        if constexpr (servos_in_use > 0)
        {
            publisher_actuator_servos_ = create_publisher<px4_msgs::msg::ActuatorServos>(
                "/fmu/in/actuator_servos",
                10);
        }

        /// Creation of the vehicle command publisher
        publisher_vehicle_command_ = create_publisher<px4_msgs::msg::VehicleCommand>(
            "/fmu/in/vehicle_command",
            10);

        /// Creation of the offboard control mode publisher
        publisher_offboard_control_mode_ = create_publisher<px4_msgs::msg::OffboardControlMode>(
            "/fmu/in/offboard_control_mode",
            10);


        /// Creation of the vehicle status subscriber (arming state and flight mode of PX4)
        rmw_qos_profile_t status_qos_profile = rmw_qos_profile_sensor_data;
        auto status_qos = rclcpp::QoS(rclcpp::QoSInitialization(status_qos_profile.history, 5), status_qos_profile);
        subscription_vehicle_status_ = create_subscription<px4_msgs::msg::VehicleStatus>(
            "/fmu/out/vehicle_status", status_qos,
            std::bind(&controlNode::vehicle_status_callback, this, _1));

        /// Get the initial time stamp after the setup is done for more accuracy
        timestamp_initial_ = this->get_clock()->now().seconds();     

        /// Print that control node started at initial timestamp
        FLIGHTSTACK_INFO(MsgSource::CONTROL, "CONTROL NODE STARTED AT ROS2 NODE TIME:", timestamp_initial_.load());
    }

    /***********************************************************************************************/
    /*                                  HELPER FUNCTIONS                                           */
    /***********************************************************************************************/
    /// Funtion that updates the current time when called.
    void controlNode::updateCurrentTime(){
        // Udpate local time
        time_current_ = this->get_clock()->now().seconds() - timestamp_initial_;

        // Update the time in the vehicle object
        vehicle_ptr->set_controltime(time_current_);

        // Output the time to the screen
        FLIGHTSTACK_STATUS_THROTTLE(1000, "t:", time_current_);

    }

    void controlNode::publish_vehicle_command(uint16_t command, float param1, float param2)
    {
        /// Construct the message
        px4_msgs::msg::VehicleCommand msg{};

        // -> Package the vehicle command 
        // -> defines for this are found in control.hpp
        msg.param1 = param1;
        msg.param2 = param2;
        msg.command = command;
        msg.target_system = TARGET_SYSTEM;
        msg.target_component = TARGET_COMPONENT;
        msg.source_system = SOURCE_SYSTEM;
        msg.source_component = SOURCE_COMPONENT;
        msg.from_external = FROM_EXTERNAL_BOOL;
        msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;

        // -> Publish the message
        publisher_vehicle_command_->publish(msg);
    }

    /// Function to arm the vehicle
    void controlNode::arm()
    {
        publish_vehicle_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, ARM_ACSL_VEH);

        FLIGHTSTACK_INFO(MsgSource::CONTROL, "Arm command sent");
    }

    /// Function to disarm the vehicle
    void controlNode::disarm()
    {
        publish_vehicle_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, DISARM_ACSL_VEH);
    }

    /// Function to publish offboard control mode
    void controlNode::publish_offboard_control_mode()
    {
        /// Construct the message
        px4_msgs::msg::OffboardControlMode msg{};

        // -> Package the offboard control mode
        // -> defines for this are found in px4_defines.hpp
        msg.position = OFFBOARD_POS_CTRL_BOOL;
        msg.velocity = OFFBOARD_VEL_CTRL_BOOL;
        msg.acceleration = OFFBOARD_ACCEL_CTRL_BOOL;
        msg.attitude = OFFBOARD_ATT_CTRL_BOOL;
        msg.body_rate = OFFBOARD_BODY_RATE_CTRL_BOOL;
        msg.thrust_and_torque = OFFBOARD_THRST_TRQ_CTRL_BOOL;
        msg.direct_actuator = OFFBOARD_DIRECT_ACT_CTRL_BOOL;
        msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;

        // -> publish the message
        publisher_offboard_control_mode_->publish(msg);
    }

    /// Function to publish motor thrust commands
    void controlNode::publish_actuator_motors(const float t1,
                                              const float t2,
                                              const float t3,
                                              const float t4,
                                              const float t5,
                                              const float t6,
                                              const float t7,
                                              const float t8)
    {
        /// Construct the message
        px4_msgs::msg::ActuatorMotors msg{};
        
        // -> Package the message
        msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;        
        msg.control[0] = t1;
        msg.control[1] = t2;
        msg.control[2] = t3;
        msg.control[3] = t4;
        msg.control[4] = t5;
        msg.control[5] = t6;
        msg.control[6] = t7;
        msg.control[7] = t8;        
        msg.reversible_flags = 0;
        
        // -> publish the message   
        publisher_actuator_motors_->publish(msg);
    }

    /// Function to publish servo commands
    void controlNode::publish_actuator_servos(const float s1,
                                              const float s2,
                                              const float s3,
                                              const float s4,
                                              const float s5,
                                              const float s6,
                                              const float s7,
                                              const float s8)
    {
        if constexpr (servos_in_use > 0)
        {
            /// Construct the message
            px4_msgs::msg::ActuatorServos msg{};

            // -> Package the message
            msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
            msg.control[0] = s1;
            msg.control[1] = s2;
            msg.control[2] = s3;
            msg.control[3] = s4;
            msg.control[4] = s5;
            msg.control[5] = s6;
            msg.control[6] = s7;
            msg.control[7] = s8;

            // -> publish the message
            publisher_actuator_servos_->publish(msg);
        }
    }

    double controlNode::get_rk4_timestep()
    {
        // Convert to ms by multiplying with 1e-3
        return flight_params_ptr->controller_rate*0.001;
    }

    float controlNode::get_min_thrust()
    {
        return flight_params_ptr->min_thrust_after_arm;
    }

    float controlNode::get_zero_thrust()
    {
        return MOTOR_ZERO_THRUST;
    }


    /***********************************************************************************************/
    /*                                  PX4 STATUS                                                 */
    /***********************************************************************************************/
    void controlNode::vehicle_status_callback(const px4_msgs::msg::VehicleStatus::UniquePtr msg)
    {
        px4_arming_state_ = msg->arming_state;
        px4_nav_state_ = msg->nav_state;
        px4_status_received_ = true;
        last_status_time_ = time_current_;
    }

    bool controlNode::px4StatusValid() const
    {
        return px4_status_received_ && time_current_ - last_status_time_ < PX4_STATUS_TIMEOUT_S;
    }

    bool controlNode::px4ArmedInOffboard() const
    {
        return px4StatusValid() &&
               px4_arming_state_ == px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED &&
               px4_nav_state_ == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD;
    }

    bool controlNode::px4Disarmed() const
    {
        return px4StatusValid() && px4_arming_state_ == px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED;
    }

    bool controlNode::px4InOffboardMode() const
    {
        return px4StatusValid() && px4_nav_state_ == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD;
    }

    bool controlNode::px4InManualMode() const
    {
        return px4StatusValid() && px4_nav_state_ == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_MANUAL;
    }

    /***********************************************************************************************/
    /*                                  MOTOR COMMANDS                                             */
    /***********************************************************************************************/
    void controlNode::publish_zero_motors()
    {
        const float zero = get_zero_thrust();
        publish_actuator_motors(zero, zero, zero, zero, zero, zero, zero, zero);
    }

    void controlNode::publish_idle_motors()
    {
        if constexpr (_config_param_::PUBLISH_ACTUATOR)
        {
            // Minimum thrust on the motors the platform uses (motors_in_use, control_config.hpp)
            auto idle = [this](int motor) {
                return motor <= motors_in_use ? get_min_thrust() : get_zero_thrust();
            };
            publish_actuator_motors(idle(1), idle(2), idle(3), idle(4),
                                    idle(5), idle(6), idle(7), idle(8));
        }
        else
        {
            publish_zero_motors();
        }
    }

    /***********************************************************************************************/
    /*                                  SERVO COMMANDS                                             */
    /***********************************************************************************************/
    void controlNode::publish_neutral_servos()
    {
        publish_actuator_servos(servo_neutral[0], servo_neutral[1], servo_neutral[2], servo_neutral[3],
                                servo_neutral[4], servo_neutral[5], servo_neutral[6], servo_neutral[7]);
    }

    /***********************************************************************************************/
    /*                                  MISSION STATE MACHINE                                      */
    /***********************************************************************************************/
    const char* controlNode::missionStateName(MissionState state)
    {
        switch (state)
        {
            case MissionState::PREARM:        return "PREARM";
            case MissionState::SET_OFFBOARD:  return "SET_OFFBOARD";
            case MissionState::ARMING:        return "ARMING";
            case MissionState::IDLE:          return "IDLE";
            case MissionState::FLIGHT:        return "FLIGHT";
            case MissionState::DISARMING:     return "DISARMING";
            case MissionState::RETURN_MANUAL: return "RETURN_MANUAL";
            case MissionState::DONE:          return "DONE";
        }
        return "UNKNOWN";
    }

    void controlNode::setMissionState(MissionState next_state)
    {
        mission_state_ = next_state;
        state_start_time_ = time_current_;

        // The first command of the new state is sent immediately
        last_command_time_ = time_current_ - COMMAND_RETRY_PERIOD_S;

        FLIGHTSTACK_INFO(MsgSource::CONTROL, "Mission state:", missionStateName(next_state),
                         "at t [s]:", time_current_.load());
    }

    bool controlNode::commandRetryDue()
    {
        if (time_current_ - last_command_time_ < COMMAND_RETRY_PERIOD_S)
        {
            return false;
        }
        last_command_time_ = time_current_;
        return true;
    }

    /***********************************************************************************************/
    /*                                  MAIN CONTROL LOOP                                          */
    /***********************************************************************************************/
    /// Runs every controller_rate milliseconds. See the mission state machine in control.hpp.
    void controlNode::run()
    {
        /// Update the current time at the beginning of every loop
        updateCurrentTime();
        const double t = time_current_;

        switch (mission_state_)
        {
            case MissionState::PREARM:
                // Heartbeat from startup, so that PX4 accepts the switch to offboard at arm_time
                publish_offboard_control_mode();
                publish_zero_motors();
                publish_neutral_servos();

                if (t >= flight_params_ptr->arm_time)
                {
                    setMissionState(MissionState::SET_OFFBOARD);
                }
                break;

            case MissionState::SET_OFFBOARD:
                publish_offboard_control_mode();
                publish_zero_motors();
                publish_neutral_servos();

                if (px4InOffboardMode())
                {
                    setMissionState(MissionState::ARMING);
                }
                else if (t - state_start_time_ >= ARMING_STEP_TIMEOUT_S)
                {
                    FLIGHTSTACK_ERROR(MsgSource::CONTROL, "PX4 did not switch to offboard mode. Stopping.");
                    setMissionState(MissionState::DISARMING);
                }
                else if (commandRetryDue())
                {
                    publish_vehicle_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE,
                                            ENABLE_CUSTOM_MODE, CUSTOM_MAIN_MODE_OFFBOARD);
                }
                break;

            case MissionState::ARMING:
                // Only reached once PX4 reports offboard mode: arming in manual mode would hand the
                // throttle to the RC stick
                publish_offboard_control_mode();
                publish_zero_motors();
                publish_neutral_servos();

                if (px4ArmedInOffboard())
                {
                    setMissionState(MissionState::IDLE);
                }
                else if (t - state_start_time_ >= ARMING_STEP_TIMEOUT_S)
                {
                    FLIGHTSTACK_ERROR(MsgSource::CONTROL, "PX4 did not arm. Stopping.");
                    // The last arm command may still be on its way
                    disarm();
                    setMissionState(MissionState::DISARMING);
                }
                else if (commandRetryDue())
                {
                    arm();
                }
                break;

            case MissionState::IDLE:
                publish_offboard_control_mode();
                publish_idle_motors();
                publish_neutral_servos();

                // The controller only starts if PX4 is still armed in offboard mode
                if (!px4ArmedInOffboard())
                {
                    FLIGHTSTACK_ERROR(MsgSource::CONTROL, "PX4 is not armed in offboard mode. Stopping.");
                    setMissionState(MissionState::DISARMING);
                }
                else if (t >= flight_params_ptr->start_time)
                {
                    setMissionState(MissionState::FLIGHT);
                }
                break;

            case MissionState::FLIGHT:
                // Publishes the heartbeat and the controller output
                compute_and_publish_control();

                if (t >= flight_params_ptr->end_time)
                {
                    setMissionState(MissionState::DISARMING);
                }
                break;

            case MissionState::DISARMING:
                publish_offboard_control_mode();
                publish_zero_motors();
                publish_neutral_servos();

                if (px4Disarmed())
                {
                    setMissionState(MissionState::RETURN_MANUAL);
                }
                else if (commandRetryDue())
                {
                    disarm();
                }
                break;

            case MissionState::RETURN_MANUAL:
                // Only reached once PX4 reports disarmed: switching to manual while armed would hand the
                // throttle to the RC stick
                publish_offboard_control_mode();
                publish_zero_motors();
                publish_neutral_servos();

                if (!px4Disarmed())
                {
                    // A late arm command got through
                    setMissionState(MissionState::DISARMING);
                }
                else if (px4InManualMode())
                {
                    setMissionState(MissionState::DONE);
                }
                else if (commandRetryDue())
                {
                    publish_vehicle_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE,
                                            ENABLE_CUSTOM_MODE, CUSTOM_MAIN_MODE_MANUAL);
                }
                break;

            case MissionState::DONE:
                // Disarmed and in manual mode: stop the flight stack
                rclcpp::shutdown();
                break;
        }
    }

    /***********************************************************************************************/
    /*                                  CONTROL COMPUTATION                                        */
    /***********************************************************************************************/
    // Add your controller to the switch case statement and the controllers can be picked in the flight_main_params.json
    void controlNode::compute_and_publish_control()
    {
        // Update the states and trajectories and compute some matrices.
        // Read one complete state sample so all inputs come from the same odometry message
        const vehicle_state_struct state = vehicle_ptr->get_state();

        controller_.update(vehicle_ptr->get_controltime(),
                           state.x,
                           state.y,
                           state.z,
                           state.vx,
                           state.vy,
                           state.vz,
                           state.q0,
                           state.q1,
                           state.q2,
                           state.q3,
                           state.roll,
                           state.pitch,
                           state.yaw,
                           state.rollspeed,
                           state.pitchspeed,
                           state.yawspeed);

        // Process the dynamics and do the integration.
        controller_.run(get_rk4_timestep());

        // Publish the command if you set it to publish
        publish_offboard_control_mode();
        if constexpr (_config_param_::PUBLISH_ACTUATOR)
        {
            std::array<float, 8> motors = {controller_.get_t1(), controller_.get_t2(), controller_.get_t3(),
                                           controller_.get_t4(), controller_.get_t5(), controller_.get_t6(),
                                           controller_.get_t7(), controller_.get_t8()};

            // Emulated motor failure, timed from takeoff (= start of the trajectory at start_time)
            const double time_after_takeoff = time_current_ - flight_params_ptr->start_time;
            if (applyMotorFailure(flight_params_ptr->motor_failure, time_after_takeoff, motors) &&
                !motor_failure_reported_) {
                FLIGHTSTACK_WARNING(MsgSource::CONTROL, "Emulated motor failure active. Motor:", flight_params_ptr->motor_failure.motor_id);
                motor_failure_reported_ = true;
            }

            publish_actuator_motors(motors[0], motors[1], motors[2], motors[3],
                                    motors[4], motors[5], motors[6], motors[7]);

            publish_actuator_servos(controller_.get_s1(), controller_.get_s2(), controller_.get_s3(),
                                    controller_.get_s4(), controller_.get_s5(), controller_.get_s6(),
                                    controller_.get_s7(), controller_.get_s8());
        }
        else
        {
            publish_zero_motors();
            publish_neutral_servos();
        }
    }
    

}   // namespace _control_