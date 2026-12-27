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
 * File:        control_config.hpp
 * Author:      Giri Mugundan Kumar
 * Date:        January 20, 2025
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 * 
 * Description: Header file for configuring which platform and controller to pick during compilation.
 *              Used by control.hpp (and through it flight_bridge).
 *              >> Do NOT include this from control_algorithm_base.hpp, the trajectory headers or any controller
 *              header: it includes the controller headers, so that would create an include cycle. <<
 *              Global build settings (UDP, SIMULATION_LOCKSTEP, feature flags) are in global_config.hpp.
 * 
 * GitHub:    https://github.com/andrealaffly/ACSL-flightstack-winged
 **********************************************************************************************************************/

#ifndef CONTROL_CONFIG_HPP_
#define CONTROL_CONFIG_HPP_

#include <array>

/*********************************************************************************************************************
  PLATFORM selection
**********************************************************************************************************************
*/
// Define named constants for controller types
#define __QRBP__ 1
#define __QUADM__ 2
#define __X8__    3
#define __CRUZAT2__ 4

/*********************************************************************************************************************
  CONTROLLER selection
**********************************************************************************************************************
*/
// Define named constants for controller types
#define __PID__            1
#define __PID_OMEGA__      3
#define __MRAC_OMEGA__     4
#define __MRAC_OBSERVER__  6
#define __MRAC_GEOMETRIC__ 7
#define __NMPC__           8
#define __NMPC_HYBRID__    9
#define __MRAC_GEOMETRIC_2L__       10
#define __MRAC_GEOMETRIC_NA_EBCI__  11
#define __BACKSTEPPING_GEOMETRIC__  12
#define __PID_GEOMETRIC__           13

// SELECT here the PLATFORM you are using ---------------------------------------------------------------------------
#define SELECTED_PLATFORM __CRUZAT2__

// SELECT here the CONTROLLER you want to run -----------------------------------------------------------------------
#define SELECTED_CONTROLLER __PID_GEOMETRIC__

/*********************************************************************************************************************
  HELPER BLOCK OF CODE - MODIFY ONLY IF THERE ARE CHANGES TO CONTROLLERS
**********************************************************************************************************************
*/
/// ------- INITIALIZING THE CONTROLLER -------- ///
#if SELECTED_PLATFORM == __QRBP__

    // Define the platform of choice for sending to the mocap file.
    // This directory name should be used in the logger for all your controllers! - DO NOT FORGET
    // SIMULATION LOCKSTEP: must also match the platform key in the simulator's sim-config.yaml (handshake check).
    constexpr const char* platform_of_choice = "qrbp";

    // Number of motors driven by the controller (motors spun at min thrust between arm and start time)
    inline constexpr int motors_in_use = 4;

    // Number of servos driven by the controller (0: no servo commands are published)
    inline constexpr int servos_in_use = 0;

    // Servo commands sent whenever the controller is not running
    inline constexpr std::array<float, 8> servo_neutral = {};

    // Define ControlType based on SELECTED_CONTROLLER using type aliasing
    #if SELECTED_CONTROLLER == __PID_OMEGA__

        #include "PID_OMEGA.hpp"
        // Remember the class name you used in control_algorithms
        using _picked_controller_ = _qrbp_::_pid_omega_::pid_omega;    
        // Lockstep handshake name, must match the controller key in the simulator's sim-config.yaml
        constexpr const char* controller_of_choice = "pid_omega";
        // True if the platform can follow a pitch reference of its own (the "pitch" block of the trajectory file)
        inline constexpr bool platform_has_free_pitch = false;

    #elif SELECTED_CONTROLLER == __MRAC_OMEGA__

        #include "MRAC_OMEGA.hpp"
        // Remember the class name you used in control_algorithms
        using _picked_controller_ = _qrbp_::_mrac_omega_::mrac_omega;
        // Lockstep handshake name, must match the controller key in the simulator's sim-config.yaml
        constexpr const char* controller_of_choice = "mrac_omega";
        // True if the platform can follow a pitch reference of its own (the "pitch" block of the trajectory file)
        inline constexpr bool platform_has_free_pitch = false;

    #elif SELECTED_CONTROLLER == __MRAC_OBSERVER__
        #include "MRAC_OBSERVER.hpp"
        // Remember the class name you used in control_algorithms
        using _picked_controller_ = _qrbp_::_mrac_observer_::mrac_observer;
        // Lockstep handshake name, must match the controller key in the simulator's sim-config.yaml
        constexpr const char* controller_of_choice = "mrac_observer";
        // True if the platform can follow a pitch reference of its own (the "pitch" block of the trajectory file)
        inline constexpr bool platform_has_free_pitch = false;

    #elif SELECTED_CONTROLLER == __MRAC_GEOMETRIC__

        #include "MRAC_GEOMETRIC.hpp"
        // Remember the class name you used in control_algorithms
        using _picked_controller_ = _qrbp_::_mrac_geometric_::mrac_geometric;
        // Lockstep handshake name, must match the controller key in the simulator's sim-config.yaml
        constexpr const char* controller_of_choice = "mrac_geometric";
        // True if the platform can follow a pitch reference of its own (the "pitch" block of the trajectory file)
        inline constexpr bool platform_has_free_pitch = false;

    #else

        #error "ERROR: Unsupported controller type selected"

    #endif

#elif SELECTED_PLATFORM == __QUADM__

    // Define the platform of choice for sending to the mocap file.
    // This directory name should be used in the logger for all your controllers! - DO NOT FORGET
    // SIMULATION LOCKSTEP: must also match the platform key in the simulator's sim-config.yaml (handshake check).
    constexpr const char* platform_of_choice = "quadm";

    // Number of motors driven by the controller (motors spun at min thrust between arm and start time)
    inline constexpr int motors_in_use = 4;

    // Number of servos driven by the controller (0: no servo commands are published)
    inline constexpr int servos_in_use = 0;

    // Servo commands sent whenever the controller is not running
    inline constexpr std::array<float, 8> servo_neutral = {};

    // Define ControlType based on SELECTED_CONTROLLER using type aliasing
    #if SELECTED_CONTROLLER == __PID__ 

        #include "PID_TD.hpp"
        // Remember the class name you used in control_algorithms
        using _picked_controller_ = _quadm_::_pid_::pid;    
        // Lockstep handshake name, must match the controller key in the simulator's sim-config.yaml
        constexpr const char* controller_of_choice = "pid";
        // True if the platform can follow a pitch reference of its own (the "pitch" block of the trajectory file)
        inline constexpr bool platform_has_free_pitch = false;

    #elif SELECTED_CONTROLLER == __MRAC_GEOMETRIC__

        #include "MRAC_GEOMETRIC_TD.hpp"
        // Remember the class name you used in control_algoritms
        using _picked_controller_ = _quadm_::_mrac_geometric_::mrac_geometric;
        // Lockstep handshake name, must match the controller key in the simulator's sim-config.yaml
        constexpr const char* controller_of_choice = "mrac_geometric";
        // True if the platform can follow a pitch reference of its own (the "pitch" block of the trajectory file)
        inline constexpr bool platform_has_free_pitch = false;

    #elif SELECTED_CONTROLLER == __MRAC_GEOMETRIC_2L__

        #include "MRAC_GEOMETRIC_2L_TD.hpp"
        // Remember the class name you used in control_algoritms
        using _picked_controller_ = _quadm_::_mrac_geometric_2l_::mrac_geometric_2l;
        // Lockstep handshake name, must match the controller key in the simulator's sim-config.yaml
        constexpr const char* controller_of_choice = "mrac_geometric_2l";
        // True if the platform can follow a pitch reference of its own (the "pitch" block of the trajectory file)
        inline constexpr bool platform_has_free_pitch = false;

    #elif SELECTED_CONTROLLER == __MRAC_GEOMETRIC_NA_EBCI__

        #include "MRAC_GEOMETRIC_NA_EBCI_TD.hpp"
        // Remember the class name you used in control_algoritms
        using _picked_controller_ = _quadm_::_mrac_geometric_na_ebci_::mrac_geometric_na_ebci;
        // Lockstep handshake name, must match the controller key in the simulator's sim-config.yaml
        constexpr const char* controller_of_choice = "mrac_geometric_na_ebci";
        // True if the platform can follow a pitch reference of its own (the "pitch" block of the trajectory file)
        inline constexpr bool platform_has_free_pitch = false;

    #elif SELECTED_CONTROLLER == __BACKSTEPPING_GEOMETRIC__

        #include "BACKSTEPPING_GEOMETRIC_TD.hpp"
        // Remember the class name you used in control_algoritms
        using _picked_controller_ = _quadm_::_backstepping_geometric_::backstepping_geometric;
        // Lockstep handshake name, must match the controller key in the simulator's sim-config.yaml
        constexpr const char* controller_of_choice = "backstepping_geometric";
        // True if the platform can follow a pitch reference of its own (the "pitch" block of the trajectory file)
        inline constexpr bool platform_has_free_pitch = false;

    #elif SELECTED_CONTROLLER == __NMPC__

        #include "NMPC_TD.hpp"
        // Remember the class name you used in control_algoritms
        using _picked_controller_ = _quadm_::_nmpc_::nmpc;
        // Lockstep handshake name, must match the controller key in the simulator's sim-config.yaml
        constexpr const char* controller_of_choice = "nmpc";
        // True if the platform can follow a pitch reference of its own (the "pitch" block of the trajectory file)
        inline constexpr bool platform_has_free_pitch = false;

    #elif SELECTED_CONTROLLER == __NMPC_HYBRID__

        #include "NMPC_HYBRID_TD.hpp"
        // Remember the class name you used in control_algoritms
        using _picked_controller_ = _quadm_::_nmpc_hybrid_::nmpc_hybrid;
        // Lockstep handshake name, must match the controller key in the simulator's sim-config.yaml
        constexpr const char* controller_of_choice = "nmpc_hybrid";
        // True if the platform can follow a pitch reference of its own (the "pitch" block of the trajectory file)
        inline constexpr bool platform_has_free_pitch = false;

    #else

        #error "ERROR: Unsupported controller type selected"

    #endif

#elif SELECTED_PLATFORM == __X8__

    // Define the platform of choice for sending to the mocap file.
    // This directory name should be used in the logger for all your controllers! - DO NOT FORGET
    // SIMULATION LOCKSTEP: must also match the platform key in the simulator's sim-config.yaml (handshake check).
    constexpr const char* platform_of_choice = "x8";

    // Number of motors driven by the controller (motors spun at min thrust between arm and start time)
    inline constexpr int motors_in_use = 8;

    // Number of servos driven by the controller (0: no servo commands are published)
    inline constexpr int servos_in_use = 0;

    // Servo commands sent whenever the controller is not running
    inline constexpr std::array<float, 8> servo_neutral = {};

    // Define ControlType based on SELECTED_CONTROLLER using type aliasing
    #if SELECTED_CONTROLLER == __MRAC_GEOMETRIC__

        #include "MRAC_GEOMETRIC_X8.hpp"
        // Remember the class name you used in control_algoritms
        using _picked_controller_ = _x8_::_mrac_geometric_::mrac_geometric;
        // Lockstep handshake name, must match the controller key in the simulator's sim-config.yaml
        constexpr const char* controller_of_choice = "mrac_geometric";
        // True if the platform can follow a pitch reference of its own (the "pitch" block of the trajectory file)
        inline constexpr bool platform_has_free_pitch = false;

    #else

        #error "ERROR: Unsupported controller type selected"

    #endif

#elif SELECTED_PLATFORM == __CRUZAT2__

    // Include for the neutral servo commands
    #include "cruzat2.hpp"

    // Define the platform of choice for sending to the mocap file.
    // This directory name should be used in the logger for all your controllers! - DO NOT FORGET
    // SIMULATION LOCKSTEP: must also match the platform key in the simulator's sim-config.yaml (handshake check).
    constexpr const char* platform_of_choice = "cruzat2";

    // Number of motors driven by the controller (motors spun at min thrust between arm and start time)
    inline constexpr int motors_in_use = 3;

    // Number of servos driven by the controller (0: no servo commands are published)
    inline constexpr int servos_in_use = 5;

    // Servo commands sent whenever the controller is not running
    inline constexpr std::array<float, 8> servo_neutral = _cruzat2_::servo_neutral_cruzat2;

    // Define ControlType based on SELECTED_CONTROLLER using type aliasing
    #if SELECTED_CONTROLLER == __PID_GEOMETRIC__

        #include "PID_GEOMETRIC.hpp"
        // Remember the class name you used in control_algorithms
        using _picked_controller_ = _cruzat2_::_pid_geometric_::pid_geometric;
        // Lockstep handshake name, must match the controller key in the simulator's sim-config.yaml
        constexpr const char* controller_of_choice = "pid_geometric";
        // True if the platform can follow a pitch reference of its own (the "pitch" block of the trajectory file)
        inline constexpr bool platform_has_free_pitch = true;

    #else

        #error "ERROR: Unsupported controller type selected"

    #endif

#else

    #error "ERROR: Platform not defined"

#endif

#endif  // CONTROL_CONFIG_HPP_
