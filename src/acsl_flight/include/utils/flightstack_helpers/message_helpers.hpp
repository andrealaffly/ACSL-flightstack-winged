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
 * File:        message_helpers.hpp
 * Author:      Giri Mugundan Kumar
 * Date:        September 12, 2024
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 * 
 * Description: Terminal and log messages for all the classes of the flightstack.
 *
 *              Every message goes through the ROS 2 logger and prints as
 *                  [SEVERITY] [time] [FLTxxx]: message
 *              where FLTxxx is the source of the message (see MsgSource). Messages go to the terminal and, after
 *              rclcpp::init, to the ROS 2 log file. ROS 2 colors the severities in the terminal.
 *
 *              FLIGHTSTACK_DEBUG / INFO / WARNING / ERROR (source, parts...)   parts are joined with spaces
 *              FLIGHTSTACK_FATAL (source, parts...)                            logs the message and exits the program
 *              FLIGHTSTACK_INFO_MATRIX (source, name, matrix)
 *              FLIGHTSTACK_INFO_THROTTLE / WARNING_THROTTLE (source, period_ms, parts...)
 *              FLIGHTSTACK_STATUS_THROTTLE (period_ms, parts...)               live status line, terminal only
 * 
 * GitHub:    https://github.com/andrealaffly/ACSL-flightstack-winged
 **********************************************************************************************************************/

#ifndef MESSAGE_HELPERS_HPP_
#define MESSAGE_HELPERS_HPP_

#include <array>        // For the source tag and logger tables
#include <chrono>       // For the status line throttle
#include <cstdint>      // For uint8_t
#include <cstdlib>      // For std::exit
#include <iostream>     // For the status line
#include <sstream>      // For joining the message parts
#include <string>       // For std::string
#include <utility>      // For std::index_sequence
#include <Eigen/Dense>  // For Eigen library support
#include <rclcpp/rclcpp.hpp>

namespace _flightstack_
{

// Source of a message. Each source prints as its tag, e.g. [FLTCTL].
enum class MsgSource : uint8_t
{
    SYSTEM,       // FLTSYS : flight_main, flight_bridge
    PARAMS,       // FLTPRM : flight_params
    CONTROL,      // FLTCTL : control node, controllers, adaptive laws
    LOGGER,       // FLTLOG : controller loggers
    PIXHAWK,      // FLTPIX : read_pix
    MOCAP,        // FLTMOC : mocap
    VIO,          // FLTVIO : vio
    LOCKSTEP,     // FLTLKS : lockstep (HIL/SIL)
    TRAJECTORY,   // FLTTRJ : piecewise polynomial trajectory
    UDP,          // FLTUDP : UDP driver
    WEATHER,      // FLTWTH : WeatherApp
    COUNT         // Number of sources, keep last
};

// Tag of each source, in the order of MsgSource
inline constexpr std::array<const char*, static_cast<std::size_t>(MsgSource::COUNT)> MSG_SOURCE_TAGS = {
    "FLTSYS", "FLTPRM", "FLTCTL", "FLTLOG", "FLTPIX", "FLTMOC", "FLTVIO", "FLTLKS", "FLTTRJ", "FLTUDP", "FLTWTH"};

static_assert(MSG_SOURCE_TAGS.back() != nullptr, "Every MsgSource needs a tag in MSG_SOURCE_TAGS");

// One ROS 2 logger per source, in the order of MsgSource
template <std::size_t... Index>
inline std::array<rclcpp::Logger, sizeof...(Index)> makeSourceLoggers(std::index_sequence<Index...>)
{
    return {rclcpp::get_logger(MSG_SOURCE_TAGS[Index])...};
}

// ROS 2 logger of a source. Created once per source and reused, so a message does not build a logger each time.
inline const rclcpp::Logger& flightstackLogger(MsgSource source)
{
    static const auto loggers = makeSourceLoggers(std::make_index_sequence<MSG_SOURCE_TAGS.size()>{});
    return loggers[static_cast<std::size_t>(source)];
}

// Steady clock used by the throttled messages
inline rclcpp::Clock& messageClock()
{
    static rclcpp::Clock clock(RCL_STEADY_TIME);
    return clock;
}

// Join the message parts with spaces, e.g. ("Motor:", 3) -> "Motor: 3"
template <typename... Parts>
inline std::string joinMessage(const Parts&... parts)
{
    std::ostringstream stream;
    const char* separator = "";
    ((stream << separator << parts, separator = " "), ...);
    return stream.str();
}

// Debug message, hidden unless the log level is set to DEBUG
template <typename... Parts>
inline void FLIGHTSTACK_DEBUG(MsgSource source, const Parts&... parts)
{
    RCLCPP_DEBUG(flightstackLogger(source), "%s", joinMessage(parts...).c_str());
}

// Information message
template <typename... Parts>
inline void FLIGHTSTACK_INFO(MsgSource source, const Parts&... parts)
{
    RCLCPP_INFO(flightstackLogger(source), "%s", joinMessage(parts...).c_str());
}

// Warning message
template <typename... Parts>
inline void FLIGHTSTACK_WARNING(MsgSource source, const Parts&... parts)
{
    RCLCPP_WARN(flightstackLogger(source), "%s", joinMessage(parts...).c_str());
}

// Error message. The program keeps running; the caller handles the error.
template <typename... Parts>
inline void FLIGHTSTACK_ERROR(MsgSource source, const Parts&... parts)
{
    RCLCPP_ERROR(flightstackLogger(source), "%s", joinMessage(parts...).c_str());
}

// Logs an error message when the condition is false, and returns the condition
template <typename... Parts>
inline bool FLIGHTSTACK_REQUIRE(MsgSource source, const bool condition, const Parts&... parts)
{
    if (!condition) {
        FLIGHTSTACK_ERROR(source, parts...);
    }
    return condition;
}

// Fatal error: logs the message and terminates the program
template <typename... Parts>
[[noreturn]] inline void FLIGHTSTACK_FATAL(MsgSource source, const Parts&... parts)
{
    RCLCPP_FATAL(flightstackLogger(source), "%s", joinMessage(parts...).c_str());
    std::exit(EXIT_FAILURE);
}

// Matrix with a name, printed on the lines below the message header
template <typename T, int Rows, int Cols>
inline void FLIGHTSTACK_INFO_MATRIX(MsgSource source, const std::string& name, const Eigen::Matrix<T, Rows, Cols>& matrix)
{
    std::ostringstream stream;
    stream << name << ":\n" << matrix;
    RCLCPP_INFO(flightstackLogger(source), "%s", stream.str().c_str());
}

}  // namespace _flightstack_

// Throttled messages: printed at most once every period_ms. They are macros so that every call site has its own
// timer, and two different messages never suppress each other.
#define FLIGHTSTACK_INFO_THROTTLE(source, period_ms, ...)                                                            \
    RCLCPP_INFO_THROTTLE(_flightstack_::flightstackLogger(source), _flightstack_::messageClock(), period_ms, "%s",   \
                         _flightstack_::joinMessage(__VA_ARGS__).c_str())

#define FLIGHTSTACK_WARNING_THROTTLE(source, period_ms, ...)                                                         \
    RCLCPP_WARN_THROTTLE(_flightstack_::flightstackLogger(source), _flightstack_::messageClock(), period_ms, "%s",   \
                         _flightstack_::joinMessage(__VA_ARGS__).c_str())

// Live status line in the terminal (e.g. the flight time). It overwrites itself on one line, so it is not a log
// message and is not written to the log file. Printed at most once every period_ms, with a timer per call site.
#define FLIGHTSTACK_STATUS_THROTTLE(period_ms, ...)                                                                  \
    do {                                                                                                             \
        static auto flightstack_status_last_ = std::chrono::steady_clock::time_point{};                              \
        const auto flightstack_status_now_ = std::chrono::steady_clock::now();                                       \
        if (flightstack_status_now_ - flightstack_status_last_ >= std::chrono::milliseconds(period_ms)) {            \
            flightstack_status_last_ = flightstack_status_now_;                                                      \
            std::cout << "\r" << _flightstack_::joinMessage(__VA_ARGS__) << " " << std::flush;                       \
        }                                                                                                            \
    } while (0)

#endif  // MESSAGE_HELPERS_HPP_
