# ======================================================================================================================
# BSD 3-Clause License

# Copyright (c) 2024 Giri M. Kumar, Mattia Gramuglia, Andrea L'Afflitto. All rights reserved.

# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:

# 1. Redistributions of source code must retain the above copyright notice, this
#    list of conditions and the following disclaimer.

# 2. Redistributions in binary form must reproduce the above copyright notice,
#    this list of conditions and the following disclaimer in the documentation
#    and/or other materials provided with the distribution.

# 3. Neither the name of the copyright holder nor the names of its
#    contributors may be used to endorse or promote products derived from
#    this software without specific prior written permission.

# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
# DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
# FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
# DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
# SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
# OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
# OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
# ======================================================================================================================

cmake_minimum_required(VERSION 3.8)
project(acsl_flight)

# Set CMake build type to release
set(CMAKE_BUILD_TYPE Release)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(acsl_lockstep_interfaces REQUIRED)  # Simulation lockstep services (src/acsl_lockstep_interfaces)
find_package(realsense2 REQUIRED)  # For VIO                                        
find_package(Boost 1.86 REQUIRED COMPONENTS log log_setup system filesystem thread)   # Most systems have 1.71.0. Change it to that if needed.

# read the selected platform and controller
#
# include/config/control_config.hpp is the only place that selects the platform and the controller, for example
#
#     #define SELECTED_PLATFORM __CRUZAT2__
#     #define SELECTED_CONTROLLER __PID_GEOMETRIC__
#
# Only the selected controller is used by the flight stack: its header is included through the #if blocks of
# control_config.hpp and no other file includes a controller directly. So colcon build uses only the include folders
# and compiles only the source files of the selected platform and controller, and the other controllers are left out
# of the build.
#
# The two names are turned into the folders of the platform and of the controller: the __ around each name are removed
# and the platform is written in lower case. The example above gives
#
#     include/control/platforms/cruzat2/                                   platform header, cruzat2.hpp
#     include/control/platforms/cruzat2/control_algorithms/PID_GEOMETRIC/  controller headers
#     src/control/platforms/cruzat2/control_algorithms/PID_GEOMETRIC/      controller source files
#
# Every .cpp file in the source folder is compiled, so the file names inside it do not matter (for example the _TD
# files of the quadm controllers and the _X8 files of the x8 controller).
#
# Rules for the folders:
#   - each controller folder is named like its #define in control_config.hpp, without the __, in include/ and in src/
#   - each controller source folder holds only the .cpp files of that controller (the controller and its logger)
#   - a platform folder with more headers than the platform header, like qrbp/aerodynamics/, is listed by hand in the
#     include directories below
#
# To select another controller, change the two #define lines in control_config.hpp and run colcon build again, e.g.
#
#     colcon build --packages-select acsl_flight
#
# colcon build sees the change in control_config.hpp, configures the package again and compiles the new controller.
# There is no need to delete the build/ folder.
#
# A new controller needs no change here: add its folder, its #define and its #if block in control_config.hpp.
#
# Note: while one controller is selected, colcon build does not compile the other controllers, so a change to a shared
# header that breaks them only shows when they are selected.

# read the two selection lines of control_config.hpp
file(STRINGS include/config/control_config.hpp SELECTED_PLATFORM_LINE REGEX "^#define SELECTED_PLATFORM ")
file(STRINGS include/config/control_config.hpp SELECTED_CONTROLLER_LINE REGEX "^#define SELECTED_CONTROLLER ")

# keep only the names between the __, e.g. __CRUZAT2__ -> CRUZAT2 and __PID_GEOMETRIC__ -> PID_GEOMETRIC
string(REGEX REPLACE ".*__(.+)__.*" "\\1" SELECTED_PLATFORM "${SELECTED_PLATFORM_LINE}")
string(REGEX REPLACE ".*__(.+)__.*" "\\1" SELECTED_CONTROLLER "${SELECTED_CONTROLLER_LINE}")

# platform folders are in lower case, e.g. CRUZAT2 -> cruzat2
string(TOLOWER "${SELECTED_PLATFORM}" SELECTED_PLATFORM)

# print the selected controller in the colcon build log, log/latest_build/acsl_flight/stdout_stderr.log
# (or on screen with colcon build --event-handlers console_direct+)
message(STATUS "Selected controller: ${SELECTED_PLATFORM}/${SELECTED_CONTROLLER}")

# configure the package again on the next colcon build when control_config.hpp changes, so that selecting another
# controller compiles the right files
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS include/config/control_config.hpp)

# include directories
include_directories(${Boost_INCLUDE_DIRS}
                    ${realsense_INCLUDE_DIR}
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/utils/json/include/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/utils/eigen/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/config/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/utils/flightstack_helpers/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/utils/flight_log/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/utils/lyapunov_solver/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/utils/adaptive_laws/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/utils/adaptive_laws/operators/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/utils/control_algorithm_base/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/utils/user_defined_trajectory_base/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/udp_driver/io_context/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/udp_driver/udp_driver
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/udp_driver/udp_socket/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/mocap/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/vio/  
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/WeatherAPP/  
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/flight_main/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/flight_bridge/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/read_pix/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/vehicle_class/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/flight_params/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/setpoint_trajectory/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/lockstep_trajectory/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/lockstep/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/control/                  
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/control/platforms/qrbp/aerodynamics/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/control/platforms/${SELECTED_PLATFORM}/
                    ${CMAKE_CURRENT_SOURCE_DIR}/include/control/platforms/${SELECTED_PLATFORM}/control_algorithms/${SELECTED_CONTROLLER}/
                  )

# add source files
set(SOURCES
  ${CMAKE_CURRENT_SOURCE_DIR}/include/utils/lyapunov_solver/continuous_lyapunov_equation.cpp
  src/udp_driver/io_context/io_context.cpp
  src/udp_driver/udp_driver/udp_driver.cpp
  src/udp_driver/udp_socket/udp_socket.cpp
  src/mocap/mocap.cpp
  src/vio/vio.cpp
  src/WeatherAPP/weatherapp.cpp
  src/flight_main/flight_main.cpp
  src/flight_bridge/flight_bridge.cpp
  src/read_pix/read_pix.cpp
  src/vehicle_class/vehicle_class.cpp
  src/control/control.cpp
  src/flight_params/flight_params.cpp
  src/setpoint_trajectory/setpoint_planner.cpp
  src/setpoint_trajectory/setpoint_trajectory.cpp
  src/lockstep_trajectory/lockstep_trajectory.cpp
  src/lockstep/lockstep_node.cpp
)

# add the source files of the selected controller: all the .cpp files in its folder
file(GLOB CONTROLLER_SOURCES CONFIGURE_DEPENDS
  src/control/platforms/${SELECTED_PLATFORM}/control_algorithms/${SELECTED_CONTROLLER}/*.cpp
)

# stop colcon build with an error if the folder does not exist or has no source files
if(NOT CONTROLLER_SOURCES)
  message(FATAL_ERROR "No sources for the selected controller: ${SELECTED_PLATFORM}/${SELECTED_CONTROLLER}")
endif()

list(APPEND SOURCES ${CONTROLLER_SOURCES})

# add executable
add_executable(start ${SOURCES})

# Link against Boost libraries and realsense2 libraries
target_link_libraries(start ${Boost_LIBRARIES} realsense2::realsense2)

# ament dependencies
ament_target_dependencies(start rclcpp px4_msgs std_msgs lifecycle_msgs rclcpp_lifecycle acsl_lockstep_interfaces)

# install targets
install(TARGETS
  start
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # uncomment the line when a copyright and license is not present in all source files
  #set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # uncomment the line when this package is not in a git repo
  #set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

# export ament dependencies
ament_export_dependencies(rclcpp px4_msgs std_msgs lifecycle_msgs)

ament_package()
