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

// FS-024: contracts for descending-power, segment-local polynomial input.
#ifndef TRAJECTORY_VALIDATION_HPP_
#define TRAJECTORY_VALIDATION_HPP_
#include "configuration_validation.hpp"
#include <vector>

namespace _configuration_ {
struct TrajectoryData {
    std::vector<double> times;
    std::vector<std::vector<double>> coefficients;
};
struct PolynomialValue {
    long double value;
    long double magnitude;
};
// Horner evaluation is used for validation only; the production evaluator is unchanged.
inline PolynomialValue polynomial(const std::vector<double>& c, double time, int derivative,
                                  const std::string& path) {
    long double value = 0.0L, magnitude = 0.0L;
    const int degree = static_cast<int>(c.size()) - 1;
    for (int k = 0; k <= degree - derivative; ++k) {
        long double coefficient = c[k];
        for (int d = 0; d < derivative; ++d) coefficient *= degree - k - d;
        if (std::abs(coefficient) > std::numeric_limits<double>::max()) fail(path, "derivative coefficient overflows");
        value = value * time + coefficient;
        magnitude = magnitude * std::abs(time) + std::abs(coefficient);
        if (!std::isfinite(magnitude) || magnitude > std::numeric_limits<double>::max())
            fail(path, "polynomial evaluation is not representable over the segment");
    }
    return {value, magnitude};
}
inline void continuous(PolynomialValue a, PolynomialValue b, std::size_t columns, const std::string& path) {
    // Backward-error allowance for text-exported doubles and polynomial arithmetic.
    // This is a numerical tolerance, not a physical tracking or actuator allowance.
    const long double tolerance = 128.0L * std::numeric_limits<double>::epsilon() * columns * columns
        * std::max({1.0L, a.magnitude, b.magnitude});
    if (!std::isfinite(tolerance)) fail(path, "continuity tolerance is not numerically resolvable");
    if (std::abs(a.value - b.value) > tolerance)
        fail(path, "incompatible polynomial boundary; residual=" + std::to_string(static_cast<double>(a.value-b.value)));
}
inline TrajectoryData trajectory(const Json& j, const std::string& path) {
    TrajectoryData out;
    const auto& times = required(j, "waypoint_times", path);
    if (!times.is_array() || times.size() < 2 || times.size() > static_cast<std::size_t>(std::numeric_limits<int>::max()/3))
        fail(path + "/waypoint_times", "expected at least two waypoint times within evaluator index range");
    for (std::size_t i = 0; i < times.size(); ++i) {
        const double t = number(times.at(i), path + "/waypoint_times/" + std::to_string(i));
        if ((i == 0 && t != 0.0) || (i > 0 && !(t > out.times.back())))
            fail(path + "/waypoint_times/" + std::to_string(i), "times must start at zero and strictly increase");
        out.times.push_back(t);
    }
    const auto& coefficients = required(j, "piecewise_polynomial_coefficients", path);
    const auto rows = 3 * (times.size() - 1);
    if (!coefficients.is_array() || coefficients.size() != rows)
        fail(path + "/piecewise_polynomial_coefficients", "expected three rows per time interval (x, y, z)");
    if (!coefficients.at(0).is_array() || coefficients.at(0).size() < 4
        || coefficients.at(0).size() > static_cast<std::size_t>(std::numeric_limits<int>::max()))
        fail(path + "/piecewise_polynomial_coefficients/0", "at least four coefficients required for derivatives through jerk");
    const auto columns = coefficients.at(0).size();
    for (std::size_t row = 0; row < rows; ++row) {
        const auto row_path = path + "/piecewise_polynomial_coefficients/" + std::to_string(row);
        if (!coefficients.at(row).is_array() || coefficients.at(row).size() != columns)
            fail(row_path, "all coefficient rows must have the same length");
        std::vector<double> c;
        for (std::size_t col = 0; col < columns; ++col)
            c.push_back(number(coefficients.at(row).at(col), row_path + "/" + std::to_string(col)));
        out.coefficients.push_back(c);
        const double duration = out.times[row/3+1] - out.times[row/3];
        // The current evaluator calls pow(time, degree), including zero coefficients.
        if (!std::isfinite(std::pow(duration, static_cast<double>(columns - 1))))
            fail(row_path, "time powers overflow in the production evaluator");
        for (int derivative = 0; derivative <= 3; ++derivative)
            polynomial(c, duration, derivative, row_path);
    }
    for (std::size_t interval = 0; interval + 2 < times.size(); ++interval)
        for (std::size_t axis = 0; axis < 3; ++axis)
            for (int derivative = 0; derivative <= 2; ++derivative) {
                const auto boundary = path + "/boundary/" + std::to_string(interval+1)
                    + "/axis/" + std::to_string(axis) + "/derivative/" + std::to_string(derivative);
                continuous(polynomial(out.coefficients[3*interval+axis], out.times[interval+1]-out.times[interval], derivative, boundary),
                           polynomial(out.coefficients[3*(interval+1)+axis], 0.0, derivative, boundary), columns, boundary);
            }
    return out;
}

// Ordinary flight starts at the local origin at rest, holds the endpoint, then uses
// the existing four-second landing polynomial whose initial z is -1 m.
// Lockstep references are supplied by Chrono and do not use this local contract.
inline void localMissionBoundaries(const TrajectoryData& t, const std::string& path) {
    const std::size_t columns = t.coefficients.front().size();
    const std::size_t last = t.coefficients.size() - 3;
    const double duration = t.times.back() - t.times[t.times.size()-2];
    for (std::size_t axis = 0; axis < 3; ++axis) {
        for (int derivative = 0; derivative <= 2; ++derivative) {
            const auto context = path + "/mission/start/axis/" + std::to_string(axis) + "/derivative/" + std::to_string(derivative);
            continuous(polynomial(t.coefficients[axis], 0.0, derivative, context), {0.0L,0.0L}, columns, context);
        }
        for (int derivative = 1; derivative <= 2; ++derivative) {
            const auto context = path + "/mission/hold/axis/" + std::to_string(axis) + "/derivative/" + std::to_string(derivative);
            continuous(polynomial(t.coefficients[last+axis], duration, derivative, context), {0.0L,0.0L}, columns, context);
        }
    }
    continuous(polynomial(t.coefficients[last+2], duration, 0, path), {-1.0L,1.0L}, columns,
               path + "/mission/landing_z (current landing requires z=-1 m)");
}

inline void flightSettings(const Json& j, const std::string& path) {
    const auto input = [&](const std::string& pointer) -> const Json& { return field(j, pointer, path); };
    const double arm = nonnegative(input("/FlightMainParams/arm_time"), path + ":/FlightMainParams/arm_time");
    const double start = positive(input("/FlightMainParams/start_time"), path + ":/FlightMainParams/start_time");
    if (!(start > arm)) fail(path + ":/FlightMainParams/start_time", "must be later than arm_time");
    const double thrust = nonnegative(input("/FlightMainParams/min_thrust_after_arm"), path + ":/FlightMainParams/min_thrust_after_arm");
    if (thrust > 1.0) fail(path + ":/FlightMainParams/min_thrust_after_arm", "normalized arming command must be in [0,1]");
    nonnegative(input("/FlightMainParams/hover_after_trajectory_time_seconds"), path + ":/FlightMainParams/hover_after_trajectory_time_seconds");
    integer(input("/FlightMainParams/controller_rate"), path + ":/FlightMainParams/controller_rate", 1, std::numeric_limits<int>::max());
    string(input("/FlightMainParams/user_defined_trajectory_file"), path + ":/FlightMainParams/user_defined_trajectory_file");
    for (const auto* key : {"mocap", "vio", "weatherApp"})
        boolean(input(std::string("/FlightMainParams/") + key), path + ":/FlightMainParams/" + key);
    if (j.contains("MotorFailureParams")) {
        boolean(input("/MotorFailureParams/enabled"), path + ":/MotorFailureParams/enabled");
        integer(input("/MotorFailureParams/motor_id"), path + ":/MotorFailureParams/motor_id", 1, 8);
        nonnegative(input("/MotorFailureParams/failure_time_after_takeoff"), path + ":/MotorFailureParams/failure_time_after_takeoff");
        const double efficiency = nonnegative(input("/MotorFailureParams/total_efficiency"), path + ":/MotorFailureParams/total_efficiency");
        if (efficiency > 1.0) fail(path + ":/MotorFailureParams/total_efficiency", "must be in [0,1]");
    }
}
inline void flightSchedule(double start, double duration, double hover, double landing_start,
                           double landing_end, double end, const std::string& path) {
    const double trajectory_end = start + duration;
    if (!std::isfinite(trajectory_end) || !(trajectory_end > start)
        || !std::isfinite(landing_start) || landing_start < trajectory_end
        || (hover > 0.0 && !(landing_start > trajectory_end))
        || !std::isfinite(landing_end) || !(landing_end > landing_start)
        || !std::isfinite(end) || !(end > landing_end)) fail(path, "derived mission times overflow or lose their ordering");
}
} // namespace _configuration_
#endif
