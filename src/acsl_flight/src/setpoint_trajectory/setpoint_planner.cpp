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
 * File:        setpoint_planner.cpp
 * Author:      Giri Mugundan Kumar
 * Date:        December 21, 2026
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 * Description: Planner of the setpoint trajectory, see setpoint_planner.hpp.
 *              Each leg is stored as a polynomial in the normalized leg time tau = t / T (0 to 1) while it is
 *              planned. Its boundary values are the position, and the velocity, acceleration and jerk multiplied by
 *              T, T^2 and T^3, at the start and at the end of the leg.
 * GitHub:    https://github.com/andrealaffly/ACSL-flightstack-winged
 **********************************************************************************************************************/

#include "setpoint_planner.hpp"
#include <cmath>       // For std::pow, std::sqrt, std::cbrt, std::abs and std::remainder
#include <algorithm>   // For std::max

namespace _setpoint_trajectory_{

namespace {

// Polynomial coefficients of a leg (7th order polynomial)
constexpr int NUM_COEFFICIENTS = 8;

// Axes of the spline: x, y, z, yaw
constexpr int NUM_AXES = 4;

// Rows of a leg: x, y, z, yaw, pitch
constexpr int NUM_ROWS = 5;
constexpr int YAW_ROW = 3;
constexpr int PITCH_ROW = 4;

// Samples per leg to find the peaks, while the leg times are searched and for the final leg times.
// Odd counts, so the middle of the leg is a sample
constexpr int SEARCH_SAMPLES = 41;
constexpr int FINAL_SAMPLES = 20001;

// Samples per leg for the geofence check
constexpr int GEOFENCE_SAMPLES = 201;

// Leg time search: first and last step (relative change of one leg time), and the most sweeps over the legs
constexpr double FIRST_STEP = 0.5;
constexpr double LAST_STEP = 1e-3;
constexpr int MAX_SWEEPS = 200;

// Below this distance [m] or angle [rad] nothing moves
constexpr double NO_MOTION = 1e-9;

// Shortest leg [s]. A shorter leg would lose precision once its polynomials are in seconds
constexpr double MIN_LEG_TIME = 0.05;

// Peaks of the rest-to-rest quintic over a unit change in a unit time: rate, acceleration and jerk
constexpr double QUINTIC_PEAK_RATE = 1.875;
constexpr double QUINTIC_PEAK_ACCELERATION = 5.773502691896258;   // 10 / sqrt(3)
constexpr double QUINTIC_PEAK_JERK = 60.0;

// A point of the spline, or a limit per axis: x, y, z, yaw
using Point = Eigen::Matrix<double, NUM_AXES, 1>;

// Normalized polynomials of a leg, lowest power first: one row per axis (x, y, z, yaw), or one row per leg row
using AxisPolynomials = Eigen::Matrix<double, NUM_AXES, NUM_COEFFICIENTS>;
using LegPolynomials = Eigen::Matrix<double, NUM_ROWS, NUM_COEFFICIENTS>;
using Polynomial = Eigen::Matrix<double, 1, NUM_COEFFICIENTS>;

// Wraps an angle to [-pi, pi]
//
//   wrapped = angle - 2 pi * round(angle / (2 pi))
double wrapToPi(double angle)
{
    return std::remainder(angle, 2.0 * M_PI);
}

// Factor of the power i in the derivative of that order
//
//   d^order / dtau^order (tau^i) = derivativeFactor(i, order) * tau^(i - order)
//   derivativeFactor(i, order) = i * (i - 1) * ... * (i - order + 1)        (1 for order 0)
//
// Pseudocode:
//   factor = 1
//   for k = 0 .. order - 1:  factor = factor * (i - k)
double derivativeFactor(int i, int order)
{
    double factor = 1.0;
    for (int k = 0; k < order; ++k) {
        factor *= (i - k);
    }
    return factor;
}

// Derivative of a normalized polynomial at tau
//
//   p(tau) = sum_i c_i tau^i                                      (c_0 .. c_7, lowest power first)
//   p^(order)(tau) = sum over i >= order of derivativeFactor(i, order) * c_i * tau^(i - order)
//
// Pseudocode (Horner's rule, from the highest power down):
//   value = 0
//   for i = 7 down to order:  value = value * tau + derivativeFactor(i, order) * c_i
double derivativeAt(const Polynomial& polynomial, int order, double tau)
{
    double value = 0.0;
    for (int i = NUM_COEFFICIENTS - 1; i >= order; --i) {
        value = value * tau + derivativeFactor(i, order) * polynomial(i);
    }
    return value;
}

// Matrix from the 8 boundary values of a leg to its normalized polynomial
//
//   boundary values  b = [p(0), p'(0), p''(0), p'''(0), p(1), p'(1), p''(1), p'''(1)]
//   b = B c  with  B(d, i)     = derivativeFactor(d, d) = d!  if i = d, else 0   (tau = 0: only the power d is left)
//                  B(4 + d, i) = derivativeFactor(i, d)                        (tau = 1: every power i >= d)
//   so  c = B^-1 b.  Returns B^-1
//
// Pseudocode:
//   B = 0
//   for d = 0 .. 3:
//     B(d, d) = d!
//     for i = d .. 7:  B(4 + d, i) = derivativeFactor(i, d)
//   return the inverse of B
Eigen::Matrix<double, 8, 8> boundaryToPolynomial()
{
    // Boundary values of a normalized polynomial: derivative d at tau = 0 (rows 0 to 3) and at tau = 1 (rows 4 to 7)
    Eigen::Matrix<double, 8, 8> boundary = Eigen::Matrix<double, 8, 8>::Zero();
    for (int d = 0; d < 4; ++d) {
        boundary(d, d) = derivativeFactor(d, d);
        for (int i = d; i < NUM_COEFFICIENTS; ++i) {
            boundary(4 + d, i) = derivativeFactor(i, d);
        }
    }
    return boundary.inverse();
}

// Integral of the squared jerk over a normalized leg, as a quadratic form of its 8 boundary values
//
//   J = integral from 0 to 1 of p'''(tau)^2 dtau = c^T Q c
//   Q(i, j) = derivativeFactor(i, 3) * derivativeFactor(j, 3) / (i + j - 5)      (i, j >= 3, else 0)
//   with c = B^-1 b:  J = b^T (B^-T Q B^-1) b.  Returns B^-T Q B^-1
//
// For a leg of time T (t = tau T), with the boundary values in normalized units (derivative of order d times T^d),
// the integral over the real time is J / T^5
Eigen::Matrix<double, 8, 8> legJerkCost(const Eigen::Matrix<double, 8, 8>& boundary_to_polynomial)
{
    // Integral of the squared jerk over tau from 0 to 1, as a quadratic form of the polynomial coefficients
    Eigen::Matrix<double, 8, 8> jerk_cost = Eigen::Matrix<double, 8, 8>::Zero();
    for (int i = 3; i < NUM_COEFFICIENTS; ++i) {
        for (int j = 3; j < NUM_COEFFICIENTS; ++j) {
            jerk_cost(i, j) = derivativeFactor(i, 3) * derivativeFactor(j, 3) / (i + j - 5);
        }
    }
    return boundary_to_polynomial.transpose() * jerk_cost * boundary_to_polynomial;
}

// Minimum jerk spline through the points with the given leg times: the smallest integral of the squared jerk,
// continuous up to the jerk, at rest (zero velocity, acceleration and jerk) at the first and at the last point.
// The unknowns are the velocity, acceleration and jerk at each point flown through.
// Returns the normalized polynomials of each leg.
//
//   leg k, time T_k:  boundary values in real units u = [x, v, a, j at the start, x, v, a, j at the end]
//                     normalized boundary values b(e) = u(e) * T_k^(e mod 4)
//   cost of leg k = b^T C b / T_k^5 = sum over e1, e2 of C(e1, e2) * T_k^(e1 mod 4 + e2 mod 4 - 5) * u(e1) * u(e2)
//   (C = legJerkCost). An unknown is shared by the two legs that meet at its point, so the spline is continuous
//   up to the jerk. The smallest total cost has a zero gradient:  M * unknowns = r  (M symmetric positive definite)
//
// Pseudocode:
//   for each leg k:
//     known: the positions at both ends, and v = a = j = 0 at the first and at the last point
//     index each unknown v, a, j (-1 if known)
//     for each boundary value e1 that is unknown, and each boundary value e2:
//       w = C(e1, e2) * T_k^(e1 mod 4 + e2 mod 4 - 5)
//       if e2 is unknown:  M(e1, e2) += w      else:  r(e1) -= w * value of e2
//   unknowns = solve M * unknowns = r  (LDLT, one column per axis)
//   for each leg k:  b(e) = (known value or unknown) * T_k^(e mod 4),  polynomial = B^-1 b
std::vector<AxisPolynomials> minimumJerkSpline(const std::vector<Point>& points,
                                               const std::vector<double>& leg_times)
{
    const int num_legs = leg_times.size();
    const int num_unknowns = 3 * (num_legs - 1);
    const Eigen::Matrix<double, 8, 8> boundary_to_polynomial = boundaryToPolynomial();
    const Eigen::Matrix<double, 8, 8> leg_jerk_cost = legJerkCost(boundary_to_polynomial);

    // Boundary values of each leg (rows: position, velocity, acceleration, jerk at the start, then at the end).
    // Only the positions are known, the rest is zero at the first and the last point
    std::vector<Eigen::Matrix<double, 8, NUM_AXES>> boundary_values(num_legs,
                                                                    Eigen::Matrix<double, 8, NUM_AXES>::Zero());

    // Index of each boundary value of a leg among the unknowns, -1 if it is known
    std::vector<Eigen::Matrix<int, 8, 1>> unknown_index(num_legs);

    // Normal equations of the smallest total cost: cost_matrix * unknowns = cost_vector, one column per axis
    Eigen::MatrixXd cost_matrix = Eigen::MatrixXd::Zero(num_unknowns, num_unknowns);
    Eigen::MatrixXd cost_vector = Eigen::MatrixXd::Zero(num_unknowns, NUM_AXES);

    for (int k = 0; k < num_legs; ++k)
    {
        boundary_values[k].row(0) = points[k].transpose();
        boundary_values[k].row(4) = points[k + 1].transpose();

        for (int d = 0; d < 4; ++d) {
            unknown_index[k](d) = (d > 0 && k > 0) ? 3 * (k - 1) + d - 1 : -1;
            unknown_index[k](4 + d) = (d > 0 && k < num_legs - 1) ? 3 * k + d - 1 : -1;
        }

        // Cost of the leg in real time: the boundary value of derivative order d is multiplied by T^d
        for (int a = 0; a < 8; ++a) {
            if (unknown_index[k](a) < 0) {
                continue;
            }
            for (int b = 0; b < 8; ++b) {
                const double cost = leg_jerk_cost(a, b) * std::pow(leg_times[k], a % 4 + b % 4 - 5);
                if (unknown_index[k](b) >= 0) {
                    cost_matrix(unknown_index[k](a), unknown_index[k](b)) += cost;
                } else {
                    cost_vector.row(unknown_index[k](a)) -= cost * boundary_values[k].row(b);
                }
            }
        }
    }

    // Velocity, acceleration and jerk at the points flown through
    Eigen::MatrixXd unknowns = Eigen::MatrixXd::Zero(num_unknowns, NUM_AXES);
    if (num_unknowns > 0) {
        unknowns = cost_matrix.ldlt().solve(cost_vector);
    }

    // Normalized polynomials of each leg from its boundary values
    std::vector<AxisPolynomials> legs(num_legs);
    for (int k = 0; k < num_legs; ++k)
    {
        for (int e = 0; e < 8; ++e) {
            if (unknown_index[k](e) >= 0) {
                boundary_values[k].row(e) = unknowns.row(unknown_index[k](e));
            }
            boundary_values[k].row(e) *= std::pow(leg_times[k], e % 4);
        }
        legs[k] = (boundary_to_polynomial * boundary_values[k]).transpose();
    }

    return legs;
}

// Shortest total time of the spline through the points, with the leg times given as fractions of the total time
// (sum of 1): the velocity, acceleration and jerk stay within the limits and each leg is at least as long as its
// minimum time. Zero if nothing moves.
// Stretching all the leg times by a factor s keeps the path, and divides the velocity by s, the acceleration by
// s^2 and the jerk by s^3. So the shortest total time comes straight from the peaks of the spline of total time 1.
//
//   leg times f_k * T (sum of f_k = 1).  v1, a1, j1: peaks of the spline of total time 1, per axis
//   T >= v1 / v_max,  T >= sqrt(a1 / a_max),  T >= cbrt(j1 / j_max)  on every axis,  and  T >= minimum_leg_time_k / f_k
//
// Pseudocode:
//   legs = minimumJerkSpline(points, fractions)            (total time 1)
//   T = 0
//   for each leg k:
//     T = max(T, minimum_leg_time_k / f_k)
//     for each sample tau and each axis:
//       v1 = |p'(tau)| / f_k,  a1 = |p''(tau)| / f_k^2,  j1 = |p'''(tau)| / f_k^3
//       T = max(T, v1 / v_max, sqrt(a1 / a_max), cbrt(j1 / j_max))
//   return T
double shortestTotalTime(const std::vector<Point>& points, const std::vector<double>& fractions,
                         const std::vector<double>& minimum_leg_times, const Point& max_velocity,
                         const Point& max_acceleration, const Point& max_jerk, int samples)
{
    const std::vector<AxisPolynomials> legs = minimumJerkSpline(points, fractions);

    double total_time = 0.0;
    for (int k = 0; k < static_cast<int>(legs.size()); ++k)
    {
        const double T = fractions[k];
        total_time = std::max(total_time, minimum_leg_times[k] / T);

        for (int s = 0; s < samples; ++s)
        {
            const double tau = s / (samples - 1.0);
            for (int axis = 0; axis < NUM_AXES; ++axis)
            {
                const double velocity = std::abs(derivativeAt(legs[k].row(axis), 1, tau)) / T;
                const double acceleration = std::abs(derivativeAt(legs[k].row(axis), 2, tau)) / (T * T);
                const double jerk = std::abs(derivativeAt(legs[k].row(axis), 3, tau)) / (T * T * T);
                total_time = std::max({total_time,
                                       velocity / max_velocity(axis),
                                       std::sqrt(acceleration / max_acceleration(axis)),
                                       std::cbrt(jerk / max_jerk(axis))});
            }
        }
    }

    return total_time;
}

// Shortest time of a rest-to-rest quintic over an angle change, within the limits. Zero if nothing moves
//
//   peaks over a time T, d = |change|:  rate 1.875 d / T,  acceleration (10 / sqrt(3)) d / T^2,  jerk 60 d / T^3
//   T = max(1.875 d / max_rate,  sqrt((10 / sqrt(3)) d / max_acceleration),  cbrt(60 d / max_jerk))
double restToRestQuinticTime(double change, const AngleLimits& limits)
{
    const double distance = std::abs(change);
    if (distance < NO_MOTION) {
        return 0.0;
    }

    return std::max({QUINTIC_PEAK_RATE * distance / limits.max_rate,
                     std::sqrt(QUINTIC_PEAK_ACCELERATION * distance / limits.max_acceleration),
                     std::cbrt(QUINTIC_PEAK_JERK * distance / limits.max_jerk)});
}

// Normalized rest-to-rest quintic from start to start + change
//
//   q(tau) = start + change * (10 tau^3 - 15 tau^4 + 6 tau^5)
//   q(0) = start, q(1) = start + change, and the rate and its derivative are zero at both ends
Polynomial restToRestQuintic(double start, double change)
{
    Polynomial polynomial = Polynomial::Zero();
    polynomial(0) = start;
    polynomial(3) = 10.0 * change;
    polynomial(4) = -15.0 * change;
    polynomial(5) = 6.0 * change;
    return polynomial;
}

// Point of the spline at a setpoint: its position and its yaw
//
//   point = [x, y, z, yaw]
Point splinePoint(const TrajectorySetpoint& setpoint)
{
    Point point;
    point << setpoint.position, setpoint.yaw;
    return point;
}

// Limit per axis of the spline: the position limit for x, y, z and the yaw limit for yaw
//
//   limit = [limit_x, limit_y, limit_z, yaw_limit]
Point splineLimit(const Eigen::Vector3d& position_limit, double yaw_limit)
{
    Point limit;
    limit << position_limit, yaw_limit;
    return limit;
}

// Adds a leg of the given time: its normalized polynomials become polynomials in seconds, highest power first
//
//   p(t) = sum_i c_i (t / T)^i = sum_i (c_i / T^i) t^i       (0 <= t <= T)
//
// Pseudocode:
//   for each row (x, y, z, yaw, pitch):
//     coefficients[7 - i] = c_i / T^i  for i = 0 .. 7
//     add the row to polynomial_coefficients_
//   add (end of the last leg + T) to leg_times_
void appendLeg(SetpointTrajectoryInfo& info, double leg_time, const LegPolynomials& leg)
{
    for (int row = 0; row < NUM_ROWS; ++row)
    {
        std::vector<double> coefficients(NUM_COEFFICIENTS);
        for (int i = 0; i < NUM_COEFFICIENTS; ++i) {
            coefficients[NUM_COEFFICIENTS - 1 - i] = leg(row, i) / std::pow(leg_time, i);
        }
        info.polynomial_coefficients_.push_back(coefficients);
    }

    info.leg_times_.push_back(info.leg_times_.back() + leg_time);
}

// Adds a hold at the setpoint
//
//   x, y, z, yaw, pitch held constant (polynomials with only the constant coefficient) for hold_time seconds
void appendHold(SetpointTrajectoryInfo& info, const TrajectorySetpoint& setpoint)
{
    LegPolynomials leg = LegPolynomials::Zero();
    leg.block<3, 1>(0, 0) = setpoint.position;
    leg(YAW_ROW, 0) = setpoint.yaw;
    leg(PITCH_ROW, 0) = setpoint.pitch;
    appendLeg(info, setpoint.hold_time, leg);
}

// true if the vehicle stops at setpoints[i]: the start, a setpoint with a hold time, the last setpoint, and a
// setpoint at the same position as the one before or after it (the vehicle does not loop through the same point)
//
// Pseudocode:
//   if i is the first or the last setpoint, or the setpoint has a hold_s:  stop
//   else if |p_i - p_(i-1)| < NO_MOTION or |p_(i+1) - p_i| < NO_MOTION:      stop
//   else:                                                                  flown through
bool isStop(const SetpointTrajectoryInfo& info, int i)
{
    const std::vector<TrajectorySetpoint>& setpoints = info.setpoints;
    const int last = setpoints.size() - 1;
    if (i == 0 || i == last || setpoints[i].stop) {
        return true;
    }

    return (setpoints[i].position - setpoints[i - 1].position).norm() < NO_MOTION ||
           (setpoints[i + 1].position - setpoints[i].position).norm() < NO_MOTION;
}

// Direction of the path in the XY plane at setpoints[i], from the setpoints only: at a setpoint flown through, from
// the setpoint before to the setpoint after; at a stop, from the setpoint before (the arrival).
// Returns false if the path has no direction in the XY plane there (straight up or down, or in place)
//
//   flown through:  (dx, dy) = p_(i+1) - p_(i-1)       stop:  (dx, dy) = p_i - p_(i-1)
//   direction = atan2(dy, dx),  none if sqrt(dx^2 + dy^2) < NO_MOTION
bool pathDirection(const SetpointTrajectoryInfo& info, int i, double& direction)
{
    const Eigen::Vector3d& from = info.setpoints[i - 1].position;
    const Eigen::Vector3d& to = isStop(info, i) ? info.setpoints[i].position : info.setpoints[i + 1].position;
    const Eigen::Vector2d change = (to - from).head<2>();
    if (change.norm() < NO_MOTION) {
        return false;
    }

    direction = std::atan2(change.y(), change.x());
    return true;
}

// Direction of the planned path in the XY plane at setpoints[i], in the section from the stop at setpoints[first]
// to the stop at setpoints[last]: of the velocity at a setpoint flown through, and of the arrival at the last stop
// (at rest the velocity, acceleration and jerk are zero there, so the arrival is along minus the snap). Without the
// spline (before the leg times are known) it is the direction from the setpoints (pathDirection).
// Returns false if the setpoints give the path no direction in the XY plane there
//
//   flown through (end of leg k, tau = 1):  direction = atan2(y'(1), x'(1))
//   arrival at the stop: v = a = j = 0 at tau = 1, so near the stop  x(tau) = x(1) + s (tau - 1)^4 / 24  with s the
//   snap, and the velocity s (tau - 1)^3 / 6 points along -s (tau < 1):  direction = atan2(-y''''(1), -x''''(1))
//
// Pseudocode:
//   if pathDirection gives no direction:  return false
//   if there is no spline:                return the direction from the setpoints
//   if the planned direction vector is not zero:  direction = its angle (else keep the one from the setpoints)
//   return true
bool sectionDirection(const SetpointTrajectoryInfo& info, int first, int last, int i,
                      const std::vector<AxisPolynomials>& spline, double& direction)
{
    if (!pathDirection(info, i, direction)) {
        return false;
    }
    if (spline.empty()) {
        return true;
    }

    const int leg = i - first - 1;
    const int order = (i == last) ? 4 : 1;
    const double sign = (i == last) ? -1.0 : 1.0;
    const Eigen::Vector2d planned(sign * derivativeAt(spline[leg].row(0), order, 1.0),
                                  sign * derivativeAt(spline[leg].row(1), order, 1.0));
    if (planned.norm() > NO_MOTION) {
        direction = std::atan2(planned.y(), planned.x());
    }
    return true;
}

// Yaw of the setpoints from setpoints[first] (its yaw is known) to setpoints[last], yaw_mode "path_tangent": the
// shortest turn to the direction of the path (sectionDirection). Where the path has no direction, the
// direction of the next setpoint is used while flying through (for example while climbing), and the yaw is held at
// the last stop
//
//   yaw_i = yaw_(i-1) + wrapToPi(target_i - yaw_(i-1))
//
// Pseudocode:
//   for i = first + 1 .. last:
//     target = yaw_(i-1)                                          (held if no direction is found)
//     for next = i .. last:  if sectionDirection(next) exists:  target = it, stop looking
//     yaw_i = yaw_(i-1) + wrapToPi(target - yaw_(i-1))
void pathTangentYaw(SetpointTrajectoryInfo& info, int first, int last, const std::vector<AxisPolynomials>& spline)
{
    for (int i = first + 1; i <= last; ++i)
    {
        const double yaw_before = info.setpoints[i - 1].yaw;
        double target = yaw_before;
        for (int next = i; next <= last; ++next)
        {
            double direction = 0.0;
            if (sectionDirection(info, first, last, next, spline, direction)) {
                target = direction;
                break;
            }
        }

        info.setpoints[i].yaw = yaw_before + wrapToPi(target - yaw_before);
    }
}

// Yaw of the setpoints from setpoints[first] (its yaw is known) to setpoints[last], yaw_mode "setpoints": the
// shortest turn to the given yaw, or the yaw before when none is given
//
//   yaw_i = yaw_(i-1) + wrapToPi(target_i - yaw_(i-1)),   target_i = given yaw, or yaw_(i-1) if none
//
// Pseudocode:
//   for i = first + 1 .. last:
//     target = (no yaw given) ? yaw_(i-1) : given yaw
//     yaw_i = yaw_(i-1) + wrapToPi(target - yaw_(i-1))
void setpointsYaw(SetpointTrajectoryInfo& info, int first, int last)
{
    for (int i = first + 1; i <= last; ++i)
    {
        const double yaw_before = info.setpoints[i - 1].yaw;
        const double target = info.setpoints[i].keep_yaw ? yaw_before : info.setpoints[i].yaw;
        info.setpoints[i].yaw = yaw_before + wrapToPi(target - yaw_before);
    }
}

// Plans the legs from the stop at setpoints[first] to the stop at setpoints[last], flying through the setpoints
// in between
//
//   points: [x, y, z, yaw] of each setpoint.  Leg times f_k * T, sum of f_k = 1.  T(f) = shortestTotalTime
//   search:  the fractions f with the smallest T(f)
//   minimum leg time_k = max(MIN_LEG_TIME, time of the pitch quintic of leg k)
//
// Pseudocode:
//   yaw of the setpoints:  setpointsYaw, or path tangent from the setpoints (pathTangentYaw without spline)
//   points, minimum leg times, limits [x, y, z, yaw]
//   if nothing moves (position, yaw and pitch):  return
//   f = equal fractions,  best = T(f),  step = FIRST_STEP
//   repeat while step >= LAST_STEP (at most MAX_SWEEPS):
//     for each leg k, for factor (1 + step) and (1 - step):
//       trial = f with f_k times the factor, normalized to a sum of 1
//       if T(trial) < best:  f = trial, best = T(trial)
//     if nothing improved:  step = step / 2
//   yaw_mode "path_tangent":  yaw of the setpoints from the spline of f (pathTangentYaw), into the points
//   T = T(f) with FINAL_SAMPLES (the yaw limits too)
//   for each leg k:  x, y, z, yaw from the spline of f,  pitch from the quintic,  appendLeg(f_k * T)
void planStopToStop(SetpointTrajectoryInfo& info, int first, int last)
{
    const int num_legs = last - first;

    // Yaw of the setpoints. The path tangent yaw comes from the setpoints until the leg times are known
    if (info.yaw_path_tangent) {
        pathTangentYaw(info, first, last, {});
    }
    else {
        setpointsYaw(info, first, last);
    }

    // Points of the spline (position and yaw), their limits, and the minimum time of each leg: MIN_LEG_TIME, and
    // the time to turn the pitch within its limits
    std::vector<Point> points;
    std::vector<double> minimum_leg_times(num_legs);
    bool moves = false;
    for (int i = first; i <= last; ++i) {
        points.push_back(splinePoint(info.setpoints[i]));
    }
    for (int k = 0; k < num_legs; ++k)
    {
        const TrajectorySetpoint& from = info.setpoints[first + k];
        const TrajectorySetpoint& to = info.setpoints[first + k + 1];
        const double pitch_time = restToRestQuinticTime(to.pitch - from.pitch, info.pitch_limits);
        minimum_leg_times[k] = std::max(MIN_LEG_TIME, pitch_time);
        moves = moves || (points[k + 1] - points[k]).norm() >= NO_MOTION || pitch_time > 0.0;
    }
    const Point max_velocity = splineLimit(info.max_velocity, info.yaw_limits.max_rate);
    const Point max_acceleration = splineLimit(info.max_acceleration, info.yaw_limits.max_acceleration);
    const Point max_jerk = splineLimit(info.max_jerk, info.yaw_limits.max_jerk);

    // Nothing to fly: same position, yaw and pitch from the first to the last setpoint
    if (!moves) {
        return;
    }

    // Leg times as fractions of the total time: equal at first, then time moves from leg to leg while the total
    // time gets shorter, with smaller and smaller steps
    std::vector<double> fractions(num_legs, 1.0 / num_legs);
    double best_time = shortestTotalTime(points, fractions, minimum_leg_times, max_velocity,
                                         max_acceleration, max_jerk, SEARCH_SAMPLES);
    double step = FIRST_STEP;
    for (int sweep = 0; sweep < MAX_SWEEPS && step >= LAST_STEP && num_legs > 1; ++sweep)
    {
        bool improved = false;
        for (int k = 0; k < num_legs; ++k)
        {
            for (const double direction : {1.0, -1.0})
            {
                std::vector<double> trial = fractions;
                trial[k] *= 1.0 + direction * step;
                double sum = 0.0;
                for (const double fraction : trial) {
                    sum += fraction;
                }
                for (double& fraction : trial) {
                    fraction /= sum;
                }

                const double trial_time = shortestTotalTime(points, trial, minimum_leg_times, max_velocity,
                                                            max_acceleration, max_jerk, SEARCH_SAMPLES);
                if (trial_time < best_time) {
                    best_time = trial_time;
                    fractions = trial;
                    improved = true;
                }
            }
        }
        if (!improved) {
            step *= 0.5;
        }
    }

    // Path tangent yaw from the planned path (its direction does not change with the total time)
    if (info.yaw_path_tangent)
    {
        pathTangentYaw(info, first, last, minimumJerkSpline(points, fractions));
        for (int i = first; i <= last; ++i) {
            points[i - first] = splinePoint(info.setpoints[i]);
        }
    }

    // Final total time, with the peaks found on many more samples (and the yaw within its limits)
    const double total_time = shortestTotalTime(points, fractions, minimum_leg_times, max_velocity,
                                                max_acceleration, max_jerk, FINAL_SAMPLES);

    // Position and yaw from the spline (the same normalized polynomials for any total time), pitch from the quintics
    const std::vector<AxisPolynomials> spline = minimumJerkSpline(points, fractions);
    for (int k = 0; k < num_legs; ++k)
    {
        const TrajectorySetpoint& from = info.setpoints[first + k];
        const TrajectorySetpoint& to = info.setpoints[first + k + 1];

        LegPolynomials leg;
        leg.topRows<NUM_AXES>() = spline[k];
        leg.row(PITCH_ROW) = restToRestQuintic(from.pitch, to.pitch - from.pitch);
        appendLeg(info, total_time * fractions[k], leg);
    }
}

// Turns the yaw in place at the stop setpoints[i] by its yaw_turn, within the yaw limits, and keeps the yaw after
// the turn as the yaw of the setpoint
//
//   one leg of the spline from [x, y, z, yaw] to [x, y, z, yaw + yaw_turn] (rest to rest), time T from
//   shortestTotalTime: for a turn d,  T = max(2.1875 d / max_rate, sqrt(7.5132 d / max_acceleration),
//   cbrt(52.5 d / max_jerk))  (at least MIN_LEG_TIME)
//
// Pseudocode:
//   if no turn:  return
//   T = shortestTotalTime([yaw, yaw + yaw_turn], yaw limits)
//   appendLeg(T): yaw from the spline, position and pitch held
//   yaw of the setpoint = yaw + yaw_turn
void planTurnInPlace(SetpointTrajectoryInfo& info, int i)
{
    TrajectorySetpoint& setpoint = info.setpoints[i];
    if (std::abs(setpoint.yaw_turn) < NO_MOTION) {
        return;
    }

    TrajectorySetpoint turned = setpoint;
    turned.yaw += setpoint.yaw_turn;
    const std::vector<Point> points = {splinePoint(setpoint), splinePoint(turned)};
    const std::vector<double> fractions = {1.0};
    const std::vector<double> minimum_leg_times = {MIN_LEG_TIME};
    const double turn_time = shortestTotalTime(points, fractions, minimum_leg_times,
                                               splineLimit(info.max_velocity, info.yaw_limits.max_rate),
                                               splineLimit(info.max_acceleration, info.yaw_limits.max_acceleration),
                                               splineLimit(info.max_jerk, info.yaw_limits.max_jerk), FINAL_SAMPLES);

    LegPolynomials leg;
    leg.topRows<NUM_AXES>() = minimumJerkSpline(points, fractions)[0];
    leg.row(PITCH_ROW) = restToRestQuintic(setpoint.pitch, 0.0);
    appendLeg(info, turn_time, leg);

    setpoint.yaw = turned.yaw;
}

// Plans the landing: straight down from the last setpoint to the height of the first one, within the landing
// limits. Yaw and pitch are held
//
//   from [x, y, z_last] to [x, y, z_first]: one leg of the spline (rest to rest), time from shortestTotalTime with
//   LANDING_MAX_VELOCITY, LANDING_MAX_ACCELERATION, LANDING_MAX_JERK. For a height h:
//   T = max(2.1875 h / v_max, sqrt(7.5132 h / a_max), cbrt(52.5 h / j_max))   (1 m with the landing limits: 4 s)
//
// Pseudocode:
//   ground = last setpoint at the height of the first one
//   if the last setpoint is on the ground:  return
//   T = shortestTotalTime([last, ground], landing limits)
//   appendLeg(T): x, y, z, yaw from the spline, pitch held
void planLanding(SetpointTrajectoryInfo& info)
{
    const TrajectorySetpoint& last = info.setpoints.back();
    TrajectorySetpoint ground = last;
    ground.position.z() = info.setpoints.front().position.z();

    // Already on the ground
    if ((ground.position - last.position).norm() < NO_MOTION) {
        return;
    }

    const std::vector<Point> points = {splinePoint(last), splinePoint(ground)};
    const std::vector<double> fractions = {1.0};
    const std::vector<double> minimum_leg_times = {MIN_LEG_TIME};
    const double landing_time = shortestTotalTime(points, fractions, minimum_leg_times,
                                                  splineLimit(Eigen::Vector3d::Constant(LANDING_MAX_VELOCITY),
                                                              info.yaw_limits.max_rate),
                                                  splineLimit(Eigen::Vector3d::Constant(LANDING_MAX_ACCELERATION),
                                                              info.yaw_limits.max_acceleration),
                                                  splineLimit(Eigen::Vector3d::Constant(LANDING_MAX_JERK),
                                                              info.yaw_limits.max_jerk), FINAL_SAMPLES);

    LegPolynomials leg;
    leg.topRows<NUM_AXES>() = minimumJerkSpline(points, fractions)[0];
    leg.row(PITCH_ROW) = restToRestQuintic(last.pitch, 0.0);
    appendLeg(info, landing_time, leg);
}

} // namespace

// Plans the trajectory of info.setpoints within the limits of info, and writes the legs in info
//
// Pseudocode:
//   leg_times_ = [0], no coefficients
//   if the start has a hold:  appendHold(start)
//   first = 0
//   for i = 1 .. last setpoint:
//     if isStop(i):
//       planStopToStop(first, i)
//       planTurnInPlace(i)                     (a stop with a hold can turn in place, before its hold)
//       if setpoint i has a hold:  appendHold(i)
//       first = i
//   landing_start_time = end of the last leg
//   planLanding
//   num_legs = number of legs
void planSetpointTrajectory(SetpointTrajectoryInfo& info)
{
    info.leg_times_ = {0.0};
    info.polynomial_coefficients_.clear();

    // Hold at the start
    if (info.setpoints.front().hold_time > 0.0) {
        appendHold(info, info.setpoints.front());
    }

    // From stop to stop (isStop)
    const int num_setpoints = info.setpoints.size();
    int first = 0;
    for (int i = 1; i < num_setpoints; ++i)
    {
        if (!isStop(info, i)) {
            continue;
        }

        planStopToStop(info, first, i);
        planTurnInPlace(info, i);
        if (info.setpoints[i].hold_time > 0.0) {
            appendHold(info, info.setpoints[i]);
        }
        first = i;
    }

    // Landing
    info.landing_start_time = info.leg_times_.back();
    planLanding(info);

    info.num_legs = info.leg_times_.size() - 1;
}

// Returns true if every point of the planned trajectory is inside the geofence of info
//
// Pseudocode:
//   for each leg, GEOFENCE_SAMPLES times t from 0 to the leg time, each axis x, y, z:
//     position = polynomial of the axis at t (Horner's rule, highest power first)
//     if position < geofence_min - NO_MOTION or position > geofence_max + NO_MOTION:  return false
//   return true
bool trajectoryInsideGeofence(const SetpointTrajectoryInfo& info)
{
    for (int k = 0; k < info.num_legs; ++k)
    {
        const double leg_time = info.leg_times_[k + 1] - info.leg_times_[k];
        for (int s = 0; s < GEOFENCE_SAMPLES; ++s)
        {
            const double t = leg_time * s / (GEOFENCE_SAMPLES - 1.0);
            for (int axis = 0; axis < 3; ++axis)
            {
                // Polynomial in seconds, highest power first
                double position = 0.0;
                for (const double coefficient : info.polynomial_coefficients_[NUM_ROWS * k + axis]) {
                    position = position * t + coefficient;
                }
                if (position < info.geofence_min(axis) - NO_MOTION || position > info.geofence_max(axis) + NO_MOTION) {
                    return false;
                }
            }
        }
    }

    return true;
}

} // namespace _setpoint_trajectory_
