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
 * File:        command_filter.hpp
 * Author:      Giri Mugundan Kumar
 * Date:        December 08, 2026
 * For info:    Andrea L'Afflitto
 *              a.lafflitto@vt.edu
 *
 * Description: Second or third order command filter used by the control laws to compute the derivatives of their
 *              commands.
 *
 *                  x_dot  = A x + B u
 *                  output = C x
 *                  rate   = C x_dot = C (A x + B u)
 *
 *              The rate is the exact derivative of the output. With C B = 0, as in a third-order filter whose
 *              output is the first derivative of its input, the rate is also filtered and gives a smooth second
 *              derivative of the input. In a second-order filter C B is not zero, so its rate passes the input
 *              through unfiltered.
 *
 *              The order of the filter is its number of states and can only be 2 or 3. CommandFilter<2> gives the
 *              first derivative of its input. CommandFilter<3> gives the first derivative and, through its rate, a
 *              smooth second derivative.
 *
 *              The filter states are part of the controller's integrated state array y, so they are advanced by
 *              the controller's integrator together with every other integrated state. The filter is given the
 *              address of its states in y and reads and writes them there directly.
 *
 *              The filter starts at its steady state for the first input it receives, x = -A^-1 B u. A derivative
 *              filter started at zero turns the first input into a large spike in its output; started at the steady
 *              state, its output starts at zero.
 *
 *              Usage in a controller:
 *                init()             filter.setMatrices(A, B, C);           gains from the json file or the
 *                                                                          platform header
 *                assign_from_rk4()  filter.linkStates(y, index);           address of the filter states in y
 *                control law        filter.update(u);                      feed the input of this control step
 *                                   value = filter.getOutput();            read the filter output
 *                                   rate = filter.getOutputRate();         read the rate of the filter output
 *                model()            filter.writeStateDerivatives(dy, index);
 *
 * GitHub:    https://github.com/andrealaffly/ACSL-flightstack-winged
 **********************************************************************************************************************/

#ifndef COMMAND_FILTER_HPP_
#define COMMAND_FILTER_HPP_

#include <cstddef>                       // std::size_t
#include <Eigen/Dense>                   // Include the Eigen library
#include <boost/array.hpp>               // Integrated state array of the controllers

namespace _command_filters_ {

template <int Order>
class CommandFilter
{
public:

  static_assert(Order == 2 || Order == 3, "CommandFilter: the order can only be 2 or 3");

  using MatrixN    = Eigen::Matrix<double, Order, Order>;
  using VectorN    = Eigen::Matrix<double, Order, 1>;
  using RowVectorN = Eigen::Matrix<double, 1, Order>;

  /**
   * @brief Sets the filter matrices. Called in the controller's init().
   *
   * The filter starts again at its steady state for the next input it receives.
   *
   * @param A  State matrix  (Order x Order)
   * @param B  Input matrix  (Order x 1)
   * @param C  Output matrix (1 x Order)
   */
  void setMatrices(const MatrixN& A, const VectorN& B, const RowVectorN& C)
  {
    A_ = A;
    B_ = B;
    C_ = C;
    steady_state_gain_ = -A_.inverse() * B_;
    started_ = false;
  }

  /**
   * @brief Links the filter to its states in the integrated state array. Called in assign_from_rk4().
   *
   * @param y      Integrated state array of the controller
   * @param index  Index of the first filter state in y; advanced past the filter states
   */
  template <std::size_t N>
  void linkStates(boost::array<double, N>& y, int& index)
  {
    states_ = &y[index];
    index += Order;
  }

  /**
   * @brief Feeds the input of this control step and computes the state derivative.
   *
   * On the first control step the filter is first reset to its steady state for this input.
   *
   * @param u  Filter input
   */
  void update(const double u)
  {
    if (!started_)
    {
      resetToSteadyState(u);
    }

    state_derivative_ = A_ * getState() + B_ * u;
  }

  /**
   * @brief Resets the filter states in y to the steady state for the input u, x = -A^-1 B u.
   *
   * @param u  Filter input
   */
  void resetToSteadyState(const double u)
  {
    Eigen::Map<VectorN> states(states_);
    states = steady_state_gain_ * u;
    started_ = true;
  }

  /**
   * @brief Writes the state derivative into the derivative array of the integrator. Called in model().
   *
   * @param dy     Derivative array of the integrator
   * @param index  Index of the first filter state in dy; advanced past the filter states
   */
  template <std::size_t N>
  void writeStateDerivatives(boost::array<double, N>& dy, int& index) const
  {
    for (int i = 0; i < Order; i++)
    {
      dy[index + i] = state_derivative_(i);
    }
    index += Order;
  }

  // Filter output, C x
  double getOutput() const { return C_ * getState(); }

  // Rate of the filter output, C (A x + B u), from the last update()
  double getOutputRate() const { return C_ * state_derivative_; }

  // Filter states, read from y
  VectorN getState() const { return Eigen::Map<const VectorN>(states_); }

  // State derivative computed in the last update(), A x + B u
  const VectorN& getStateDerivative() const { return state_derivative_; }

  // Filter matrices
  const MatrixN&    getA() const { return A_; }
  const VectorN&    getB() const { return B_; }
  const RowVectorN& getC() const { return C_; }

private:

  MatrixN    A_                 = MatrixN::Zero();       // State matrix
  VectorN    B_                 = VectorN::Zero();       // Input matrix
  RowVectorN C_                 = RowVectorN::Zero();    // Output matrix
  VectorN    steady_state_gain_ = VectorN::Zero();       // -A^-1 B, steady state for a unit input
  VectorN    state_derivative_  = VectorN::Zero();       // A x + B u from the last update()
  double*    states_            = nullptr;               // Address of the filter states in y
  bool       started_           = false;                 // False until the filter is reset to its steady state
};

} // namespace _command_filters_

#endif // COMMAND_FILTER_HPP_
