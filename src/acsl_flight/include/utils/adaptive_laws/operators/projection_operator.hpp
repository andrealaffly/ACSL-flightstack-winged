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
 * File:        projection_operator.hpp \n 
 * Author:      Mattia Gramuglia        \n 
 * Date:        September 4, 2024       \n 
 * For info:    Andrea L'Afflitto       \n 
 *              a.lafflitto@vt.edu
 * 
 * Description: Implementation of the projection operator to be used in the MRAC controllers.
 *              For reference: A. L'Afflitto, "Notes on Adaptive Control and Estimation", Springer, Sec. 3.5. or
 *              E. Lavretsky, K. Wise, "Robust and Adaptive Control", Springer 2013, Sec. 11.4
 * 
 * GitHub:    https://github.com/andrealaffly/ACSL-flightstack-winged.git
 **********************************************************************************************************************/

/**
 * @file projection_operator.hpp
 * @brief Implementation of the projection operator to be used in the MRAC controllers.
 */
#ifndef PROJECTION_OPERATOR_HPP
#define PROJECTION_OPERATOR_HPP

#include <Eigen/Dense>
#include <cmath>
#include <limits>
#include <stdexcept>

/**
 * For reference: A. L'Afflitto, "Notes on Adaptive Control and Estimation", Springer, Sec. 3.5. or
   E. Lavretsky, K. Wise, "Robust and Adaptive Control", Springer 2013, Sec. 11.4
 */

namespace _projection_operator_
{

/*
  Generate the matrix S from its diagonal terms contained in the column vector S_diagonal
*/
template<typename Derived>
inline auto generateMatrixFromDiagonal(const Eigen::MatrixBase<Derived>& S_diagonal)
  -> Eigen::Matrix<typename Derived::Scalar, Derived::RowsAtCompileTime, Derived::RowsAtCompileTime>
{
  static_assert(Derived::ColsAtCompileTime == 1, "Input must be a column vector");

  Eigen::Matrix<typename Derived::Scalar, Derived::RowsAtCompileTime, Derived::RowsAtCompileTime> S = 
    Eigen::Matrix<typename Derived::Scalar, Derived::RowsAtCompileTime, Derived::RowsAtCompileTime>::Zero();
  for (int i = 0; i < Derived::RowsAtCompileTime; ++i) {
    S(i, i) = S_diagonal(i);
  }
  return S;
}

/*
  Generate the matrix S from the ellipsoid semi-axis length terms contained in the column vector S_diagonal.
  If S = diag(1/a^2, 1/b^2, 1/c^2) then the semi-axis lengths are [a, b, c].
*/
template<typename Derived>
inline auto generateEllipsoidMatrixFromDiagonal(const Eigen::MatrixBase<Derived>& S_diagonal)
  -> Eigen::Matrix<typename Derived::Scalar, Derived::RowsAtCompileTime, Derived::RowsAtCompileTime>
{
  static_assert(Derived::ColsAtCompileTime == 1, "Input must be a column vector");

  Eigen::Matrix<typename Derived::Scalar, Derived::RowsAtCompileTime, Derived::RowsAtCompileTime> S = 
    Eigen::Matrix<typename Derived::Scalar, Derived::RowsAtCompileTime, Derived::RowsAtCompileTime>::Zero();
  for (int i = 0; i < Derived::RowsAtCompileTime; ++i) {
    S(i, i) = 1 / std::pow(S_diagonal(i), 2);
  }
  return S;
}

/* 
  Compute the epsilon parameter from the scaling coefficient alpha
*/
inline double computeEpsilonFromAlpha(const double alpha)
{
  double epsilon = (1.0 / (alpha*alpha) - 1.0);
  return epsilon;
}

/*
  Struct to hold the output of the convex function
  - h_function: convex set function
  - dh_dx_jacobian: derivative of h_function with respect to x as a row vector (Jacobian)
*/
template <int N>
struct ConvexFunctionOutput
{
  double h_function;                           // Scalar 
  Eigen::Matrix<double, 1, N> dh_dx_jacobian;  // Row vector 
};

template <int N>
struct VectorProjectionOutput
{
  Eigen::Matrix<double, N, 1> projected_vector; // Holds the projected vector
  bool projection_operator_activated; // Indicates if the condition that activates the projection operator was met
};

template <typename Derived1>
struct MatrixProjectionOutput
{
  Eigen::Matrix<typename Derived1::Scalar, Derived1::RowsAtCompileTime, Derived1::ColsAtCompileTime> projected_matrix;
  bool projection_operator_activated;
};

namespace _ball_
{

/* Project completed parameter steps onto a ball in the Gamma-inverse metric. */
template <int Rows>
class DiscreteProjection
{
public:
  // Factor the fixed metric and validate the set once, before control starts.
  void initialize(const Eigen::Matrix<double, Rows, Rows>& Gamma,
                  const double x_max, const double epsilon)
  {
    if (!std::isfinite(x_max) || !std::isfinite(epsilon)
        || x_max < 0.0 || epsilon <= 0.0 || !std::isfinite(x_max + epsilon)
        || !Gamma.allFinite() || !Gamma.isApprox(Gamma.transpose())) {
      throw std::invalid_argument("Discrete projection requires a finite ball and symmetric positive-definite Gamma.");
    }
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, Rows, Rows>> metric(Gamma);
    if (metric.info() != Eigen::Success || !metric.eigenvalues().allFinite()
        || metric.eigenvalues().minCoeff() <= 0.0) {
      throw std::invalid_argument("Discrete projection requires positive-definite Gamma.");
    }
    eigenvectors_ = metric.eigenvectors();
    relative_eigenvalues_ = metric.eigenvalues() / metric.eigenvalues().minCoeff();
    radius_squared_ = x_max + epsilon;
    // Leave a roundoff margin when reconstructing an active boundary projection.
    boundary_radius_ = std::sqrt(radius_squared_) * (1.0 - 32.0 * std::numeric_limits<double>::epsilon());
    if (!relative_eigenvalues_.allFinite() || boundary_radius_ <= std::sqrt(x_max)) {
      throw std::invalid_argument("Discrete projection metric or shell cannot be resolved in double precision.");
    }
  }

  template <typename Derived>
  bool project(Eigen::MatrixBase<Derived>& matrix) const
  {
    static_assert(Derived::RowsAtCompileTime == Rows, "The metric and estimate must have the same row count.");
    if (matrix.squaredNorm() <= radius_squared_) {
      return false;
    }

    const Eigen::Matrix<double, Rows, Derived::ColsAtCompileTime> coordinates = eigenvectors_.transpose() * matrix;
    const Eigen::Array<double, Rows, 1> row_norms_squared = coordinates.rowwise().squaredNorm().array();
    double upper = coordinates.norm() / boundary_radius_ - 1.0;
    double lower = upper / relative_eigenvalues_.maxCoeff();
    // Bracket the multiplier using the extreme eigenvalues; retain the feasible upper endpoint.
    for (int iteration = 0; iteration < 64; ++iteration) {
      const double midpoint = std::sqrt(lower) * std::sqrt(upper);
      if (midpoint <= lower || midpoint >= upper) {
        break;
      }
      const double norm_squared =
          (row_norms_squared / (1.0 + midpoint * relative_eigenvalues_.array()).square()).sum();
      if (norm_squared > boundary_radius_ * boundary_radius_) {
        lower = midpoint;
      } else {
        upper = midpoint;
      }
    }
    const Eigen::Matrix<double, Rows, 1> scale = (1.0 + upper * relative_eigenvalues_.array()).inverse().matrix();
    matrix.derived() = eigenvectors_ * (scale.asDiagonal() * coordinates);
    return true;
  }

private:
  Eigen::Matrix<double, Rows, Rows> eigenvectors_;
  Eigen::Matrix<double, Rows, 1> relative_eigenvalues_;
  double radius_squared_;
  double boundary_radius_;
};

/* 
  Convex function to compute h and dh_dx. 
  The inner convex set is a ball of radius sqrt(x_max)
  The outer convex set is a ball of radius sqrt(x_max + epsilon)
*/
template <int N>
inline ConvexFunctionOutput<N> convexFunction(const Eigen::Matrix<double, N, 1>& x,
                                              const double x_max, const double epsilon)
{
  // Compute h_function = (x'*x - x_max) / epsilon
  double h_function = (x.dot(x) - x_max) / epsilon;

  // Compute dh_dx_jacobian = 2/epsilon * x' (row vector)
  Eigen::Matrix<double, 1, N> dh_dx_jacobian = (2.0 / epsilon) * x.transpose();

  // Return a struct containing both h_function and dh_dx_jacobian
  return ConvexFunctionOutput<N>{h_function, dh_dx_jacobian};
}

/* 
  Function to project the vector x_d based on the _projection_operator_::_ball_::convexFunction()
  x_d: derivative wrt time of x (RHS of its dynamics equation)
*/
template <int N>
inline VectorProjectionOutput<N> projectionVector(const Eigen::Matrix<double, N, 1>& x,
                                                  const Eigen::Matrix<double, N, 1>& x_d,
                                                  const double x_max, const double epsilon)
{
  // Call the convex_function to get h_function and dh_dx_jacobian
  ConvexFunctionOutput<N> cfo = convexFunction<N>(x, x_max, epsilon);
  double h_function = cfo.h_function;
  Eigen::Matrix<double, 1, N> dh_dx_jacobian = cfo.dh_dx_jacobian;

  // Check if h_function > 0 and dh_dx_jacobian * x_d > 0
  bool projection_operator_activated = (h_function > 0 && dh_dx_jacobian.dot(x_d) > 0);

  if (projection_operator_activated) 
  {
    // Precompute the transpose of dh_dx_jacobian
    Eigen::Matrix<double, N, 1> dh_dx_jacobian_transpose = dh_dx_jacobian.transpose();

    // Modify x_d based on the projection formula
    Eigen::Matrix<double, N, 1> x_d_modified = 
      x_d - h_function * dh_dx_jacobian_transpose * dh_dx_jacobian * x_d / 
      dh_dx_jacobian.dot(dh_dx_jacobian_transpose);

    return {x_d_modified, projection_operator_activated};
  }
  else 
  {
    // If the conditions are not met, return x_d unchanged
    return {x_d, projection_operator_activated};
  }
}

/*
  Function to apply projectionVector to a matrix by reshaping it into a vector.
*/ 
template <typename Derived1, typename Derived2>
inline MatrixProjectionOutput<Derived1> projectionMatrix(
  const Eigen::MatrixBase<Derived1>& matrix,
  const Eigen::MatrixBase<Derived2>& matrix_d,
  const double x_max, const double epsilon)
{
  // Use Eigen::internal::traits to get uniform access to row/col dimensions
  // Two template types are used because the first input is a Eigen::Map while the
  // second input is a regular Eigen::Matrix.
  constexpr int Rows1 = Eigen::internal::traits<Derived1>::RowsAtCompileTime;
  constexpr int Cols1 = Eigen::internal::traits<Derived1>::ColsAtCompileTime;
  constexpr int Rows2 = Eigen::internal::traits<Derived2>::RowsAtCompileTime;
  constexpr int Cols2 = Eigen::internal::traits<Derived2>::ColsAtCompileTime;

  // Ensure the dimensions of both matrices are the same
  static_assert(Rows1 == Rows2 && Cols1 == Cols2, "The matrices must have the same dimensions.");

  // Total number of elements in the matrix
  constexpr int TotalElements = Rows1 * Cols1;

  // Reshape the matrix into a column vector (row-major order)
  Eigen::Map<const Eigen::Matrix<typename Derived1::Scalar, TotalElements, 1>>
    reshaped_matrix(matrix.derived().data());
  Eigen::Map<const Eigen::Matrix<typename Derived2::Scalar, TotalElements, 1>>
    reshaped_matrix_d(matrix_d.derived().data());

  // Apply the projectionVector on the reshaped vector
  VectorProjectionOutput<TotalElements> vector_projection_output = 
    projectionVector<TotalElements>(reshaped_matrix, reshaped_matrix_d, x_max, epsilon);

  // Reshape the projected vector back into a matrix of the same size
  Eigen::Map<Eigen::Matrix<double, Rows1, Cols1>> projected_matrix(vector_projection_output.projected_vector.data());

  return {projected_matrix, vector_projection_output.projection_operator_activated};
}

/* Apply ball projection in the adaptive-gain metric. Gamma must be symmetric positive definite. */
template <typename Derived1, typename Derived2, typename Derived3>
inline MatrixProjectionOutput<Derived1> projectionMatrix(
  const Eigen::MatrixBase<Derived1>& matrix,
  const Eigen::MatrixBase<Derived2>& matrix_d,
  const double x_max, const double epsilon,
  const Eigen::MatrixBase<Derived3>& Gamma)
{
  MatrixProjectionOutput<Derived1> output{matrix_d, false};
  const double h_function = (matrix.squaredNorm() - x_max) / epsilon;
  const double outward_rate = (matrix.cwiseProduct(matrix_d)).sum();
  if (h_function > 0.0 && outward_rate > 0.0) {
    const Eigen::Matrix<double, Derived1::RowsAtCompileTime, Derived1::ColsAtCompileTime>
      weighted_normal = Gamma * matrix;
    const double normal_metric = (matrix.cwiseProduct(weighted_normal)).sum();
    output.projected_matrix = matrix_d
      - h_function * weighted_normal * outward_rate / normal_metric;
    output.projection_operator_activated = true;
  }
  return output;
}
} // namespace _ball_

namespace _ellipsoid_
{

/* 
  Convex function to compute h and dh_dx. 
  The outer convex set is an ellipsoid centered in x_e with semi-axis length described by the diagonal elements
    that populate the S matrix. If S = diag(1/a^2, 1/b^2, 1/c^2) then the semi-axis lengths are [a, b, c].
  The inner convex set is the outer convex set ellipsoid scaled by the coefficient alpha = 1/sqrt(1 + epsilon).
*/
template <int N>
inline ConvexFunctionOutput<N> convexFunction(const Eigen::Matrix<double, N, 1>& x,
                                              const Eigen::Matrix<double, N, 1>& x_e,
                                              const Eigen::Matrix<double, N, N>& S,
                                              const double epsilon)
{
  // Compute the difference vector (x - x_e)
  Eigen::Matrix<double, N, 1> x_diff = x - x_e;
  
  // Compute (x - x_e)^T * S * (x - x_e)
  double quadratic_term = x_diff.transpose() * S * x_diff;
  
  // Compute h(x) = ((1 + epsilon) * quadratic_term - 1) / epsilon
  double h_function = ((1.0 + epsilon) * quadratic_term - 1.0) / epsilon;

  // Compute dh_dx_jacobian
  Eigen::Matrix<double, 1, N> dh_dx_jacobian = (2.0 * (1 + epsilon) / epsilon) * x_diff.transpose() * S;

  // Return a struct containing both h_function and dh_dx_jacobian
  return ConvexFunctionOutput<N>{h_function, dh_dx_jacobian};
}

/* 
  Function to project the vector x_d based on the _projection_operator_::_ellipsoid_::convexFunction()
  x_d: derivative wrt time of x (RHS of its dynamics equation)
*/
template <int N>
inline VectorProjectionOutput<N> projectionVector(const Eigen::Matrix<double, N, 1>& x,
                                                  const Eigen::Matrix<double, N, 1>& x_d,
                                                  const Eigen::Matrix<double, N, 1>& x_e,
                                                  const Eigen::Matrix<double, N, N>& S,
                                                  const double epsilon)
{
  // Call the convex_function to get h_function and dh_dx_jacobian
  ConvexFunctionOutput<N> cfo = convexFunction<N>(x, x_e, S, epsilon);
  double h_function = cfo.h_function;
  Eigen::Matrix<double, 1, N> dh_dx_jacobian = cfo.dh_dx_jacobian;

  // Check if h_function > 0 and dh_dx_jacobian * x_d > 0
  bool projection_operator_activated = (h_function > 0 && dh_dx_jacobian.dot(x_d) > 0);

  if (projection_operator_activated) 
  {
    // Precompute the transpose of dh_dx_jacobian
    Eigen::Matrix<double, N, 1> dh_dx_jacobian_transpose = dh_dx_jacobian.transpose();

    // Modify x_d based on the projection formula
    Eigen::Matrix<double, N, 1> x_d_modified = 
      x_d - h_function * dh_dx_jacobian_transpose * dh_dx_jacobian * x_d / 
      dh_dx_jacobian.dot(dh_dx_jacobian_transpose);

    return {x_d_modified, projection_operator_activated};
  }
  else 
  {
    // If the conditions are not met, return x_d unchanged
    return {x_d, projection_operator_activated};
  }
}

/*
  Function to apply projectionVector to a matrix by reshaping it into a vector.
*/ 
template <typename Derived1, typename Derived2>
inline MatrixProjectionOutput<Derived1> projectionMatrix(
  const Eigen::MatrixBase<Derived1>& matrix,
  const Eigen::MatrixBase<Derived2>& matrix_d,
  const Eigen::Matrix<double, Derived1::RowsAtCompileTime * Derived1::ColsAtCompileTime, 1>& x_e,
  const Eigen::Matrix<double,
                      Derived1::RowsAtCompileTime * Derived1::ColsAtCompileTime,
                      Derived1::RowsAtCompileTime * Derived1::ColsAtCompileTime>& S,
  const double epsilon)
{
  // Use Eigen::internal::traits to get uniform access to row/col dimensions
  // Two template types are used because the first input is a Eigen::Map while the
  // second input is a regular Eigen::Matrix.
  constexpr int Rows1 = Eigen::internal::traits<Derived1>::RowsAtCompileTime;
  constexpr int Cols1 = Eigen::internal::traits<Derived1>::ColsAtCompileTime;
  constexpr int Rows2 = Eigen::internal::traits<Derived2>::RowsAtCompileTime;
  constexpr int Cols2 = Eigen::internal::traits<Derived2>::ColsAtCompileTime;

  // Ensure the dimensions of both matrices are the same
  static_assert(Rows1 == Rows2 && Cols1 == Cols2, "The matrices must have the same dimensions.");

  // Total number of elements in the matrix
  constexpr int TotalElements = Rows1 * Cols1;

  // Reshape the matrix into a column vector (row-major order)
  Eigen::Map<const Eigen::Matrix<typename Derived1::Scalar, TotalElements, 1>>
    reshaped_matrix(matrix.derived().data());
  Eigen::Map<const Eigen::Matrix<typename Derived2::Scalar, TotalElements, 1>>
    reshaped_matrix_d(matrix_d.derived().data());

  // Apply the projectionVector on the reshaped vector
  VectorProjectionOutput<TotalElements> vector_projection_output = 
    projectionVector<TotalElements>(reshaped_matrix, reshaped_matrix_d, x_e, S, epsilon);

  // Reshape the projected vector back into a matrix of the same size
  Eigen::Map<Eigen::Matrix<double, Rows1, Cols1>> projected_matrix(vector_projection_output.projected_vector.data());

  return {projected_matrix, vector_projection_output.projection_operator_activated};
}
} // namespace _ellipsoid_

namespace _column_ball_
{

/*
  Matrix convex projection from Eqs. (25)--(29) of "Constrained Robust Adaptive
  Backstepping Control with Applications to Autonomous Multi-Rotor UAVs".

  The paper defines the matrix operator column-by-column.  In particular, the
  columns must not be stacked and projected as one vector.  Here each H_j is the
  ball convex function

      H_j(theta_j) = (theta_j^T theta_j - x_max) / epsilon.

  mu_step(y) is one only outside B_mu(0), as in Eq. (27).
*/
template <typename Derived1, typename Derived2, typename Derived3>
inline MatrixProjectionOutput<Derived1> projectionMatrixColumnsBall(
  const Eigen::MatrixBase<Derived1>& matrix,
  const Eigen::MatrixBase<Derived2>& matrix_d,
  const Eigen::MatrixBase<Derived3>& y,
  const double mu,
  const double x_max,
  const double epsilon,
  const Eigen::Matrix<double, Derived1::RowsAtCompileTime, Derived1::RowsAtCompileTime>& Gamma)
{
  constexpr int Rows1 = Eigen::internal::traits<Derived1>::RowsAtCompileTime;
  constexpr int Cols1 = Eigen::internal::traits<Derived1>::ColsAtCompileTime;
  constexpr int Rows2 = Eigen::internal::traits<Derived2>::RowsAtCompileTime;
  constexpr int Cols2 = Eigen::internal::traits<Derived2>::ColsAtCompileTime;

  static_assert(Rows1 == Rows2 && Cols1 == Cols2,
                "The estimate and unprojected update must have the same dimensions.");
  static_assert(Derived3::ColsAtCompileTime == 1, "The projection gate must be a column vector.");

  if (mu < 0.0) {
    throw std::invalid_argument("The robust projection radius mu must be nonnegative.");
  }
  if (x_max < 0.0 || epsilon <= 0.0) {
    throw std::invalid_argument("The ball projection requires x_max >= 0 and epsilon > 0.");
  }

  MatrixProjectionOutput<Derived1> output{matrix_d, false};
  const bool mu_step = y.norm() > mu;

  if (!mu_step) {
    return output;
  }

  for (int j = 0; j < Cols1; ++j) {
    const Eigen::Matrix<double, Rows1, 1> theta_j = matrix.col(j);
    const Eigen::Matrix<double, Rows1, 1> theta_d_j = matrix_d.col(j);
    const auto convex_output = _ball_::convexFunction<Rows1>(theta_j, x_max, epsilon);
    const Eigen::Matrix<double, 1, Rows1>& gradient = convex_output.dh_dx_jacobian;
    const double outward_rate = (gradient * theta_d_j)(0, 0);

    if (convex_output.h_function > 0.0 && outward_rate > 0.0) {
      const Eigen::Matrix<double, Rows1, 1> weighted_normal = Gamma * gradient.transpose();
      const double normal_metric = (gradient * weighted_normal)(0, 0);
      output.projected_matrix.col(j) = theta_d_j
        - convex_output.h_function * weighted_normal * outward_rate / normal_metric;
      output.projection_operator_activated = true;
    }
  }

  return output;
}

} // namespace _column_ball_

} // namespace _projection_operator_

#endif // PROJECTION_OPERATOR_HPP