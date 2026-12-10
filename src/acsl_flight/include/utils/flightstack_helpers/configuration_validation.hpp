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

// FS-024: startup-only numerical contracts shared by JSON readers and host tests.
// These checks establish input validity; they do not establish closed-loop stability.
#ifndef CONFIGURATION_VALIDATION_HPP_
#define CONFIGURATION_VALIDATION_HPP_

#include <Eigen/Dense>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>
#include <type_traits>

namespace _configuration_ {
using Json = nlohmann::json;

[[noreturn]] inline void fail(const std::string& path, const std::string& reason) {
    throw std::invalid_argument("FS-024 " + path + ": " + reason);
}

inline const Json& required(const Json& object, const char* key, const std::string& path) {
    if (!object.is_object() || !object.contains(key)) fail(path + "/" + key, "required field is missing");
    return object.at(key);
}

inline Json readFile(const std::string& path) {
    std::ifstream file(path);
    if (!file.is_open()) fail(path, "cannot open JSON file");
    try {
        Json result = Json::parse(file);
        if (!result.is_object()) fail(path, "root must be an object");
        return result;
    } catch (const Json::exception& error) {
        fail(path, error.what());
    }
}

inline const Json& field(const Json& root, const std::string& pointer, const std::string& file) {
    try { return root.at(Json::json_pointer(pointer)); }
    catch (const Json::exception& error) { fail(file + ":" + pointer, error.what()); }
}

inline double number(const Json& value, const std::string& path) {
    if (!value.is_number()) fail(path, "expected a finite number (not bool, string or null)");
    const double result = value.get<double>();
    if (!std::isfinite(result)) fail(path, "number must be finite");
    return result;
}
inline double nonnegative(const Json& value, const std::string& path) {
    const double x = number(value, path);
    if (x < 0.0) fail(path, "must be nonnegative");
    return x;
}
inline double positive(const Json& value, const std::string& path) {
    const double x = number(value, path);
    if (!(x > 0.0)) fail(path, "must be positive");
    return x;
}
inline double deadZoneDelta(const Json& value, const std::string& path) {
    const double x = positive(value, path);
    if (!(x < 1.0)) fail(path, "must be strictly less than one");
    return x;
}
inline bool boolean(const Json& value, const std::string& path) {
    if (!value.is_boolean()) fail(path, "expected true or false");
    return value.get<bool>();
}
inline int integer(const Json& value, const std::string& path, int lower, int upper) {
    if (!value.is_number_integer()) fail(path, "expected an integer");
    const double x = number(value, path);
    if (x < lower || x > upper) fail(path, "integer out of permitted range");
    return value.get<int>();
}
inline std::string string(const Json& value, const std::string& path) {
    if (!value.is_string() || value.get_ref<const std::string&>().empty()) fail(path, "expected a nonempty string");
    return value.get<std::string>();
}

inline void matrixShape(const Json& value, int rows, int cols, const std::string& path) {
    if (rows <= 0 || cols <= 0) fail(path, "requested dimensions must be positive");
    if (!value.is_array() || value.size() != static_cast<std::size_t>(rows))
        fail(path, "expected exactly " + std::to_string(rows) + " rows");
    for (int i = 0; i < rows; ++i)
        if (!value.at(i).is_array() || value.at(i).size() != static_cast<std::size_t>(cols))
            fail(path + "/" + std::to_string(i), "expected exactly " + std::to_string(cols) + " columns");
}

template<class Scalar, int Rows, int Cols>
inline Eigen::Matrix<Scalar, Rows, Cols> matrix(const Json& value, const std::string& path) {
    static_assert(std::is_floating_point<Scalar>::value, "configuration matrices require floating-point scalars");
    matrixShape(value, Rows, Cols, path);
    Eigen::Matrix<Scalar, Rows, Cols> result;
    for (int i = 0; i < Rows; ++i)
        for (int k = 0; k < Cols; ++k) {
            const std::string entry = path + "/" + std::to_string(i) + "/" + std::to_string(k);
            const double x = number(value.at(i).at(k), entry);
            if (std::abs(x) > std::numeric_limits<Scalar>::max()) fail(entry, "outside target scalar range");
            result(i,k) = static_cast<Scalar>(x);
        }
    return result;
}

template<class Scalar, int Rows, int Cols>
inline Eigen::Matrix<Scalar, Rows, Cols> scaledMatrix(const Json& value, const std::string& path) {
    const double x = number(required(value, "scaling_coef", path), path + "/scaling_coef");
    if (std::abs(x) > std::numeric_limits<Scalar>::max()) fail(path, "scale outside target scalar range");
    auto result = matrix<Scalar, Rows, Cols>(required(value, "matrix", path), path + "/matrix");
    // Preserve the original reader's cast-then-multiply order for valid inputs.
    result *= static_cast<Scalar>(x);
    if (!result.allFinite()) fail(path, "scaled matrix is not finite");
    return result;
}

inline Eigen::MatrixXd scaledMatrixXd(const Json& value, int rows, int cols, const std::string& path) {
    const double scale = number(required(value, "scaling_coef", path), path + "/scaling_coef");
    const auto& entries = required(value, "matrix", path);
    matrixShape(entries, rows, cols, path + "/matrix");
    Eigen::MatrixXd result(rows, cols);
    for (int i = 0; i < rows; ++i)
        for (int k = 0; k < cols; ++k)
            result(i,k) = number(entries.at(i).at(k), path + "/matrix/" + std::to_string(i) + "/" + std::to_string(k));
    result *= scale;
    if (!result.allFinite()) fail(path, "scaled matrix is not finite");
    return result;
}

// Normalize before factorization to avoid overflow from a finite but very large gain.
inline Eigen::MatrixXd symmetricNormalized(const Eigen::MatrixXd& m, const std::string& path) {
    if (m.rows() == 0 || m.rows() != m.cols() || !m.allFinite()) fail(path, "expected a finite square matrix");
    const double scale = m.cwiseAbs().maxCoeff();
    Eigen::MatrixXd a = scale > 0.0 ? (m / scale).eval() : m;
    if (!a.isApprox(a.transpose(), 64.0 * std::numeric_limits<double>::epsilon()))
        fail(path, "matrix must be symmetric");
    return 0.5 * a + 0.5 * a.transpose();
}
inline void positiveDefinite(const Eigen::MatrixXd& m, const std::string& path) {
    const Eigen::MatrixXd a = symmetricNormalized(m, path);
    if (Eigen::LLT<Eigen::MatrixXd>(a).info() != Eigen::Success) fail(path, "matrix must be positive definite");
}
inline void positiveSemidefinite(const Eigen::MatrixXd& m, const std::string& path) {
    const Eigen::MatrixXd a = symmetricNormalized(m, path);
    const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> solver(a);
    if (solver.info() != Eigen::Success || !solver.eigenvalues().allFinite() || solver.eigenvalues().minCoeff() < 0.0)
        fail(path, "matrix must be positive semidefinite");
}
inline void hurwitz(const Eigen::MatrixXd& a, const std::string& path) {
    if (a.rows() == 0 || a.rows() != a.cols() || !a.allFinite()) fail(path, "expected finite square state matrix");
    const double scale = a.cwiseAbs().maxCoeff();
    if (!(scale > 0.0)) fail(path, "state matrix must be Hurwitz");
    const Eigen::EigenSolver<Eigen::MatrixXd> solver(a / scale, false);
    if (solver.info() != Eigen::Success || !solver.eigenvalues().allFinite()
        || !(solver.eigenvalues().real().maxCoeff() < 0.0)) fail(path, "state matrix must be Hurwitz");
}
inline void deadZonePair(double delta, double e0, const std::string& path) {
    const double width = (1.0 - delta) * e0;
    if (!std::isfinite(width) || !(width > 0.0) || !std::isfinite(1.0 / width))
        fail(path, "dead-zone transition width must be finite and numerically resolvable");
}
inline void projectionPair(double inner_squared, double epsilon, const std::string& path) {
    const double outer_squared = inner_squared + epsilon;
    if (!std::isfinite(inner_squared) || inner_squared < 0.0 || !std::isfinite(epsilon) || epsilon <= 0.0
        || !std::isfinite(outer_squared) || !(outer_squared > inner_squared)
        || !std::isfinite(2.0 / epsilon)) fail(path, "projection shell must be finite, positive and numerically resolvable");
}
inline void attitudeWeights(const Eigen::Vector3d& a, const std::string& path) {
    if (!a.allFinite() || !(a.minCoeff() > 0.0) || a(0)==a(1) || a(0)==a(2) || a(1)==a(2))
        fail(path, "attitude weights must be finite, positive and distinct");
}
} // namespace _configuration_
#endif
