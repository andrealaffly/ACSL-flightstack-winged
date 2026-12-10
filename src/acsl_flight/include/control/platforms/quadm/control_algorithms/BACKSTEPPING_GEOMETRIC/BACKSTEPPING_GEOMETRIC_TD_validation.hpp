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

/*
 * File:        BACKSTEPPING_GEOMETRIC_TD_validation.hpp
 * Author:      ACSL Flight Stack contributors
 * Date:        December 9, 2026
 * For info:    Andrea L'Afflitto, a.lafflitto@vt.edu
 * Description: Shared offline and startup checks for backstepping parameters.
 */
#ifndef BACKSTEPPING_GEOMETRIC_TD_VALIDATION_HPP_
#define BACKSTEPPING_GEOMETRIC_TD_VALIDATION_HPP_

#include <Eigen/Dense>
#include <nlohmann/json.hpp>
#include <boost/multiprecision/cpp_int.hpp>
#include "projection_operator.hpp"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace _quadm_ {
namespace _backstepping_validation_ {

using Rational = boost::multiprecision::cpp_rational;
using Integer = boost::multiprecision::cpp_int;
using Matrix = std::vector<std::vector<Rational>>;
using Vector = std::vector<Rational>;
enum class Status { pass, fail, unresolved };

struct Check {
    Status status;
    std::string condition;
    std::string detail;
};

inline const char* statusName(Status status) {
    if (status == Status::pass) return "PASS";
    if (status == Status::fail) return "FAIL";
    return "UNRESOLVED";
}

struct Report {
    std::vector<Check> checks;
    void add(Status status, const std::string& condition, const std::string& detail) {
        checks.push_back({status, condition, detail});
    }
    bool cleared() const {
        return !checks.empty() && std::all_of(checks.begin(), checks.end(),
            [](const Check& check) { return check.status == Status::pass; });
    }
    std::string text(bool include_passed = true) const {
        std::ostringstream out;
        for (const auto& check : checks) {
            if (include_passed || check.status != Status::pass)
                out << '[' << statusName(check.status) << "] " << check.condition
                    << ": " << check.detail << '\n';
        }
        return out.str();
    }
    void requireCleared() const {
        if (!cleared()) throw std::invalid_argument(
            "Backstepping parameter sanity check not cleared.\n" + text(false));
    }
};

inline Rational absolute(const Rational& x) { return x < 0 ? -x : x; }
inline std::string number(const Rational& x) {
    std::ostringstream out;
    out << std::setprecision(9) << x.convert_to<double>();
    return out.str();
}
inline Matrix zeros(std::size_t n) { return Matrix(n, Vector(n, 0)); }
inline bool symmetric(const Matrix& a) {
    for (std::size_t i = 0; i < a.size(); ++i)
        for (std::size_t j = 0; j < a.size(); ++j)
            if (a[i][j] != a[j][i]) return false;
    return true;
}
inline bool diagonal(const Matrix& a) {
    for (std::size_t i = 0; i < a.size(); ++i)
        for (std::size_t j = 0; j < a.size(); ++j)
            if (i != j && a[i][j] != 0) return false;
    return true;
}
inline bool nonnegative(const Matrix& a) {
    for (const auto& row : a) for (const auto& x : row) if (x < 0) return false;
    return true;
}
inline Rational normSquared(const Matrix& a) {
    Rational result = 0;
    for (const auto& row : a) for (const auto& x : row) result += x*x;
    return result;
}
inline Rational maxAbsRowSum(const Matrix& a) {
    Rational result = 0;
    for (const auto& row : a) {
        Rational sum = 0;
        for (const auto& x : row) sum += absolute(x);
        if (sum > result) result = sum;
    }
    return result;
}
inline Rational determinant3(const Matrix& a) {
    return a[0][0]*(a[1][1]*a[2][2]-a[1][2]*a[2][1])
         - a[0][1]*(a[1][0]*a[2][2]-a[1][2]*a[2][0])
         + a[0][2]*(a[1][0]*a[2][1]-a[1][1]*a[2][0]);
}
inline bool positiveDefinite(Matrix a) {
    if (!symmetric(a)) return false;
    for (std::size_t k = 0; k < a.size(); ++k) {
        if (a[k][k] <= 0) return false;
        for (std::size_t i = k+1; i < a.size(); ++i)
            for (std::size_t j = i; j < a.size(); ++j) {
                a[i][j] -= a[i][k]*a[j][k]/a[k][k];
                a[j][i] = a[i][j];
            }
    }
    return true;
}
inline bool positiveSemidefinite3(const Matrix& a) {
    if (!symmetric(a)) return false;
    for (int i = 0; i < 3; ++i) {
        if (a[i][i] < 0) return false;
        for (int j = i+1; j < 3; ++j)
            if (a[i][i]*a[j][j]-a[i][j]*a[i][j] < 0) return false;
    }
    return determinant3(a) >= 0;
}
inline Matrix inertiaSecondMoment(const Matrix& a) {
    Matrix result = a;
    const Rational half_trace = (a[0][0]+a[1][1]+a[2][2])/2;
    for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j)
        result[i][j] = (i == j ? half_trace : Rational(0))-a[i][j];
    return result;
}

// Rational bounds enclose square roots without accepting a rounded positive margin.
inline std::pair<Rational, Rational> squareRootBounds(const Rational& x) {
    if (x < 0) throw std::invalid_argument("Square-root argument must be nonnegative.");
    const Integer scale = Integer(1) << 96;
    const Integer quotient = numerator(x)*scale*scale/denominator(x);
    const Integer root = sqrt(quotient);
    const Rational lower = Rational(root)/scale;
    const Rational upper = lower*lower == x ? lower : Rational(root+1)/scale;
    return {lower, upper};
}

inline std::vector<Matrix> symmetricBoxVertices(const Matrix& center, const Matrix& error) {
    const int rows[] = {0, 1, 2, 0, 0, 1};
    const int cols[] = {0, 1, 2, 1, 2, 2};
    std::vector<Matrix> result;
    for (int mask = 0; mask < 64; ++mask) {
        Matrix point = center;
        for (int k = 0; k < 6; ++k) {
            const int i = rows[k], j = cols[k];
            point[i][j] += (mask & (1 << k)) ? error[i][j] : -error[i][j];
            point[j][i] = point[i][j];
        }
        if (std::find(result.begin(), result.end(), point) == result.end()) result.push_back(point);
    }
    return result;
}

// The smallest eigenvalue is concave on a symmetric affine box.
inline Rational uniformEigenvalueLowerBound(const std::vector<Matrix>& vertices) {
    Rational lower = 0, upper = vertices.front()[0][0];
    for (const auto& vertex : vertices) for (int i = 0; i < 3; ++i)
        if (vertex[i][i] < upper) upper = vertex[i][i];
    for (int step = 0; step < 48; ++step) {
        const Rational midpoint = (lower+upper)/2;
        bool positive = true;
        for (auto vertex : vertices) {
            for (int i = 0; i < 3; ++i) vertex[i][i] -= midpoint;
            if (!positiveDefinite(vertex)) { positive = false; break; }
        }
        if (positive) lower = midpoint; else upper = midpoint;
    }
    return lower;
}

struct Reader {
    const nlohmann::json& root;
    Report& report;
    Rational numeric(const nlohmann::json& value) const {
        if (!value.is_number()) throw std::invalid_argument("expected a finite number");
        const double x = value.get<double>();
        if (!std::isfinite(x)) throw std::invalid_argument("expected a finite number");
        return Rational(x);
    }
    Matrix matrix(const nlohmann::json& value, int n, int columns = -1) const {
        if (columns < 0) columns = n;
        if (!value.is_array() || value.size() != static_cast<std::size_t>(n))
            throw std::invalid_argument("wrong matrix row count");
        Matrix result(n, Vector(columns, 0));
        for (int i = 0; i < n; ++i) {
            if (!value[i].is_array() || value[i].size() != static_cast<std::size_t>(columns))
                throw std::invalid_argument("wrong matrix column count");
            for (int j = 0; j < columns; ++j) result[i][j] = numeric(value[i][j]);
        }
        return result;
    }
    std::optional<Rational> scalar(const std::string& section, const std::string& key) {
        try { return numeric(root.at(section).at(key)); }
        catch (const std::exception& error) {
            report.add(Status::fail, "INPUT."+section+"."+key, error.what()); return std::nullopt;
        }
    }
    std::optional<Matrix> gain(const std::string& section, const std::string& key, int n,
                               bool require_diagonal = false) {
        const std::string label = "GAIN."+section+"."+key;
        try {
            const auto& object = root.at(section).at(key);
            const double scale = numeric(object.at("scaling_coef")).convert_to<double>();
            Matrix result = matrix(object.at("matrix"), n);
            for (auto& row : result) for (auto& x : row) {
                const double scaled = x.convert_to<double>()*scale;
                if (!std::isfinite(scaled)) throw std::invalid_argument("non-finite scaled gain");
                x = Rational(scaled);
            }
            if (!positiveDefinite(result)) throw std::invalid_argument("scaled gain must be symmetric positive definite");
            if (require_diagonal && !diagonal(result)) {
                report.add(Status::unresolved, label, "this sufficient test requires diagonal gains");
                return std::nullopt;
            }
            report.add(Status::pass, label, "scaled matrix satisfies the required positivity/structure");
            return result;
        } catch (const std::exception& error) {
            report.add(Status::fail, label, error.what()); return std::nullopt;
        }
    }
    std::optional<nlohmann::json> field(const std::string& key) {
        const std::string label = "INPUT.OFFLINE_VALIDATION."+key;
        try {
            const auto& block = root.at("OFFLINE_VALIDATION").at(key);
            if (!block.is_object()) throw std::invalid_argument("expected an object with value and _comment");
            for (auto it = block.begin(); it != block.end(); ++it)
                if (it.key() != "value" && it.key() != "_comment")
                    throw std::invalid_argument("unrecognized field member: "+it.key());
            if (!block.contains("value") || block.at("value").is_null()) {
                report.add(Status::unresolved, label, "enter a supported bound; null is not zero");
                return std::nullopt;
            }
            return block.at("value");
        } catch (const nlohmann::json::out_of_range&) {
            report.add(Status::unresolved, label, "required field is missing"); return std::nullopt;
        } catch (const std::exception& error) {
            report.add(Status::fail, label, error.what()); return std::nullopt;
        }
    }
    std::optional<Vector> vectorField(const std::string& key, int n) {
        const auto value = field(key); if (!value) return std::nullopt;
        try {
            if (!value->is_array() || value->size() != static_cast<std::size_t>(n))
                throw std::invalid_argument("wrong vector length");
            Vector result;
            for (const auto& entry : *value) {
                const Rational x = numeric(entry);
                if (x < 0) throw std::invalid_argument("bound must be nonnegative");
                result.push_back(x);
            }
            return result;
        } catch (const std::exception& error) {
            report.add(Status::fail, "INPUT.OFFLINE_VALIDATION."+key, error.what()); return std::nullopt;
        }
    }
    std::optional<Matrix> matrixField(const std::string& key, bool error_matrix) {
        const auto value = field(key); if (!value) return std::nullopt;
        try {
            Matrix result = matrix(*value, 3);
            if (!symmetric(result)) throw std::invalid_argument("matrix must be symmetric");
            if (error_matrix && !nonnegative(result)) throw std::invalid_argument("entrywise error bounds must be nonnegative");
            if (!error_matrix && !positiveSemidefinite3(result)) throw std::invalid_argument("nominal drag must be positive semidefinite");
            return result;
        } catch (const std::exception& error) {
            report.add(Status::fail, "INPUT.OFFLINE_VALIDATION."+key, error.what()); return std::nullopt;
        }
    }
    std::optional<Rational> bound(const std::string& key, bool positive = false) {
        const auto value = field(key); if (!value) return std::nullopt;
        try {
            const Rational x = numeric(*value);
            if (x < 0 || (positive && x == 0)) throw std::invalid_argument(positive ? "bound must be positive" : "bound must be nonnegative");
            return x;
        } catch (const std::exception& error) {
            report.add(Status::fail, "INPUT.OFFLINE_VALIDATION."+key, error.what()); return std::nullopt;
        }
    }
    void filter(const std::string& suffix) {
        for (const std::string prefix : {"A", "B", "C"}) {
            const std::string key = prefix+"_filter_"+suffix;
            try {
                const auto& object = root.at("FILTERS").at(key);
                const double scale = numeric(object.at("scaling_coef")).convert_to<double>();
                Matrix a = matrix(object.at("matrix"), prefix == "C" ? 1 : 2, prefix == "B" ? 1 : 2);
                for (auto& row : a) for (auto& x : row) {
                    const double scaled = x.convert_to<double>()*scale;
                    if (!std::isfinite(scaled)) throw std::invalid_argument("non-finite scaled filter matrix");
                    x = Rational(scaled);
                }
                if (prefix == "A" && !(a[0][0]+a[1][1] < 0 && a[0][0]*a[1][1]-a[0][1]*a[1][0] > 0))
                    throw std::invalid_argument("filter A must be Hurwitz: trace(A)<0 and det(A)>0");
                report.add(Status::pass, "FILTER."+key, "finite scaled matrix with required dimensions; A is checked for continuous stability");
            } catch (const std::exception& error) { report.add(Status::fail, "FILTER."+key, error.what()); }
        }
    }
};

template<int Rows>
inline void projectionSetup(Report& report, const Matrix& gamma, const Rational& x,
                            const Rational& epsilon, const std::string& name) {
    try {
        Eigen::Matrix<double, Rows, Rows> g;
        for (int i = 0; i < Rows; ++i) for (int j = 0; j < Rows; ++j)
            g(i,j) = gamma[i][j].convert_to<double>();
        _projection_operator_::_ball_::DiscreteProjection<Rows> projection;
        projection.initialize(g, x.convert_to<double>(), epsilon.convert_to<double>());
        report.add(Status::pass, name, "production discrete-projection initialization accepted");
    } catch (const std::exception& error) { report.add(Status::fail, name, error.what()); }
}

inline Report validate(const nlohmann::json& document, double nominal_mass,
                       const Eigen::Matrix3d& nominal_inertia) {
    Report report;
    Reader read{document, report};
    const auto kp = read.gain("TRANSLATIONAL", "KP_translational", 3, true);
    const auto ki = read.gain("TRANSLATIONAL", "KI_translational", 3, true);
    const auto kd = read.gain("TRANSLATIONAL", "KD_translational", 3, true);
    const auto kpr = read.gain("TRANSLATIONAL", "KP_refmod_translational", 3, true);
    const auto kir = read.gain("TRANSLATIONAL", "KI_refmod_translational", 3, true);
    const auto kdr = read.gain("TRANSLATIONAL", "KD_refmod_translational", 3, true);
    const auto qt = read.gain("TRANSLATIONAL", "Q_translational", 6, true);
    const auto gx = read.gain("TRANSLATIONAL", "Gamma_x_translational", 6);
    const auto gr = read.gain("TRANSLATIONAL", "Gamma_r_translational", 3);
    const auto gt = read.gain("TRANSLATIONAL", "Gamma_Theta_translational", 6);
    const auto ga = read.gain("BACKSTEPPING", "Gamma_adap", 9);
    read.gain("ROTATIONAL", "KP_rotational", 3, true);
    const auto kda = read.gain("ROTATIONAL", "KD_rotational", 3, true);
    const auto k = read.gain("BACKSTEPPING", "K", 3, true);
    const auto metric = read.gain("BACKSTEPPING", "M_constraint", 3, true);
    const auto smax = read.scalar("BACKSTEPPING", "s_max");
    const auto kappa = read.scalar("BACKSTEPPING", "kappa");
    const auto mu = read.scalar("BACKSTEPPING", "robust_mu");
    const auto delta = read.scalar("ROBUSTIFICATION", "dead_zone_delta_translational");
    const auto e0 = read.scalar("ROBUSTIFICATION", "dead_zone_e0_translational");
    bool constrained = false, constraint_known = false;
    try {
        const auto& value = document.at("BACKSTEPPING").at("use_constraint");
        if (!value.is_boolean()) throw std::invalid_argument("expected a boolean");
        constrained = value.get<bool>(); constraint_known = true;
    } catch (const std::exception& error) { report.add(Status::fail, "GAIN.use_constraint", error.what()); }
    if (smax && kappa && mu && delta && e0) {
        const bool valid = *smax > 0 && *kappa > 0 && *mu >= 0 && *delta > 0 && *delta < 1 && *e0 > 0;
        report.add(valid ? Status::pass : Status::fail, "GAIN.SCALARS",
            "require s_max,kappa,e0 > 0; robust_mu >= 0; 0 < dead-zone delta < 1");
    }
    read.filter("mu");
    read.filter("omega_d");
    for (const std::string key : {"sigma_x_translational", "sigma_r_translational", "sigma_Theta_translational"}) {
        const auto value = read.scalar("ROBUSTIFICATION", key);
        if (value && *value < 0) report.add(Status::fail, "GAIN."+key, "leakage coefficient must be nonnegative");
    }
    bool scalar_metric = false;
    if (metric) {
        scalar_metric = (*metric)[0][0] == (*metric)[1][1] && (*metric)[1][1] == (*metric)[2][2];
        if (constrained) report.add(scalar_metric ? Status::pass : Status::unresolved,
            "ROT.BARRIER_METRIC", "the stated damping bound requires M = m_c I");
    }
    if (gt) {
        bool scalar = diagonal(*gt);
        for (int i = 1; i < 6; ++i) scalar = scalar && (*gt)[i][i] == (*gt)[0][0];
        report.add(scalar ? Status::pass : Status::fail, "TRAN.THETA_METRIC",
            "the current whole-matrix derivative projection requires scalar Gamma_Theta_translational");
    }
    std::optional<Rational> at2, ar2, er;
    for (const std::string suffix : {"x_translational", "r_translational", "Theta_translational", "Theta_rotational"}) {
        const auto x = read.scalar("ROBUSTIFICATION", "projection_x_max_"+suffix);
        const auto eps = read.scalar("ROBUSTIFICATION", "projection_epsilon_"+suffix);
        if (!x || !eps) continue;
        if (*x < 0 || *eps <= 0) {
            report.add(Status::fail, "PROJECTION."+suffix, "require x_max >= 0 and epsilon > 0"); continue;
        }
        if (suffix == "x_translational" && gx) projectionSetup<6>(report, *gx, *x, *eps, "PROJECTION.KX");
        if (suffix == "r_translational" && gr) projectionSetup<3>(report, *gr, *x, *eps, "PROJECTION.KR");
        if (suffix == "Theta_translational") {
            at2 = *x; if (gt) projectionSetup<6>(report, *gt, *x, *eps, "PROJECTION.THETA_TRANSLATIONAL");
        }
        if (suffix == "Theta_rotational") {
            ar2 = *x; er = *eps; if (ga) projectionSetup<9>(report, *ga, *x, *eps, "PROJECTION.THETA_ROTATIONAL");
        }
    }
    if (kp && ki && kd && kpr && kdr && qt) for (int i = 0; i < 3; ++i) {
        const Rational d = (*qt)[i][i]/(2*(*kpr)[i][i]);
        const Rational f = ((*qt)[i+3][i+3]+2*d)/(2*(*kdr)[i][i]);
        const Rational p = (*kp)[i][i], integral = (*ki)[i][i], derivative = (*kd)[i][i];
        const Matrix storage = {{integral*d, integral*f, 0}, {integral*f, d*derivative+f*p, d}, {0,d,f}};
        const Rational qp = 2*(d*p-f*integral), qv = 2*(f*derivative-d);
        report.add(positiveDefinite(storage) && qp > 0 && qv > 0 ? Status::pass : Status::fail,
            "TRAN.STORAGE.axis"+std::to_string(i+1), "require P_a > 0, Q_p > 0, Q_v > 0; Q_p="+number(qp)+", Q_v="+number(qv));
    }
    if (kpr && kir && kdr) for (int i = 0; i < 3; ++i)
        report.add((*kdr)[i][i]*(*kpr)[i][i] > (*kir)[i][i] ? Status::pass : Status::fail,
            "TRAN.REFERENCE.axis"+std::to_string(i+1), "integral reference requires Kd_ref*Kp_ref > Ki_ref");

    const std::set<std::string> fields = {
        "mass_interval_kg", "inertia_relative_error", "inertia_absolute_error_kg_m2",
        "body_moment_row_norm_bounds_n_m_s", "drag_model", "nominal_body_drag_kg_per_m",
        "body_drag_error_kg_per_m", "speed_bound_m_per_s", "angular_rate_bound_rad_per_s",
        "wind_speed_bound_m_per_s", "rate_error_tolerance_rad_per_s", "attitude_error_bound_rad",
        "force_norm_lower_bound_n", "heading_cross_norm_lower_bound",
        "other_angular_acceleration_residual_rad_per_s2", "other_force_residual_bound_n",
        "force_residual_budget_n", "residual_bound_basis"};
    if (document.contains("OFFLINE_VALIDATION") && document.at("OFFLINE_VALIDATION").is_object())
        for (auto it = document.at("OFFLINE_VALIDATION").begin(); it != document.at("OFFLINE_VALIDATION").end(); ++it)
            if (it.key() != "_comment" && !fields.count(it.key()))
                report.add(Status::fail, "INPUT.OFFLINE_VALIDATION."+it.key(), "unknown field; check spelling");

    const auto masses = read.vectorField("mass_interval_kg", 2);
    const auto relative = read.matrixField("inertia_relative_error", true);
    const auto absolute_error = read.matrixField("inertia_absolute_error_kg_m2", true);
    const auto moments = read.vectorField("body_moment_row_norm_bounds_n_m_s", 3);
    const auto d0 = read.matrixField("nominal_body_drag_kg_per_m", false);
    const auto ed = read.matrixField("body_drag_error_kg_per_m", true);
    const auto velocity = read.bound("speed_bound_m_per_s");
    const auto omega = read.bound("angular_rate_bound_rad_per_s");
    const auto wind = read.bound("wind_speed_bound_m_per_s");
    const auto tolerance = read.bound("rate_error_tolerance_rad_per_s", true);
    const auto attitude = read.bound("attitude_error_bound_rad");
    const auto force_min = read.bound("force_norm_lower_bound_n", true);
    const auto heading_min = read.bound("heading_cross_norm_lower_bound", true);
    const auto accel_other = read.bound("other_angular_acceleration_residual_rad_per_s2");
    const auto force_other = read.bound("other_force_residual_bound_n");
    const auto force_budget = read.bound("force_residual_budget_n");
    const auto basis = read.field("residual_bound_basis");
    if (basis) report.add(basis->is_string() && basis->get<std::string>().find_first_not_of(" \t\r\n") != std::string::npos
        ? Status::pass : Status::unresolved, "RESIDUAL.BASIS", "supply the derivation or bounded-domain evidence for the residuals and force budget");

    bool model_known = false, residual_model = false;
    const auto model = read.field("drag_model");
    if (model) {
        if (model->is_string() && *model == "current_unrotated_total") {
            model_known = true;
            report.add(Status::pass, "MODEL.DRAG", "current control law: charge the total drag to the parameter ball and the frame residual to the force budget");
        } else if (model->is_string() && *model == "body_residual_candidate") {
            model_known = true; residual_model = true;
            report.add(Status::unresolved, "MODEL.DRAG_IMPLEMENTATION", "nominal body drag and rotated adaptive gradient are not implemented; this choice cannot clear startup");
        } else report.add(Status::fail, "MODEL.DRAG", "expected current_unrotated_total or body_residual_candidate");
    }

    Matrix j0 = zeros(3);
    const bool nominal_finite = std::isfinite(nominal_mass) && nominal_inertia.allFinite();
    if (nominal_finite) for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j)
        j0[i][j] = Rational(nominal_inertia(i,j));
    const bool nominal_valid = nominal_finite && nominal_mass > 0 && positiveDefinite(j0)
        && positiveSemidefinite3(inertiaSecondMoment(j0));
    report.add(nominal_valid ? Status::pass : Status::fail, "MODEL.NOMINAL",
        "compiled mass must be positive; compiled inertia must be symmetric positive definite and physically realizable");

    std::optional<Rational> mass_error;
    if (masses && nominal_valid) {
        if ((*masses)[0] <= 0 || (*masses)[0] > (*masses)[1])
            report.add(Status::fail, "TRAN.MASS_INTERVAL", "require 0 < minimum mass <= maximum mass");
        else {
            mass_error = std::max(absolute(1-(*masses)[0]/Rational(nominal_mass)),
                                  absolute(1-(*masses)[1]/Rational(nominal_mass)));
            report.add(Status::pass, "TRAN.MASS_INTERVAL", "worst relative mismatch="+number(*mass_error));
        }
    }
    std::optional<Rational> drag_norm;
    if (d0 && ed) {
        const auto vertices = symmetricBoxVertices(*d0, *ed);
        const bool passive = std::all_of(vertices.begin(), vertices.end(), positiveSemidefinite3);
        report.add(passive ? Status::pass : Status::fail, "DRAG.PHYSICAL_BOX",
            "every drag matrix in the declared symmetric box must be positive semidefinite");
        Matrix upper = *ed;
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) upper[i][j] += absolute((*d0)[i][j]);
        drag_norm = maxAbsRowSum(upper);
        if (mass_error && at2 && model_known) {
            const Rational required = 3*(*mass_error)*(*mass_error)+normSquared(residual_model ? *ed : upper);
            report.add(required <= *at2 ? Status::pass : Status::fail, "TRAN.MASS_DRAG_BALL",
                "required squared norm="+number(required)+", inner squared radius="+number(*at2));
        }
    }

    std::optional<Rational> inverse_bound, damping_lower, gyro_error_bound;
    if (nominal_valid && relative && absolute_error) {
        Matrix error = *absolute_error;
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) error[i][j] += absolute(j0[i][j])*(*relative)[i][j];
        const auto vertices = symmetricBoxVertices(j0, error);
        const bool positive = std::all_of(vertices.begin(), vertices.end(), positiveDefinite);
        const bool physical = std::all_of(vertices.begin(), vertices.end(), [](const Matrix& a) {
            return positiveSemidefinite3(inertiaSecondMoment(a));
        });
        report.add(positive ? Status::pass : Status::fail, "ROT.INERTIA_POSITIVE",
            "positive definiteness over the entire symmetric box, checked at its affine vertices");
        report.add(physical ? Status::pass : Status::fail, "ROT.INERTIA_PHYSICAL",
            "the entire box must satisfy the principal-moment triangle inequalities; correlated uncertainty needs a separate representation");
        if (positive) {
            const Rational lower = uniformEigenvalueLowerBound(vertices);
            if (lower > 0) {
                inverse_bound = 1/lower;
                report.add(Status::pass, "ROT.INVERSE_BOUND", "uniform ||J^-1|| upper bound="+number(*inverse_bound));
            } else report.add(Status::unresolved, "ROT.INVERSE_BOUND", "positive eigenvalue margin is not resolved");
        }
        Vector low(3), high(3);
        Matrix off = zeros(3), uncertain_off = error;
        for (int i = 0; i < 3; ++i) {
            low[i] = j0[i][i]-error[i][i]; high[i] = j0[i][i]+error[i][i]; uncertain_off[i][i] = 0;
            for (int j = 0; j < 3; ++j) if (i != j) off[i][j] = absolute(j0[i][j])+error[i][j];
        }
        gyro_error_bound = maxAbsRowSum(uncertain_off);
        if (positive && moments && ar2 && er) {
            const Rational a = squareRootBounds(*ar2).first;
            const double rounded_outer = ar2->convert_to<double>()+er->convert_to<double>();
            if (std::isfinite(rounded_outer)) {
                const Rational outer_squared = std::max(Rational(*ar2+*er), Rational(rounded_outer));
                const Rational b = squareRootBounds(outer_squared).second;
                Vector rho(3);
                for (int i = 0; i < 3; ++i) {
                    const int j = (i+1)%3, l = (i+2)%3;
                    Rational squared = (error[j][j]+error[l][l])*(error[j][j]+error[l][l])+(*moments)[i]*(*moments)[i];
                    for (int row = 0; row < 3; ++row) squared += error[row][i]*error[row][i];
                    rho[i] = squareRootBounds(squared).second;
                    report.add(squared <= *ar2 ? Status::pass : Status::fail, "ROT.IDEAL_COLUMN.axis"+std::to_string(i+1),
                        "required column norm upper bound="+number(rho[i])+", inner radius lower bound="+number(a));
                }
                for (int i = 0; i < 3; ++i) {
                    const int j = (i+1)%3, l = (i+2)%3;
                    const Rational minor = low[j]*low[l]-off[j][l]*off[j][l];
                    if (minor <= 0) {
                        report.add(Status::unresolved, "ROT.PROJECTION.axis"+std::to_string(i+1), "cofactor denominator bound is not positive"); continue;
                    }
                    const Rational rij = (off[i][l]*off[j][l]+off[i][j]*high[l])/minor;
                    const Rational ril = (off[i][j]*off[j][l]+off[i][l]*high[j])/minor;
                    const Rational margin = a-rho[i]-rij*(b+rho[j])-ril*(b+rho[l]);
                    report.add(margin >= 0 ? Status::pass : Status::unresolved, "ROT.PROJECTION.axis"+std::to_string(i+1),
                        "uniform sufficient projection margin lower bound="+number(margin));
                }
            }
        }
        if (positive && k && kda) {
            const Rational diagonal_min = *std::min_element(low.begin(), low.end());
            const Rational off_max = maxAbsRowSum(off);
            if (diagonal_min > off_max) {
                Rational diagonal_damping = (*kda)[0][0]+(*k)[0][0]/high[0], k_max = (*k)[0][0];
                for (int i = 1; i < 3; ++i) {
                    diagonal_damping = std::min(diagonal_damping, Rational((*kda)[i][i]+(*k)[i][i]/high[i]));
                    k_max = std::max(k_max, (*k)[i][i]);
                }
                const Rational lower = diagonal_damping-k_max*off_max/(diagonal_min*(diagonal_min-off_max));
                report.add(lower > 0 ? Status::pass : Status::unresolved, "ROT.DAMPING", "uniform sufficient damping lower bound="+number(lower));
                if (lower > 0) damping_lower = lower;
            } else report.add(Status::unresolved, "ROT.DAMPING", "diagonal/off-diagonal inverse bound is inconclusive; a sharper proof is required");
        }
    }
    if (inverse_bound && damping_lower && gyro_error_bound && omega && accel_other && tolerance
        && constraint_known && (!constrained || scalar_metric)) {
        const Rational residual = (*inverse_bound)*(*gyro_error_bound)*(*omega)*(*omega)+*accel_other;
        const Rational budget = (*damping_lower)*(*tolerance);
        report.add(residual < budget ? Status::pass : Status::fail, "RESIDUAL.ROTATIONAL",
            "acceleration bound="+number(residual)+", damping budget="+number(budget));
    }
    if (constraint_known && tolerance && metric && smax && constrained && scalar_metric) {
        const Rational used = (*metric)[0][0]*(*tolerance)*(*tolerance);
        report.add(used < (*smax)*(*smax) ? Status::pass : Status::fail, "DOMAIN.BARRIER",
            "require m_c*s_tol^2 < s_max^2; this checks the requested tolerance, not trajectory invariance");
    }
    if (attitude) {
        const Rational pi_lower = Rational("314159265358979323846264338327950288")/Rational("100000000000000000000000000000000000");
        const Rational pi_limit = std::min(pi_lower, Rational(std::acos(-1.0)));
        report.add(*attitude < pi_limit ? Status::pass : Status::fail, "DOMAIN.LOGARITHM", "principal attitude-error bound must be strictly below pi, including its runtime representation");
    }
    if (force_min) report.add(Status::pass, "DOMAIN.FORCE", "declared force-norm lower bound is positive");
    if (heading_min) report.add(*heading_min <= 1 ? Status::pass : Status::fail, "DOMAIN.HEADING", "require 0 < heading cross-product lower bound <= 1");
    if (drag_norm && velocity && wind && force_other && force_budget && model_known) {
        const Rational wind_force = (*drag_norm)*(2*(*velocity)+*wind)*(*wind)/2;
        const Rational frame_force = residual_model ? Rational(0) : Rational((*drag_norm)*(*velocity)*(*velocity));
        const Rational total = wind_force+frame_force+*force_other;
        report.add(total <= *force_budget ? Status::pass : Status::fail, "RESIDUAL.TRANSLATIONAL",
            "wind="+number(wind_force)+", frame="+number(frame_force)+", other="+number(*force_other)
            +", total="+number(total)+", supplied force budget="+number(*force_budget));
    }
    return report;
}

} // namespace _backstepping_validation_
} // namespace _quadm_
#endif // BACKSTEPPING_GEOMETRIC_TD_VALIDATION_HPP_
