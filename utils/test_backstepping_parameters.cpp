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
 * File:        test_backstepping_parameters.cpp
 * Author:      ACSL Flight Stack contributors
 * Date:        December 9, 2026
 * For info:    Andrea L'Afflitto, a.lafflitto@vt.edu
 * Description: Offline regression tests for parameter diagnostics and startup denial.
 */
#include "BACKSTEPPING_GEOMETRIC_TD_validation.hpp"
#include "quadm.hpp"
#include <fstream>
#include <functional>
#include <iostream>
#include <limits>

using nlohmann::json;
namespace validation = _quadm_::_backstepping_validation_;

static void require(bool condition, const std::string& message) {
    if (!condition) throw std::runtime_error(message);
}
static auto evaluate(const json& document) {
    return validation::validate(document, _quadm_::MASS, _quadm_::inertia_matrix_q);
}
static bool blocked(const validation::Report& report) {
    try { report.requireCleared(); } catch (const std::invalid_argument&) { return true; }
    return false;
}
static json& value(json& document, const std::string& name) {
    return document["OFFLINE_VALIDATION"][name]["value"];
}
static json diagonal(double x) {
    return json{{x,0.0,0.0},{0.0,x,0.0},{0.0,0.0,x}};
}

// These synthetic values exercise the validator; they are not flight defaults.
static json fixture(json document) {
    value(document,"mass_interval_kg") = {_quadm_::MASS, _quadm_::MASS};
    value(document,"inertia_relative_error") = diagonal(0);
    value(document,"inertia_absolute_error_kg_m2") = diagonal(0);
    value(document,"body_moment_row_norm_bounds_n_m_s") = {0.0,0.0,0.0};
    value(document,"drag_model") = "current_unrotated_total";
    value(document,"nominal_body_drag_kg_per_m") = diagonal(0.01);
    value(document,"body_drag_error_kg_per_m") = diagonal(0);
    value(document,"speed_bound_m_per_s") = 1.0;
    value(document,"angular_rate_bound_rad_per_s") = 1.0;
    value(document,"wind_speed_bound_m_per_s") = 0.0;
    value(document,"rate_error_tolerance_rad_per_s") = 0.1;
    value(document,"attitude_error_bound_rad") = 0.1;
    value(document,"force_norm_lower_bound_n") = 1.0;
    value(document,"heading_cross_norm_lower_bound") = 0.5;
    value(document,"other_angular_acceleration_residual_rad_per_s2") = 0.0;
    value(document,"other_force_residual_bound_n") = 0.0;
    value(document,"force_residual_budget_n") = 0.01;
    value(document,"residual_bound_basis") = "Synthetic regression domain: nominal inertia/mass, bounded quadratic drag; not a flight specification.";
    return document;
}

int main(int argc, char** argv) {
    try {
        require(argc == 2, "Usage: test_backstepping_parameters gains.json");
        std::ifstream input(argv[1]);
        require(input.is_open(), "Cannot open test input");
        json original; input >> original;
        const json good = fixture(original);
        int count = 0;
        const auto passing = evaluate(good);
        require(passing.cleared(), "Synthetic passing fixture rejected:\n"+passing.text(false));
        passing.requireCleared(); ++count;
        auto rejected = [&](const std::string& name, const std::string& condition,
                            const std::function<void(json&)>& mutate) {
            auto test = good; mutate(test);
            const auto report = evaluate(test);
            require(!report.cleared() && blocked(report), name+": startup was not blocked");
            const bool found = std::any_of(report.checks.begin(), report.checks.end(), [&](const auto& check) {
                return check.condition == condition && check.status != validation::Status::pass;
            });
            require(found, name+": expected diagnostic "+condition+"\n"+report.text(false));
            ++count;
        };
        const std::string prefix = "INPUT.OFFLINE_VALIDATION.";
        for (auto it = good.at("OFFLINE_VALIDATION").begin(); it != good.at("OFFLINE_VALIDATION").end(); ++it) {
            if (it.key() == "_comment") continue;
            const std::string key = it.key();
            rejected("null "+key, prefix+key, [&](json& j) { value(j,key)=nullptr; });
            rejected("missing "+key, prefix+key, [&](json& j) { j["OFFLINE_VALIDATION"].erase(key); });
        }
        rejected("missing block", prefix+"mass_interval_kg", [](json& j) { j.erase("OFFLINE_VALIDATION"); });
        rejected("unknown field", prefix+"speed_typo", [](json& j) { j["OFFLINE_VALIDATION"]["speed_typo"]={{"value",0}}; });
        rejected("unknown member", prefix+"speed_bound_m_per_s", [](json& j) { j["OFFLINE_VALIDATION"]["speed_bound_m_per_s"]["bypass"]=true; });
        rejected("negative speed", prefix+"speed_bound_m_per_s", [](json& j) { value(j,"speed_bound_m_per_s")=-1; });
        rejected("boolean bound", prefix+"speed_bound_m_per_s", [](json& j) { value(j,"speed_bound_m_per_s")=false; });
        rejected("NaN bound", prefix+"speed_bound_m_per_s", [](json& j) { value(j,"speed_bound_m_per_s")=std::numeric_limits<double>::quiet_NaN(); });
        rejected("wrong vector", prefix+"body_moment_row_norm_bounds_n_m_s", [](json& j) { value(j,"body_moment_row_norm_bounds_n_m_s")={0,0}; });
        rejected("wrong matrix", prefix+"inertia_relative_error", [](json& j) { value(j,"inertia_relative_error")={{0,0},{0,0}}; });
        rejected("asymmetric error", prefix+"inertia_relative_error", [](json& j) { value(j,"inertia_relative_error")[0][1]=0.1; });
        rejected("negative error", prefix+"inertia_absolute_error_kg_m2", [](json& j) { value(j,"inertia_absolute_error_kg_m2")[0][0]=-0.1; });
        rejected("reversed mass", "TRAN.MASS_INTERVAL", [](json& j) { value(j,"mass_interval_kg")={2,1}; });
        rejected("zero mass", "TRAN.MASS_INTERVAL", [](json& j) { value(j,"mass_interval_kg")={0,1}; });
        rejected("mass exceeds ball", "TRAN.MASS_DRAG_BALL", [](json& j) { value(j,"mass_interval_kg")={_quadm_::MASS, 1.2*_quadm_::MASS}; });
        rejected("coupled mass drag", "TRAN.MASS_DRAG_BALL", [](json& j) {
            value(j,"mass_interval_kg")={0.95*_quadm_::MASS, 1.05*_quadm_::MASS};
            value(j,"nominal_body_drag_kg_per_m")=diagonal(0.075);
            value(j,"force_residual_budget_n")=1;
        });
        rejected("nonpassive drag", "DRAG.PHYSICAL_BOX", [](json& j) { value(j,"body_drag_error_kg_per_m")=diagonal(0.02); });
        rejected("candidate model", "MODEL.DRAG_IMPLEMENTATION", [](json& j) { value(j,"drag_model")="body_residual_candidate"; });
        rejected("unknown model", "MODEL.DRAG", [](json& j) { value(j,"drag_model")="disabled"; });
        rejected("nonpositive inertia", "ROT.INERTIA_POSITIVE", [](json& j) { value(j,"inertia_absolute_error_kg_m2")[0][0]=0.007; });
        rejected("nonphysical inertia", "ROT.INERTIA_PHYSICAL", [](json& j) { value(j,"inertia_absolute_error_kg_m2")[2][2]=0.003; });
        rejected("ideal column", "ROT.IDEAL_COLUMN.axis1", [](json& j) { value(j,"body_moment_row_norm_bounds_n_m_s")[0]=0.2; });
        rejected("cross-column margin", "ROT.PROJECTION.axis1", [](json& j) { value(j,"body_moment_row_norm_bounds_n_m_s")={0.14999,0.14999,0.14999}; });
        rejected("damping unresolved", "ROT.DAMPING", [](json& j) {
            value(j,"inertia_absolute_error_kg_m2")[0][1]=0.005;
            value(j,"inertia_absolute_error_kg_m2")[1][0]=0.005;
        });
        rejected("rate residual", "RESIDUAL.ROTATIONAL", [](json& j) { value(j,"other_angular_acceleration_residual_rad_per_s2")=1000; });
        rejected("gyro residual", "RESIDUAL.ROTATIONAL", [](json& j) {
            value(j,"inertia_absolute_error_kg_m2")[0][1]=0.000001;
            value(j,"inertia_absolute_error_kg_m2")[1][0]=0.000001;
            value(j,"angular_rate_bound_rad_per_s")=10000;
        });
        rejected("barrier tolerance", "DOMAIN.BARRIER", [](json& j) { value(j,"rate_error_tolerance_rad_per_s")=100; });
        rejected("half-turn", "DOMAIN.LOGARITHM", [](json& j) { value(j,"attitude_error_bound_rad")=std::acos(-1.0); });
        rejected("force zero", prefix+"force_norm_lower_bound_n", [](json& j) { value(j,"force_norm_lower_bound_n")=0; });
        rejected("heading above unit", "DOMAIN.HEADING", [](json& j) { value(j,"heading_cross_norm_lower_bound")=1.01; });
        rejected("frame residual", "RESIDUAL.TRANSLATIONAL", [](json& j) { value(j,"force_residual_budget_n")=0; });
        rejected("wind residual", "RESIDUAL.TRANSLATIONAL", [](json& j) { value(j,"wind_speed_bound_m_per_s")=1; });
        rejected("other force residual", "RESIDUAL.TRANSLATIONAL", [](json& j) { value(j,"other_force_residual_bound_n")=1; });
        rejected("missing evidence", "RESIDUAL.BASIS", [](json& j) { value(j,"residual_bound_basis")="  \n"; });
        rejected("indefinite gain", "GAIN.BACKSTEPPING.Gamma_adap", [](json& j) { j["BACKSTEPPING"]["Gamma_adap"]["matrix"][0][0]=-1; });
        rejected("nonscalar metric", "ROT.BARRIER_METRIC", [](json& j) { j["BACKSTEPPING"]["M_constraint"]["matrix"][0][0]=2; });
        rejected("nonscalar theta metric", "TRAN.THETA_METRIC", [](json& j) { j["TRANSLATIONAL"]["Gamma_Theta_translational"]["matrix"][0][0]=2; });
        rejected("unstable reference", "TRAN.REFERENCE.axis1", [](json& j) { j["TRANSLATIONAL"]["KI_refmod_translational"]["matrix"][0][0]=100; });
        rejected("outer storage", "TRAN.STORAGE.axis1", [](json& j) { j["TRANSLATIONAL"]["KI_translational"]["matrix"][0][0]=1000; });
        rejected("invalid delta", "GAIN.SCALARS", [](json& j) { j["ROBUSTIFICATION"]["dead_zone_delta_translational"]=1; });
        rejected("negative leakage", "GAIN.sigma_x_translational", [](json& j) { j["ROBUSTIFICATION"]["sigma_x_translational"]=-1; });
        rejected("zero shell", "PROJECTION.Theta_rotational", [](json& j) { j["ROBUSTIFICATION"]["projection_epsilon_Theta_rotational"]=0; });
        rejected("unresolvable shell", "PROJECTION.THETA_ROTATIONAL", [](json& j) { j["ROBUSTIFICATION"]["projection_epsilon_Theta_rotational"]=1e-30; });
        rejected("unstable filter", "FILTER.A_filter_mu", [](json& j) { j["FILTERS"]["A_filter_mu"]["matrix"][0][0]=1; });
        rejected("wrong filter shape", "FILTER.B_filter_mu", [](json& j) { j["FILTERS"]["B_filter_mu"]["matrix"]={{1}}; });
        auto box=good;
        value(box,"inertia_relative_error")=diagonal(0.01);
        value(box,"inertia_absolute_error_kg_m2")={{1e-7,1e-7,1e-7},{1e-7,1e-7,1e-7},{1e-7,1e-7,1e-7}};
        const auto bounded=evaluate(box);
        require(bounded.cleared(), "Full inertia-box fixture rejected:\n"+bounded.text(false)); ++count;
        auto changed=good; value(changed,"force_residual_budget_n")=0;
        require(blocked(evaluate(changed)), "Prior clearance was incorrectly reused after a parameter change"); ++count;
        validation::Report empty;
        require(blocked(empty), "Empty report cleared startup"); ++count;
        const auto bad_nominal=validation::validate(good, -1, _quadm_::inertia_matrix_q);
        require(blocked(bad_nominal), "Invalid compiled mass cleared startup"); ++count;
        std::cout << "PASS: " << count << " parameter/clearance regression cases.\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}
