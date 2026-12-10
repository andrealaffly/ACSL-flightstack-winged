#!/usr/bin/env python3
# Copyright (c) 2026 ACSL Flight Stack contributors. BSD-3-Clause.
"""Compile the production parameter readers with their real member types.
Only the ROS logging macros and surrounding controller class are replaced.
This is a host startup regression, not a ROS/PX4 build or closed-loop test.
Requires g++, Eigen, nlohmann JSON and Boost headers; no Python packages.
"""
import argparse
import copy
import json
import os
from pathlib import Path
import re
import subprocess
import tempfile

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--root", type=Path, default=Path(__file__).resolve().parents[1])
parser.add_argument("--eigen", type=Path)
parser.add_argument("--json", type=Path)
parser.add_argument("--boost", type=Path)
parser.add_argument("--build-dir", type=Path)
args = parser.parse_args()
root = args.root.resolve()
inc = root / "src/acsl_flight/include"
temporary = tempfile.TemporaryDirectory(prefix="fs024-") if args.build_dir is None else None
build = Path(temporary.name) if temporary else args.build_dir.resolve()
build.mkdir(parents=True, exist_ok=True)


def method(source, marker):
    start = source.index(marker)
    begin = source.index("{", start)
    end, depth = begin + 1, 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[start:end]


def eye(n, value=1.0):
    return [[value if i == k else 0.0 for k in range(n)] for i in range(n)]


sources = sorted((root / "src/acsl_flight/src/control/platforms").glob("*/control_algorithms/*/*.cpp"))
profiles, blocks = [], []
prelude = """
#include "helper_functions.hpp"
#include "control_law_helpers.hpp"
#include "BACKSTEPPING_GEOMETRIC_TD_validation.hpp"
#include <iostream>
#define FLIGHTSTACK_INFO(...) ((void)0)
#define FLIGHTSTACK_ERROR(...) ((void)0)
#define FLIGHTSTACK_FATAL(...) throw std::invalid_argument("production fatal diagnostic")
using namespace _utilities_;
using nlohmann::json;
template<class Derived> json dumpMatrix(const Eigen::MatrixBase<Derived>& value) {
    json result=json::array();
    for(Eigen::Index i=0;i<value.rows();++i) {
        json row=json::array();
        for(Eigen::Index k=0;k<value.cols();++k)row.push_back(value(i,k));
        result.push_back(row);
    }
    return result;
}
"""
for source in sources:
    if "NMPC" in str(source) or "_logger" in source.name:
        continue
    text = source.read_text()
    match = re.search(r"void (\w+)::read_params\(", text)
    if not match:
        continue
    cls = match[1]
    code = method(text, match[0])
    namespaces = re.findall(r"namespace\s+(\w+)\s*\{", text[:match.start()])[:2]
    relative = source.relative_to(root / "src/acsl_flight/src")
    member = inc / relative.parent / (source.stem + "_members.hpp")
    header = (inc / relative.with_suffix(".hpp")).read_text()
    declarations = re.findall(r"\b(\w+)\s+(cip|oip|dip)\s*;", header)
    matrices = re.findall(r'(\w+\.\w+) = jsonTo(Scaled)?Matrix<double,\s*(\d+),\s*(\d+)>\(input\("([^"]+)"\)', code)
    scalars = re.findall(r'(\w+\.\w+) = _configuration_::(\w+)\(input\("([^"]+)"\)', code)
    data = "\n".join("    " + typ + " " + var + ";" for typ, var in declarations)
    export = "\n".join('result["' + path + '"]=dumpMatrix(' + var + ");" for var, _, _, _, path in matrices)
    export += "\n" + "\n".join('result["' + path + '"]=' + var + ";" for var, _, path in scalars)
    profile = source.parents[2].name + "/" + source.parent.name
    block = '#include "' + str(member) + '"\n'
    block += "".join("namespace " + n + " {\n" for n in namespaces)
    block += "struct " + cls + " {\n" + data + "\n void read_params(const std::string& jsonFile);\n"
    block += " json loaded() const {json result=json::object();\n" + export + "\nreturn result;}\n};\n"
    block += code + "\n" + "}\n" * len(namespaces)
    blocks.append(block)
    profiles.append((profile, "::".join(namespaces + [cls]), matrices, scalars, code))
assert len(profiles) == 10, "Update coverage when controller entry points change"
main = """
int main(int argc,char** argv) {
 if(argc!=3)return 2;
 try {
"""
for name, cls, *_ in profiles:
    main += ' if(std::string(argv[1])=="' + name + '") {' + cls + ' controller; controller.read_params(argv[2]); std::cout<<controller.loaded().dump();return 0;}\n'
main += ' throw std::invalid_argument("unknown profile");\n} catch(const std::exception& e){std::cerr<<e.what();return 1;}\n}\n'
cpp = build / "production_readers.cpp"
cpp.write_text(prelude + "\n".join(blocks) + main)
binary = build / "production_readers"
command = [os.environ.get("CXX", "g++"), "-std=c++17", "-O0", "-g0", "-Wall", "-Wextra", "-Werror", "-pedantic"]
for dep in (args.eigen or inc/"utils/eigen", args.json or inc/"utils/json/include", args.boost):
    if dep is not None:
        command += ["-isystem", str(dep.resolve())]
for folder in ("utils/flightstack_helpers", "utils/lyapunov_solver", "utils/adaptive_laws/operators",
               "control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC",
               "control/platforms/quadm", "control/platforms/qrbp", "control/platforms/qrbp/aerodynamics", "control/platforms/x8"):
    command += ["-I", str(inc/folder)]
subprocess.run(command + [str(cpp), "-o", str(binary)], check=True)
count = 0
input_file = build / "test-input.json"


def run(profile, document, accepted=True, diagnostic=None):
    global count
    input_file.write_text(json.dumps(document, allow_nan=False))
    result = subprocess.run([str(binary), profile, str(input_file)], capture_output=True, text=True)
    count += 1
    if (result.returncode == 0) != accepted:
        raise AssertionError(profile + ": unexpected acceptance/rejection: " + result.stderr)
    if diagnostic and diagnostic not in result.stderr:
        raise AssertionError(profile + ": wrong diagnostic: " + result.stderr)
    return json.loads(result.stdout) if accepted else None


def get(document, pointer):
    value = document
    for key in pointer.strip("/").split("/"):
        value = value[key]
    return value


def set_value(document, pointer, value, remove=False):
    keys = pointer.strip("/").split("/")
    obj = document
    for key in keys[:-1]:
        obj = obj[key]
    if remove:
        del obj[keys[-1]]
    else:
        obj[keys[-1]] = value


for profile, _, matrices, scalars, code in profiles:
    platform, controller = profile.split("/")
    path = root / "src/acsl_flight/params/control_algorithms" / profile / ("gains_" + controller + ".json")
    original = json.loads(path.read_text())
    fixture = copy.deepcopy(original)
    hybrid = "readControllerParameters" in code
    backstepping = controller == "BACKSTEPPING_GEOMETRIC"
    run(profile, original, accepted=not (hybrid or backstepping))
    if hybrid:
        n = int(re.search(r"readControllerParameters<(\d+)>", code)[1])
        fixture["ATTITUDE_GENERATOR"] = dict(force_damping=[12,13,14], force_stiffness=120,
            heading_damping=6, heading_stiffness=24, force_off=.1, force_on=.2, force_full=1,
            heading_off=.05, heading_on=.1, heading_full=.3, force_hysteresis=.15, heading_hysteresis=.15,
            antipodal_chart_on=-.95, antipodal_chart_off=-.9, initial_reference_quaternion=[1,0,0,0],
            initial_reference_rate=[0,0,0])
        rotation = dict(reference_damping=[4,5,3], tracking_damping=[6,7,4], reference_stiffness=6,
            tracking_stiffness=3, attitude_rate_gain=2, reference_hysteresis=.15, tracking_hysteresis=.2,
            Gamma_s=eye(3,1e-6), Gamma_r=eye(3,1e-8), Gamma_Theta=eye(n,1e-7))
        fixture["HYBRID_ROTATIONAL"] = rotation
        fixture["HYBRID_ROTATIONAL_2L"] = rotation
        fixture["MRAC_VARIANT"] = "single_layer"
        npos = 2 if platform == "qrbp" else 3
        fixture["TWO_LAYER_TRANSLATIONAL"] = dict(reference_position_gain=[.4,.5,.6],
            reference_velocity_gain=[1.2,1.3,1.4], transient_position_gain=[.8,1,1.2],
            transient_velocity_gain=[1.8,2,2.2], position_error_weight=[1]*3, velocity_error_weight=[1]*3,
            Gamma_x=eye(6,.001), Gamma_r=eye(3,.02), Gamma_g=eye(6,.001), Gamma_Theta=eye(npos,.001))
    if backstepping:
        mass_text = (inc / "control/platforms/quadm/quadm.hpp").read_text()
        mass = float(re.search(r"inline constexpr double MASS[^=]*=\s*([0-9.]+)", mass_text)[1])
        values = dict(mass_interval_kg=[mass,mass], inertia_relative_error=eye(3,0),
            inertia_absolute_error_kg_m2=eye(3,0), body_moment_row_norm_bounds_n_m_s=[0]*3,
            drag_model="current_unrotated_total", nominal_body_drag_kg_per_m=eye(3,.01),
            body_drag_error_kg_per_m=eye(3,0), speed_bound_m_per_s=1., angular_rate_bound_rad_per_s=1.,
            wind_speed_bound_m_per_s=0., rate_error_tolerance_rad_per_s=.1, attitude_error_bound_rad=.1,
            force_norm_lower_bound_n=1., heading_cross_norm_lower_bound=.5,
            other_angular_acceleration_residual_rad_per_s2=0., other_force_residual_bound_n=0.,
            force_residual_budget_n=.01, residual_bound_basis="Synthetic regression fixture, not flight evidence.")
        for key, value in values.items():
            fixture["OFFLINE_VALIDATION"][key]["value"] = value
    loaded = run(profile, fixture)
    for var, scaled, rows, cols, pointer in matrices:
        block = get(fixture, pointer)
        expected = [[float(x)*float(block["scaling_coef"]) for x in row] for row in block["matrix"]] if scaled else block
        assert loaded[pointer] == expected, (profile, pointer, "valid values changed")
        variants = []
        # Too many rows used to be silently ignored; short/ragged rows could assert.
        for change in ("extra-row", "short-row", "bool-entry", "missing"):
            bad = copy.deepcopy(fixture)
            block = get(bad, pointer)
            matrix = block["matrix"] if scaled else block
            if change == "extra-row": matrix.append(copy.deepcopy(matrix[0]))
            elif change == "short-row": matrix[0].pop()
            elif change == "bool-entry": matrix[0][0] = True
            else: set_value(bad, pointer, None, remove=True)
            run(profile, bad, False, diagnostic=None if backstepping else pointer)
    for _, rule, pointer in scalars:
        assert loaded[pointer] == get(fixture, pointer), (profile, pointer)
        bad = copy.deepcopy(fixture)
        set_value(bad, pointer, 1 if rule == "boolean" else (-1 if rule != "deadZoneDelta" else 1))
        run(profile, bad, False, diagnostic=None if backstepping else pointer)
    if hybrid:
        # Inactive legacy rotational/filter data must not be validated as an active law.
        unused = copy.deepcopy(fixture)
        unused["ROTATIONAL"] = None
        unused["FILTERS"] = None
        run(profile, unused)
    print("PASS", profile, flush=True)
print("PASS", count, "production-reader cases; valid consumed values preserved.", flush=True)

# Compile the actual flight/trajectory reader translation unit in both modes.
# Its logging dependency is replaced; schemas, types, JSON, and source remain real.
stubs = build / "logging-stub"
stubs.mkdir(exist_ok=True)
(stubs / "message_helpers.hpp").write_text("""
#pragma once
#include <iomanip>
namespace _flightstack_ {}
#define FLIGHTSTACK_WARNING(...) ((void)0)
""")
flight_main = build / "flight_reader.cpp"
flight_main.write_text("""
#include "flight_params.hpp"
#include <iostream>
int main(int argc,char** argv) {
 try {
   if(argc!=3)return 2;
   _flight_params_::FlightConfigReader reader;
   if(std::string(argv[1])=="flight") {
     const auto p=reader.readFlightConfig(argv[2]);
     std::cout<<p.controller_rate<<" "<<p.landing_start_time<<" "<<p.end_time;
   } else {
     const auto t=reader.readTrajectoryConfig(argv[2]);std::cout<<t.num_waypts;
   }
   return 0;
 } catch(const std::exception& error) {std::cerr<<error.what();return 1;}
}
""")
for mode in (0, 1):
    mode_dir = build / ("mode-" + str(mode))
    mode_dir.mkdir(exist_ok=True)
    global_config = (inc / "config/global_config.hpp").read_text()
    global_config = global_config.replace("#define SIMULATION_LOCKSTEP 0", "#define SIMULATION_LOCKSTEP " + str(mode))
    (mode_dir / "global_config.hpp").write_text(global_config)
    target = mode_dir / "flight_reader"
    flags = command[:1] + ["-I", str(stubs), "-I", str(mode_dir), "-I", str(inc/"flight_params")] + command[1:]
    subprocess.run(flags + [str(flight_main), str(root/"src/acsl_flight/src/flight_params/flight_params.cpp"),
                            "-o", str(target)], check=True)
    flight_path = root/"src/acsl_flight/params/flight_params/flight_main_params.json"
    def flight_run(kind, path, accepted):
        global count
        result = subprocess.run([str(target), kind, str(path)], cwd=root, capture_output=True, text=True)
        count += 1
        assert (result.returncode == 0) == accepted, result.stderr
        return result.stdout
    assert flight_run("flight", flight_path, True) == "10 24 30"
    assert flight_run("trajectory", "takeoff_1meter.json", True) == "2"
    flight_run("trajectory", "landing_1meter.json", mode == 1)
    flight_run("trajectory", "missing-fs024-file.json", False)
    changed = json.loads(flight_path.read_text())
    changed["FlightMainParams"]["controller_rate"] = 0
    input_file.write_text(json.dumps(changed))
    flight_run("flight", input_file, False)
    input_file.write_text("{malformed")
    flight_run("flight", input_file, False)
    flight_run("flight", build/"absent-file.json", False)
    print("PASS production flight reader, SIMULATION_LOCKSTEP=" + str(mode), flush=True)
print("PASS", count, "total production-reader cases.", flush=True)
