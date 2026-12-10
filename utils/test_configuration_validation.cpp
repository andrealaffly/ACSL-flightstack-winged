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

// FS-024 regression tests. Runs without ROS; inputs are never written to flight files.
#include "configuration_validation.hpp"
#include "trajectory_validation.hpp"
#include "command_filter.hpp"
#include <filesystem>
#include <functional>
#include <iostream>
namespace cfg = _configuration_;
using Json = nlohmann::json;
int checks = 0;
void check(bool ok, const std::string& name) {
    ++checks;
    if (!ok) throw std::runtime_error(name);
}
void reject(const std::function<void()>& action, const std::string& diagnostic) {
    try { action(); }
    catch (const std::invalid_argument& error) {
        check(std::string(error.what()).find(diagnostic) != std::string::npos,
              "wrong diagnostic: " + std::string(error.what()));
        return;
    }
    throw std::runtime_error("invalid input accepted: " + diagnostic);
}
int main(int argc, char** argv) {
    try {
        if (argc != 2) throw std::runtime_error("Usage: test_configuration_validation repository-root");
        const std::filesystem::path root(argv[1]);
        const auto params = root / "src/acsl_flight/params";
        const Json identity = {{1.0, 0.0}, {0.0, 1.0}};
        const Json scaled = {{"matrix", identity}, {"scaling_coef", 0.5}};
        const auto m = cfg::scaledMatrix<double,2,2>(scaled, "gain");
        check(m == 0.5*Eigen::Matrix2d::Identity(), "valid scaled input changed");
        check(cfg::scaledMatrixXd(scaled,2,2,"dynamic")==m, "dynamic differs");
        for (Json bad : {Json::array(), Json{{1.0},{0.0}}, Json{{1.,0.,0.},{0.,1.,0.}},
                         Json{{1.,0.},{0.,1.},{0.,0.}}, Json{{1.,0.}, {1.}}, Json(1)}) {
            reject([&]{cfg::matrix<double,2,2>(bad,"gain");}, "gain");
            Json input = scaled; input["matrix"] = bad;
            reject([&]{cfg::scaledMatrixXd(input,2,2,"dynamic");},"dynamic");
        }
        for (Json bad : {Json(nullptr),Json(true),Json("1.0"),
                         Json(std::numeric_limits<double>::infinity()),Json(std::numeric_limits<double>::quiet_NaN())}) {
            Json input=scaled; input["scaling_coef"]=bad;
            reject([&]{cfg::scaledMatrix<double,2,2>(input,"scale");},"scale");
            input=scaled; input["matrix"][0][1]=bad;
            reject([&]{cfg::scaledMatrix<double,2,2>(input,"entry");},"entry/matrix/0/1");
        }
        Json bad=scaled;bad.erase("scaling_coef");
        reject([&]{cfg::scaledMatrix<double,2,2>(bad,"missing");},"missing/scaling_coef");
        bad=scaled;bad["scaling_coef"]=1e308;bad["matrix"][0][0]=2.;
        reject([&]{cfg::scaledMatrix<double,2,2>(bad,"overflow");},"overflow");
        bad=identity;bad[0][0]=1e100;
        reject([&]{cfg::matrix<float,2,2>(bad,"float");},"float/0/0");
        reject([&]{cfg::scaledMatrixXd(scaled,-1,2,"dimension");},"dimension");
        Eigen::Matrix2d a=Eigen::Matrix2d::Identity();
        cfg::positiveDefinite(a,"spd");
        cfg::positiveDefinite(a*1e300,"large-spd");
        cfg::positiveSemidefinite(Eigen::Matrix2d::Zero(),"disabled-integral");
        a(1,1)=-1; reject([&]{cfg::positiveDefinite(a,"spd");},"positive definite");
        reject([&]{cfg::positiveSemidefinite(a,"psd");},"semidefinite");
        a<<1.,0.1,0.,1.;reject([&]{cfg::positiveDefinite(a,"symmetry");},"symmetric");
        a<<-1.,8.,0.,-2.;cfg::hurwitz(a,"stable-nonnormal");
        a(1,1)=0.;reject([&]{cfg::hurwitz(a,"zero-pole");},"Hurwitz");
        a(1,1)=1.;reject([&]{cfg::hurwitz(a,"positive-pole");},"Hurwitz");
        for (double delta : {0.,1.,-0.5,2.}) reject([&]{cfg::deadZoneDelta(delta,"delta");},"delta");
        cfg::projectionPair(0.,0.04,"projection");
        reject([]{cfg::projectionPair(1.,0.,"projection");},"projection");
        reject([]{cfg::projectionPair(1e300,1.,"projection");},"projection");
        reject([]{cfg::projectionPair(0.,1e-310,"projection");},"projection");
        cfg::attitudeWeights(Eigen::Vector3d(1.,2.,3.),"weights");
        reject([]{cfg::attitudeWeights(Eigen::Vector3d(1.,1.,3.),"weights");},"weights");

        cfg::deadZonePair(0.5,0.15,"dead-zone");
        reject([]{cfg::deadZonePair(0.9,1e-320,"dead-zone");},"dead-zone");
        _command_filters_::CommandFilter filter;
        Eigen::Matrix2d A; A << 0., 1., -4., -3.;
        const Eigen::Vector2d B(0.,4.);
        const Eigen::RowVector2d C(0.,1.);
        filter.setMatrices(A,B,C);
        boost::array<double,2> states{};int index=0;filter.linkStates(states,index);
        filter.update(0.5);
        check((filter.getState()+A.inverse()*B*0.5).norm()<1e-14,"filter initialization changed");
        check(std::abs(filter.getOutput())<1e-14,"filter starts with a derivative spike");
        A(1,0)=4.;reject([&]{filter.setMatrices(A,B,C);},"Hurwitz");
        A.setZero();reject([&]{filter.setMatrices(A,B,C);},"Hurwitz");
        A << 0.,1.,-4.,-3.;
        Eigen::Vector2d badB=B;badB(0)=std::numeric_limits<double>::infinity();
        reject([&]{filter.setMatrices(A,badB,C);},"finite");
        const Json flight=cfg::readFile((params/"flight_params/flight_main_params.json").string());
        cfg::flightSettings(flight,"flight");
        check(flight["FlightMainParams"]["controller_rate"]==10,"shipped 100 Hz period changed");
        const std::vector<std::pair<std::string,Json>> invalid_settings = {
            {"/FlightMainParams/controller_rate",0}, {"/FlightMainParams/controller_rate",-10},
            {"/FlightMainParams/controller_rate",10.5}, {"/FlightMainParams/controller_rate",1e100},
            {"/FlightMainParams/arm_time",-1}, {"/FlightMainParams/start_time",4},
            {"/FlightMainParams/hover_after_trajectory_time_seconds",-1},
            {"/FlightMainParams/mocap",1}, {"/FlightMainParams/min_thrust_after_arm",1.1},
            {"/FlightMainParams/user_defined_trajectory_file",""},
            {"/MotorFailureParams/motor_id",1.5}, {"/MotorFailureParams/motor_id",9},
            {"/MotorFailureParams/enabled",1}, {"/MotorFailureParams/total_efficiency",1.1},
            {"/MotorFailureParams/failure_time_after_takeoff",-1}};
        for (const auto& item:invalid_settings) {
            Json changed=flight;changed[Json::json_pointer(item.first)]=item.second;
            reject([&]{cfg::flightSettings(changed,"flight");},item.first);
        }
        bad=flight;bad["FlightMainParams"].erase("controller_rate");
        reject([&]{cfg::flightSettings(bad,"missing-flight");},"controller_rate");
        bad=flight;bad.erase("MotorFailureParams");cfg::flightSettings(bad,"optional-section");
        cfg::flightSchedule(10,4,10,24,28,30,"schedule");
        reject([]{cfg::flightSchedule(1e300,4,10,1e300,1e300,1e300,"schedule");},"schedule");
        reject([]{cfg::flightSchedule(10,4,10,24,23,30,"schedule");},"schedule");

        const Json takeoff=cfg::readFile((params/"user_defined_trajectory/takeoff_1meter.json").string());
        const auto t=cfg::trajectory(takeoff,"takeoff");
        cfg::localMissionBoundaries(t,"takeoff");
        check(t.times==takeoff["waypoint_times"].get<std::vector<double>>(),"times changed");
        check(t.coefficients==takeoff["piecewise_polynomial_coefficients"].get<std::vector<std::vector<double>>>(),"coefficients changed");
        for (const Json& times : {Json::array(),Json{0},Json{0,0},Json{0,-1},Json{1,4},Json{0,true}}) {
            bad=takeoff;bad["waypoint_times"]=times;
            reject([&]{cfg::trajectory(bad,"times");},"times/waypoint_times");
        }
        bad=takeoff;bad["piecewise_polynomial_coefficients"].erase(0);
        reject([&]{cfg::trajectory(bad,"rows");},"three rows");
        bad=takeoff;bad["piecewise_polynomial_coefficients"][1].push_back(0);
        reject([&]{cfg::trajectory(bad,"ragged");},"same length");
        bad=takeoff;for(auto& row:bad["piecewise_polynomial_coefficients"])row=Json{0,0,0};
        reject([&]{cfg::trajectory(bad,"degree");},"four coefficients");
        bad=takeoff;bad["piecewise_polynomial_coefficients"][0][0]=true;
        reject([&]{cfg::trajectory(bad,"type");},"not bool");
        bad=takeoff;bad["piecewise_polynomial_coefficients"][0][0]=1e308;
        reject([&]{cfg::trajectory(bad,"overflow");},"overflow");
        // Two otherwise stationary pieces joined with a position, velocity or acceleration jump.
        for (int derivative=0;derivative<3;++derivative) {
            Json piece={{"waypoint_times",{0,1,2}},
                {"piecewise_polynomial_coefficients",Json::array()}};
            for (int row=0;row<6;++row)piece["piecewise_polynomial_coefficients"].push_back(Json{0,0,0,0});
            piece["piecewise_polynomial_coefficients"][3][3-derivative]=1.;
            reject([&]{cfg::trajectory(piece,"jump");},"/boundary/1");
        }
        auto altered=t;altered.coefficients[0].back()=1.;
        reject([&]{cfg::localMissionBoundaries(altered,"start");},"mission/start");
        altered=t;for(auto& x:altered.coefficients[2])x*=2.;
        reject([&]{cfg::localMissionBoundaries(altered,"altitude");},"landing_z");
        altered=t;altered.coefficients[0][6]=0.1;
        reject([&]{cfg::localMissionBoundaries(altered,"velocity");},"derivative/1");

        int structural=0, missions=0, incompatible=0;
        for (const auto& entry:std::filesystem::directory_iterator(params/"user_defined_trajectory")) {
            if(entry.path().extension()!=".json")continue;
            const auto data=cfg::trajectory(cfg::readFile(entry.path().string()),entry.path().string());
            ++structural;
            if(entry.path().filename()=="landing_1meter.json") {
                reject([&]{cfg::localMissionBoundaries(data,"landing-only");},"mission/start");
                ++incompatible;
            } else {cfg::localMissionBoundaries(data,entry.path().string());++missions;}
        }
        std::cout<<"PASS "<<checks<<" assertions; "<<structural<<" trajectory structures; "
                 <<missions<<" local missions; "<<incompatible<<" landing-only file rejected as a full mission.\n";
        return 0;
    } catch(const std::exception& error) {std::cerr<<"FAIL "<<error.what()<<"\n";return 1;}
}
