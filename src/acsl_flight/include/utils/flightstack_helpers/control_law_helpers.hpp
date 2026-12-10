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
 * File:        control_law_helpers.hpp
 * Author:      Giri Mugundan Kumar
 * Date:        December 08, 2026
 * For info:    Andrea L'Afflitto
 *              a.lafflitto@vt.edu
 *
 * Description: Helper functions shared by the control laws of all platforms.
 *
 *              _attitude_commands_::forceToEuler
 *                Converts the commanded translational force into the total thrust and the desired roll and pitch for
 *                the Euler-angle controllers (PID, PID_OMEGA, MRAC_OMEGA, MRAC_OBSERVER). Only the desired yaw is
 *                used, never the measured attitude.
 * 
 *              _attitude_commands_::bodyRateFeedforward
 *                Rotational feedforward torque for the geometric MRAC controllers. Cancels the gyroscopic torque and
 *                adds the torque needed to follow the angular velocity reference model.
 *
 *              _hybrid_mrac_
 *                Direct quaternion MRAC, reference generation, attitude error-transient models,
 *                two-layer position MRAC and continuous-clamping position MRAC.
 *
 * GitHub:    https://github.com/andrealaffly/ACSL-flightstack-winged
 **********************************************************************************************************************/

#ifndef CONTROL_LAW_HELPERS_HPP_
#define CONTROL_LAW_HELPERS_HPP_

#include <Eigen/Dense>                   // Include the Eigen library
#include <Eigen/Geometry>
#include "../adaptive_laws/operators/projection_operator.hpp"
#include <algorithm>
#include <stdexcept>
#include <string>
#include <limits>
#include <cmath>                         // std::atan2, std::hypot, std::isfinite, std::cos, std::sin

namespace _attitude_commands_ {

// Output of forceToEuler: total thrust and the desired roll and pitch angles
struct EulerThrustCommand {
    double thrust;      // Total thrust u1 = ||force||            [N]
    double roll;        // Desired roll angle phi_d              [rad]
    double pitch;       // Desired pitch angle theta_d           [rad]
};

/**
 * @brief Inverts the commanded force into total thrust, desired roll and desired pitch.
 *
 * The thrust acts along -z of the FRD body frame, so the commanded force in the inertial frame I is
 *
 *      force = -T * Rz(yaw_d) * Ry(pitch_d) * Rx(roll_d) * e3
 *
 * Rotating the unit force direction by Rz(-yaw_d) gives h = [h_x, h_y, h_z], and then
 *
 *      roll_d  = atan2( h_y, sqrt(h_x^2 + h_z^2) )
 *      pitch_d = atan2( -h_x, -h_z )
 *
 * Only the desired yaw enters this inversion; the measured attitude does not.
 *
 * Degenerate cases (these avoid division by zero; they do not make a command physically feasible):
 *  - Zero thrust: the force direction is undefined, so the previous roll and pitch are held.
 *  - Purely lateral force: roll is +/- 90 deg and pitch is undefined, so the previous pitch is held.
 *
 * @param force           Commanded translational force in the inertial frame I (mu_tran_I) [N]
 * @param yaw_d           Desired yaw angle [rad]
 * @param previous_roll   Desired roll from the previous step, held when the thrust is zero [rad]
 * @param previous_pitch  Desired pitch from the previous step, held when the thrust is zero or the force is lateral [rad]
 * @return EulerThrustCommand with the total thrust and the desired roll and pitch
 */
inline EulerThrustCommand forceToEuler(const Eigen::Vector3d& force,
                                       double yaw_d,
                                       double previous_roll,
                                       double previous_pitch)
{
    // Total thrust (stableNorm avoids overflow/underflow in the squared terms)
    const double thrust = force.stableNorm();

    // Previous attitude to fall back on (zero if it was never set)
    const double held_roll  = std::isfinite(previous_roll)  ? previous_roll  : 0.0;
    const double held_pitch = std::isfinite(previous_pitch) ? previous_pitch : 0.0;

    // Zero thrust: the force direction is undefined, keep the previous tilt
    if (thrust <= 1.e-9)
    {
        return {thrust, held_roll, held_pitch};
    }

    // Unit force direction rotated by Rz(-yaw_d), i.e. expressed in the desired-heading frame
    const Eigen::Vector3d direction = force / thrust;
    const double c = std::cos(yaw_d);
    const double s = std::sin(yaw_d);
    const double h_x =  c * direction.x() + s * direction.y();
    const double h_y = -s * direction.x() + c * direction.y();
    const double h_z =  direction.z();

    // Compute the desired roll (hypot avoids sqrt(1 - r1^2) turning into NaN from roundoff near |r1| = 1)
    const double h_xz = std::hypot(h_x, h_z);
    const double roll = std::atan2(h_y, h_xz);

    // Compute the desired pitch (undefined for a purely lateral force, keep the previous pitch)
    const double pitch = (h_xz > 1.e-12) ? std::atan2(-h_x, -h_z) : held_pitch;

    return {thrust, roll, pitch};
}

/**
 * @brief Rotational feedforward torque for the geometric controllers.
 * 
 * Rigid-body rotational dynamics in the FRD body frame:
 * 
 *      J * omega_dot + omega x (J * omega) = tau
 * 
 * The angular velocity error is omega_e = omega - omega_ref. Cancelling the dynamics with
 * 
 *      tau_ff = omega x (J * omega) + J * omega_ref_dot
 * 
 * and adding the baseline J * (-Kp * Xi_e - Kd * omega_e) gives, for nominal inertia,
 * 
 *      omega_e_dot = -Kp * Xi_e - Kd * omega_e
 * 
 * @param inertia        Inertia matrix J in the body frame [kg m^2]
 * @param omega          Measured angular velocity in the body frame [rad/s]
 * @param omega_ref_dot  Time derivative of the angular velocity reference model, body frame [rad/s^2]
 * @return Feedforward torque in the body frame [N m]
 */
inline Eigen::Vector3d bodyRateFeedforward(const Eigen::Matrix3d& inertia,
                                           const Eigen::Vector3d& omega,
                                           const Eigen::Vector3d& omega_ref_dot)
{
    return omega.cross(inertia * omega) + inertia * omega_ref_dot;
}

}   // namespace _attitude_commands_

namespace _hybrid_mrac_ {

// Direct attitude MRAC and translational MRAC kernels use fixed-size Eigen objects.
// Attitudes map body axes into inertial axes; angular rates use the associated body frame.
// N is the platform regressor size. The first five attitude entries represent inertia coupling.
template<int N> struct Parameters {
    static_assert(N >= 5, "The full-inertia regressor needs five entries");
    Eigen::Matrix3d D_m=Eigen::Matrix3d::Zero(), D_s=Eigen::Matrix3d::Zero();
    Eigen::Matrix3d Gamma_s=Eigen::Matrix3d::Zero(), Gamma_r=Eigen::Matrix3d::Zero();
    Eigen::Matrix<double,N,N> Gamma_Theta=Eigen::Matrix<double,N,N>::Zero();
    Eigen::Matrix3d J_0=Eigen::Matrix3d::Zero(); // Fixed nominal inertia, never an estimated state.
    // Reference/tracking stiffness, composite-error rate gain, and branch hysteresis widths.
    double k_m=0.0, k=0.0, lambda=0.0, delta_m=0.0, delta=0.0;
    bool two_layer=false, variable_structure_outer=false;
};

template<int N> struct State {
    // Reference-model attitude and its body angular velocity in rad/s.
    Eigen::Quaterniond q_m=Eigen::Quaterniond::Identity();
    Eigen::Vector3d omega_m=Eigen::Vector3d::Zero();
    // Independent direct gains: torque = K_s^T s + K_r^T r - Theta^T phi - known_moment.
    Eigen::Matrix3d K_s=Eigen::Matrix3d::Zero(), K_r=Eigen::Matrix3d::Zero();
    Eigen::Matrix<double,N,3> Theta=Eigen::Matrix<double,N,3>::Zero();
    Eigen::Quaterniond previous_error=Eigen::Quaterniond::Identity();
    Eigen::Quaterniond previous_reference_error=Eigen::Quaterniond::Identity();
    // Two-layer relative attitude Q_t and relative rate; the target attitude is R_m Q_t.
    Eigen::Quaterniond q_t=Eigen::Quaterniond::Identity();
    Eigen::Vector3d e_t=Eigen::Vector3d::Zero();
    // Tracking, reference and transient branch signs; previous errors retain quaternion lifts.
    int h=1, h_m=1, h_t=1;
    bool initialized=false;
};

template<int N> struct Output {
    // Errors compare plant/target and reference/command; all torque outputs are body-frame N m.
    Eigen::Quaterniond q_error=Eigen::Quaterniond::Identity();
    Eigen::Quaterniond q_reference_error=Eigen::Quaterniond::Identity();
    Eigen::Quaterniond q_target=Eigen::Quaterniond::Identity();
    Eigen::Vector3d e_omega=Eigen::Vector3d::Zero(), e_m=Eigen::Vector3d::Zero();
    Eigen::Vector3d s=Eigen::Vector3d::Zero(), r=Eigen::Vector3d::Zero();
    Eigen::Vector3d a_m=Eigen::Vector3d::Zero(), target_omega=Eigen::Vector3d::Zero();
    Eigen::Vector3d target_alpha=Eigen::Vector3d::Zero();
    Eigen::Vector3d s_t=Eigen::Vector3d::Zero(), e_t_dot=Eigen::Vector3d::Zero();
    Eigen::Vector3d torque=Eigen::Vector3d::Zero(), nominal_torque=Eigen::Vector3d::Zero();
    Eigen::Matrix3d K_s_dot=Eigen::Matrix3d::Zero(), K_r_dot=Eigen::Matrix3d::Zero();
    Eigen::Matrix<double,N,3> Theta_dot=Eigen::Matrix<double,N,3>::Zero();
    Eigen::Matrix<double,N,1> phi=Eigen::Matrix<double,N,1>::Zero();
    // Rate-dependent branch functions and continuous/jump storage diagnostics.
    double g=0.0, g_t=0.0, state_storage=0.0, reference_storage=0.0, transient_storage=0.0;
    double jump_storage_change=0.0, reference_jump_storage_change=0.0, transient_jump_storage_change=0.0;
    bool jumped=false, reference_jumped=false, transient_jumped=false, two_layer=false, variable_structure_outer=false;
};

// W^T phi(w) = -w cross (J w), with phi ordered as in gyroscopicRegressor.
inline Eigen::Matrix<double,5,3> gyroscopicCoefficients(const Eigen::Matrix3d& J)
{
    Eigen::Matrix<double,5,3> W;
    W << 0.0,J(0,2),-J(0,1), -J(1,2),0.0,J(0,1),
        -J(0,2),J(1,2),J(0,0)-J(1,1), J(0,1),J(2,2)-J(0,0),-J(1,2),
         J(1,1)-J(2,2),-J(0,1),J(0,2);
    return W;
}

// Independent quadratic body-rate terms for a full symmetric inertia matrix.
inline Eigen::Matrix<double,5,1> gyroscopicRegressor(const Eigen::Vector3d& w)
{
    Eigen::Matrix<double,5,1> phi;
    phi << w.x()*w.x()-w.z()*w.z(), w.y()*w.y()-w.z()*w.z(), w.x()*w.y(), w.x()*w.z(), w.y()*w.z();
    return phi;
}

// Keep the quaternion representation closest to the previous sample; branch selection is separate.
inline Eigen::Quaterniond continuousLift(const Eigen::Matrix3d& R, const Eigen::Quaterniond& previous)
{
    Eigen::Quaterniond q(R); q.normalize();
    if(q.coeffs().dot(previous.coeffs())<0.0) q.coeffs()*=-1.0;
    return q;
}

// Unit quaternion exponential for a rotation vector in radians; the sinc series covers zero.
inline Eigen::Quaterniond rotationIncrement(const Eigen::Vector3d& vector)
{
    const Eigen::Vector3d half=0.5*vector;
    const double a=half.norm();
    const double scale=a<1.e-8 ? 1.0-a*a/6.0 : std::sin(a)/a;
    return Eigen::Quaterniond(std::cos(a),scale*half.x(),scale*half.y(),scale*half.z());
}

// Evaluate torque and held derivatives without advancing continuous states.
// R, omega describe the plant; R_d, omega_d, alpha_d describe the generated command.
// The supplied known moment and returned torque are in the plant body frame.
template<int N>
inline Output<N> evaluate(const Parameters<N>& p, State<N>& state,
                          const Eigen::Matrix3d& R, const Eigen::Vector3d& omega,
                          const Eigen::Matrix3d& R_d, const Eigen::Vector3d& omega_d,
                          const Eigen::Vector3d& alpha_d, const Eigen::Matrix<double,N,1>& phi,
                          const Eigen::Vector3d& known_moment)
{
    if(!state.initialized) {
        // The error-transient model captures the initial plant/reference mismatch.
        state.q_m=Eigen::Quaterniond(p.two_layer ? R_d : R).normalized();
        state.omega_m=p.two_layer ? omega_d : omega;
        state.K_s=-p.D_s*p.J_0; state.K_r=p.J_0; state.Theta.setZero();
        state.Theta.template topRows<5>()=gyroscopicCoefficients(p.J_0);
        state.previous_reference_error=Eigen::Quaterniond(R_d.transpose()*state.q_m.toRotationMatrix()).normalized();
        state.previous_error=Eigen::Quaterniond::Identity();
        state.h=1; state.h_m=state.previous_reference_error.w()<0.0 ? -1 : 1;
        if(p.two_layer) {
            const Eigen::Matrix3d Q_t=R_d.transpose()*R;
            state.q_t=Eigen::Quaterniond(Q_t).normalized();
            state.e_t=omega-Q_t.transpose()*omega_d;
            state.h_t=state.q_t.w()<0.0 ? -1 : 1;
        }
        state.initialized=true;
    }
    Output<N> out; out.phi=phi; out.two_layer=p.two_layer; out.variable_structure_outer=p.variable_structure_outer;
    const Eigen::Matrix3d R_m=state.q_m.toRotationMatrix();
    // Q_m transports the reference frame into the command frame.
    const Eigen::Matrix3d Q_m=R_d.transpose()*R_m;
    out.q_reference_error=continuousLift(Q_m,state.previous_reference_error);
    state.previous_reference_error=out.q_reference_error;
    if(state.h_m*out.q_reference_error.w()<=-p.delta_m) {
        out.reference_jump_storage_change=4.0*p.k_m*state.h_m*out.q_reference_error.w();
        state.h_m=out.q_reference_error.w()<0.0 ? -1 : 1;
        out.reference_jumped=true;
    }
    // Transport command derivatives into the reference frame before forming rate errors.
    const Eigen::Vector3d nu_m=Q_m.transpose()*omega_d;
    out.e_m=state.omega_m-nu_m;
    out.a_m=Q_m.transpose()*alpha_d-state.omega_m.cross(nu_m)-p.D_m*out.e_m
            -p.k_m*state.h_m*out.q_reference_error.vec();
    out.reference_storage=2.0*p.k_m*(1.0-state.h_m*out.q_reference_error.w())+0.5*out.e_m.squaredNorm();

    out.q_target=state.q_m; out.target_omega=state.omega_m; out.target_alpha=out.a_m;
    if(p.two_layer) {
        // This autonomous model evolves on SO(3); its physical states do not jump.
        out.g_t=state.q_t.w()-p.lambda/(2.0*p.k)*state.e_t.dot(state.q_t.vec());
        if(state.h_t*out.g_t<=-p.delta) {
            out.transient_jump_storage_change=4.0*p.k*state.h_t*out.g_t;
            state.h_t=out.g_t<0.0 ? -1 : 1;
            out.transient_jumped=true;
        }
        out.s_t=state.e_t+p.lambda*state.h_t*state.q_t.vec();
        const Eigen::Vector3d eps_t_dot=0.5*(state.q_t.w()*state.e_t+state.q_t.vec().cross(state.e_t));
        out.e_t_dot=-p.D_s*out.s_t-p.k*state.h_t*state.q_t.vec()-p.lambda*state.h_t*eps_t_dot;
        out.transient_storage=2.0*p.k*(1.0-state.h_t*state.q_t.w())+0.5*out.s_t.squaredNorm();
        // Compose the transient with the reference and include the moving-frame derivative.
        const Eigen::Matrix3d Q_t=state.q_t.toRotationMatrix();
        const Eigen::Vector3d nu_t=Q_t.transpose()*state.omega_m;
        out.q_target=(state.q_m*state.q_t).normalized();
        out.target_omega=nu_t+state.e_t;
        out.target_alpha=Q_t.transpose()*out.a_m-state.e_t.cross(nu_t)+out.e_t_dot;
    }

    const Eigen::Matrix3d Q=out.q_target.toRotationMatrix().transpose()*R;
    out.q_error=continuousLift(Q,state.previous_error); state.previous_error=out.q_error;
    const Eigen::Vector3d nu=Q.transpose()*out.target_omega;
    out.e_omega=omega-nu;
    // This rate-dependent jump function makes the composite-error storage nonincreasing.
    out.g=out.q_error.w()-p.lambda/(2.0*p.k)*out.e_omega.dot(out.q_error.vec());
    if(state.h*out.g<=-p.delta) {
        out.jump_storage_change=4.0*p.k*state.h*out.g;
        state.h=out.g<0.0 ? -1 : 1; out.jumped=true;
    }
    // s is the composite attitude/rate error; r includes frame transport and quaternion kinematics.
    out.s=out.e_omega+p.lambda*state.h*out.q_error.vec();
    const Eigen::Vector3d eps_dot=0.5*(out.q_error.w()*out.e_omega+out.q_error.vec().cross(out.e_omega));
    out.r=Q.transpose()*out.target_alpha-omega.cross(nu)-p.lambda*state.h*eps_dot-p.k*state.h*out.q_error.vec();
    out.torque=state.K_s.transpose()*out.s+state.K_r.transpose()*out.r-state.Theta.transpose()*phi-known_moment;
    out.nominal_torque=p.J_0*(-p.D_s*out.s+out.r)+omega.cross(p.J_0*omega)-known_moment;
    // Direct matrix-gain updates cancel the matching terms; no inertia identification is used.
    out.K_s_dot=-p.Gamma_s*out.s*out.s.transpose();
    out.K_r_dot=-p.Gamma_r*out.r*out.s.transpose();
    out.Theta_dot=p.Gamma_Theta*phi*out.s.transpose();
    out.state_storage=2.0*p.k*(1.0-state.h*out.q_error.w())+0.5*out.s.squaredNorm();
    return out;
}

// Advance the preceding sample's held derivatives once; quaternion increments use midpoint rates.
template<int N> inline void advance(State<N>& state,const Output<N>& out,double dt)
{
    state.q_m=(state.q_m*rotationIncrement(dt*(state.omega_m+0.5*dt*out.a_m))).normalized();
    state.omega_m+=dt*out.a_m;
    if(out.two_layer) {
        state.q_t=(state.q_t*rotationIncrement(dt*(state.e_t+0.5*dt*out.e_t_dot))).normalized();
        state.e_t+=dt*out.e_t_dot;
    }
    state.K_s+=dt*out.K_s_dot; state.K_r+=dt*out.K_r_dot; state.Theta+=dt*out.Theta_dot;
}

// Parameter validation runs during construction, before the control timer starts.
template<class Json> inline double positiveNumber(const Json& value,const char* name)
{
    if(!value.is_number()) throw std::invalid_argument(std::string("MRAC: supply ")+name);
    const double v=value.template get<double>();
    if(!std::isfinite(v)||v<=0.0) throw std::invalid_argument(std::string("MRAC: positive finite ")+name+" required");
    return v;
}
// Read a full SPD gain matrix; Eigen's Cholesky factorization checks positive definiteness.
template<int N,class Json> inline Eigen::Matrix<double,N,N> positiveMatrix(const Json& value,const char* name)
{
    if(!value.is_array()||value.size()!=N) throw std::invalid_argument(std::string("MRAC: wrong matrix size for ")+name);
    Eigen::Matrix<double,N,N> matrix;
    for(int i=0;i<N;++i) {
        if(!value.at(i).is_array()||value.at(i).size()!=N) throw std::invalid_argument(std::string("MRAC: wrong row size for ")+name);
        for(int j=0;j<N;++j) {
            if(!value.at(i).at(j).is_number()) throw std::invalid_argument(std::string("MRAC: numeric entries required for ")+name);
            matrix(i,j)=value.at(i).at(j).template get<double>();
        }
    }
    if(!matrix.allFinite()||!matrix.isApprox(matrix.transpose(),1.e-12)
       ||Eigen::LLT<Eigen::Matrix<double,N,N>>(matrix).info()!=Eigen::Success)
        throw std::invalid_argument(std::string("MRAC: symmetric positive definite ")+name+" required");
    return matrix;
}
// Three JSON entries specify independent diagonal axis gains.
template<class Json> inline Eigen::Matrix3d positiveDiagonal(const Json& value,const char* name)
{
    if(!value.is_array()||value.size()!=3) throw std::invalid_argument(std::string("MRAC: three diagonal entries required for ")+name);
    Eigen::Matrix3d matrix=Eigen::Matrix3d::Zero();
    for(int i=0;i<3;++i) matrix(i,i)=positiveNumber(value.at(i),name);
    return matrix;
}
// Validate attitude gains and fixed nominal inertia once during controller construction.
template<int N,class Json> inline Parameters<N> readParameters(const Json& j,const Eigen::Matrix3d& J_0)
{
    Parameters<N> p;
    p.D_m=positiveDiagonal(j.at("reference_damping"),"reference_damping");
    p.D_s=positiveDiagonal(j.at("tracking_damping"),"tracking_damping");
    p.k_m=positiveNumber(j.at("reference_stiffness"),"reference_stiffness");
    p.k=positiveNumber(j.at("tracking_stiffness"),"tracking_stiffness");
    p.lambda=positiveNumber(j.at("attitude_rate_gain"),"attitude_rate_gain");
    p.delta_m=positiveNumber(j.at("reference_hysteresis"),"reference_hysteresis");
    p.delta=positiveNumber(j.at("tracking_hysteresis"),"tracking_hysteresis");
    if(p.delta_m>=1.0||p.delta>=1.0) throw std::invalid_argument("HYBRID_ROTATIONAL: hysteresis widths must be less than one");
    p.Gamma_s=positiveMatrix<3>(j.at("Gamma_s"),"Gamma_s");
    p.Gamma_r=positiveMatrix<3>(j.at("Gamma_r"),"Gamma_r");
    p.Gamma_Theta=positiveMatrix<N>(j.at("Gamma_Theta"),"Gamma_Theta");
    if(!J_0.allFinite()||!J_0.isApprox(J_0.transpose(),1.e-12)||Eigen::LLT<Eigen::Matrix3d>(J_0).info()!=Eigen::Success)
        throw std::invalid_argument("HYBRID_ROTATIONAL: nominal inertia must be symmetric positive definite");
    p.J_0=J_0; return p;
}
// Select one architecture at startup; the dedicated two-layer entry overrides the selector.
template<int N,class Json> inline Parameters<N> readControllerParameters(const Json& root,const Eigen::Matrix3d& J_0,bool force_two_layer=false)
{
    const std::string variant=root.value("MRAC_VARIANT",std::string("single_layer"));
    if(variant!="single_layer"&&variant!="two_layer"&&variant!="theorem_10_2")
        throw std::invalid_argument("MRAC_VARIANT must be single_layer, two_layer or theorem_10_2");
    const bool two=force_two_layer||variant=="two_layer";
    Parameters<N> p=readParameters<N>(root.at(two ? "HYBRID_ROTATIONAL_2L" : "HYBRID_ROTATIONAL"),J_0);
    p.two_layer=two; p.variable_structure_outer=!two&&variant=="theorem_10_2"; return p;
}


// Classical two-layer direct MRAC for a scalar-mass translational plant.
// State order is [inertial position (m); inertial velocity (m/s)]; N is the force regressor size.
template<int N> struct TranslationParameters {
    Eigen::Matrix3d K_p_m=Eigen::Matrix3d::Zero(), K_d_m=Eigen::Matrix3d::Zero();
    Eigen::Matrix3d K_p_t=Eigen::Matrix3d::Zero(), K_d_t=Eigen::Matrix3d::Zero();
    Eigen::Matrix<double,6,6> A_m=Eigen::Matrix<double,6,6>::Zero(), A_t=Eigen::Matrix<double,6,6>::Zero();
    Eigen::Matrix<double,6,6> P=Eigen::Matrix<double,6,6>::Zero(); // A_t^T P + P A_t = -Q.
    Eigen::Matrix<double,6,6> Gamma_x=Eigen::Matrix<double,6,6>::Zero(), Gamma_g=Eigen::Matrix<double,6,6>::Zero();
    Eigen::Matrix3d Gamma_r=Eigen::Matrix3d::Zero();
    Eigen::Matrix<double,N,N> Gamma_Theta=Eigen::Matrix<double,N,N>::Zero();
    double mass_0=0.0;
};

template<int N> struct TranslationState {
    // x_m is the reference state; e_t is the autonomous error transient, initialized to x - x_m.
    Eigen::Matrix<double,6,1> x_m=Eigen::Matrix<double,6,1>::Zero(), e_t=Eigen::Matrix<double,6,1>::Zero();
    // K_x acts on the plant state; K_g is the independent gain multiplying the first-layer error.
    Eigen::Matrix<double,6,3> K_x=Eigen::Matrix<double,6,3>::Zero(), K_g=Eigen::Matrix<double,6,3>::Zero();
    Eigen::Matrix3d K_r=Eigen::Matrix3d::Zero();
    Eigen::Matrix<double,N,3> Theta=Eigen::Matrix<double,N,3>::Zero();
    bool initialized=false;
};

template<int N> struct TranslationOutput {
    Eigen::Matrix<double,6,1> x_m_dot=Eigen::Matrix<double,6,1>::Zero(), e_t_dot=Eigen::Matrix<double,6,1>::Zero();
    // e = x - x_m; epsilon = e - e_t drives adaptation, with multiplier B_0^T P epsilon.
    Eigen::Matrix<double,6,1> e=Eigen::Matrix<double,6,1>::Zero(), epsilon=Eigen::Matrix<double,6,1>::Zero();
    Eigen::Vector3d r=Eigen::Vector3d::Zero(), multiplier=Eigen::Vector3d::Zero();
    Eigen::Vector3d force=Eigen::Vector3d::Zero(), nominal_force=Eigen::Vector3d::Zero();
    Eigen::Matrix<double,6,3> K_x_dot=Eigen::Matrix<double,6,3>::Zero(), K_g_dot=Eigen::Matrix<double,6,3>::Zero();
    Eigen::Matrix3d K_r_dot=Eigen::Matrix3d::Zero();
    Eigen::Matrix<double,N,3> Theta_dot=Eigen::Matrix<double,N,3>::Zero();
    Eigen::Matrix<double,N,1> phi=Eigen::Matrix<double,N,1>::Zero();
    double error_storage=0.0, transient_storage=0.0;
};

// Build the diagonal-axis reference/transient models and their analytic Lyapunov solution.
template<int N,class Json>
inline TranslationParameters<N> readTranslationParameters(const Json& j,double mass_0)
{
    TranslationParameters<N> p;
    p.K_p_m=positiveDiagonal(j.at("reference_position_gain"),"reference_position_gain");
    p.K_d_m=positiveDiagonal(j.at("reference_velocity_gain"),"reference_velocity_gain");
    p.K_p_t=positiveDiagonal(j.at("transient_position_gain"),"transient_position_gain");
    p.K_d_t=positiveDiagonal(j.at("transient_velocity_gain"),"transient_velocity_gain");
    const Eigen::Matrix3d Q_p=positiveDiagonal(j.at("position_error_weight"),"position_error_weight");
    const Eigen::Matrix3d Q_v=positiveDiagonal(j.at("velocity_error_weight"),"velocity_error_weight");
    p.Gamma_x=positiveMatrix<6>(j.at("Gamma_x"),"Gamma_x");
    p.Gamma_r=positiveMatrix<3>(j.at("Gamma_r"),"Gamma_r");
    p.Gamma_g=positiveMatrix<6>(j.at("Gamma_g"),"Gamma_g");
    p.Gamma_Theta=positiveMatrix<N>(j.at("Gamma_Theta"),"Gamma_Theta");
    if(!std::isfinite(mass_0)||mass_0<=0.0) throw std::invalid_argument("TWO_LAYER_TRANSLATIONAL: positive finite nominal mass required");
    p.mass_0=mass_0;
    p.A_m.template topRightCorner<3,3>().setIdentity();
    p.A_m.template bottomLeftCorner<3,3>()=-p.K_p_m;
    p.A_m.template bottomRightCorner<3,3>()=-p.K_d_m;
    p.A_t.template topRightCorner<3,3>().setIdentity();
    p.A_t.template bottomLeftCorner<3,3>()=-p.K_p_t;
    p.A_t.template bottomRightCorner<3,3>()=-p.K_d_t;
    // Each independent position/velocity axis contributes a 2-by-2 block of P.
    for(int i=0;i<3;++i) {
        const double kp=p.K_p_t(i,i), kd=p.K_d_t(i,i);
        const double p12=Q_p(i,i)/(2.0*kp), p22=(p12+0.5*Q_v(i,i))/kd;
        p.P(i,i)=kd*p12+kp*p22; p.P(i,i+3)=p.P(i+3,i)=p12; p.P(i+3,i+3)=p22;
        // Both held-derivative reference models must be Schur at the fixed 100 Hz rate.
        for(int model=0;model<2;++model) {
            const double a=model==0 ? p.K_p_m(i,i) : kp;
            const double b=model==0 ? p.K_d_m(i,i) : kd;
            if(!(b>0.01*a && 4.0-0.02*b+0.0001*a>0.0))
                throw std::invalid_argument("TWO_LAYER_TRANSLATIONAL: reference/transient model unstable at 100 Hz");
        }
    }
    if(!p.P.allFinite() || Eigen::LLT<Eigen::Matrix<double,6,6>>(p.P).info()!=Eigen::Success)
        throw std::invalid_argument("TWO_LAYER_TRANSLATIONAL: invalid Lyapunov matrix");
    return p;
}

// Return inertial force in N and held derivatives. Gravity is an inertial acceleration.
// uncertainty_frame maps the coefficient frame (body or wind) into the inertial frame;
// known_force is already inertial. Theta is stored in that coefficient frame.
template<int N>
inline TranslationOutput<N> evaluateTranslation(const TranslationParameters<N>& p,TranslationState<N>& state,
            const Eigen::Matrix<double,6,1>& x,const Eigen::Vector3d& position_d,
            const Eigen::Vector3d& velocity_d,const Eigen::Vector3d& acceleration_d,
            const Eigen::Vector3d& gravity,const Eigen::Matrix3d& uncertainty_frame,
            const Eigen::Matrix<double,N,1>& phi,const Eigen::Vector3d& known_force)
{
    if(!state.initialized) {
        state.x_m << position_d,velocity_d; state.e_t=x-state.x_m;
        state.K_x.template topRows<3>()=-p.mass_0*p.K_p_m;
        state.K_x.template bottomRows<3>()=-p.mass_0*p.K_d_m;
        state.K_r=p.mass_0*Eigen::Matrix3d::Identity();
        state.K_g.template topRows<3>()=p.mass_0*(p.K_p_m-p.K_p_t);
        state.K_g.template bottomRows<3>()=p.mass_0*(p.K_d_m-p.K_d_t);
        state.Theta.setZero(); state.initialized=true;
    }
    TranslationOutput<N> out; out.phi=phi;
    const Eigen::Vector3d command=p.K_p_m*position_d+p.K_d_m*velocity_d+acceleration_d;
    out.r=command-gravity;
    out.x_m_dot=p.A_m*state.x_m; out.x_m_dot.template tail<3>()+=command;
    out.e_t_dot=p.A_t*state.e_t; out.e=x-state.x_m; out.epsilon=out.e-state.e_t;
    out.multiplier=p.P.template bottomRows<3>()*out.epsilon;
    out.force=state.K_x.transpose()*x+state.K_r.transpose()*out.r+state.K_g.transpose()*out.e
              -uncertainty_frame*state.Theta.transpose()*phi-known_force;
    out.nominal_force=p.mass_0*(out.x_m_dot.template tail<3>()-p.K_p_t*out.e.template head<3>()
                               -p.K_d_t*out.e.template tail<3>()-gravity)-known_force;
    // The uncertainty-frame factor appears in both force compensation and its adaptive update.
    out.K_x_dot=-p.Gamma_x*x*out.multiplier.transpose();
    out.K_r_dot=-p.Gamma_r*out.r*out.multiplier.transpose();
    out.K_g_dot=-p.Gamma_g*out.e*out.multiplier.transpose();
    out.Theta_dot=p.Gamma_Theta*phi*out.multiplier.transpose()*uncertainty_frame;
    out.error_storage=out.epsilon.dot(p.P*out.epsilon);
    out.transient_storage=state.e_t.dot(p.P*state.e_t);
    return out;
}

// Advance the previous sample's reference, transient and direct gains with held derivatives.
template<int N> inline void advanceTranslation(TranslationState<N>& state,const TranslationOutput<N>& out,double dt)
{
    state.x_m+=dt*out.x_m_dot; state.e_t+=dt*out.e_t_dot;
    state.K_x+=dt*out.K_x_dot; state.K_r+=dt*out.K_r_dot;
    state.K_g+=dt*out.K_g_dot; state.Theta+=dt*out.Theta_dot;
}

// Continuous-clamping MRAC for the scalar-mass outer loop.
// Continuous-clamping outer MRAC: stack K_x (6 rows), K_r (3 rows), then Theta (N rows).
template<int N> struct VSTranslationParameters {
    static constexpr int Rows=9+N;
    Eigen::Matrix3d K_p=Eigen::Matrix3d::Zero(), K_d=Eigen::Matrix3d::Zero();
    Eigen::Matrix<double,6,6> A_m=Eigen::Matrix<double,6,6>::Zero(), P=Eigen::Matrix<double,6,6>::Zero();
    Eigen::Matrix<double,Rows,Rows> Gamma=Eigen::Matrix<double,Rows,Rows>::Zero();
    Eigen::Matrix<double,Rows,3> center=Eigen::Matrix<double,Rows,3>::Zero();
    Eigen::Vector3d inner_squared=Eigen::Vector3d::Zero(), shell_squared=Eigen::Vector3d::Zero();
    // One projector object per gain column; each object's matrix algebra is implemented in Eigen.
    _projection_operator_::_ball_::DiscreteProjection<Rows> step_projection[3];
    double mass_0=0.0, mass_min=0.0, mass_max=0.0, xi_bar=0.0, lambda_lower=0.0, delta_in=0.0, delta=0.0;
};

template<int N> struct VSTranslationState {
    Eigen::Matrix<double,6,1> x_m=Eigen::Matrix<double,6,1>::Zero();
    Eigen::Matrix<double,9+N,3> K=Eigen::Matrix<double,9+N,3>::Zero(); // Direct gains, not physical estimates.
    Eigen::Vector3d step_projected=Eigen::Vector3d::Zero();
    bool initialized=false;
};

template<int N> struct VSTranslationOutput {
    Eigen::Matrix<double,6,1> x_m_dot=Eigen::Matrix<double,6,1>::Zero(), e=Eigen::Matrix<double,6,1>::Zero();
    // s = B_0^T P e; psi is the inertial clamping force in N.
    Eigen::Vector3d r=Eigen::Vector3d::Zero(), s=Eigen::Vector3d::Zero(), psi=Eigen::Vector3d::Zero();
    Eigen::Vector3d force=Eigen::Vector3d::Zero(), nominal_force=Eigen::Vector3d::Zero();
    Eigen::Vector3d projection_h=Eigen::Vector3d::Zero(), projected=Eigen::Vector3d::Zero();
    Eigen::Matrix<double,9+N,3> K_dot=Eigen::Matrix<double,9+N,3>::Zero();
    Eigen::Matrix<double,N,1> phi=Eigen::Matrix<double,N,1>::Zero();
    double clamp=0.0, error_storage=0.0;
};

// Bounds may be zero, unlike strictly positive gains and widths.
template<class Json> inline double nonnegativeNumber(const Json& value,const char* name)
{
    if(!value.is_number()) throw std::invalid_argument(std::string("MRAC: numeric value required for ")+name);
    const double x=value.template get<double>();
    if(!std::isfinite(x)||x<0.0) throw std::invalid_argument(std::string("MRAC: finite nonnegative ")+name+" required");
    return x;
}

// Validate declared uncertainty bounds and construct the weighted projection sets at startup.
template<int N,class Json>
inline VSTranslationParameters<N> readVSTranslationParameters(const Json& j,double mass_0)
{
    VSTranslationParameters<N> p;
    p.K_p=positiveDiagonal(j.at("reference_position_gain"),"reference_position_gain");
    p.K_d=positiveDiagonal(j.at("reference_velocity_gain"),"reference_velocity_gain");
    const Eigen::Matrix3d Q_p=positiveDiagonal(j.at("position_error_weight"),"position_error_weight");
    const Eigen::Matrix3d Q_v=positiveDiagonal(j.at("velocity_error_weight"),"velocity_error_weight");
    p.Gamma.template topLeftCorner<6,6>()=positiveMatrix<6>(j.at("Gamma_x"),"Gamma_x");
    p.Gamma.template block<3,3>(6,6)=positiveMatrix<3>(j.at("Gamma_r"),"Gamma_r");
    p.Gamma.template bottomRightCorner<N,N>()=positiveMatrix<N>(j.at("Gamma_Theta"),"Gamma_Theta");
    p.mass_min=positiveNumber(j.at("mass_min"),"mass_min");
    p.mass_max=positiveNumber(j.at("mass_max"),"mass_max");
    if(!std::isfinite(mass_0)||mass_0<p.mass_min||mass_0>p.mass_max)
        throw std::invalid_argument("VS_TRANSLATIONAL: nominal mass must lie in the declared positive mass interval");
    p.mass_0=mass_0; p.lambda_lower=1.0/p.mass_max;
    p.xi_bar=nonnegativeNumber(j.at("residual_acceleration_bound"),"residual_acceleration_bound");
    p.delta_in=positiveNumber(j.at("clamp_inner_width"),"clamp_inner_width");
    p.delta=positiveNumber(j.at("clamp_outer_width"),"clamp_outer_width");
    if(p.delta_in>=p.delta || !std::isfinite(1.0/p.delta_in) || !std::isfinite(p.xi_bar/p.lambda_lower/p.delta_in))
        throw std::invalid_argument("VS_TRANSLATIONAL: require resolvable 0 < inner clamp width < outer clamp width");
    const Eigen::Vector3d inner=positiveDiagonal(j.at("projection_inner_radius"),"projection_inner_radius").diagonal();
    const Eigen::Vector3d outer=positiveDiagonal(j.at("projection_outer_radius"),"projection_outer_radius").diagonal();
    const auto& bounds=j.at("force_coefficient_column_bounds");
    if(!bounds.is_array()||bounds.size()!=3)
        throw std::invalid_argument("VS_TRANSLATIONAL: three force coefficient column bounds required");
    p.center.template topRows<3>()=-mass_0*p.K_p;
    p.center.template block<3,3>(3,0)=-mass_0*p.K_d;
    p.center.template block<3,3>(6,0)=mass_0*Eigen::Matrix3d::Identity();
    p.A_m.template topRightCorner<3,3>().setIdentity();
    p.A_m.template bottomLeftCorner<3,3>()=-p.K_p;
    p.A_m.template bottomRightCorner<3,3>()=-p.K_d;
    const double mass_error=std::max(mass_0-p.mass_min,p.mass_max-mass_0);
    for(int i=0;i<3;++i) {
        const double kp=p.K_p(i,i), kd=p.K_d(i,i);
        if(!(kd>0.01*kp && 4.0-0.02*kd+0.0001*kp>0.0))
            throw std::invalid_argument("VS_TRANSLATIONAL: reference model unstable at 100 Hz");
        const double p12=Q_p(i,i)/(2.0*kp), p22=(p12+0.5*Q_v(i,i))/kd;
        p.P(i,i)=kd*p12+kp*p22; p.P(i,i+3)=p.P(i+3,i)=p12; p.P(i+3,i+3)=p22;
        const double force_bound=nonnegativeNumber(bounds.at(i),"force_coefficient_column_bounds");
        // Squared distance from the nominal column bounds all declared ideal matching gains.
        const double ideal_bound=mass_error*mass_error*(kp*kp+kd*kd+1.0)+force_bound*force_bound;
        p.inner_squared(i)=inner(i)*inner(i); p.shell_squared(i)=outer(i)*outer(i)-p.inner_squared(i);
        if(!(outer(i)>inner(i))||!std::isfinite(ideal_bound)||!std::isfinite(p.inner_squared(i))
           ||ideal_bound>p.inner_squared(i))
            throw std::invalid_argument("VS_TRANSLATIONAL: projection inner set must contain the declared ideal gains");
        p.step_projection[i].initialize(p.Gamma,p.inner_squared(i),p.shell_squared(i));
    }
    if(!p.center.allFinite()||!p.P.allFinite()||Eigen::LLT<Eigen::Matrix<double,6,6>>(p.P).info()!=Eigen::Success)
        throw std::invalid_argument("VS_TRANSLATIONAL: invalid nominal gains or Lyapunov matrix");
    return p;
}

// Use the same inertial/uncertainty-frame convention as evaluateTranslation, without a transient.
// xi_bar must include generator, attitude-tracking and other unmodeled acceleration residuals.
template<int N>
inline VSTranslationOutput<N> evaluateVSTranslation(const VSTranslationParameters<N>& p,VSTranslationState<N>& state,
            const Eigen::Matrix<double,6,1>& x,const Eigen::Vector3d& position_d,
            const Eigen::Vector3d& velocity_d,const Eigen::Vector3d& acceleration_d,
            const Eigen::Vector3d& gravity,const Eigen::Matrix3d& uncertainty_frame,
            const Eigen::Matrix<double,N,1>& phi,const Eigen::Vector3d& known_force)
{
    if(!state.initialized) {
        state.x_m << position_d,velocity_d; state.K=p.center; state.initialized=true;
    }
    VSTranslationOutput<N> out; out.phi=phi;
    const Eigen::Vector3d command=p.K_p*position_d+p.K_d*velocity_d+acceleration_d;
    out.r=command-gravity;
    out.x_m_dot=p.A_m*state.x_m; out.x_m_dot.template tail<3>()+=command;
    out.e=x-state.x_m;
    const Eigen::Matrix<double,6,1> Pe=p.P*out.e;
    out.s=Pe.template tail<3>(); out.error_storage=out.e.dot(Pe);
    const double s_norm=out.s.norm();
    // The inner dead band avoids division at s = 0; the transition is continuous at both widths.
    if(s_norm>p.delta_in) {
        out.clamp=s_norm>=p.delta ? 1.0 : (s_norm-p.delta_in)/(p.delta-p.delta_in);
        out.psi=-(out.clamp*p.xi_bar/p.lambda_lower)*(Pe.template lpNorm<1>()/s_norm)*(out.s/s_norm);
    }
    out.force=state.K.template topRows<6>().transpose()*x+state.K.template block<3,3>(6,0).transpose()*out.r
              -uncertainty_frame*state.K.template bottomRows<N>().transpose()*phi+out.psi-known_force;
    out.nominal_force=p.mass_0*(-p.K_p*x.template head<3>()-p.K_d*x.template tail<3>()+out.r)-known_force;
    Eigen::Matrix<double,9+N,3> gradient;
    gradient.template topRows<6>()=x*out.s.transpose();
    gradient.template block<3,3>(6,0)=out.r*out.s.transpose();
    gradient.template bottomRows<N>()=-phi*out.s.transpose()*uncertainty_frame;
    // Project each column with the same Gamma metric used by its adaptive update.
    const Eigen::Matrix<double,9+N,3> raw=-p.Gamma*gradient;
    for(int i=0;i<3;++i) {
        const Eigen::Matrix<double,9+N,1> offset=state.K.col(i)-p.center.col(i);
        const auto projected=_projection_operator_::_ball_::projectionMatrix(offset,raw.col(i),
                                p.inner_squared(i),p.shell_squared(i),p.Gamma);
        out.K_dot.col(i)=projected.projected_matrix;
        out.projected(i)=projected.projection_operator_activated ? 1.0 : 0.0;
        out.projection_h(i)=(offset.squaredNorm()-p.inner_squared(i))/p.shell_squared(i);
    }
    return out;
}

// Contain each completed held-derivative gain step in its configured outer projection set.
template<int N>
inline void advanceVSTranslation(const VSTranslationParameters<N>& p,VSTranslationState<N>& state,
                                 const VSTranslationOutput<N>& out,double dt)
{
    state.x_m+=dt*out.x_m_dot;
    for(int i=0;i<3;++i) {
        Eigen::Matrix<double,9+N,1> offset=state.K.col(i)-p.center.col(i)+dt*out.K_dot.col(i);
        state.step_projected(i)=p.step_projection[i].project(offset) ? 1.0 : 0.0;
        state.K.col(i)=p.center.col(i)+offset;
    }
}

// Dynamic force/heading reference: force thresholds are in N; heading thresholds are dimensionless.
// Force-frame and heading stiffness/damping are selected jointly with the MRAC bandwidths.
struct GeneratorParameters {
    Eigen::Matrix3d D_F=Eigen::Matrix3d::Zero();
    Eigen::Quaterniond initial_attitude=Eigen::Quaterniond::Identity(); // Mission fallback, body to inertial.
    Eigen::Vector3d initial_rate=Eigen::Vector3d::Zero();
    double k_F=0.0, d_heading=0.0, k_heading=0.0;
    double force_off=0.0, force_on=0.0, force_full=0.0;
    double heading_off=0.0, heading_on=0.0, heading_full=0.0;
    double delta_F=0.0, delta_heading=0.0, bridge_on=0.0, bridge_off=0.0;
};

// R_g = H Z: H carries the thrust direction; Z spins only about H's third axis.
struct GeneratorState {
    // H is the integrated force frame; M is its transported target frame.
    Eigen::Quaterniond q_H=Eigen::Quaterniond::Identity(), q_M=Eigen::Quaterniond::Identity();
    Eigen::Vector3d omega_F=Eigen::Vector3d::Zero(); // Body rate of H, expressed in H (rad/s).
    // z = [cos(heading_spin/2), sin(heading_spin/2)]; retained error lifts avoid sign discontinuities.
    Eigen::Vector2d z=Eigen::Vector2d(1.0,0.0), previous_heading_error=Eigen::Vector2d(1.0,0.0);
    Eigen::Quaterniond previous_force_error=Eigen::Quaterniond::Identity();
    double nu=0.0; // Heading-spin rate in rad/s, about the shared third axis.
    int h_F=1, h_heading=1;
    bool initialized=false, force_active=false, heading_active=false, bridge=false;
};

// R maps the generated body frame to inertial; omega/alpha use that generated body frame.
struct GeneratorOutput {
    Eigen::Matrix3d R=Eigen::Matrix3d::Identity(), R_dot=Eigen::Matrix3d::Zero();
    Eigen::Vector3d omega=Eigen::Vector3d::Zero(), alpha=Eigen::Vector3d::Zero();
    // alpha_F is expressed in H (rad/s^2); force_residual is inertial (N).
    Eigen::Vector3d alpha_F=Eigen::Vector3d::Zero(), force_residual=Eigen::Vector3d::Zero();
    Eigen::Quaterniond force_error=Eigen::Quaterniond::Identity();
    Eigen::Vector2d heading_error=Eigen::Vector2d(1.0,0.0);
    // sigma measures heading projection; rho terms weight corrections from zero to one.
    double nu_dot=0.0, thrust=0.0, sigma=0.0, rho_F=0.0, rho_heading=0.0;
    double force_jump_storage=0.0, heading_jump_storage=0.0;
    bool force_restarted=false, heading_restarted=false, force_jumped=false, heading_jumped=false;
};

// Validate gains, chart margins and mission initial state before the control timer starts.
template<class Json> inline GeneratorParameters readGeneratorParameters(const Json& j)
{
    GeneratorParameters p;
    p.D_F=positiveDiagonal(j.at("force_damping"),"force_damping");
    p.k_F=positiveNumber(j.at("force_stiffness"),"force_stiffness");
    p.d_heading=positiveNumber(j.at("heading_damping"),"heading_damping");
    p.k_heading=positiveNumber(j.at("heading_stiffness"),"heading_stiffness");
    p.force_off=positiveNumber(j.at("force_off"),"force_off");
    p.force_on=positiveNumber(j.at("force_on"),"force_on");
    p.force_full=positiveNumber(j.at("force_full"),"force_full");
    p.heading_off=positiveNumber(j.at("heading_off"),"heading_off");
    p.heading_on=positiveNumber(j.at("heading_on"),"heading_on");
    p.heading_full=positiveNumber(j.at("heading_full"),"heading_full");
    p.delta_F=positiveNumber(j.at("force_hysteresis"),"force_hysteresis");
    p.delta_heading=positiveNumber(j.at("heading_hysteresis"),"heading_hysteresis");
    auto finite=[](const Json& value) {
        if(!value.is_number()) throw std::invalid_argument("ATTITUDE_GENERATOR: numeric entry required");
        const double x=value.template get<double>();
        if(!std::isfinite(x)) throw std::invalid_argument("ATTITUDE_GENERATOR: finite entry required");
        return x;
    };
    p.bridge_on=finite(j.at("antipodal_chart_on"));
    p.bridge_off=finite(j.at("antipodal_chart_off"));
    if(!(p.force_off<p.force_on && p.force_on<p.force_full
       && p.heading_off<p.heading_on && p.heading_on<p.heading_full && p.heading_full<1.0
       && p.delta_F<1.0 && p.delta_heading<1.0
       && -1.0<p.bridge_on && p.bridge_on<p.bridge_off && p.bridge_off<0.0))
        throw std::invalid_argument("ATTITUDE_GENERATOR: inconsistent thresholds or hysteresis");
    // Lower bounds keep both direct and bridge quaternion normalizations resolvable.
    const double margin=64.0*std::numeric_limits<double>::epsilon();
    const double bridge_denominator=p.bridge_off*p.bridge_off/(1.0+std::sqrt(1.0-p.bridge_off*p.bridge_off));
    if(1.0+p.bridge_on<margin || bridge_denominator<margin)
        throw std::invalid_argument("ATTITUDE_GENERATOR: transport chart margins are too small for double precision");
    const auto& q=j.at("initial_reference_quaternion");
    const auto& w=j.at("initial_reference_rate");
    if(!q.is_array()||q.size()!=4||!w.is_array()||w.size()!=3)
        throw std::invalid_argument("ATTITUDE_GENERATOR: supply a wxyz quaternion and three body rates");
    // JSON uses w,x,y,z; Eigen's coeffs() vector and CSV logs use x,y,z,w.
    p.initial_attitude=Eigen::Quaterniond(finite(q.at(0)),finite(q.at(1)),finite(q.at(2)),finite(q.at(3)));
    if(std::abs(p.initial_attitude.norm()-1.0)>1.e-9)
        throw std::invalid_argument("ATTITUDE_GENERATOR: initial quaternion must have unit norm");
    p.initial_attitude.normalize();
    for(int i=0;i<3;++i) p.initial_rate(i)=finite(w.at(i));
    // Nonexpansive rate steps and Schur local held-acceleration maps at 100 Hz.
    if(0.01*p.D_F.diagonal().maxCoeff()>1.0 || 0.01*p.d_heading>1.0
       || 0.01*p.k_F>=4.0*p.D_F.diagonal().minCoeff() || 0.01*p.k_heading>=4.0*p.d_heading)
        throw std::invalid_argument("ATTITUDE_GENERATOR: incompatible 100 Hz gains");
    return p;
}

// Quintic activation weight with zero first/second derivatives at both endpoints.
inline double generatorWeight(double x)
{
    if(x<=0.0) return 0.0;
    if(x>=1.0) return 1.0;
    return x*x*x*(10.0+x*(-15.0+6.0*x));
}

// Transport the third axis by proper rotations; the retained first axis resolves antipodes.
inline Eigen::Quaterniond transportGeneratorFrame(const GeneratorParameters& p,
    const Eigen::Quaterniond& frame,const Eigen::Vector3d& direction,bool& bridge)
{
    const Eigen::Vector3d a=frame*Eigen::Vector3d::UnitZ();
    const double cosine=a.dot(direction);
    if(cosine<=p.bridge_on) bridge=true;
    else if(cosine>=p.bridge_off) bridge=false;
    // Shortest proper turn between unit vectors; chart selection excludes antipodal endpoints.
    auto turn=[](const Eigen::Vector3d& from,const Eigen::Vector3d& to) {
        const Eigen::Vector3d v=from.cross(to);
        return Eigen::Quaterniond(1.0+from.dot(to),v.x(),v.y(),v.z()).normalized();
    };
    if(bridge) {
        // Two safe legs preserve the retained frame's choice of direction at a half-turn.
        const Eigen::Vector3d r=frame*Eigen::Vector3d::UnitX();
        return (turn(r,direction)*turn(a,r)*frame).normalized();
    }
    return (turn(a,direction)*frame).normalized();
}

// Evaluate from inertial force (N) and heading (rad), retaining all continuous states.
// Activity/chart/branch updates select well-defined directions without resetting physical rates.
inline GeneratorOutput evaluateGenerator(const GeneratorParameters& p,GeneratorState& state,
                                         const Eigen::Vector3d& force,double heading)
{
    GeneratorOutput out;
    out.thrust=force.norm();
    const Eigen::Vector3d c(std::cos(heading),std::sin(heading),0.0);
    if(!state.initialized) {
        // Use the mission fallback for missing directions; never replace it with measured attitude.
        state.q_H=p.initial_attitude; state.omega_F=p.initial_rate;
        state.z=Eigen::Vector2d(1.0,0.0); state.nu=0.0;
        state.force_active=false; state.heading_active=false; state.bridge=false;
        state.h_F=1; state.h_heading=1;
        if(out.thrust>=p.force_on) {
            const Eigen::Vector3d n=-force/out.thrust;
            state.q_H=transportGeneratorFrame(p,state.q_H,n,state.bridge);
            const Eigen::Vector3d tangent=c-n*n.dot(c);
            const double length=tangent.norm();
            if(length>=p.heading_on) {
                Eigen::Matrix3d initial;
                initial.col(0)=tangent/length; initial.col(1)=n.cross(initial.col(0)); initial.col(2)=n;
                state.q_H=Eigen::Quaterniond(initial).normalized();
            }
        }
        state.q_M=state.q_H; state.initialized=true;
    }
    // Normalize force only in the active mode; off/on hysteresis retains the last usable frame.
    const bool force_was_active=state.force_active;
    if(state.force_active) { if(out.thrust<=p.force_off) state.force_active=false; }
    else if(out.thrust>=p.force_on) state.force_active=true;
    const Eigen::Matrix3d H=state.q_H.toRotationMatrix();
    out.alpha_F=-p.D_F*state.omega_F;
    if(state.force_active) {
        out.force_restarted=!force_was_active;
        const Eigen::Vector3d n=-force/out.thrust;
        // Restart transport from H on reactivation, otherwise continue the retained target M.
        state.q_M=transportGeneratorFrame(p,force_was_active ? state.q_M : state.q_H,n,state.bridge);
        out.force_error=continuousLift(state.q_M.toRotationMatrix().transpose()*H,state.previous_force_error);
        state.previous_force_error=out.force_error;
        out.rho_F=generatorWeight((out.thrust-p.force_on)/(p.force_full-p.force_on));
        if(out.force_restarted) {
            if(out.force_error.w()!=0.0) state.h_F=out.force_error.w()<0.0 ? -1 : 1;
        } else if(state.h_F*out.force_error.w()<=-p.delta_F) {
            out.force_jump_storage=4.0*p.k_F*out.rho_F*state.h_F*out.force_error.w();
            state.h_F=out.force_error.w()<0.0 ? -1 : 1; out.force_jumped=true;
        }
        out.alpha_F-=p.k_F*out.rho_F*state.h_F*out.force_error.vec();
    }
    // Project heading onto H's tangent plane; suppress its correction when this direction vanishes.
    const Eigen::Vector2d u(H.col(0).dot(c),H.col(1).dot(c));
    out.sigma=u.norm();
    const bool heading_was_active=state.heading_active;
    if(!state.force_active) state.heading_active=false;
    else if(state.heading_active) { if(out.sigma<=p.heading_off) state.heading_active=false; }
    else if(out.sigma>=p.heading_on) state.heading_active=true;
    out.nu_dot=-p.d_heading*state.nu;
    if(state.heading_active) {
        out.heading_restarted=!heading_was_active;
        // Compute heading error on the half-angle circle only when the projection is reliable.
        const double half=0.5*std::atan2(u.y(),u.x());
        const double a=std::cos(half),b=std::sin(half);
        out.heading_error << a*state.z.x()+b*state.z.y(), a*state.z.y()-b*state.z.x();
        if(out.heading_error.dot(state.previous_heading_error)<0.0) out.heading_error*=-1.0;
        state.previous_heading_error=out.heading_error;
        out.rho_heading=out.rho_F*generatorWeight((out.sigma-p.heading_on)/(p.heading_full-p.heading_on));
        if(out.heading_restarted) {
            if(out.heading_error.x()!=0.0) state.h_heading=out.heading_error.x()<0.0 ? -1 : 1;
        } else if(state.h_heading*out.heading_error.x()<=-p.delta_heading) {
            out.heading_jump_storage=4.0*p.k_heading*out.rho_heading*state.h_heading*out.heading_error.x();
            state.h_heading=out.heading_error.x()<0.0 ? -1 : 1; out.heading_jumped=true;
        }
        out.nu_dot-=p.k_heading*out.rho_heading*state.h_heading*out.heading_error.y();
    }
    // Compose R_g = H Z and transport both derivatives into the generated body frame.
    // The cross term in alpha accounts for Z's moving coordinates.
    const Eigen::Matrix3d Z=Eigen::Quaterniond(state.z.x(),0.0,0.0,state.z.y()).toRotationMatrix();
    out.R=H*Z;
    const Eigen::Vector3d transported=Z.transpose()*state.omega_F;
    out.omega=transported+state.nu*Eigen::Vector3d::UnitZ();
    out.alpha=Z.transpose()*out.alpha_F-state.nu*Eigen::Vector3d::UnitZ().cross(transported)
              +out.nu_dot*Eigen::Vector3d::UnitZ();
    for(int i=0;i<3;++i) out.R_dot.col(i)=out.R*out.omega.cross(Eigen::Vector3d::Unit(i));
    // Generator-only force mismatch; vehicle attitude and actuator errors add separate residuals.
    out.force_residual=-out.thrust*out.R.col(2)-force;
    return out;
}

// Advance the preceding held derivatives once; both orientation states remain on their unit manifolds.
// Midpoint rotation increments accompany Euler rate steps; the full moving-command scheme is first order.
inline void advanceGenerator(GeneratorState& state,const GeneratorOutput& out,double dt)
{
    state.q_H=(state.q_H*rotationIncrement(dt*(state.omega_F+0.5*dt*out.alpha_F))).normalized();
    state.omega_F+=dt*out.alpha_F;
    const double half=0.5*dt*(state.nu+0.5*dt*out.nu_dot);
    const double a=std::cos(half),b=std::sin(half);
    state.z=Eigen::Vector2d(a*state.z.x()-b*state.z.y(),b*state.z.x()+a*state.z.y()).normalized();
    state.nu+=dt*out.nu_dot;
}

} // namespace _hybrid_mrac_

#endif  // CONTROL_LAW_HELPERS_HPP_
