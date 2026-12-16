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
 * File:        MRAC_OBSERVER.hpp
 * Author:      Giri Mugundan Kumar
 * Date:        December 22, 2025
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 * 
 * Description: MRAC with angular velocities for the QRBP. Inherits 
 *              controller_base class for the basic functionality 
 *              that is to be used for all control algorithms.
 *              Runs, alongside the controller, four adaptive observers
 *              (MRAO, VS MRAO, 2L MRAO, VS 2L MRAO) that estimate the
 *              position and velocity from the measured velocity, and four
 *              adaptive differentiators (MRAD, VS MRAD, 2L MRAD, VS 2L MRAD)
 *              that estimate the Euler angle rates from the measured Euler
 *              angles. Their estimates are logged and do not enter the
 *              control law.
 *
 * Notes:       The rotational law runs on body angular rates. The desired
 *              Euler-angle rates are mapped to body rates with the Euler-rate
 *              map, which has no singularity, so the law never inverts it.
 *              The Euler-angle error is used directly as a body-axis
 *              proportional term; this is exact for small attitude errors,
 *              and the feedback absorbs the difference for larger ones.
 *              The inverse map is used only to log the Euler-angle rates.
 * 
 * GitHub:    https://github.com/andrealaffly/ACSL-flightstack-winged
 **********************************************************************************************************************/

/*
________/\\\__________/\\\\\\\\\______/\\\\\\\\\\\\\____/\\\\\\\\\\\\\___        
 _____/\\\\/\\\\_____/\\\///////\\\___\/\\\/////////\\\_\/\\\/////////\\\_       
  ___/\\\//\////\\\__\/\\\_____\/\\\___\/\\\_______\/\\\_\/\\\_______\/\\\_      
   __/\\\______\//\\\_\/\\\\\\\\\\\/____\/\\\\\\\\\\\\\\__\/\\\\\\\\\\\\\/__     
    _\//\\\______/\\\__\/\\\//////\\\____\/\\\/////////\\\_\/\\\/////////____    
     __\///\\\\/\\\\/___\/\\\____\//\\\___\/\\\_______\/\\\_\/\\\_____________   
      ____\////\\\//_____\/\\\_____\//\\\__\/\\\_______\/\\\_\/\\\_____________  
       _______\///\\\\\\__\/\\\______\//\\\_\/\\\\\\\\\\\\\/__\/\\\_____________ 
        _________\//////___\///________\///__\/////////////____\///______________
*/

#ifndef CONTROLLERS_MRAC_OBSERVER_HPP_
#define CONTROLLERS_MRAC_OBSERVER_HPP_

#include "control_algorithm_base.hpp"           // Include for the base class for the basis of control algorithms
#include "MRAC_OBSERVER_members.hpp"            // Include for all the members of the MR
#include "MRAC_OBSERVER_logger.hpp"             // Include for the logging.
#include "adaptive_laws.hpp"                    // Include for the adaptive laws.

#include "piecewise_polynomial_trajectory.hpp"  // Include for the piecewise polynomial trajectory

using namespace _control_algorithm_base_;
using namespace _piecewise_polynomial_trajectory_;
using namespace _adaptive_laws_;

// Define the number of states in the boost array for integration
#define NSI 148

// Define the number of observer (138) and differentiator (129) states, integrated separately from the controller
#define NSE 267

namespace _qrbp_{
namespace _mrac_observer_{

class mrac_observer : public controller_base
{
    public:
        // Constructor
        mrac_observer(flight_params* p, const std::string & controller_log_dir_);

        // Destructor
        ~mrac_observer();

        // Implementing functions from controller_base
        void run(const double time_step_rk4_);
        void update(double time, 
                    double x,
                    double y,
                    double z,
                    double vx,
                    double vy,
                    double vz,
                    double q0,
                    double q1,
                    double q2,
                    double q3,
                    double roll,
                    double pitch,
                    double yaw,
                    double w_x,
                    double w_y,
                    double w_z);

        // Implementing getter functions from controller_base
        float get_t1() const;
        float get_t2() const;
        float get_t3() const;
        float get_t4() const;
        float get_t5() const;
        float get_t6() const;
        float get_t7() const;
        float get_t8() const;

    private:
        // Implementing functions from controller_base
        void read_params(const std::string& jsonFile);
        void init();
        void validateGains() const;

        // Piecewise polynomial trajectory object
        piecewise_polynomial_trajectory ud;

        // Initilaize the logger
        mrac_observer_logger logger;

    private:
        // Define the state vector
        rk4_array<double, NSI> y;
        rk4_array<double, NSI> dy;

        // Define the model
        void model(const rk4_array<double, NSI> &y, rk4_array<double, NSI>  &dy, double t);

        // Create a RungeKutta object.
        boost::numeric::odeint::runge_kutta4<rk4_array<double, NSI>> rk4;

        // Create a RungeKutta-Cash-Karp54 object
        boost::numeric::odeint::runge_kutta_cash_karp54<rk4_array<double, NSI>> rk54;

        // Define the observer and differentiator state vector
        rk4_array<double, NSE> y_est;

        // Define the observer and differentiator model, evaluated at each Runge-Kutta stage
        void estimator_model(const rk4_array<double, NSE> &y, rk4_array<double, NSE> &dy, double t);

        // Create a RungeKutta object for the observers and differentiators
        boost::numeric::odeint::runge_kutta4<rk4_array<double, NSE>> rk4_est;

        // Longest integration step of the observers and differentiators [s]. Their fastest mode, about -480 1/s
        // (2L MRAO), is stable with RK4 for steps shorter than 2.78/480 s
        static constexpr double ESTIMATOR_MAX_STEP = 0.0025;

        // Define the internal parameter members of the controller 
        controller_internal_paramters cip;

        // Define the internal members of the controller
        controller_internal_members cim;   

        // Define the internal integrated state members of the controller
        controller_integrated_state_members csm; 

        // Define the internal parameter members of the observer
        observer_internal_paramters oip;

        // Define the internal members of the observer
        observer_internal_members oim;

        // Define the internal integrated state members of the observer
        observer_integrated_state_members osm;

        // Define the internal parameter members of the differentiator
        differentiator_internal_paramters dip;

        // Define the internal members of the differentiator
        differentiator_internal_members dim;

        // Define the internal integrated state members of the differentiator
        differentiator_integrated_state_members dsm;

        // Yaw unwrapping state for the differentiators
        AngleUnwrapState psiState;

        // True once the observer and differentiator states start at the measured states
        bool estimators_initialized = false;

    private:
        // Function to compute the outer loop regressor vector
        void compute_outer_loop_regressor();

        // Function to compute the translational control in the inertial frame
        void compute_translational_control_in_I();

        // Function to compute the thrust (u1) and the desired angles
        void compute_u1_eta_d();

        // Function to compute the inner loop regressor vector
        void compute_innner_loop_regressor();

        // Function to compute the rotational control input
        void compute_rotational_control();

        // Function to compute the normalized thrust
        void compute_normalized_thrusts();

        // Function to compute the adaptive observer dynamics for the given observer states
        void observe_outerloop(const observer_integrated_state_members& s, observer_internal_members& m);

        // Function to compute the adaptive differentiator dynamics for the given differentiator states
        void differentiate_innerloop(const differentiator_integrated_state_members& s,
                                     differentiator_internal_members& m);

        // Function to integrate the observers and differentiators over one controller step
        void integrate_estimators(const double time_step);

        // Function to start the observer and differentiator states at the measured states and initial gains
        void initialize_estimators();

        // Functions to read and write the observer and differentiator states in their state vector
        void unpack_estimator_states(rk4_array<double, NSE>& y, observer_integrated_state_members& o,
                                     differentiator_integrated_state_members& d);
        void pack_estimator_states(observer_integrated_state_members& o, differentiator_integrated_state_members& d,
                                   rk4_array<double, NSE>& y);


        // Assign the values from rk4 to controller internal members
        void assign_from_rk4();

        // Function to print to terminal
        void debug2terminal();
};

}   // namespace _mrac_observer_
}   // namespace _qrbp_

#endif  // CONTROLLERS_MRAC_OBSERVER_HPP_