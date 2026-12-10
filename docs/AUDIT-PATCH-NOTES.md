# Audit fixes ported to ACSL-flightstack-winged

| # | Fix | Audit ID | Status | Changes from the audit |
|---|---|---|---|---|
| 1 | Quaternion components assigned correctly in Euler-angle controllers | YAW-08, FS-001 | Done | Same as audit |
| 2 | Desired roll and pitch computed from the desired yaw, not the measured attitude | YAW-07 | Done | Same fix as the audit. The helper lives in a new shared file, `control_law_helpers.hpp`, instead of the audit's `attitude_commands.hpp` |
| 3 | Correct rotational feedforward torque in geometric MRAC controllers | YAW-05 | Done | Same fix as the audit. Helper added to `control_law_helpers.hpp`. Backstepping has the same issue and is fixed under item 16 |
| 4 | Startup heading correction applied in the right frame for attitude, position and velocity | YAW-01, YAW-02, YAW-03 | Done | Same frame math as the audit, done inside the existing odometry state machine instead of the audit's new `ControlFrame` class. No new config option: mocap/VIO zero the heading, RTK does not (the audit's default) |
| 5 | Controller reads one consistent vehicle-state sample per step | YAW-09, FS-010 | Done | Lock-free sequence lock instead of the audit's mutex (see note below). Validity and freshness flags come with items 6 and 7 |
| 5a | Flight stack messages go through the ROS 2 logger with a source tag per module | None (supports item 6) | Done | Not an audit item. Needed so the odometry warnings of item 6 are timestamped and saved to the log file (see note below) |
| 6 | Odometry samples with NaN/Inf are rejected; EKF2 estimator resets are reported | FS-009, FS-011 | Done | Only the NaN/Inf rejection is ported, plus a warning on EKF2 resets. The audit's other odometry checks are not needed with PX4 EKF2 odometry and the current launch procedure (see note below) |
| 7 | Mission state machine: offboard heartbeat before arming, confirmed disarm and return to manual mode | YAW-10 | Done | Rewritten for our procedure instead of the audit's activation class. No health checks, no aborts and no PX4 handover (see note below) |
| 8 | Trajectory defined in the same frame as the measurements | YAW-12, FS-008 | Done, no code change | Already true since item 4: mocap and VIO zero the position and heading at startup, RTK zeroes the position only, and the trajectory is used as written. It is never rotated or shifted, so the same trajectory file flies the same path relative to the start on every run. The audit's `trajectory_frame` key has one allowed value and is not ported (see note below)|
| 9 | Weighted attitude error in geometric controllers; attitude weights checked at startup | YAW-13 | Done | Attitude error unchanged: it implements the published law exactly (see note below). Added a startup check that `Ka_rotational` is positive and distinct in all five geometric MRAC controllers |
| 10 | Correct sign of the leakage term in adaptive laws | YAW-05a, YAW-05b, FS-005 | Done | Sign change at the call sites instead of the audit's new helper. Fixed in all 18 affected calls, translational and rotational, across 9 controllers (including NMPC_HYBRID); the audit fixed only the 5 rotational calls of the geometric controllers (see note below) |
| 11 | Adaptive inertia experiment | YAW-05c | Not ported | Superseded in the audit by item 12. Winged has no inertia adaptation, so there is nothing to remove |
| 12 | Direct MRAC: adapt controller gains instead of physical inertia | YAW-05c, YAW-05d, FS-004, FS-032 | Not ported | A new rotational controller, not a correction. The current controllers match the published MRAC law, now with the leakage sign corrected (item 10) (see note below) |
| 13 | Diagonal rotational reference model and inertia consistency checks | FS-024, FS-028 | Not ported | Part of the direct-MRAC design (item 12), which is not ported. The existing controllers already use diagonal reference models and do not need the inertia check (see note below) |
| 14 | Integrator recomputes dynamics at every Runge-Kutta stage; PID filter order fixed | FS-006, FS-007 | Done (FS-007); FS-006 kept as is | PID filter order corrected. The integration is unchanged: derivatives are computed once per control tick, as the flight stack always has, and the controllers are tuned, flown and stable with this scheme (see note below) |
| 15 | Command filters start at their steady state, so their derivatives do not spike at the first control step | YAW-04, FS-009, FS-026 | Done | All command filters now use one small filter class that starts at the steady state of its first input, in all 11 controllers including NMPC_HYBRID. Reference models still start at zero (our frames are zeroed). No per-step checks, fault latching or aborts, and no new initialization framework (see note below) |
| 16 | Corrected backstepping rotational law; constraint violation no longer aborts the flight stack | YAW-14 | Done | Taken from the later fix in acsl-flight-stack, without its stage-integration changes. The abort on a barrier violation is replaced by a warning that holds the previous torque. Inertia adaptation gain retuned in simulation for the corrected law (see note below) |
| 17 | Backstepping command-filter scaling (0.5 force, 0.1 angular acceleration) | FS-026 | Left for tuning | Left for Duy Ahn to tune in simulation and in flight, together with the backstepping gains of item 16 |
| 18 | MRAC_PID fixes: state size, biplane yaw filter, adaptation profile | FS-003, FS-002, FS-039 | Not applicable | MRAC_PID does not exist in winged |
| 19 | Adaptive observer role | FS-038, FS-028 | Done | Porting the observers and differentiators that flew on the vehicle |
| 20 | MOCAP packets checked before they are published | FS-012 | Done | No new checks: the MOCAP software checks each packet for NaN and malformed values before sending it. The fatal exit on a packet with the wrong prefix, which would stop the flight stack, is now a throttled warning that drops the packet. It has never fired in over 1000 hours of flight testing |
| 21 | External odometry timestamps and uncertainty | FS-013 | Not needed | Timestamps are sent as the PX4 documentation specifies, and EKF2 weighs MOCAP and VIO through its own noise and delay parameters (EKF2 tuning is in the wiki). VIO tracking resets are handled by the PX4 firmware, not the flight stack. Not an issue in testing |
| 22 | MOCAP angular rates published as zero | FS-014 | Not needed | The rates are parsed for logging only. EKF2 fuses only the MOCAP pose, which gave better results than fusing the rates, and does not fuse the angular velocity field |
| 23 | VIO camera mounting and lever arm | FS-015 | Done | On the T265 the position and orientation are decoupled, as verified in flight. The position starts at 0,0,0, and the camera position relative to the center of mass is set in PX4 (`EKF2_EV_POS_X/Y/Z`), so no lever arm is applied here. The orientation starts at the true camera attitude, so the mounting angles are needed. They moved from `vio.hpp` to `global_config.hpp` (`VIO_MOUNT_ROLL_DEG`, `VIO_MOUNT_PITCH_DEG`, `VIO_MOUNT_YAW_DEG`, in degrees; 30° pitch as before) |
| 24 | VIO angular-acceleration fields hold angular velocity | FS-016 | Done | The roll, pitch and yaw acceleration fields now take the angular acceleration. They are only logged |
| 25 | Remaining attitude-command degeneracies | FS-017 | Pending (to be discussed with Dr. L'Afflitto) | A theoretically correct way to handle the singular desired-axes cases is to be agreed with Dr. L'Afflitto, then implemented and tested by Giri. In practice trajectories always command thrust and never free fall |
| 26 | PX4 acceptance of mode and arm commands | FS-018 | Not needed | Retries, timeouts and an offboard-loss response would add the checks and PX4 handovers the flight stack avoids. The mission state machine (item 7) sends the offboard heartbeat before arming, confirms the disarm and returns to manual mode, and PX4 refuses offboard or arming itself when its preconditions are not met |
| 27 | Meaning of the `PUBLISH_ACTUATOR` flag | FS-019 | Done | Comment only: the flag is a dry-run switch. With false, everything runs as usual (arming, offboard mode, controller, logging) but every motor is commanded zero thrust |
| 28 | Final motor commands checked for valid numbers | FS-020 | Not needed | A check in the control loop, which the flight stack avoids. A non-finite command can only come from a diverging controller, which the controller fixes guard against, and holding a stale command would not save the flight: that is the pilot's takeover |
| 29 | Lockstep input and retry contract | FS-021 | Not needed | Works as intended and tested. The lockstep node checks the protocol version, handshake, step size, trajectory upload order and non-finite outputs; the simulator does the remaining checks. SIL is a development environment, so NaNs and other controller bugs are meant to surface there, not be filtered out |
| 30 | Trajectory end values and landing from the final state | FS-023 | Not needed | As intended: after the last waypoint the trajectory holds the last evaluated x and y, and the landing always starts from 1 m altitude, where every trajectory ends |
| 31 | Controller sample period and filter timing | FS-025 | Not needed | Design decision: the controllers always run at 0.01 s, so measuring the exact step adds compute to the control loop for nothing. All command filters are well inside the stable range at 0.01 s. NMPC is out of scope and will be recoded with its fixes. BACKSTEPPING_GEOMETRIC has never flown and still needs tuning for the flight rate |
| 32 | Implementation guarantees, build and flight evidence | FS-033, YAW-11 | Not needed | SIL with acsl-chrono-simulator at the flight time step covers the sampled implementation, followed by flight testing as usual. No further tests needed |
| 33 | Replay logs and run provenance | FS-034 | Pending (wiki procedure, no code change) | Each run already saves the flight parameters, controller gains and trajectory polynomial, and logs the motor commands, adaptive states and execution time. A git commit recorded at run time would not identify the code that flew: changes are made and flown on the vehicle computer, which has no internet, and are committed from the ground station computer only once confirmed. A wiki procedure for tying flight logs to the commit that is later pushed is to be written |
| 34 | Lockstep executable identity and launcher | FS-036 | Done | Comment only: the launcher header now matches what it does. It runs with sudo for both SIL and HIL (tested), so the lockstep thread gets real-time priority, and ROS_DOMAIN_ID is set inside the root shell, so sudo keeps it. No binary-identity check: a mismatched build gets no handshake, so nothing runs |
| 35 | Sine-command test overwrites the measured attitude | FS-037 | Done | Feature removed. It was added to tune the inner-loop reference model offline, before the simulator existed: it replaced the desired attitude with a sine wave and copied it into the measured attitude. It was always off, only in qrbp MRAC_OMEGA and MRAC_OBSERVER, and the simulator now covers that tuning, so the flag, the two blocks and `sine_wave_generator.hpp` are gone. The compiled controllers are unchanged |
| 36 | Wiki navigation, publications page and software citation | FS-040, FS-041, FS-042 | Pending (wiki check, no code change) | These were in the acsl-flight-stack repository's documentation and were resolved there. This repository has no docs, publications page or software citation of its own. To check later that the wiki's navigation, publications and citation are up to date |
| 37 | README tail-sitter paper citation | FS-043 | Done | Corrected to AIAA SCITECH 2022 Forum, 2022, matching the paper's DOI. Title, authors and link unchanged |
| 38 | Observer and differentiator zero-error model consistency | WNG-001 | - | An exact stationary-position estimate and an exact constant-angle differentiator state do not remain exact with the current equations and gains; derive the matching conditions. See CS-09 in audit-review/2026-12-09/Findings.md. No implementation. |
| 39 | Multi-turn yaw unwrapping | WNG-002 | - | Comparing wrapped input with accumulated unwrapped yaw and correcting only once loses a revolution after sufficient rotation; audit the observer input and six desired-yaw logging paths. See CS-02–05 and CS-08–10. No implementation. |
| 40 | Projection with unequal adaptive gains | WNG-003 | - | Euclidean projection of an already Gamma-scaled update can violate the Gamma-inverse weighted Lyapunov inequality; reconcile the operator and parameter-error metric in all eight adaptive controllers. Distinct from finite-step containment FS-028. No implementation. |
| 41 | Observer and differentiator Theta adaptation sign | WNG-004 | - | Theta enters the estimate with a plus sign but uses the same negative gradient sign as the subtractive K term; audit the error-sign derivation before enabling the currently zero Theta adaptation gains. See CS-09. No implementation. |
| 42 | QRBP airfoil tables exclude valid near-reversed airflow angles | WNG-005 | - | Truncated pi and half-open endpoints leave valid atan2 angles outside every coefficient interval, yielding zero lift/drag/moment coefficients. Reported for joint decision; no implementation. See the CS-07 review of December 10. |

## Note: why a sequence lock instead of the audit's mutex (item 5)

The vehicle state is written by the odometry thread and read by the real-time control loop, and later by slower planners. A mutex there lets any of those threads delay the control loop. The sequence lock removes that coupling:

- **The writer never waits.** The odometry thread updates the state without checking whether anyone is reading.
- **Readers never block each other or the writer.** The control loop cannot be held up by a planner or logger that happens to be reading at the same time, and vice versa.
- **No priority inversion.** With a mutex, a low-priority thread holding the lock can stall the high-priority control thread. There is no lock to hold here.
- **No kernel involvement.** A contended mutex can put a thread to sleep and wake it later, adding unpredictable latency. The sequence lock is only a few atomic loads and stores (plain memory moves on x86 and ARM64).
- **Bounded, tiny cost.** A read is 17 field loads plus 2 counter loads. If a write lands during the read, it is repeated once; a write takes well under a microsecond.
- **No overflow.** The 64-bit sequence counter does not wrap in any realistic flight time, and a wrap would still be handled correctly.
- **Why not `std::atomic<struct>`:** for a 136-byte struct it is not lock-free; the compiler adds a hidden lock.

Stress test (1 writer, 2 readers, 3 s at full speed): about 67 million reads with **0** inconsistent samples. Reading the fields one by one, as the controller did before, gave about 12.8 million inconsistent samples out of 62 million.

## Note: flight stack messages through the ROS 2 logger (item 5a)

The old message helpers printed straight to the terminal. Messages had no timestamp, were not saved anywhere, and the throttled versions shared one timer between unrelated messages. Every message now goes through the ROS 2 logger:

- **One format everywhere:** `[SEVERITY] [time] [FLTxxx]: message`. The tag says which module the message comes from, like the simulator's `[SIMxxx]` tags. Sources are listed in one enum, `MsgSource`, at the top of `message_helpers.hpp` (renamed from `global_helpers.hpp`).
- **Saved for post-flight analysis:** after ROS 2 starts, every message also goes to the ROS 2 log file with its timestamp, so a warning can be matched to the flight data.
- **Colors from ROS 2:** warnings and errors are colored by ROS 2 itself, so the custom color formatter is gone. The color codes stay only for the startup banner and the parameter table.
- **Fatal vs. error:** `FLIGHTSTACK_FATAL` logs and exits, which is what the old `FLIGHTSTACK_ERROR` did. `FLIGHTSTACK_ERROR` now logs and keeps running, as ROS 2 errors do in the mocap, VIO, UDP and WeatherApp nodes.
- **No more per-step printing:** "SPOOFING ORIENTATION" (MRAC_OMEGA, MRAC_OBSERVER) and "controller output is not finite" (lockstep) printed every control step. They are now throttled to once per second, with a timer per message.
- **The `t:` counter stays terminal only.** It is a live status line, not a log message, and it is the cheaper option in the control loop: about 18 ns per step, and under 1 µs on the step that prints. Routing it through the ROS 2 logger would add a file write and a shared lock once per second. A log line can still print right after the counter on the same terminal line, as before; the log file copy is clean.
- **Not on `/rosout`:** the tagged messages go to the terminal and the log file, but are not published on the `/rosout` topic, so they are not in rosbags.
- **Same flight:** in SIL with NMPC, the flight with the new messages is identical, step for step, to the flight without them.

## Note: odometry checks (item 6)

**Ported: NaN/Inf rejection.** PX4 publishes NaN in the odometry fields it has no valid estimate for. One NaN reaching the controller is integrated into its states, and every motor command is NaN from then on. A sample with any non-finite position, velocity, attitude or angular velocity is now skipped. The controller keeps the last valid sample, and a warning prints at most once per second.

**EKF2 resets are only logged.** The audit stops offboard control on an EKF2 reset and hands the vehicle to the PX4 failsafe. We do not, for two reasons:

- **Resets do not happen in our flights.** We have flown with mocap data dropping out, and EKF2 has never reset. EKF2 resets only after a large position change that lasts for a long time. The worst dropout we have observed is a single frame up to 5 to 10 frames, and EKF2 rode through it every time.
- **A handover would be the riskier option.** The PX4 attitude and position loops are not tuned for our vehicles, so handing control to PX4 mid-flight is more dangerous than a small jump in the estimate.

If a reset ever does happen, the flight stack keeps flying and prints one warning with the old and new reset counter, so the jump can be explained in the flight data.

**Not ported, and why:** every check runs on every odometry message, before startup and during the whole flight. Each one adds work to the path that feeds the control loop and adds another way to stop or reject a flight. Checks that guard against problems we have never seen in practice slow the loop down and are more likely to cause a crash than to prevent one. Only the NaN check guards against a failure that actually happens.

| Audit check | Why it is not needed |
|---|---|
| Quaternion norm check and normalization | EKF2 publishes unit quaternions; a NaN quaternion is already rejected |
| Pose and velocity frame checks, body-frame velocity rotation | EKF2 always publishes NED position and NED velocity |
| Duplicate and out-of-order timestamp rejection | A duplicate carries the same data; out-of-order messages do not happen on the local link to PX4, and one would be overwritten within one message period |
| 1 s stationary window before capturing the reference | The vehicle sits still until takeoff; the existing capture works for this procedure |
| Freezing the reference early, plus a 5 cm check at arming | The vehicle is not moved after it is placed (see below) |
| Horizontal heading check (vehicle near vertical) | None of the platforms starts nose-up |

### Why the audit's in-flight checks are a crash risk for us

After arming, every audit fault stops all offboard messages and PX4's offboard-loss failsafe takes over. The fault is latched, so control never returns to the flight stack. This is a problem for us because:

- **The PX4 loops are not tuned** for our vehicles, so the failsafe is the less safe controller.
- **It fights the pilot's mode switch.** The flight mode switch on the remote still says offboard while PX4 has switched itself to the failsafe mode, so the pilot and PX4 disagree about who is flying.
- **It can interfere with our experiments.** Motor failure tests and other disturbance tests push the vehicle hard by design, which is exactly when a check is most likely to fire and end the flight.

The in-flight triggers: odometry older than 0.25 s, one control-loop step more than 0.25 s late, an EKF2 reset or frame change, or an exception in the controller.

The early freeze of the zero reference and the 5 cm check at arming are not needed either: once the vehicle is placed it is not moved before takeoff, and we do not run tests that move it. They would also break our startup procedure. Mocap data is fed to EKF2 only once the flight stack starts, so EKF2 takes a moment to converge, and while it does the estimated position and velocity drift beyond the audit's limits. Our procedure is to leave the vehicle sitting, let the estimate converge for 5 s, then arm and take off. With the audit's checks, the reference would be frozen during convergence, or the stationary window would keep restarting, and arming would be refused, so the vehicle would not enter offboard mode.

**The audit's handover depends on PX4 failsafes we deliberately disable.** Our PX4 parameters switch off the failsafes so that we can push the vehicle hard. The audit's in-flight response only makes sense with those failsafes on, and turning them back on so that PX4's internal controller can take over would rule out many of our experiments.

**So only the NaN check is kept.**

## Note: mission state machine (item 7)

The control loop was driven by time alone and never looked at what PX4 was doing. Two real problems came out of that:

- **The switch to offboard was rejected.** PX4 only accepts offboard mode when it is already receiving offboard heartbeat messages. The heartbeat started in the same tick as the mode command, so the command was most likely refused, and the vehicle entered offboard only when the pilot flipped the RC switch.
- **The end of the flight was assumed, not confirmed.** Disarm was sent every tick forever, and the vehicle was never put back in manual mode.

The state machine is now a named enum that follows our procedure:

| Time | State | What is published |
|---|---|---|
| 0 → 5 s | PREARM | Heartbeat and zero motors while EKF2 converges on the mocap data |
| 5 s | → IDLE | Switch to offboard and arm, once; PX4 accepts because the heartbeat is already streaming |
| 5 → 10 s | IDLE | Heartbeat and minimum thrust (0.05) |
| 10 s → end | FLIGHT | Controller output. If PX4 does not report armed in offboard at 10 s, one warning is printed |
| after end | DISARMING | Zero motors; disarm every 0.5 s until PX4 reports disarmed |
| after disarm | RETURN_MANUAL | Manual mode every 0.5 s until PX4 reports manual; only after disarm, so the throttle is never handed to the RC stick while armed |
| | DONE | Nothing |

The arming state and flight mode come from `/fmu/out/vehicle_status`. The callback runs on the control thread and only stores two bytes, so it adds no lock or measurable time to the loop. The takeoff timing is exactly as before.

**Not ported from the audit:** a steady mission clock (NTP is off and the ODROID has no network in flight), stale-odometry detection (implemented before and removed because it slowed the loop and caused lockups), health and readiness checks at arming, the late-start abort, the 0.25 s control-gap abort, and the abort that hands the vehicle to the PX4 failsafe (see item 6).

**Assumption, also written in `control.hpp`:** the pilot does not flip the RC mode switch during the flight. The switch is only the fallback; once the pilot takes over, the vehicle is landed manually and not switched back to offboard.

## Note: trajectory frame (item 8)

**Why the trajectory is never rotated or shifted.** The trajectory depends only on time: it is evaluated from the coefficients in the trajectory file and never reads the vehicle state. The controller subtracts it directly from the zeroed measurement. Because mocap and VIO zero the position and heading at startup, every run starts at exactly the trajectory's origin with heading zero. Reference and vehicle agree at takeoff, so there is no initial jump. The trajectory file flies the same path relative to the start on every run, and the flight logs of different runs overlay directly.

Rotating the trajectory to the measured heading would make the flown path depend on how the vehicle was placed. A placement a few degrees off would become a skewed path, different for every run. Run-to-run comparisons would need per-run re-alignment.

| | Zeroed frame (ours) | Trajectory rotated to the measured heading |
|---|---|---|
| Takeoff | Reference and vehicle agree, no jump | No jump |
| Path relative to the start | Identical every run | Bent by each run's placement error |
| Logs between runs | Overlay directly | Must be de-rotated per run |
| Extra code | None | A rotation on every reference |

We place the vehicle roughly along +x. A small placement error only moves the whole path rigidly in the room. It never changes the path's shape or what the controller sees.

## Note: attitude error (item 9)

**The code matches the paper exactly.** The geometric MRAC controllers compute `Xi_e = Σ aᵢ eᵢ × (R_dᵀ Rji eᵢ)`. This is Eq. (23) of N. A. Chaturvedi, A. K. Sanyal and N. H. McClamroch, "Rigid-Body Attitude Control", *IEEE Control Systems Magazine*, vol. 31, no. 3, pp. 30–51, June 2011, term for term and in the same frames: `Rji` body to inertial, `R_d` desired to inertial.

**Why the audit's rewrite does not matter for us.** The audit's transposed form, Σ aᵢ (Rᵀ R_d eᵢ) × eᵢ, is identical to Eq. (23) at the equilibria and to first order around them. The two differ only at second order in the attitude error. Worst-case difference in `Xi_e`:

| Attitude error | Weights 2.0 / 2.4 / 3.5 | Weights 2.0 / 2.4 / 5.5 |
|---|---|---|
| 3° | 0.8 % | 1.5 % |
| 10° | 2.5 % | 5.0 % |
| 20° | 5.1 % | 10 % |

The vehicle starts at zero attitude and tracks with errors of a few degrees. At those errors the difference is about 1 %, well below what the adaptive terms already correct for. So the published law is kept.

**Weights.** The paper requires a₁, a₂, a₃ to be distinct and positive. Each controller now checks this once, when the gains are loaded, and stops before flight if they are not.

## Note: leakage sign (item 10)

The adaptive-law helper computes `K_hat_dot = Gamma * d * (phi * eTPB + sigma * ||eTPB|| * K_hat)`. The sign of `Gamma` passed in sets the direction of the gradient term, but it also multiplies the e-modification (leakage) term.

| Estimate | Enters the control as | Call passed | Leakage |
|---|---|---|---|
| `K_hat_x`, `K_hat_r` | `+K_hatᵀ phi` | `-Gamma` | Damps the estimate (correct) |
| `Theta_hat` | `-Theta_hatᵀ Phi` | `+Gamma` | Grows the estimate (wrong) |
| `K_hat_g` (2L) | `+K_hat_gᵀ e` | `+Gamma`, regressor `-e` | Grows the estimate (wrong) |

With sigma = 0.5 in every gain file, the e-modification pushed `Theta_hat` and `K_hat_g` away from zero whenever there was tracking error, held back only by the projection bound.

**Fix.** Each wrong call now passes `-Gamma` and the regressor with its sign flipped. The gradient term is unchanged (two sign flips), and only the leakage term changes sign, so it now damps the estimate. The helper is unchanged, and every call now passes `-Gamma`.

**Calls changed (18, in 9 controllers):** Theta_hat translational and rotational in QUADM MRAC_GEOMETRIC, MRAC_GEOMETRIC_2L, MRAC_GEOMETRIC_NA_EBCI, QRBP MRAC_GEOMETRIC, MRAC_OMEGA, MRAC_OBSERVER and X8 MRAC_GEOMETRIC; Theta_hat translational in QUADM BACKSTEPPING_GEOMETRIC; K_hat_g in QUADM MRAC_GEOMETRIC_2L; Theta_hat translational and rotational in QUADM NMPC_HYBRID (kept as the starting point for its recode). With these, no call passes a positive Gamma. The backstepping rotational law is separate (item 16).

**Expected effect.** The estimates now stay smaller instead of drifting to the projection bound. The gains were tuned with the old behaviour, so this should be checked in SIL before flight.

## Note: direct MRAC (item 12)

**What the audit proposes.** A replacement for the rotational loop of the five geometric MRAC controllers. Gains: three new adaptive gain matrices (K_x 3×3, K_r 3×3, Theta 10×3), centred on values computed from the nominal inertia. Reference model: attitude error added, with new parameters `a` and `c`. Regressor: grows from 3 gyro terms to 6 quadratic terms plus a constant. Integration: a separate RK4 sub-integrator with 51 new states, stepping at 2 ms or less inside each control step. Configuration: a `legacy` / `direct_mrac_v1` switch and a new gain block in every gain file, plus new log columns. The package is about 3,300 lines, and item 13 reworks its reference model again.

**Why it is not ported.**

- **The controllers already match the paper.** MRAC_GEOMETRIC implements the published law. Items 3 and 10 corrected the feedforward and the leakage sign. Item 9 checks the attitude weights.
- **It is a different controller, not a fix.** It changes the control law the published results are based on, and every platform would need retuning from scratch. The audit calls its gains *"untuned engineering seeds"* and *"not target flight gains"*. Its own decision tracker says to review it only for controllers we *"elect to add or port"*.
- **The issues it addresses are gaps in the proof, not flight problems.**
  - The audit's concern is that the first block of Theta, which scales the baseline torque, could cancel the attitude feedback if it reached its ideal value (the identity). The projection bound on Theta has outer radius √(0.0225 + 0.04) = 0.25, so that block can never remove more than a quarter of the baseline torque. At least 75 % of the attitude feedback always remains.
  - The three-term gyro regressor (ω_y ω_z, ω_x ω_z, ω_x ω_y) is exact for a diagonal inertia. Ours are close to diagonal: the largest off-diagonal term is I_xz = 0.0007 kg·m² on X8 (about 5 % of its smallest diagonal term), 0.0005–0.0007 kg·m² on QRBP, and below 0.00001 kg·m² on QUADM. The gyro moment the regressor misses is of order I_xz·ω², about 0.006 N·m at 3 rad/s. That is a small, bounded disturbance, handled by the dead-zone and e-modification.
- **It adds cost to the control loop.** The 51-state sub-integrator runs at every control step.

If the direct design is wanted for research, it belongs in a new, separate controller next to the existing ones, not in place of the published law.

## Note: diagonal reference and inertia checks (item 13)

Item 13 only changes the direct-MRAC design of item 12: its helper, its `DIRECT_MRAC` gain block and its tests. Nothing in it touches the existing controllers.

- **Diagonal reference model.** Item 12 used one scalar reference decay for all three axes. Item 13 makes it diagonal again, which is what the existing controllers already do. Their reference models are already diagonal, for example QUADM MRAC_GEOMETRIC −A_ref = diag(35, 30, 5.5), with no off-diagonal terms in any gain file.
- **Inertia consistency check.** This is a pre-flight check that a declared inertia uncertainty satisfies two conditions the direct-MRAC proof needs: J positive definite, and (J D + D J)/2 positive definite. The existing MRAC reference model does not involve the inertia, so these conditions do not arise. The audit also leaves the uncertainty percentage unset, to be filled in by us.
- **FS-028 (parameter bounds in discrete time).** Still open in the audit, with no patch. The projection bounds the derivative and the estimates are integrated afterwards, so a single step can overshoot the bound slightly. Integration is covered by item 14.

## Note: integration and PID filter order (item 14)

**PID filter order (FS-007), fixed.** In QUADM PID, the second filter (desired roll/pitch acceleration) was driven by the desired roll/pitch rates before those rates were updated from the first filter. It therefore used the previous tick's rates, a one-tick delay, and zero on the first tick. The rates are now computed first. PID is the only controller with this cascade.

**Integration (FS-006), kept as is.** The controller states are advanced with the Boost odeint `runge_kutta4` stepper, set up following the Boost odeint documentation. The stepper runs all four stages; the controller derivatives are computed once per control tick and held over the step, so each step behaves as an explicit Euler step. This was checked when the integration was coded, by counting the stepper calls and printing the intermediate stages. It gives us speed and stability, and every controller has been tuned and flown with it.

- **Euler is very stable at our rate.** At the 10 ms control step, every integrated filter and reference model is well inside the Euler stability region. The fastest one, the `omega_d` derivative filter, would only become unstable at a 20 ms step, twice our step. The others would need 45–57 ms.
- **The control rate is fixed.** Per the PX4 documentation, we cannot run the control at a faster or slower rate, so 10 ms is the rate to integrate at. At this rate the held-derivative step is ideal: stable, accurate enough, and one evaluation of the control law per tick.
- **Recomputing at every stage gains nothing in practice.** It would run each control law about four times per tick and change the response of every tuned controller, for no benefit in stability.

## Note: controller start-up (item 15)

**What was wrong.** Every command filter starts at state zero. These filters produce the derivatives the controller needs: the force derivative for `b3d_dot`, the desired angular acceleration for the feedforward, and the desired roll/pitch rates and accelerations in the Euler controllers. At the first control step their input jumps from nothing to its first value, for example the hover force. A derivative filter turns that jump into a spike of about 20 times the jump, lasting about 80 ms. The vertical part of the force is removed by the projection in `b3d_dot`, but any horizontal force at the first step passes into `omega_d` and the feedforward.

**Fix.** The command filters are now one class, `CommandFilter` in `flightstack_helpers/command_filter.hpp`, used by all 11 controllers. Each controller sets the filter gains in `init()`, from the JSON file or the platform header as before. Each filter is linked to its two states in the integrated state array, and the controller's integrator advances them as before. At the first control step, the filter starts at its steady state for the first input it receives, `x0 = −A⁻¹ B u0`, so its derivative output starts at zero instead of spiking. After that, it behaves exactly like the hand-written filter it replaces. The integrated-state layout, the gains and the integration are unchanged. NMPC_HYBRID previously started its force filters at a fixed hover-force estimate; it now starts them from the actual first force.

**Not ported.**

- **Reference models started at the measured state.** Mocap and VIO zero the position and heading at start-up, and the vehicle sits still until the controller starts. The measured position, velocity and body rate are therefore already about zero, which is where the reference models start.
- **Checks on every update, fault latching and abort.** These add checks to the control loop and stop the heartbeat and commands mid-flight, which hands the vehicle to PX4. That is the in-flight abort and hand-over rejected in items 6 and 7.
- **New initialization framework.** Not needed to start a few filters.

## Note: backstepping rotational law (item 16)

**What was wrong.** The baseline torque of QUADM BACKSTEPPING_GEOMETRIC had three errors:

- **Gyroscopic term:** it was multiplied by the inertia a second time, `J (ω × Jω)` instead of `ω × Jω`.
- **Feedforward:** it was `−J Ω̇d`. That is in the desired frame, has the wrong sign, and is only part of the derivative of the virtual rate α.
- **Derivative of the attitude error:** it used the left inverse Jacobian of SO(3). The attitude error `Q = R_dᵀ R` moves with the body rate, so it needs the right inverse Jacobian.

The inertia regressor also used a different acceleration term from the one in the nominal torque. In the constrained case, the barrier gradient was off by a factor of 2.

**Fix.**

- **Baseline torque:** it is now `ω × Jω − J h`, with the acceleration command `h = Jr⁻ᵀ Kp φ + Kd s − α̇`.
- **α̇:** it is computed in the body frame. The filtered `Ω̇d` is transported by `Qᵀ`, and the frame-rotation term and the `Jr⁻¹` term are included.
- **Regressor:** it uses the same `h` as the nominal torque.
- **Barrier metric:** it is now `I + 2 V_s M`, and in the constrained case the attitude coupling is taken through this metric.

**Constraint violation.** The controller used to throw an exception when `s` left the barrier, which terminates the flight stack in flight. It now prints a throttled warning and returns for that step. The previous torque command is held, and the rotational adaptation is frozen for that step.

**Tuning.** In the corrected law, the regressor's last block is the acceleration command `h`, of several hundred rad/s², where it used to be of order one. Since `h` contains `Kd s`, the inertia rows of the update grow with `Kd s sᵀ` whenever `s` is nonzero. With the old `Gamma_adap`, the inertia estimates rose to the projection ball (|θ| ≤ 0.25, 35 times the nominal inertia of 0.007 kg m²) within a second, and the loop diverged at 0.6 s on the aggressive figure-eight in the simulator. Lowering the whole `Gamma_adap` by up to 100 times only delayed it.

The inertia block of `Gamma_adap` (diagonal entries 7 to 9) is lowered from 100 to 0.1. The gyroscopic and body-moment blocks keep 100, and the scaling and every other gain are unchanged. Tested in acsl-chrono-simulator on the aggressive figure-eight, with the controller at 1 kHz as in its backstepping presets:

| Case | Position error RMS | Max | Attitude error RMS, motor-fault window |
|---|---|---|---|
| Nominal, old law and old gains | 0.004 m | 0.046 m | |
| Nominal, corrected law, rotational adaptation off | 0.004 m | 0.043 m | |
| Nominal, corrected law, inertia block 0.1 | 0.004 m | 0.044 m | |
| Motor 1 dither 30 to 80 % (14.8 to 30.8 s), rotational adaptation off | 0.020 m | 0.056 m | 0.221 rad |
| Same, inertia block 0 | 0.020 m | 0.056 m | 0.218 rad |
| Same, inertia block 0.1 | 0.020 m | 0.057 m | 0.173 rad |

The loop diverges with the inertia block at 1 in both cases and flies at 0.7, so 0.1 leaves a margin of 7 to 10. With the controller at 200 Hz the results are the same, and 0.3 starts to lose position with the motor fault.

**Controller rate.** These gains are tuned for the 1 kHz controller of the simulator presets. With the controller at 100 Hz, the rate in `flight_main_params.json` (`controller_rate: 10`), the old law leaves the barrier at 0.4 s and the corrected law diverges even without adaptation. Fly this controller at 200 Hz or faster, or retune its rotational gains for 100 Hz. The command-filter scaling of item 17 is still left for Duy Ahn.

## Implementation update: WNG-003, CS-05 only

Dr. L’Afflitto explicitly authorized the WNG-003 correction on dev, keeping the rate at 100 Hz and all gains unchanged. Authorization was recorded on December 9, 2026 at 21:08 EST. The weighted projection is implemented for QUADM BACKSTEPPING_GEOMETRIC's rotational Theta update and translational Kx and Kr updates. The scalar translational Theta path and other controller callers are unchanged.

The two source files and derivation are recorded in [the CS-05 finding](audit-review/2026-12-09/Findings.md#cs-05--quadm--backstepping_geometric). This later note updates the CS-05 implementation state described in row 40 without changing that row or Giri's status. WNG-003 remains open for the other controller groups. FS-028, FS-032 and 100 Hz nonlinear tuning remain separate. WNG-002's unused-code removal was not implemented.

Implementation checks: the modified projection header and three exact call expressions compiled as C++17 with warnings treated as errors; 40,000 randomized cases and the counterexample, boundary, gate and legacy-behavior checks passed with Eigen heap allocation disabled. Gains and parameter files match the base revision byte-for-byte; the period is still 10 ms. No production build was run because colcon is unavailable, and no SIL/HIL/flight validation was performed.

## Implementation update: FS-028, CS-05 only

Dr. L’Afflitto authorized the FS-028 correction within CS-05 in this conversation on December 9, 2026 (America/New_York). The local dev implementation adds a discrete Gamma-inverse-metric projection after integration for QUADM BACKSTEPPING_GEOMETRIC's three translational parameter matrices and three rotational parameter columns. Existing radii, gains, the robust derivative gate, held-derivative integration and 100 Hz period are preserved. The finite-step correction also applies when the derivative gate is inactive. Original register rows and explanatory notes remain unchanged.

The reported rotational step of 0.617933 now stays within the configured outer radius 0.25. The discrete correction has a weighted parameter-energy derivation and passes 60,000 randomized projection cases plus checks using extracted production controller methods and 10,000 repeated steps, with Eigen heap allocation disabled during runtime checks. No production ROS/PX4 build or SIL/HIL/flight validation was performed. The source changes, derivation and limitations are recorded in [the FS-028 finding](audit-review/2026-12-09/Findings.md#fs-028--sampled-parameter-containment-and-the-barrier); the separate file list is in [the review README](audit-review/2026-12-09/README.md#files-changed-for-cs-05-fs-028).

This addresses CS-05's stored-parameter overshoot. It does not establish vehicle-state barrier invariance, resolve FS-032, retune the controller, change actuator handling, or close FS-028 for other controller groups. Giri retains the production build, timing check and nonlinear acceptance at 100 Hz.

## Review update: FS-032, CS-05 only

The December 9, 2026 review of dev f2b2e02 derives an augmented outer-loop storage function that includes the integral state and preserves the implemented adaptive multiplier. Its required inequalities hold for the shipped gains. The prior positive six-state eigenvalue is correct but does not require replacing that multiplier. The review also gives scalar-mass matching, ideal rotational coefficients, residual bounds, and sufficient full-inverse-inertia projection and damping conditions. Details and verification are in [the FS-032 finding](audit-review/2026-12-09/Findings.md#fs-032--matching-and-uncertainty-assumptions).

FS-032 remains open for a declared uncertainty set, the body-to-inertial drag qualification and the complete robust/cascade argument. This does not reverse item 12's decision on a replacement controller. The work changes documentation only; no source, gain, control-rate or actuator-policy change was made. Giri retains nonlinear tuning and acceptance at 100 Hz. The separate file list appears in [the review README](audit-review/2026-12-09/README.md#files-changed-for-cs-05-fs-032). Original register rows and notes are preserved.

## Implementation update: FS-032 parameter sanity check, CS-05 only

On December 9, 2026 (America/New_York), Dr. L'Afflitto requested formula-based JSON guidance, an offline test identifying unmet conditions, and a mandatory startup gate if the sanity check is not cleared. The local dev implementation adds one shared C++ validator, used by the offline executable and the QUADM BACKSTEPPING_GEOMETRIC constructor before initialization. Missing/null inputs, failed inequalities, unresolved bounds and file errors deny startup before the control timer/publishers or lockstep services are created. No saved clearance file or bypass flag is used.

The existing gains JSON now contains an OFFLINE_VALIDATION block with eighteen documented fields. The current drag-model identifier is supplied; the seventeen user-estimated bounds/evidence entries are null, so this controller is intentionally blocked until they are filled and all checks clear. Current drag-frame mismatch is charged to the residual budget. The proposed nominal/rotated body-drag law is not implemented and cannot be enabled through this block. Existing numeric gains, filters, physical constants, projection settings, actuator handling and 100 Hz timing are preserved, with no extra control-loop work.

The standalone validator and regression target compile with warnings treated as errors. All 84 parameter/clearance regression cases and nine extracted-production-constructor cases pass. The actual ROS/PX4 build, SIL/HIL and flight tests were not run because ROS/colcon are unavailable. Clearance remains conditional on the declared bounds and supporting argument; the complete robust/cascade, sampled vehicle-state barrier and 100 Hz nonlinear acceptance work remains open. Derivations and authorization are in [the FS-032 finding](audit-review/2026-12-09/Findings.md#authorized-parameter-validation-and-startup-gate); the parameter guide and separate file list are in [the review README](audit-review/2026-12-09/README.md#cs-05-parameter-sanity-check-and-required-startup-clearance). Original register rows and prior notes are preserved.

## Authorized replacement proposal: YAW-06 and both-loop two-layer MRAC

On December 10, 2026, Dr. L'Afflitto explicitly requested coding the derived direct hybrid MRAC as a proposed replacement of geometric MRAC on all platforms, followed by its two-layer version. He clarified that the two-layer extension covers **both position and attitude on QUADM, QRBP and X8**. This later authorization changes the proposal scope described in the earlier historical notes; those rows and notes remain intact and Giri's statuses are not changed.

The local dev implementation supplies the quaternion direct MRAC and its geometric attitude-error transient in one shared helper. The new position layer uses the classical error-transient model, its distinct adaptive error-feedback gain, explicit scalar-mass matching, and consistent body/wind force-coordinate transformations. The three base geometric controllers can select the combined two-layer mode; QUADM's dedicated two-layer entry uses the same new laws. It also retains the separately authorized backstepping logarithm correction without altering that control law. Numeric legacy gains, 100 Hz configuration, actuator handling, dependencies and default selection are preserved. New gain blocks are null pending tuning and prevent startup when selected but unfilled.

Giri's note, the separate audit work list/upload list and test scope are in [the review README](audit-review/2026-12-10/README.md). The complete theory, including the smooth-law half-turn equilibrium, direct matching, flow/jump storage identities, both error-transient models and the remaining cascade/residual assumptions, is in [derivation.md](audit-review/2026-12-10/derivation.md). Authorization, findings and reproducible host checks are in [Findings.md](audit-review/2026-12-10/Findings.md).

Host validation passed the 144 attitude-only runs, 24 position-model runs and 48 coupled position/attitude runs at 100 Hz, randomized matching/storage checks, production adapter and logging checks, and 100,000 principal-log cases. These use synthetic validation gains and a rigid-body plant, not full-vehicle SIL. The actual ROS/PX4 build, Chrono SIL, HIL, flight timing and flights were not run. Giri retains review, gain tuning and acceptance. FS-017's desired-axis degeneracies, sampled/cascade robustness, legacy single-layer qualifications and the separate NA/EBCI algorithm remain outside this implementation's closure claims. No remote push or message to Giri was performed.

## Authorized third alternative: Theorem 10.2 outer-loop MRAC

On December 10, 2026, Dr. L'Afflitto requested an additional version based on the book's Theorem 10.2, restricted to the outer loop on all surveyed UAVs, with the proposed MRAC inner loop. The local dev implementation now offers `MRAC_VARIANT: "theorem_10_2"` through the base QUADM, QRBP and X8 geometric entries. It combines continuous-clamping position MRAC and weighted column projection with the unchanged single-layer direct quaternion attitude MRAC. Its declared mass/force/residual bounds, gain-set containment and sampled parameter projection are derived explicitly. It introduces no attitude clamping, two-layer transient, normalized adaptation or actuator-policy change. New settings remain null for Giri's tuning.

The handoff now explicitly presents **three alternatives to Giri's geometric MRAC family, including its two-layer and NA/EBCI variations**: single-layer direct quaternion attitude MRAC with legacy outer control; two-layer MRAC in both loops; and Theorem 10.2 outer control with single-layer quaternion MRAC attitude control. The old NA/EBCI source is retained for comparison, and selecting it does not enable the third alternative. This is a replacement proposal, not a claim that the three architectures reproduce those legacy algorithms.

The [README](audit-review/2026-12-10/README.md) contains the comparison, Giri's note, separate audit/upload lists and validation limits. Section 11 of the full [derivation.md](audit-review/2026-12-10/derivation.md) identifies the supplied book edition and proves the force-frame specialization of Theorem 10.2. [Findings.md](audit-review/2026-12-10/Findings.md) includes authorization and reproducible checks. The new outer law passed 799,841 checks, 24 disturbed virtual-force runs and 36 coupled half-turn runs on the three platforms at 100 Hz. The production build, full-vehicle SIL/HIL, timing and flights remain unperformed. The outer theorem depends on a valid bound including force-realization error and does not certify the whole cascade or bound the inner-loop adaptive gains. Original rows, statuses and historical notes are preserved. No push or external message to Giri was performed.

## Theory-only update: FS-017 desired-attitude generator and MRAC coupling

On December 10, 2026, Dr. L'Afflitto requested derivation of the proposed generator and its MRAC coupling before coding. Section 12 of [derivation.md](audit-review/2026-12-10/derivation.md#12-fs-017-proposed-attitude-reference-generator-and-its-mrac-coupling) now gives a common formulation for the three alternatives on QUADM, QRBP and X8: force-frame transport, bounded quaternion reference dynamics, heading correction about the generated thrust axis, hysteretic activity and branch rules, antipodal restart, and consistent desired attitude/rate/acceleration outputs. It derives the extra force residual, its coupling to both MRAC loops, and the revised residual-bound requirement for the Theorem 10.2 outer loop. Initialization preserves the intended role of the two-layer attitude transient.

This is a theoretical proposal, not a code change or a closure of item 25. Its input-output well-posedness and static-command convergence do not establish a full sampled-vehicle theorem for arbitrary moving commands. Raw MRAC still needs the stated residual conditions, and the Theorem 10.2 bound needs a noncircular justification. Production source and configuration are unchanged by this extension; no generator tests, production build, push or message to Giri were performed. [Findings.md](audit-review/2026-12-10/Findings.md#item-25-fs-017-desired-attitude-generator-proposal-theory-only) records scope and authorization; the [README](audit-review/2026-12-10/README.md) keeps the audit work list separate from the documentation upload list. Original register rows and historical notes are preserved.

## Authorized implementation: FS-017 generator with all three MRAC alternatives

On December 10, 2026, Dr. L'Afflitto authorized coding the derived generator and making it work with all three MRAC-like systems designed in this session. The common generator is now integrated locally on dev with the single-layer, both-loop two-layer and Theorem 10.2 outer-loop alternatives on QUADM, QRBP and X8, including QUADM's dedicated two-layer entry. Its desired attitude, body rate and acceleration feed the existing MRAC reference models. All existing MRAC torque, position and adaptive laws are unchanged. The obsolete force/rate differentiators are removed from these four entries; base RK packing now has 57 legacy position states, and the dedicated entry no longer needs its former twelve-state filter array. The 100 Hz rate, actuator policy, default controller, dependencies and legacy numeric gain values are preserved. New generator settings remain null for Giri to select before startup.

The generator passed 1,204,844 numerical checks and the integration passed all twelve entry/mode combinations, 210 coupled rigid-body runs, singular-input adapter checks and 46 scope/order checks. The coupled runs include near/exact half-turn yaw, moving references and mass/inertia uncertainty. Forty-two Theorem 10.2 cases explicitly remained within their declared geometric-residual bound at every sample; larger-error stress runs recovered but exceeded that bound and are not cited as theorem validation. A slower locally admissible generator missed the coupled settling criterion, demonstrating the need for joint bandwidth selection. These are host checks with synthetic settings, not flight tuning or a full sampled-cascade theorem.

Section 12.13 of the full [derivation.md](audit-review/2026-12-10/derivation.md#1213-implemented-discretization-and-startup-contract) gives the discrete update, gain checks, initial reference selection and numerical limits. [Findings.md](audit-review/2026-12-10/Findings.md#item-25-fs-017-common-reference-generator-integrated-with-all-three-alternatives) records authorization, exact test scope, residual qualifications and reproducible checks. The [README](audit-review/2026-12-10/README.md) retains the three-alternative comparison for Giri and separates the audit work list from the upload-file list. The full ROS/PX4 build, real-time vehicle timing, Chrono SIL, HIL and flights remain unperformed. No push or external message to Giri was performed; original register rows and previous notes are preserved.

## Standing implementation conventions and mission-envelope decision

On December 10, 2026, Dr. L'Afflitto confirmed Giri's request that code be duly commented and instructed that Eigen be used, with both requirements applying to future changes. Explain function purpose, coordinate frames, units, state/regressor layout, initialization and nontrivial mathematical/update rules in concise source comments. Use Eigen for numerical vector, matrix, quaternion and factorization operations, with fixed dimensions for runtime control calculations where dimensions are known. Interface buffers and collections of solver objects retain their interface roles.

The current three-alternative/generator handoff was reviewed accordingly. Its numerical linear algebra already uses Eigen; comments were expanded across the shared kernels, four controller adapters, member declarations, interface headers, loggers and corrected logarithm. All 18 edited C++ files have identical non-comment code tokens to the preceding tested implementation; gain JSONs are byte-identical, and all 46 scope/order checks pass. No control behavior, tuning, runtime policy or numerical test fixture changed. [The implementation review](audit-review/2026-12-10/Findings.md#implementation-review-comments-and-eigen) records the scope and verification.

Dr. L'Afflitto also confirmed that missions using Euler-based controllers are designed to avoid pitch near ±90°. Treat that singularity as an accepted operating-envelope restriction requiring no corrective implementation, with mission design responsible for adequate separation. Existing register rows and historical notes remain intact. No push or external message to Giri was performed.


## CS-07 QRBP regressor correction and attitude requirement

On December 10, 2026 (America/New_York), Dr. L'Afflitto requested reduced-regressor/matching derivations and gain-dimension reconciliation for CS-07 / FS-032. He stated that QRBP must have no attitude restrictions, takes off vertically, cruises horizontally, has small vertical surfaces and may have large headings. He allowed a separate alternative based on the quaternion inner loops from the FS-017/YAW-06 review, then specified: “In the Euler formulation just fix the regressor vector problem.” This current requirement supersedes the preceding blanket pitch-envelope note for QRBP only.

The local dev increment reduces MRAC_OMEGA's duplicated 27-entry force regressor to nine entries, corrects its side-force direction using the existing wind/body/inertial matrices, and reconciles the augmented estimate and both Theta gain files to twelve rows. A sqrt(3) basis normalization preserves aggregate adaptation, leakage and parameter-ball geometry for the shipped scalar gains and zero initialization. The integrated state count falls from 202 to 148; the logger automatically follows the reduced matrix dimensions. Numeric tuning, 100 Hz, Euler attitude feedback, filters, robustification and actuator handling retain their existing settings. The separate quaternion alternative is a documented proposal and is not implemented by this increment.

[The CS-07 finding](audit-review/2026-12-10/Findings.md#cs-07--fs-032--qrbp-reduced-regressor-and-matching) contains the reduction, conditional matching equations, integral-state storage, adaptive-law signs, source diff, checks and remaining qualifications. [The current README](audit-review/2026-12-10/README.md#current-increment-cs-07--fs-032-qrbp-review) separates the audit list from the seven files to upload. This resolves the duplicate-vector/direction and gain-schema subitems, not all of FS-032. Unequal-gain projection, sampled containment, aerodynamic residuals and the full attitude/cascade argument retain their separate audit scopes. CS-09 is not changed. Original register rows, Giri's statuses and historical notes are preserved. No remote push or message to Giri was performed.

The subsequent request to report other non-pitch issues is recorded in the CS-07 finding. The compiled review adds WNG-005 (row 42) for the airfoil-angle coverage defect and reports the existing projection, sampled-containment, matching and filter qualifications with concrete evidence. These additional issues remain unapplied for joint decision.

## WNG-005 implementation and comments for Giri

On December 10, 2026 (America/New_York), after reviewing the precise-pi and endpoint proposal, Dr. L'Afflitto authorized it with: “Ok. But make sure that this and all other edits are duly commented for Giri's review”. Individual message times are not supplied. This approval covers WNG-005; the other non-pitch findings remain for joint decision.

The local dev implementation uses a precise shared pi constant and maps +pi to -pi in each QRBP lift, drag and moment evaluator. The full atan2 domain is covered. The existing empirical coefficients, their lift discontinuity across reversed airflow, numeric tuning and 100 Hz rate are retained. Source comments identify radians, the half-open table convention and the shared degree-conversion effects. The earlier regressor edits now also explain basis order/normalization, force coefficient coordinates, gain dimensions and the 148-state layout; both gain arrays have descriptive JSON metadata. These conventions apply to subsequent edits as well.

The new host harness passed 600,235 checks over 200,065 angle samples, with no table fallback, and checked the actual wing-state/force pipeline and shared 70-degree switch/90-degree frame geometry. Token comparison confirms that comments introduce no additional C++ behavior, and all gain values remain unchanged. Production ROS/PX4 build, SIL, HIL and flight validation remain unperformed. [The implementation finding](audit-review/2026-12-10/Findings.md#wng-005-authorized-implementation-and-comments-for-giri) contains the diff, evidence and reproducible checks. The updated cumulative handoff has nine files, listed separately from the audit work list in [README.md](audit-review/2026-12-10/README.md#files-to-upload-for-this-increment). Row 42 and all earlier register rows/notes are preserved; Giri sets their statuses. No push or message to Giri was performed.


## Implementation update: FS-028, QRBP MRAC_OMEGA

On December 10, 2026 (America/New_York), Dr. L'Afflitto instructed: “Go ahead and implement FS-028 for QRBP MRAC_OMEGA. Make sure the changes are duly commented for Giri’s review and update the audit documentation.” Individual message times are not supplied. The local dev follow-up from `a950269` applies the existing Gamma-inverse-metric discrete projector to all six adaptive matrices immediately after integration, directly in the stored buffer. The existing whole-matrix radii, gains, derivative laws, 148-state layout, 100 Hz rate and projection switch are retained. Metric initialization and validation occur before control starts; no new runtime validator or abort is added.

Comments explain the parameter dimensions, metric, buffer maps, skipped integral/reference states and activation flags. The dedicated enabled/disabled harness passed 576,190 and 540,172 checks, respectively, including 9,000 randomized active matrices, the weighted parameter-energy property and 10,000 repeated steps in each mode. It verifies that the 31 nonadaptive entries retain their ordinary integrated updates and that the next tick reads the corrected estimates. The existing regressor harness was rebuilt and again passed 44,162 checks. The host fixture uses held-step integration and stubs unchanged control/ROS interfaces; it is not a production build or flight test.

[The FS-028 finding](audit-review/2026-12-10/Findings.md#fs-028-qrbp-completed-step-parameter-containment) contains the scoped derivation, authorization, source diff, reproducible checks and remaining limits. This addresses stored-parameter overshoot for QRBP MRAC_OMEGA only; it does not close WNG-003, FS-032, sampled closed-loop stability or other controller groups. The [README](audit-review/2026-12-10/README.md#files-to-upload-for-this-increment) separates the audit work list from the upload files: this follow-up changes two source files and three audit documents, while the cumulative QRBP handoff still has nine files. Production build, target timing and SIL/HIL/flight acceptance remain for Giri. All prior register rows, statuses and notes are preserved. No push or message to Giri was performed.


## Implementation update: WNG-003, QRBP MRAC_OMEGA

On December 10, 2026 (America/New_York), Dr. L'Afflitto instructed: “Go ahead and fix WNG-003 in QRBP MRAC_OMEGA using the weighted continuous projection. Keep the gains unchanged, comment the changes for Giri’s review, and update the audit documentation.” Individual message times are not supplied. The local dev follow-up from `df64c1f` passes the matching positive Gamma to all six continuous matrix projectors. The complete gain file, projection bounds, shared helper, FS-028 completed-step code, 100 Hz rate and other controllers are unchanged. Comments explain the row metric, scalar-gain equivalence and why the already-scaled derivative is not multiplied by Gamma again.

The recorded Kx/Kr counterexample contributions change from +0.001596032638246/+0.3688612077781 to -0.002318808325549/-0.2301174022139. The dedicated enabled/disabled suites passed 265,821 and 108,005 checks, including 7,812 randomized active matrices and 10,000 synthetic coefficient-update cycles per mode; 42,769 completed-step corrections occurred in the enabled run. The rebuilt regressor harness again passed 44,162 checks. All tests use the documented host fixtures, not a production ROS/PX4 build or full vehicle simulation.

[The WNG-003 finding](audit-review/2026-12-10/Findings.md#wng-003-qrbp-weighted-continuous-projection) gives the continuous projection inequality for nonzero ideal matrices in the inner ball, source diff, authorization and reproducible checks. This addresses the generic row-metric operator issue for QRBP MRAC_OMEGA only. FS-032's matching/ideal-set assumptions, full uncertain-inertia/cascade arguments and sampled stability remain separate. Production build, target timing and SIL/HIL/flight acceptance remain for Giri. [The README](audit-review/2026-12-10/README.md#files-to-upload-for-this-increment) separates the audit list from the upload files: this follow-up changes one source file and three audit documents; the cumulative QRBP handoff still has nine files. All prior register rows, statuses and notes are preserved. No push or message to Giri was performed.


## Implementation update: FS-032 Euler coupling, QRBP MRAC_OMEGA

On December 10, 2026 (America/New_York), Dr. L'Afflitto instructed: “Fix this issue with the Euler-angle setting. I will ask you to work on an unrestricted non-Eulerian attitude representation framework soon. I am trying to clean up existing code first and then propose an alternative to Giri.” Individual message times are unavailable. The local dev follow-up from `5db05fe` implements the finite-angle Euler/integral/body-rate correction for QRBP MRAC_OMEGA. This is the separately discussed FS-032 qualification; Item 2 / YAW-07's desired-yaw command-generation correction remains Done and untouched. Item 12's original row and all prior rows/notes/statuses remain intact.

The rotational baseline now uses a coupled energy gradient mapped to body torque, and direct adaptive updates use its composite body-rate error. The Kr regressor becomes composite target acceleration. Two square-rate differences complete the constant full-inertia gyro span; rotational Theta expands to 14-by-3 and the integration buffer to 154 entries. Existing numerical gains are preserved, with two identity rows/columns appended at the existing 0.01 scalar rotational Theta gain. Numerical gains being unchanged does not mean identical learning dynamics: the multiplier, dead-zone input and finite-angle feedback change as derived. No physical inertia estimate is inverted. Startup checks the derived energy weights; no flight-time attitude clamp, validator or abort is added. All source changes are commented for Giri and the CSV includes the new adaptive error/acceleration signals.

The coupled-law harness passes 70,015/70,011 checks with projection enabled/disabled, including 5,000 randomized full-inertia cases per mode and four 100 Hz rigid-body fixtures per mode. Updated force/layout/logger checks pass 44,168 checks with 271 CSV fields. Updated completed-step checks pass 576,190/540,172 checks; updated continuous projection checks pass 265,871/108,005 checks. These are extracted-function host fixtures, not a production build or full vehicle simulation. Existing whole-matrix projection bounds and the 100 Hz rate remain unchanged.

[The Euler repair finding](audit-review/2026-12-10/Findings.md#fs-032--yaw-07-qrbp-euler-coupling-repair) supplies the coupled derivation, complete matching coefficients, robustification/projection terms, source diff, approval and reproducible tests. The intrinsic Euler chart and existing yaw wrapping remain; QRBP is not assigned a new attitude or heading restriction. The unrestricted non-Euler framework is deferred. Physical aerodynamic residuals, ideal-set membership, reference/filter/cascade arguments and sampled vehicle acceptance remain qualified under FS-032. Production build, target timing and SIL/HIL/flight validation remain for review. The current [README](audit-review/2026-12-10/README.md#files-to-upload-for-this-increment) separates the audit list from the ten cumulative upload files. This follow-up changes five controller files and three audit documents. No push or message to Giri was performed.


## Note for Giri: FS-026 QRBP acceleration-filter attenuation

On December 10, 2026 (America/New_York), Dr. L'Afflitto instructed: “Just leave a note for Giri and don't take any action.” The QRBP MRAC_OMEGA filter settings are therefore retained without implementation or tuning changes under FS-026.

**Question for Giri:** All three desired-body-rate derivative filters use $H(s)=375s/(s^2+50s+2500)$, giving approximately $0.15\dot\omega_d$ for slowly varying commands. Please confirm whether this attenuation is intentional and should be retained. Its output should be treated as a filtered, attenuated acceleration signal; the mismatch $\alpha_f-\dot\omega_d$ remains in the reference-error dynamics. The current Euler derivation already retains reference/filter residuals. This note does not infer instability or request a filter change.

The command-filter startup correction remains Done. The separate backstepping scaling decision remains Left for tuning. No filter coefficients, gains, controller code or 100 Hz timing are changed by this note; no new tests or retuning are undertaken. Existing register rows and statuses are preserved.


## Proposal update: CS-07 non-Euler QRBP reuse of FS-017 / YAW-06

On December 10, 2026 (America/New_York), after reporting a successful push through `cf597e7`, Dr. L'Afflitto authorized proceeding with the unrestricted non-Euler alternative and instructed: “Try to use most of the work done in the chat ‘FS-017 YAW-06 Review’.” Individual message times are unavailable. This increment adds a derivation and candidate diff for Giri; it changes no production source, gain, selector, filter, allocator or integration rate. Existing register rows, statuses and notes remain intact. It continues CS-07 / FS-017 / FS-032 rather than adding a duplicate issue.

The proposal reuses the existing quaternion reference model, direct adaptive kernel, complete-storage branch rule, optional attitude transient and nonsingular force/heading generator. The QRBP adapter selects eleven moment functions: five for full constant-inertia gyro matching and six for the empirical aerodynamic residual space retained in the Euler review. The current eight-function geometric adapter uses a different aerodynamic model; containment of its three coefficient-weighted wing functions in the six-function proposal is not asserted. The shared source and prior derivation are unchanged.

The new finding gives matching equations and gain dimensions, coherent full-attitude trajectory requirements, an explicit position-force residual, and an optional centered constant-leakage extension with a conditional global practical rotational bound. A numerical counterexample records why Euler row-metric projection cannot automatically be applied to the new kernel's unknown right-inertia parameter metric. The Euler WNG-003/FS-028 fixes keep their own scope. FS-026 remains a note to Giri with no filter or tuning action. No actual or planned attitude domain is excluded; physical feasibility, bounded-input assumptions and full-cascade qualifications remain explicit.

The unchanged shared kernel at eleven functions, plus a host-only leakage extension, passed 458,427 checks: 12,000 randomized raw/robust identity cases, 450 actual/planned orientation pairs, 24 synthetic 100 Hz rigid-body runs with exact all-axis half-turn starts, and 18 generator exceptional-geometry cases. The largest final attitude error was 0.000969760 rad in those runs. These are host checks, not a production adapter build, full-vehicle simulation or flight evidence. No flight gains were chosen.

The [new finding](audit-review/2026-12-10/Findings.md#cs-07--fs-017--fs-032-non-euler-qrbp-proposal-reusing-yaw-06) records the equations, assumptions, diff and reproducible checks. The [README](audit-review/2026-12-10/README.md#files-to-upload-for-this-documentation-increment) separates the audit work list from the three documentation files to upload. Production implementation, tuning and validation remain the next increment. No push or message to Giri was performed.


## FS-024 follow-up — December 10, 2026

Base: dev a3563f8. The [configuration validation report](audit-review/2026-12-10/FS-024-Configuration-Validation.md)
records the implemented startup checks, host verification and remaining production acceptance.

- Enforce exact finite matrix reads and active non-NMPC gain/robustification contracts.
- Check command filters before inversion and reference matrices before the legacy Lyapunov solves.
- Check flight timing, strict integer/boolean fields and polynomial structure/phase compatibility.
- Reduce MRAC_OBSERVER's rotational Gamma_Theta JSON to the 12×12 block already consumed.
- Retain the specialized hybrid and CS-05 startup gates, current 100 Hz period, gains and actuator policy.

This additive entry does not rewrite the original implementation table or imply closure of
FS-022/FS-023, controller-specific mathematical qualifications or NMPC-specific validation.
