# Flight Stack Audit — controller consistency review

**Date:** December 9, 2026 (America/New_York).\
**Branch:** dev.\
**Reviewed commit:** [2da0f6cac1f13c053f18963b5f70c62f05cb9465](https://github.com/andrealaffly/ACSL-flightstack-winged/commit/2da0f6cac1f13c053f18963b5f70c62f05cb9465).

**Authorized implementation:** WNG-003 and the FS-028 finite-step parameter correction are implemented for CS-05 only; the FS-028 change is prepared on the local dev branch. Gains and the 100 Hz rate are unchanged; Giri retains retuning responsibility. NMPC and NMPC_HYBRID remain excluded.

The table contains **one entry per controller implementation**. CS codes identify the controller work groups. Existing FS/YAW/WNG codes remain the issue identifiers and are not replaced or duplicated when a concern spans controllers.

| Group code | Platform / controller | Work to carry forward | Issue identifiers |
|---|---|---|---|
| **CS-01** | QUADM / PID | Resolve the Euler-acceleration/body-torque mismatch; reconcile derivative-filter scaling and Euler-coordinate domain. | YAW-07; FS-026; FS-017 |
| **CS-02** | QUADM / MRAC_GEOMETRIC | Reconcile joint attitude/rate and integral-state matching, body/inertial drag basis, attitude-potential conventions, projection and sampled bounds. Retain filter/domain findings and the unused yaw computation. | FS-004; FS-032; YAW-13; WNG-003; FS-028; FS-026; FS-017; YAW-06; WNG-002 |
| **CS-03** | QUADM / MRAC_GEOMETRIC_2L | Establish feasible two-layer ideal gains inside the projection sets and the complete auxiliary-error dynamics, plus the shared geometric MRAC concerns. | FS-032; FS-004; WNG-003; FS-028; YAW-13; FS-026; FS-017; YAW-06; WNG-002 |
| **CS-04** | QUADM / MRAC_GEOMETRIC_NA_EBCI | Establish the EBCI disturbance inequality, gain normalization and resulting bound, plus the shared geometric MRAC concerns. | FS-033; FS-004; FS-032; WNG-003; FS-028; YAW-13; FS-026; FS-017; YAW-06; WNG-002 |
| **CS-05** | QUADM / BACKSTEPPING_GEOMETRIC | Continuous weighted projection and discrete parameter containment implemented with authorization. Plant-barrier invariance remains open. Matching, filter residuals, logarithm domain and Giri's 100 Hz tuning remain open. YAW-14 is accepted. | WNG-003; FS-028; FS-026; FS-025; FS-032; FS-017; YAW-06; WNG-002 |
| **CS-06** | QRBP / PID_OMEGA | Establish the finite-angle Euler-error/body-rate formulation and include the acceleration-filter residual; state the coordinate domain. | YAW-07; FS-026; FS-017 |
| **CS-07** | QRBP / MRAC_OMEGA | Reconcile the aerodynamic basis, duplicate regressors, adaptive matching, projection and filter dynamics; resolve the 30×30-versus-12×12 gain-file mismatch. | FS-032; WNG-003; FS-028; YAW-07; FS-026; FS-017; FS-024 |
| **CS-08** | QRBP / MRAC_GEOMETRIC | Complete the shared geometric MRAC argument using this implementation's explicit wind/inertial transformation and aerodynamic model. | FS-004; FS-032; YAW-13; WNG-003; FS-028; FS-026; FS-017; YAW-06; WNG-002 |
| **CS-09** | QRBP / MRAC_OBSERVER | Resolve stationary-state observer/differentiator matching, multi-turn yaw unwrapping, dormant Theta-gradient signs, and two-layer/VS bounds; retain underlying MRAC_OMEGA concerns. | WNG-001; WNG-002; WNG-004; WNG-003; FS-032; FS-028; YAW-07; FS-026; FS-017; FS-024 |
| **CS-10** | X8 / MRAC_GEOMETRIC | Complete the shared geometric MRAC argument and quantify the X8 off-diagonal uncertainty residual. | FS-004; FS-032; YAW-13; WNG-003; FS-028; FS-026; FS-017; YAW-06; WNG-002 |

[Findings.md](Findings.md) contains one detailed section per group, source permalinks, concrete cases, severity/confidence, future work, and shared mathematical evidence.

## CS-05 WNG-003 implementation

Dr. L’Afflitto authorized the WNG-003 correction on dev, retaining 100 Hz and all gains. Authorization was recorded on December 9, 2026 at 21:08 EST. The implementation uses the existing Gamma matrices for rotational Theta_hat_rot and translational K_hat_x_tran and K_hat_r_tran. [Findings.md](Findings.md#cs-05--quadm--backstepping_geometric) records the derivation, permission, exact diff and verification.

FS-028 is addressed by the subsequent discrete correction below; the earlier continuous weighted projection alone does not guarantee finite-step containment. FS-032's matching and non-diagonal-effectiveness questions remain open, as do the other CS-05 items. YAW-14 remains accepted. WNG-002's unused-code removal is still a proposal. Other controller groups retain their WNG-003 findings. Giri retains nonlinear retuning and acceptance at 100 Hz.

## Implementation verification

The modified projection header compiled as C++17 with warnings treated as errors. All 40,000 randomized cases passed, covering the three CS-05 matrix shapes and an additional dense positive-definite metric. The original counterexample, boundary and gate cases, scalar-gain equivalence, unchanged legacy overload, and all three extracted production call expressions passed. Eigen heap allocation was disabled during the checks. Gain and parameter files match the base revision byte-for-byte; the control period remains 10 ms. Git diff --check passed.

No production ROS/PX4 build was run because colcon is unavailable. SIL, HIL and flight acceptance remain pending. These earlier WNG-003 checks did not close FS-028 or FS-032. The subsequent FS-028 checks are recorded below.

## Issue-code continuity

- **WNG-001** remains the observer-model inconsistency code. This review extends its evidence to all four observer and four differentiator variants.
- **WNG-002** remains the multi-turn unwrap code. **Correction from the CS-05 review:** the six geometric-controller desired-yaw copies compute values that are never read; their earlier claimed logging impact was incorrect. The active MRAC_OBSERVER input remains a separate use. Giri's existing row 39 is preserved; Findings.md records the corrected scope.
- **WNG-003:** the metric correction is implemented for CS-05 only. Other affected controller groups remain open. This differs from FS-028's finite-step containment question.
- **WNG-004** is new: the observer/differentiator Theta gradient has the wrong cancellation sign under the stated standard error convention. It is dormant with the current zero Theta adaptation gains.
- FS-005's controller leakage correction and YAW-14's backstepping correction remain accepted. FS-038's observer port is not called missing.
- FS-002, FS-003 and FS-039 remain historical/not applicable because MRAC_PID is absent.
- YAW-06 remains limitation documentation/testing, not a request for a hybrid redesign.
- Giri's original register rows and explanations remain unchanged. Rows 38–41 append WNG-001–004 with status `-` for Giri's disposition.

## What was checked

Source review covered all ten implementations, their gain files, common filter/adaptive/projection helpers, and relevant platform/aerodynamic definitions. Static state counts matched all ten controller vectors and the observer's additional 267-state vector. A comparison of 216 named matrix loads found two oversized rotational-Gamma JSON matrices.

Independent numerical checks evaluated the finite-angle PID mapping, weighted projection, finite-step bounds, stationary observer/differentiator residuals, yaw unwrapping, the geometric potential derivative, filter gains and the nominal backstepping small-signal model. The latter was stable at 100 Hz under its stated nominal assumptions; this is not a nonlinear adaptive flight validation.

No production build, actual-controller executable test, SIL/HIL or flight was performed. Confirmed algebraic inconsistencies are distinguished from proof questions and accepted approximations in the detailed report.

## Work remaining outside this controller grouping

The preceding audit's separate configuration/log/documentation work is retained: FS-024 beyond the two specific matrix-shape findings, FS-035 log units/frame labels, FS-034 run provenance, and FS-040/FS-041/FS-042 wiki navigation/publications/citation. These were not re-audited here. NMPC-related FS-022/FS-027/FS-029/FS-030 remain deferred. FS-031 actuator-saturation redesign remains excluded.

## Audit documents prepared locally

This file list is separate from the audit work list above.

- [../../AUDIT-PATCH-NOTES.md](../../AUDIT-PATCH-NOTES.md): Giri's report with the prior four appended findings and a later CS-05 implementation note; original rows and notes are preserved.
- [../../AUDIT-PATCH-INSTRUCTIONS.md](../../AUDIT-PATCH-INSTRUCTIONS.md): unchanged copy of the supplied instructions.
- [README.md](README.md): this controller-level work list and review scope.
- [Findings.md](Findings.md): detailed evidence and qualifications.


## Source files changed for CS-05 WNG-003

This file list is separate from the audit work list. For the WNG-003 correction, no other production files changed.

- [projection_operator.hpp](../../../src/acsl_flight/include/utils/adaptive_laws/operators/projection_operator.hpp): weighted matrix-ball overload and weighted column-ball normal.
- [BACKSTEPPING_GEOMETRIC_TD.cpp](../../../src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp): pass the existing Gamma matrices at the three affected calls.


## CS-05 FS-028 implementation

The completed adaptive updates are projected onto the existing parameter balls using the Gamma-inverse metric. Three translational whole-matrix balls and three independent rotational column balls are preserved. Feasible updates are unchanged. The stored estimates are bounded even when the rotational derivative-projection gate is inactive. Gains, the 96-state layout, filter integration, torque-hold response and 100 Hz period are unchanged.

The [FS-028 finding](Findings.md#fs-028--sampled-parameter-containment-and-the-barrier) records authorization, the discrete derivation, parameter-energy inequality, numerical solve, log-flag meaning and remaining qualifications. The original 0.617933 rotational step now remains at 0.25 within roundoff. All 60,000 randomized projection cases and 10,000 repeated integration steps passed. The extracted production rotational/control-integration methods compiled and passed their checks; this does not constitute a full ROS/PX4 build or SIL/HIL/flight validation.

The CS-05 parameter overshoot is corrected. FS-028 remains open in other controller groups, and plant-barrier invariance is not established. FS-032 and Giri's nonlinear retuning remain open. No original register row or historical note was edited.

## Files changed for CS-05 FS-028

This upload list is separate from the audit work list above. The base is dev commit 98f14ae, which already includes WNG-003.

- src/acsl_flight/include/utils/adaptive_laws/operators/projection_operator.hpp
- src/acsl_flight/include/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD_members.hpp
- src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp
- docs/AUDIT-PATCH-NOTES.md
- docs/audit-review/2026-12-09/README.md
- docs/audit-review/2026-12-09/Findings.md
