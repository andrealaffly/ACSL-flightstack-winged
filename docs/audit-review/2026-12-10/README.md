# December 10 controller review: QRBP non-Euler proposal and preceding repairs

## FS-024 configuration validation update

The [FS-024 report](FS-024-Configuration-Validation.md) describes the startup checks,
MRAC_OBSERVER gain-shape correction, validation coverage and remaining scope.

**Audit work list:** shared readers, non-NMPC active numerical schemas, timing and static
trajectory compatibility are implemented locally. Production acceptance is pending.
FS-022/FS-023 runtime trajectory behavior and the existing controller-theorem qualifications
remain separate. NMPC-specific schemas are not closed by this increment.

**Files to upload:** see the separate upload section in the report and the delivery manifest.
The update preserves the existing 100 Hz period and consumed gains.


## Current increment: QRBP non-Euler proposal reusing FS-017 / YAW-06

The user confirmed that the Euler cleanup through **dev `cf597e7`** was pushed. This new increment starts at that commit and changes **three audit documents only**. It develops the requested all-attitude alternative using the existing FS-017/YAW-06 quaternion reference, direct-MRAC kernel, complete-storage hysteresis, optional autonomous attitude transient and force/heading generator. The shared source and earlier [derivation.md](derivation.md) are reused unchanged.

The [new proposal](Findings.md#cs-07--fs-017--fs-032-non-euler-qrbp-proposal-reusing-yaw-06) derives the QRBP eleven-function moment adapter: five full-inertia gyro functions plus the six empirical aerodynamic functions retained in the Euler review. It gives the matching equations, 11-by-3 estimate / 11-by-11 row-gain dimensions, complete flow/jump argument, coherent full-attitude command interface and minimal source diff for Giri. The current eight-function geometric adapter uses a different aerodynamic residual model; its three coefficient-weighted wing functions are not claimed to lie in the proposed six-function span.

The representation and branch logic admit every actual and planned orientation, including vertical attitudes, large headings and exact half-turn errors. This is distinct from a guarantee of arbitrary force/attitude feasibility or complete vehicle stability. The existing generator handles zero-force and heading-alignment ambiguity using retained states. Full-attitude missions can supply a consistent quaternion/rate/acceleration triple to the same kernel; the flight-node trajectory adapter remains to be implemented.

The raw law is the prior exact-matching baseline. The proposal separately derives a centered constant-leakage alternative with a global practical rotational bound conditional on a justified moment-residual bound. It explains, with a concrete counterexample, why the Euler weighted row projector cannot simply be imported into this kernel's inertia-weighted parameter metric. No leakage values, gain matrices or new projection radii are selected. The Euler WNG-003 and FS-028 fixes retain their original scope; FS-026 remains a note only.

The unchanged shared helpers instantiated with eleven functions passed **458,427 host checks**, including 12,000 randomized identity cases, 450 actual/planned orientation pairs and 24 synthetic 100 Hz rigid-body runs. Maximum final physical attitude error in those runs was 0.000969760 rad. The driver and settings are recorded in the finding. No production adapter build, full-vehicle simulation, sampled stability certificate or flight validation is claimed.

### Audit work list for the non-Euler proposal

| Existing issue / topic | Disposition in this increment |
|---|---|
| CS-07 / FS-017, YAW-06 | Reuse the previously implemented quaternion framework and generator; no attitude-chart restriction or discarded half-turn case |
| CS-07 / FS-032 | Derive the eleven-function QRBP moment model, direct matching and conditional raw/robust rotational guarantees |
| CS-07 / FS-024 | Specify consistent candidate dimensions; leave all production gain files unchanged |
| WNG-003 / FS-028 compatibility | Preserve Euler fixes; explain why their projection/containment contracts are not automatically the contracts of the new quaternion law |
| Full-attitude mission interface | Specify coherent planned quaternion, desired-frame rate/acceleration and compatible thrust input; flight-node adapter remains implementation work |
| Physical modeling and cascade | Retain explicit aerodynamic, wind, generator, actuator and outer-loop residual qualifications; no complete vehicle theorem asserted |
| FS-026 | Existing question to Giri retained without filter or tuning changes |

### Files to upload for this documentation increment

This list is separate from the audit work list. No production file belongs to this upload increment.

| File | Purpose |
|---|---|
| `docs/audit-review/2026-12-10/Findings.md` | Appended derivation, reuse map, candidate source diff, robustness extension and reproducible host checks |
| `docs/audit-review/2026-12-10/README.md` | Current proposal, evidence, work list and separate upload list |
| `docs/AUDIT-PATCH-NOTES.md` | Append-only proposal record; all preceding rows, statuses and notes preserved |

The earlier derivation and all source/configuration files are unchanged from `cf597e7`. The handoff is a documentation-only fast-forward from that base; it does not apply the source diff embedded in the finding. The older ten-file Euler and 26-file FS-017 handoffs below are historical records, not additional upload instructions. No push or message to Giri was performed for this increment.

## Previous increment: CS-07 / FS-032 QRBP Euler review

This cumulative increment starts at **dev `1237648`**. It contains the QRBP `MRAC_OMEGA` regressor correction, WNG-005 airflow-table correction, FS-028 completed-step containment, WNG-003 weighted continuous projection and the newly authorized **FS-032 finite-angle Euler repair**. The latest repair changes the rotational feedback, adaptive error and acceleration regressor to account jointly for Euler angle, integral and body-rate errors. Two additional gyro functions allow exact matching of constant full-inertia uncertainty. It is a direct adaptive controller; no physical inertia estimate is inverted.

The existing numerical gain values, command filters, reference models, projection bounds and fixed 100 Hz rate are retained. The rotational Theta gain is extended from $0.01I_{12}$ to $0.01I_{14}$ for the two additional functions. The effective learning dynamics change because the multiplier now uses the derived composite error $s$. Startup verifies compatibility of the coupled energy weights. No attitude clamp or runtime abort is added. Source comments explain the derivation-dependent changes for Giri. [The Euler repair finding](Findings.md#fs-032--yaw-07-qrbp-euler-coupling-repair) gives the equations, matching conditions, robustification terms, scope, approval and reproducible host checks.

The force regressor remains the reduced nine-entry aerodynamic basis with twelve augmented entries. The earlier correction reduces three repeated blocks to one basis and fixes the side-force direction using the existing frame matrices. The normalized reduction preserves aggregate adaptation for the shipped equal gains and zero initialization. The current packed buffer has **154 entries**, including 42 rotational Theta coefficients; it supersedes the earlier 148-entry layout. Six new CSV fields report $s$ and the composite target acceleration. Use the new headers: saved parameter vectors and older CSV column positions are not interchangeable with this controller.

WNG-005 uses precise pi and a consistent +pi-to-minus-pi airflow-table endpoint convention. FS-028 projects all six completed adaptive updates directly in their stored buffer using the Gamma-inverse metric. WNG-003 uses the matching positive row gain for all six continuous projections. Both projection paths include the expanded rotational matrix. [The original CS-07 finding](Findings.md#cs-07--fs-032--qrbp-reduced-regressor-and-matching), [WNG-005 update](Findings.md#wng-005-authorized-implementation-and-comments-for-giri), [FS-028 finding](Findings.md#fs-028-qrbp-completed-step-parameter-containment) and [WNG-003 finding](Findings.md#wng-003-qrbp-weighted-continuous-projection) retain the derivations and historical checks for their respective increments. Their earlier 148-state/12-row rotational statements describe those earlier commits; the Euler repair section supersedes those dimensions and the rotational law.

**QRBP has no requested attitude restriction.** Its required operation includes vertical takeoff, horizontal cruise and large headings. Dr. L'Afflitto has now requested cleanup of the existing Euler controller before work on an unrestricted non-Euler alternative. This repair retains the intrinsic Euler singularity and existing yaw wrapping; it does not claim unrestricted attitude coverage or impose a new vehicle limit. The earlier non-Euler proposal is still documentation only. Aerodynamic residuals, command filters, ideal-set membership and the full sampled vehicle/cascade argument remain qualified.

### Current audit work list

| Group / issue | Current disposition |
|---|---|
| QRBP / WNG-005 | Authorized endpoint correction implemented locally; prior full-domain host checks pass. Production/vehicle acceptance remains. |
| CS-07 / FS-032, force regressor | Duplicate blocks removed and side-force direction corrected; nine independent aerodynamic entries. |
| CS-07 / FS-024 | Theta readers/files now agree: twelve translational rows and fourteen rotational rows, with existing scalar adaptation gains retained. |
| CS-07 / FS-032, Euler coupling and inertia | Authorized repair implemented locally: coupled Euler/integral/body-rate energy, direct torque adaptation and complete constant-inertia gyro span. Host tests pass. |
| CS-07 / FS-032, remaining qualifications | Physical aerodynamic span/residuals, ideal projection-set membership, reference/filter residuals, sampled closed-loop and outer-loop cascade acceptance remain open. |
| CS-07 / FS-028 | All six completed updates are contained, including the 14-row rotational matrix. Updated host checks pass in both switch modes. |
| CS-07 / WNG-003 | Weighted continuous projection retained for all six matrices; the new rotational energy uses its row metric without unknown inertia column coupling. |
| YAW-07, original Item 2 | Desired-yaw command-generation correction remains Done and unchanged. The finite-angle issue above is a separate FS-032 qualification. |
| CS-07 / FS-017, FS-026, WNG-002 | Euler chart, filter behavior and multi-turn yaw wrapping retain their separate qualifications. The unrestricted representation is deferred. |
| CS-09 / MRAC_OBSERVER | No observer-specific modification; it receives only the earlier shared airflow-table correction. |

### Files to upload for this increment

The cumulative patch/bundle contains exactly these ten repository files. This file list is separate from the audit work list.

| File | Purpose |
|---|---|
| `src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp` | Reduced force basis; coupled Euler torque/adaptation; complete gyro basis; startup weights; continuous and completed-step projection. |
| `src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA_members.hpp` | Basis/estimate dimensions, energy weights, kinematic/error signals and cached projection objects. |
| `src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.hpp` | 154-state integration buffer and layout comment. |
| `src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA_logger.cpp` | Composite-error/acceleration CSV fields; matrix logging follows the expanded Theta shape. |
| `src/acsl_flight/params/control_algorithms/qrbp/MRAC_OMEGA/gains_MRAC_OMEGA.json` | Twelve-row translational and fourteen-row rotational Theta gains; existing values retained. |
| `src/acsl_flight/include/control/platforms/qrbp/qrbp.hpp` | Earlier precise pi correction and shared-use comments. |
| `src/acsl_flight/include/control/platforms/qrbp/aerodynamics/aero_qrbp.hpp` | Earlier commented endpoint convention for lift, drag and moment tables. |
| `docs/audit-review/2026-12-10/Findings.md` | Derivations, assumptions, authorizations, source diffs and reproducible checks. |
| `docs/audit-review/2026-12-10/README.md` | Current review, audit work list and separate upload list. |
| `docs/AUDIT-PATCH-NOTES.md` | Append-only implementation updates; Giri's statuses preserved. |

The Euler follow-up changes five controller files and three audit documents. The cumulative handoff supersedes the earlier CS-07 packages. Its bundle can fast-forward the base `1237648` or any prior local QRBP increment (`d3e9451`, `a950269`, `df64c1f`, `5db05fe`); the cumulative patch applies to the base. No push or message to Giri was performed. No production ROS/PX4 build, target timing, SIL/HIL or flight validation is claimed. The earlier MRAC-alternative/generator handoff below remains historical context; its 26-file package is not the upload list for this increment.

## Preceding MRAC-alternative and generator handoff


Prepared on local `dev`, based on `d229b06` (December 10, 2026). This cumulative handoff proposes **three alternative architectures on QUADM, QRBP and X8**. It includes the separately authorized backstepping logarithm correction and supersedes the earlier single-layer and two-layer exports. Apply only the latest cumulative patch to the recorded base; do not stack the exports.

## Note for Giri

The smooth weighted attitude error in geometric MRAC is proportional to $\sin\psi$ for pure yaw. At an exact stationary 180° error it gives zero restoring torque, even with positive distinct attitude weights. The adaptive terms also vanish in the stationary zero-regressor case. Changing gains does not remove this equilibrium.

**Giri: we are proposing three alternatives to your geometric MRAC family, including its existing two-layer and NA/EBCI variations.** They are separate controller choices to review and compare; they are not three corrections to enable together, and the third is not asserted to reproduce the existing NA/EBCI algorithm.

| Alternative | Outer loop | Inner loop |
|---|---|---|
| 1. Single-layer direct MRAC | Existing platform position law retained | Direct quaternion MRAC with hysteretic branch selection |
| 2. Two-layer direct MRAC | New position reference and error-transient models, with adaptive error-feedback gain | New attitude reference and error-transient models, with direct quaternion MRAC |
| 3. Theorem 10.2 MRAC | Continuous-clamping MRAC with weighted projection, based on the book's Theorem 10.2 | The same single-layer direct quaternion MRAC as alternative 1 |

All three adapt independent controller gains. Alternatives 2 and 3 transport QUADM/X8 body drag and QRBP wind-frame force uncertainty consistently in both the force and adaptive update. Theorem 10.2 is applied **only to the outer loop**. Its clamping and projection are not inserted into the attitude law. Alternative 1 retains the existing outer-loop qualifications; its complete position law is not rederived here.

**Please read the full [derivation.md](derivation.md)**, including the matching assumptions, initialization, switching maps, parameter metrics, position–attitude residual and limits of the continuous-time proof. Section 11 derives the Theorem 10.2 outer loop, its frame-correct projected update, clamping formula, ultimate set and sampled containment. The additional layer in alternative 2 prescribes an autonomous error transient; it does not automatically prescribe the actual adaptive tracking rate. Alternative 3's guarantee depends on valid uncertainty bounds, including the thrust-direction residual. The coupled host tests do not constitute full-vehicle SIL or flight qualification.

The new gains are deliberately unset. Please select and tune them at **100 Hz**, then run the production build and the normal simulator/flight acceptance sequence. Old numerical gains have been preserved, but the new laws require their own gain blocks and do not inherit the old rotational or two-layer robustification. No online physical inertia or mass estimator, actuator-policy change, automatic flight abort, or new runtime validation loop was added.

## Implementation conventions

Dr. L'Afflitto confirmed Giri's requirements on December 10, 2026: **code must be duly commented, and numerical linear algebra must use Eigen**. Apply these requirements to future changes as well as this handoff. Comments must explain function purpose, coordinate frames, units, state/regressor ordering, initialization, nontrivial mathematical operations and integration/switching rules where relevant. Keep them concise and consistent with the implemented equations.

The shared MRAC kernels and generator use fixed-size Eigen matrices, vectors, quaternions, products and factorizations. The existing Boost.Odeint flat buffers are integration-interface storage; control calculations use Eigen. The three projection objects are a collection of solver objects, each using Eigen internally. These interface/object containers are not substitute linear-algebra implementations.

The comment review expanded the shared kernels, all four controller adapters and their member/header/logger descriptions, and the corrected backstepping logarithm. All 18 edited C++ files retain identical non-comment tokens; all gain JSON files are unchanged. The 46 scope/order checks pass. This revision changes comments and documentation only, so the previously recorded numerical results continue to apply.

The earlier mission decision allowed an Euler pitch-domain restriction. The subsequent QRBP requirement above supersedes that decision for QRBP; this increment does not claim that the retained Euler attitude law meets the unrestricted-attitude requirement.

## FS-017 generator integrated with all three alternatives

Section 12 of [derivation.md](derivation.md#12-fs-017-proposed-attitude-reference-generator-and-its-mrac-coupling) derives the common dynamic attitude reference now implemented in all three alternatives on QUADM, QRBP and X8. It retains a valid reference near zero force, reduces heading correction near alignment, and handles antipodal force changes through a retained transport frame. Attitude, body rate and body acceleration come from the same reference states. Thrust magnitude remains the requested force norm. The dedicated QUADM two-layer entry uses the same generator.

**Giri: the common generator is now included in the cumulative implementation proposal.** Please review Section 12.13 for its 100 Hz discretization, gain conditions, initial command selection and output timing. The generator feeds the existing MRAC reference models; it does not change their torque, position or adaptive laws. Its initial command is independent of the measured attitude, preserving the two-layer error transient. The superseded force/rate differentiators and their twelve packed states have been removed from these four entries; the legacy `FILTERS` JSON values remain archived and are no longer read there.

The generator adds finite response time. Its force residual and the attitude contribution must both be included in the outer-loop argument. Theorem 10.2 needs a valid bound covering them; a bounded persistent residual alone does not prevent drift in raw MRAC. The host tests include a slower, locally admissible generator that misses the coupled recovery criterion, and separate Theorem 10.2 runs that check the declared residual bound at every sample. Select the generator bandwidth jointly with the controller gains. All production generator settings remain null for tuning.

The latest cumulative handoff includes the implementation and updated derivation. It supersedes the earlier controller-only archive and theory-only revision. Do not stack their patches. The 100 Hz rate, actuator mapping/policy, direct adaptive laws, default controller and dependencies are preserved. Full ROS build, vehicle timing, Chrono SIL, HIL and flight acceptance remain for the vehicle workspace.

## Coverage and selection

| Platform/controller entry | `single_layer` | `two_layer` | `theorem_10_2` |
|---|---|---|---|
| QUADM `MRAC_GEOMETRIC` | Alternative 1 | Alternative 2, both loops | Alternative 3, Theorem 10.2 outer only |
| QRBP `MRAC_GEOMETRIC` | Alternative 1 | Alternative 2, both loops | Alternative 3, Theorem 10.2 outer only |
| X8 `MRAC_GEOMETRIC` | Alternative 1 | Alternative 2, both loops | Alternative 3, Theorem 10.2 outer only |
| QUADM `MRAC_GEOMETRIC_2L` | Forces alternative 2 | Alternative 2 | Forces alternative 2; select the base entry for alternative 3 |

For each base controller, set the existing gains file's new key:

```json
"MRAC_VARIANT": "theorem_10_2"
```

For the other alternatives, use `single_layer` or `two_layer` in that field. In `two_layer` mode both loops switch together at startup. The compile-time platform/controller selector and current default controller are unchanged. QUADM's existing `MRAC_GEOMETRIC_NA_EBCI` source/selector is retained for comparison and keeps its own audit scope; selecting that entry does **not** activate the new Theorem 10.2 law. The proposed replacement family is available through the three base entries above. No normalized-adaptation behavior is implicitly inherited.

A missing variant key defaults to the base single-layer architecture for compatibility; an invalid value is rejected. Runtime mode switching is not implemented. Construct a fresh controller to change architecture.

## Gain-file contract

The active attitude block is `HYBRID_ROTATIONAL` for alternatives 1 and 3, or `HYBRID_ROTATIONAL_2L` for alternative 2. The active new position block is `TWO_LAYER_TRANSLATIONAL` for alternative 2 or `VS_TRANSLATIONAL` for alternative 3. Alternative 1 reads the legacy position/robustification blocks.

Matrices in the **new** blocks are plain nested arrays, without `scaling_coef`. Three-element arrays specify diagonal matrices. All new entries currently contain `null`; constructor validation rejects an unfilled selected block before the control timer starts. Unselected blocks may remain null. The validation checks mathematical inputs and the autonomous position models' 100 Hz stability; it is not a flight clearance certificate.

| Attitude field | Required value |
|---|---|
| `reference_damping` | Three finite positive entries of $D_m$ |
| `tracking_damping` | Three finite positive entries of $D_s$ |
| `reference_stiffness` | Finite positive $k_m$ |
| `tracking_stiffness` | Finite positive $k$ |
| `attitude_rate_gain` | Finite positive $\lambda$ |
| `reference_hysteresis` | $0<\delta_m<1$ |
| `tracking_hysteresis` | $0<\delta<1$; used for both corrective and transient attitude branches |
| `Gamma_s`, `Gamma_r` | Symmetric positive-definite $3\times3$ matrices |
| `Gamma_Theta` | Symmetric positive-definite $N_R\times N_R$ matrix |

| Two-layer position field | Required value |
|---|---|
| `reference_position_gain`, `reference_velocity_gain` | Three finite positive entries of $K_{pm},K_{dm}$ |
| `transient_position_gain`, `transient_velocity_gain` | Three finite positive entries of $K_{pt},K_{dt}$ |
| `position_error_weight`, `velocity_error_weight` | Three finite positive diagonal entries of $Q_p,Q_v$ |
| `Gamma_x`, `Gamma_g` | Symmetric positive-definite $6\times6$ matrices |
| `Gamma_r` | Symmetric positive-definite $3\times3$ matrix |
| `Gamma_Theta` | Symmetric positive-definite $N_F\times N_F$ matrix |

Every selected architecture additionally requires `ATTITUDE_GENERATOR`:

| Field | Meaning and required value |
|---|---|
| `force_damping`, `force_stiffness` | Three positive diagonal entries of $D_F$ and positive $k_F$ |
| `heading_damping`, `heading_stiffness` | Positive $d_\psi,k_\psi$ |
| `force_off`, `force_on`, `force_full` | Force thresholds in N, strictly positive and increasing |
| `heading_off`, `heading_on`, `heading_full` | Projection-norm thresholds, strictly increasing between zero and one |
| `force_hysteresis`, `heading_hysteresis` | Branch hysteresis widths strictly between zero and one |
| `antipodal_chart_on`, `antipodal_chart_off` | Ordered cosine thresholds between -1 and zero, with resolvable double-precision denominator margins |
| `initial_reference_quaternion` | Unit fallback mission attitude in **w,x,y,z** order; used when the initial command cannot fully determine attitude |
| `initial_reference_rate` | Three finite initial body-rate components in rad/s, expressed in the selected initial reference frame |

The generator reader checks $0.01\max_i(D_F)_{ii}\le1$, $0.01d_\psi\le1$, $0.01k_F<4\min_i(D_F)_{ii}$ and $0.01k_\psi<4d_\psi$. These are rate-containment and local sampled-model conditions, not a vehicle stability or flight-clearance certificate. A reliable initial force and heading determine the initial command attitude; otherwise the configured fallback frame supplies missing orientation. Measured attitude is not substituted for that mission reference. `initial_reference_rate` may be zero, but it must be supplied explicitly.

| Platform | Attitude $N_R$ | Position $N_F$ |
|---|---:|---:|
| QUADM, including dedicated two-layer entry | 5 | 3 |
| QRBP | 8 | 2 |
| X8 | 5 | 3 |

Each position reference/transient axis must also satisfy $k_d>0.01k_p$ and $4-0.02k_d+0.0001k_p>0$. The reader constructs $P$ from $A_t^\top P+PA_t=-\operatorname{diag}(Q_p,Q_v)$ using the formula in the derivation. There is no scalar restriction on the adaptation matrices. Attitude damping is diagonal rather than one common scalar.

The two-layer position law has no integral feedback. Its additional regressor is the first-layer error $e$, and its adaptive multiplier uses $\varepsilon=e-e_t$. The new attitude law uses the quaternion-composed target and its second-layer deviation. Reusing the old gains, error signals, projection or leakage settings without rederivation would change these laws.

The `VS_TRANSLATIONAL` block uses the following independent settings:

| Theorem 10.2 position field | Required value |
|---|---|
| `reference_position_gain`, `reference_velocity_gain` | Three positive diagonal entries of $K_p,K_d$; same 100 Hz Schur condition as above |
| `position_error_weight`, `velocity_error_weight` | Three positive entries of $Q_p,Q_v$; $P$ is constructed from the ordinary reference model |
| `Gamma_x`, `Gamma_r`, `Gamma_Theta` | SPD $6\times6$, $3\times3$, and $N_F\times N_F$ matrices; assembled into block-diagonal $\Gamma$ |
| `mass_min`, `mass_max` | Positive admissible mass interval in kg, containing the platform nominal mass; $\underline\lambda=1/m_{\max}$ |
| `residual_acceleration_bound` | Finite $\bar\xi\ge0$ bounding the norm of the full residual in the six-state error equation; for force residuals, divide the force bound by $m_{\min}$ |
| `clamp_inner_width`, `clamp_outer_width` | $0<\delta_{\rm in}<\delta$, applied to $\|B_0^\top Pe\|$ |
| `force_coefficient_column_bounds` | Three nonnegative upper bounds on the norms of the columns of the constant force-coefficient matrix in its body/wind frame |
| `projection_inner_radius`, `projection_outer_radius` | Three positive radii each; outer greater than inner; inner sets must contain all ideal gains admitted by the declared mass/coefficient bounds |

The projection sets are centered at the nominal direct gains, separately for each column. The startup reader verifies their containment inequality from Section 11.3. The existing weighted projector is reused for both continuous derivatives and completed 0.01 s steps. These are parameter bounds, not physical-state constraints or actuator limits. The uncertainty bounds still need physical justification; constructor validation does not establish them. Alternative 3 has no position transient, $K_g$, integral feedback, old leakage or normalized adaptation.

## Evidence and remaining validation

The common generator passed **1,204,844** numerical checks, including exact/near singular commands, quaternion representations, switching, rate bounds, manifold preservation, the force residual and the rate/acceleration identities. The latter finite-difference residuals were below $1.2\times10^{-9}$. Halving the step from 0.01 to 0.005 s approximately halved the moving-reference error against a 0.00025 s reference, consistent with the documented integration order. All runtime checks used fixed-size Eigen operations with allocation disabled and undefined-behavior sanitization enabled.

All **12 entry/mode combinations** passed the extracted-production adapter checks, including the dedicated two-layer entry under all accepted selector strings. The suite executes the actual initialization and run bodies, checks the generator advances once per sample, verifies removal of the old filter dependency, exercises singular commands through the MRAC adapter, preserves the two-layer transient, and checks matching CSV column counts.

The coupled suite passed **210 runs at 100 Hz**. Of these, 168 are stress/recovery runs, including moving position and heading commands; 42 additional Theorem 10.2 runs check the declared residual bound at every sample. Cases use near/exact ±180° yaw, nominal and ±20% mass/inertia scaling and matched force functions. Across these runs, the largest final position error was **0.0218893 m** and largest final generated-attitude error was **0.0261118°** at 60 s. The bounded cases remained below 0.126025 m/s² against a declared 0.2 m/s² geometric-residual bound.

The larger-error Theorem 10.2 stress cases recovered but exceeded that bound. They are recovery tests outside its declared envelope; they do not verify the theorem there. The bounded cases deliberately use a smaller initial-position/trajectory envelope, with the same half-turn yaw cases and mass/inertia uncertainty. The raw MRAC and full-cascade qualifications remain in the derivation.

A slower synthetic generator passed the local startup inequalities but missed the two-layer 60 s position criterion: 0.09934 m against 0.06 m. The passing coupled fixture uses faster generator dynamics. This is evidence that generator bandwidth must be selected jointly with the controller, not a flight tuning prescription or proof of instability of the slower configuration. All synthetic settings and reproducible checks are in [Findings.md](Findings.md).

The earlier controller-only attitude, position, Theorem 10.2 and logarithm checks remain evidence for the unchanged kernels. The current scope checks preserve actuator handling, legacy numeric JSON, default selection, dependencies, 100 Hz rate and the separately authorized backstepping-log correction. No new change was made to any MRAC force, torque or adaptive law during generator integration.

Host adapters replace ROS/publication and Boost/logging drivers with fixtures and use a rigid-body plant. They omit motor/ESC/PX4 dynamics, full aerodynamics, actuator saturation and sensor pipelines. **The production ROS/PX4 build, vehicle timing, full Chrono SIL, HIL and flight tests were not run.** Giri retains gain selection and vehicle acceptance.

Logs retain architecture versions **2 = alternative 1**, **3 = alternative 2**, **4 = alternative 3**, and add **attitude generator version 1** with states, modes, branches, weights, switches and force residuals. Use column labels. The CSV “Total force realization residual” contains the complete geometric term; actual allocation and other unmodeled forces still belong in the disturbance budget. Outer-loop projection does not bound inner-loop adaptive parameters.

## Audit work list — separate from upload files

| Audit scope | This handoff | Still open |
|---|---|---|
| YAW-06; CS-02/03/08/10 | Three replacement alternatives, including both-loop two-layer and Theorem 10.2 outer-loop versions | Giri architecture review, tuning and vehicle acceptance; the old NA/EBCI source retains its own scope |
| FS-017, backstepping log component | Numerical principal-log evaluation corrected | Log cut-locus/domain qualification and backstepping tuning |
| FS-017, desired-axis component | Shared generator implemented and host-tested in all three MRAC alternatives on all surveyed platforms | Giri tuning, noncircular cascade/residual bounds, sampled-vehicle and flight acceptance; backstepping command generation retains separate scope |
| CS-03 / FS-032, two-layer matching | Derives and replaces the selected QUADM two-layer position/attitude laws, with shared implementations on QRBP/X8 | Full cascade/residual and sampled adaptive-vehicle guarantees; legacy single-layer and NA/EBCI findings are not closed |
| WNG-003 / FS-028 | Alternative 3 outer loop uses derived weighted column projection and sampled containment; the new attitude laws and alternative 2 retain their derived raw updates | No projection or drift guarantee is transferred to the inner loop, alternative 2 or other controllers |

Historical register rows and notes are preserved. No issue is marked flight-complete by this handoff.

## Files to upload

Use the cumulative patch in the handoff, based on `dev` at `d229b06`. It contains the following 26 repository files. The source changes are limited to the authorized controller alternatives, their shared reference generator and the separately authorized logarithm correction.

| Group | Files |
|---|---|
| Shared implementation | `src/acsl_flight/include/utils/flightstack_helpers/control_law_helpers.hpp` |
| QUADM base MRAC | Its controller `.hpp`, `_members.hpp`, `.cpp`, `_logger.cpp`, and `gains_MRAC_GEOMETRIC.json` |
| QRBP base MRAC | Its controller `.hpp`, `_members.hpp`, `.cpp`, `_logger.cpp`, and `gains_MRAC_GEOMETRIC.json` |
| X8 base MRAC | Its controller `.hpp`, `_members.hpp`, `.cpp`, `_logger.cpp`, and `gains_MRAC_GEOMETRIC.json` |
| QUADM dedicated two-layer MRAC | Its controller `.hpp`, `_members.hpp`, `.cpp`, `_logger.cpp`, and `gains_MRAC_GEOMETRIC_2L.json` |
| Backstepping | `src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp`, only `so3LogVee` |
| Review documents | `docs/AUDIT-PATCH-NOTES.md`; this README; `Findings.md`; `derivation.md` |

Full relative paths are carried by the patch. No CMake, dependency, platform constants, actuator mapping, control-period or default-selector changes are included. The proposal is local and has not been pushed or sent to Giri.

The generator integration remains within these same 26 files. It adds no standalone production source, configuration file, test framework or dependency. Reproducible host checks are embedded in Findings.md. The latest patch includes both the three MRAC alternatives and the generator; the audit work list remains separate from this upload-file list.
