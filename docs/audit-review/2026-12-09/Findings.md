# Control-system consistency audit

**Date:** December 9, 2026 (America/New_York).\
**Repository and branch:** [ACSL-flightstack-winged, dev](https://github.com/andrealaffly/ACSL-flightstack-winged/tree/dev).\
**Inspected revision:** [2da0f6cac1f13c053f18963b5f70c62f05cb9465](https://github.com/andrealaffly/ACSL-flightstack-winged/commit/2da0f6cac1f13c053f18963b5f70c62f05cb9465). The remote dev head was checked again and still matched.

This list has **one work entry per controller implementation**, including separate entries where the same controller family is implemented on different platforms. CS-01–CS-10 identify these groups; they do not replace any FS, YAW or WNG issue code. A shared problem keeps the same issue code wherever it occurs.

The review covers source equations, state and regressor dimensions, shipped gain files, command construction and filtering, adaptive-update signs and projection, and the observer/differentiator variants. NMPC and NMPC_HYBRID are excluded. Controllers mentioned in earlier work but absent from this dev branch, such as MRAC_PID, are not counted as implementations reviewed here.

Giri's supplied AUDIT-PATCH-NOTES.md governs the historical dispositions. Its original rows and explanatory notes are preserved. Accepted frame, quaternion, feedforward, leakage-sign and filter-startup corrections are not reported again as unfixed defects. Mathematical qualifications below identify precisely what remains beyond those corrections. The absence of the proposed replacement direct-MRAC controller is not a defect.

**Implementation update:** WNG-003 is implemented on dev for CS-05 only, with Dr. L’Afflitto’s explicit permission recorded on December 9, 2026 at 21:08 EST. The shared weighted projection helper and its three CS-05 call sites changed. Gains, selection flags, control rate and saturation policy are unchanged. The rate remains 100 Hz; retuning belongs to Giri. A subsequent authorized implementation addresses FS-028 parameter containment in CS-05 only; its derivation and validation are recorded below. Other proposed changes remain unimplemented.

**Correction recorded during the detailed CS-05 review:** The six geometric controllers' psi_user_unwrapped fields are computed but never read. Earlier statements that these six copies affect desired-yaw logging were incorrect; the logger uses psi_user. Their WNG-002 entries now describe unused computation. The active observer-input finding in CS-09 remains distinct. No original register row was edited.

## CS-01 — QUADM / PID

**Priority:** High.\
**Retained issue IDs:** YAW-07, FS-026, FS-017.\
**Location:** [PID_TD.cpp, rotational control](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/2da0f6cac1f13c053f18963b5f70c62f05cb9465/src/acsl_flight/src/control/platforms/quadm/control_algorithms/PID/PID_TD.cpp#L245); [QUADM filter constants](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/2da0f6cac1f13c053f18963b5f70c62f05cb9465/src/acsl_flight/include/control/platforms/quadm/quadm.hpp#L125).

**Relevant code:**

~~~cpp
cim.e_eta_rate << cim.eta_rot_rate - cim.eta_rot_rate_d;
cim.tau_rot_baseline << inertia_matrix_q * ( - cip.Kp_rot * cim.e_eta
                                             - cip.Kd_rot * cim.e_eta_rate
                                             - cip.Ki_rot * csm.e_eta_I
                                             + cim.eta_rot_acceleration_d
                                         );
~~~

**Audit work and evidence:**

- **YAW-07 — confirmed finite-angle dynamics inconsistency.** The feedback expression is an Euler-angle acceleration command, but multiplication by physical inertia makes it a body-angular-acceleration command. With `omega = T(eta) eta_dot`, exact Euler inversion requires accounting for `T` and `T_dot eta_dot`. This is separate from Giri's completed desired-yaw force-to-attitude correction.
- **FS-026 — confirmed scaling, intended compensation unresolved.** The cascaded roll/pitch acceleration filters have low-frequency derivative gain 0.15. The desired yaw acceleration enters separately. Their outputs cannot all be treated as exact derivatives of the corresponding desired rates without including the filter dynamics and scale.
- **FS-017 — domain qualification.** The measured Euler-rate map is singular at pitch ±pi/2. Retain the agreed discussion of operating domain and command degeneracies.

**Concrete case:** At roll 60°, pitch 0.4 rad and zero instantaneous angular rate, a virtual Euler acceleration `nu = (0,1,0)` gives actual Euler acceleration approximately `(0.36615,0.5,0.94025)` under the implemented nominal torque. This is an algebraic test of the mapping, not a flight trajectory.

**Next work:** Derive the intended finite-angle closed-loop equations and agree whether the controller is deliberately a local Euler approximation. Resolve filter semantics with Giri before any torque-law or gain change.

**Confidence / impact:** High for the mapping and scale facts; the applicable flight envelope and severity of the approximation need evaluation. Changing the mapping would change behavior and could require retuning. **Implemented: No.**

## CS-02 — QUADM / MRAC_GEOMETRIC

**Priority:** High for mathematical consistency; no instability demonstrated.\
**Retained issue IDs:** FS-004, FS-032, YAW-13, FS-026, FS-028, FS-017, YAW-06, WNG-002.\
**New shared issue:** WNG-003.\
**Location:** [MRAC_GEOMETRIC_TD.cpp, outer loop](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/2da0f6cac1f13c053f18963b5f70c62f05cb9465/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L342), [inner loop](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/2da0f6cac1f13c053f18963b5f70c62f05cb9465/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_TD.cpp#L554).

**Relevant code:**

~~~cpp
cim.augmented_inner_loop_regressor << cim.tau_rot_baseline, cim.inner_loop_regressor;
Matrix<double, 1, 3> e_transpose_p_b = cim.omega_e.transpose() * cip.P_rot * cip.B_rot;
~~~

**Audit work and evidence:**

- **FS-004 / FS-032:** Reconcile reference-model matching with the retained attitude feedback, outer-loop integral state and projection sets. The pure rate-error/reference-model argument cannot simply assume those independent terms disappear. See evidence E3.
- **YAW-13:** The implemented weighted cross-product expression agrees with the equation cited by Giri. It must still be reconciled with the exact body-rate and potential conventions in the claimed Lyapunov argument. E4 demonstrates why a particular trace-potential gradient identity cannot be substituted without checking. No transpose change is prescribed.
- **FS-032:** The drag regressor uses body velocity while its learned correction is added in inertial coordinates without an explicit attitude transport. A constant matching matrix across arbitrary attitudes needs justification; a bounded-residual interpretation needs a stated domain.
- **WNG-003 / FS-028:** Distinguish the continuous-time projection/metric issue from finite-step containment; E1–E2 provide counterexamples.
- **FS-026 / FS-017 / YAW-06:** Include command-filter dynamics, zero-force/heading-collinearity cases and the known half-turn equilibria in the operating assumptions. YAW-06 remains documentation/testing only.
- **WNG-002 — scope corrected during the CS-05 review:** The desired-yaw unwrapping helper is flawed, but its result is assigned and never read. The earlier logging-impact claim was incorrect; see the CS-05 correction. No control or log effect is established for this copy.

**Next work:** Produce one joint attitude/rate and outer-loop matching argument for the existing implementation, including its integral states, residual uncertainty and actual parameter bounds. Review the projection operator separately from any replacement-controller research.

**Confidence / impact:** High for source relationships and counterexamples; completeness of a suitable alternative stability proof is unresolved. The corrected feedforward and leakage signs are accepted. **Implemented: No.**

## CS-03 — QUADM / MRAC_GEOMETRIC_2L

**Priority:** High for matching and adaptive-update consistency.\
**Retained issue IDs:** FS-004, FS-032, YAW-13, FS-026, FS-028, FS-017, YAW-06, WNG-002.\
**New shared issue:** WNG-003.\
**Location:** [MRAC_GEOMETRIC_2L_TD.cpp, auxiliary model](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/2da0f6cac1f13c053f18963b5f70c62f05cb9465/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD.cpp#L221), [two-layer error and update](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/2da0f6cac1f13c053f18963b5f70c62f05cb9465/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_2L/MRAC_GEOMETRIC_2L_TD.cpp#L420).

**Relevant code:**

~~~cpp
cim.e_aux_tran_dot << cip.A_aux_tran * csm.e_aux_tran;
cim.eps_tran << cim.e_tran - csm.e_aux_tran;
cim.mu_tran_two_layer << csm.K_hat_g_tran.transpose() * cim.e_tran;
~~~

**Audit work and evidence:**

- **FS-032 — two-layer qualification:** The auxiliary initialization, `epsilon = e - e_aux`, use of `P` from `A_aux`, and corrected sign of the additional gain update are internally consistent. However, the proof must show that the *implemented* plant/error dynamics can match `A_aux` with all ideal gains inside the chosen projection sets, while accounting for the outer integral state.
- An illustrative nominal test, holding the other adaptive corrections at zero and considering the six-state proportional/derivative part alone, requires a `K_g` Frobenius norm about **42.166** to replace the baseline poles by the auxiliary poles. Its configured outer projection radius is about **10.002**. This does **not** prove that combined matching through all adaptive matrices is impossible; it shows why feasible ideal gains must be exhibited rather than presumed.
- **WNG-003 / FS-028:** The extra `Gamma_g` is anisotropic and relatively large; it participates in both the weighted-projection question and the finite-step question.
- The geometric inner-loop, body-drag-frame, filter and attitude-domain concerns from CS-02 apply unchanged. WNG-002 concerns an unused desired-yaw result here; the earlier logging-impact claim was corrected during the CS-05 review.

**Next work:** Derive the complete two-layer error system and identify a feasible ideal-parameter set, or state the residual and ultimate-bound interpretation. Keep the completed leakage correction closed.

**Confidence / impact:** High for the equations and isolated matching calculation; the full combined matching conclusion remains open. Any gain change belongs to Giri. **Implemented: No.**

## CS-04 — QUADM / MRAC_GEOMETRIC_NA_EBCI

**Priority:** High for the inherited MRAC questions; Medium for the EBCI-specific hypothesis check.\
**Retained issue IDs:** FS-004, FS-032, YAW-13, FS-026, FS-028, FS-017, YAW-06, FS-033, WNG-002.\
**New shared issue:** WNG-003.\
**Location:** [MRAC_GEOMETRIC_NA_EBCI_TD.cpp, translational EBCI](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/2da0f6cac1f13c053f18963b5f70c62f05cb9465/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD.cpp#L462), [rotational EBCI](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/2da0f6cac1f13c053f18963b5f70c62f05cb9465/src/acsl_flight/src/control/platforms/quadm/control_algorithms/MRAC_GEOMETRIC_NA_EBCI/MRAC_GEOMETRIC_NA_EBCI_TD.cpp#L688).

**Relevant code:**

~~~cpp
cim.mu_ebci_tran = -(cip.xi_bar_d_tran / cip.lambda_bar_tran)
                  * (BPe_tran / BPe_tran_norm)
                  * sum_Pe_tran;
~~~

**Audit work and evidence:**

- The base MRAC questions in CS-02 remain; the additional robust input does not itself establish the missing matching or projection inequalities.
- **FS-033 — specific EBCI hypothesis question:** Identify the precise disturbance inequality, input-gain normalization, units, and residual bound that justify `xi_bar_d`, `lambda_bar` and the activation threshold. The code uses `B_tran = [0; I]` while the physical force-to-acceleration gain is `1/MASS ≈ 0.77555`; `lambda_bar_tran = 1` is described only as “scaling.” **If** it is meant to be a lower bound on that physical gain, it is too large. If another normalization is intended, document that normalization. This is a conditional concern, not a confirmed wrong gain.
- The EBCI magnitude is proportional to `||Pe||_1` and is switched off below `||B^T Pe|| = 10^-5`. The promised error bound must therefore include these exact choices; the implementation cannot be justified merely by calling the term “error bounding.”
- WNG-002 concerns an unused desired-yaw result here; the earlier logging-impact claim was corrected during the CS-05 review.

**Next work:** Supply an implementation-specific EBCI inequality and resulting bound for both loops. This narrows FS-033 to a mathematical question; it does not reopen a generic requirement for new testing infrastructure.

**Confidence / impact:** High for the implemented formula; conditional for the interpretation of its constants and the claimed guarantee. No evidence here establishes that EBCI destabilizes the controller. **Implemented: No.**

## CS-05 — QUADM / BACKSTEPPING_GEOMETRIC

**Detailed review completed:** December 9, 2026 (America/New_York).\
**Priority:** High. **Disposition:** Remains open.\
**Issue identifiers retained:** WNG-003, FS-028, FS-026, FS-025, FS-032, FS-017, YAW-06, WNG-002.\
**Accepted correction:** YAW-14.\
**Revision:** [2da0f6cac1f13c053f18963b5f70c62f05cb9465](https://github.com/andrealaffly/ACSL-flightstack-winged/commit/2da0f6cac1f13c053f18963b5f70c62f05cb9465); the remote dev head still matched at the completion of this review.

**WNG-003 is implemented on dev:** projection now uses the existing adaptive-gain metric in the three affected CS-05 paths. The implemented diff appears below. The subsequent FS-028 correction implements finite-step parameter containment in CS-05, as described below. Neither correction establishes the complete outer-loop matching argument, vehicle-state barrier invariance, or a nonlinear flight guarantee. Gains and the 100 Hz rate are unchanged; Giri retains retuning responsibility. Other CS-05 findings remain open.

No new issue code is assigned. This section adds evidence and proposed dispositions to the existing codes. Giri's register rows and explanations are unchanged.

### Results and dispositions

| Issue | Finding | Disposition |
|---|---|---|
| WNG-003 | The reviewed implementation could increase weighted parameter-error energy relative to the raw update. | Weighted projection implemented for the three affected CS-05 paths; verification recorded below. Other controller groups remain open. |
| FS-028 | The uncorrected 10 ms update reaches a rotational column norm of 0.617933, above the outer radius 0.25. | Discrete weighted parameter projection implemented for all four CS-05 adaptive blocks. The counterexample now stays at 0.25 within roundoff. Plant-barrier invariance and other controllers remain open. |
| FS-032 | An augmented outer storage reproduces the implemented adaptive multiplier; scalar-mass matching and sufficient full-inertia projection conditions are derived. Drag-frame and off-diagonal gyro residuals still require a declared uncertainty domain. | Partly resolved analytically. Shared parameter validation and startup gate implemented; actual bounds and complete robust/cascade argument remain open. |
| FS-026 | Force and angular-acceleration filters have low-frequency derivative gains 0.5 and 0.1. The force filter also makes the constructed desired rate differ from the actual rate of the commanded attitude. | Keep Duy Ahn/Giri's tuning task; include both derivative residuals in the analysis. |
| FS-025 | The nominal stationary-reference small-signal model is locally stable at 100 Hz; Giri reports nonlinear divergence at that rate for the tested mission. | Retuning and nonlinear acceptance remain with Giri at 100 Hz. |
| FS-017 / YAW-06 | The rotation logarithm returns zero for an exact half-turn matrix and loses accuracy near pi. Force and heading degeneracies also remain. | Document and test the operating domain. No hybrid redesign. |
| WNG-002 | The flawed unwrapped-yaw result is computed but never consumed in CS-05. The earlier logging-impact claim was incorrect. | Low-priority unused-code removal proposed; no CS-05 torque or log defect from this helper. |

### What remains accepted

The corrected right Jacobian, frame transport in alpha_dot, gyroscopic torque, sign of feedforward, common acceleration command in the baseline and inertia-regressor block, and factor two in the barrier gradient are present. YAW-14 remains accepted.

The factor H/s_max^2 in the constrained attitude coupling is consistent with scaling the attitude energy by 1/s_max^2. It is not a new missing-factor defect. The derivation below makes the scaling explicit.

The current parameters mean

\[
\Gamma_{\rm adap}=\operatorname{diag}
\left(
0.0033338035804083\,I_6,\,
0.0000033338035804083\,I_3
\right),
\qquad
M=0.00015625\,I_3,\qquad s_{\max}=0.5.
\]

Thus the configured state constraint is **norm(s) < 40 rad/s**, not norm(s) < 0.5 rad/s. This is a reading of the supplied scaling, not a recommendation to change a gain.

### WNG-003 — projection uses the wrong adaptive-gain metric

**Severity:** High for the adaptive stability argument. Closed-loop instability from this mechanism has not been demonstrated.

**Locations:** [rotational update and projection](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/2da0f6cac1f13c053f18963b5f70c62f05cb9465/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp#L632-L646); [outer-loop projections](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/2da0f6cac1f13c053f18963b5f70c62f05cb9465/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp#L437-L466); [shared column operator](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/2da0f6cac1f13c053f18963b5f70c62f05cb9465/src/acsl_flight/include/utils/adaptive_laws/operators/projection_operator.hpp#L354-L400).

**Code:**

~~~cpp
cim.Theta_hat_rot_dot = cim.adaptive_scale
                         * cip.Gamma_adap
                         * (cim.augmented_inner_loop_regressor * cim.s_backstepping.transpose())
                         * cim.adaptive_metric;
~~~

The helper then subtracts a multiple of the Euclidean normal, although the derivative has already been multiplied by Gamma.

For one column, let v be the raw derivative, n the gradient of the convex function, and

\[
f(\theta)=\frac{\|\theta\|^2-0.0225}{0.04}.
\]

When projection is active, the reviewed correction and the weighted correction are

\[
P_{\rm old}=v-f\,n\frac{n^{\mathsf T}v}{n^{\mathsf T}n},
\qquad
P_{\Gamma}=v-f\,\Gamma n
              \frac{n^{\mathsf T}v}{n^{\mathsf T}\Gamma n}.
\]

The required column inequality is

\[
(\theta-\theta^\star)^{\mathsf T}\Gamma^{-1}
(P_{\Gamma}-v)\le0,
\qquad \|\theta^\star\|\le0.15.
\]

Indeed, in the active branch,

\[
(\theta-\theta^\star)^{\mathsf T}\Gamma^{-1}(P_{\Gamma}-v)
=-f\,\frac{[(\theta-\theta^\star)^{\mathsf T}n]\,
                   (n^{\mathsf T}v)}
                 {n^{\mathsf T}\Gamma n}\le0.
\]

The denominator is positive for symmetric positive-definite Gamma. Convexity gives the nonnegative first bracket when theta is outside the inner ball and theta-star is inside it. The other factors have the stated signs by the activation condition. In the inactive branch the difference is zero.

For the outer-loop matrix ball, use the Frobenius inner product and the correction

\[
D_{\Gamma}
=D-f\,\Gamma\widehat\Theta\,
 \frac{\langle\widehat\Theta,D\rangle_F}
      {\langle\widehat\Theta,\Gamma\widehat\Theta\rangle_F}.
\]

This preserves the existing whole-matrix ball rather than changing it to separate column balls.

**Concrete case:** Use the shipped 9-by-9 Gamma above. Let e_i denote coordinate i of a nine-vector, and set

\[
\theta=\frac{0.16}{\sqrt2}(e_1+e_7),\quad
\theta^\star=0.15\,
  \frac{\Gamma^{-1}\theta}{\|\Gamma^{-1}\theta\|},\quad v=\theta.
\]

Put these in the first columns; all other columns are zero. Set the projection gate to phi=(0.1,0,0), with the shipped robust_mu=0. The estimate is inside the outer ball and the ideal column is inside the inner ball. The compiled baseline helper gives

\[
(\theta-\theta^\star)^{\mathsf T}\Gamma^{-1}(P_{\rm old}-v)
=+96.6545457296.
\]

The modified helper gives -0.4000235830. The positive current result disproves the general weighted projection inequality. This is a helper-level counterexample; it does not assert that this particular raw update and estimate occur on a flight trajectory.

**Affected CS-05 paths:** rotational Theta_hat_rot, translational K_hat_x_tran, and translational K_hat_r_tran. The current translational Gamma_Theta is 0.002 times identity, so that path does not have this unequal-gain defect. The other controller groups retain their existing WNG-003 entries.

**Implemented diff relative to the reviewed commit:**

~~~diff
--- a/src/acsl_flight/include/utils/adaptive_laws/operators/projection_operator.hpp
+++ b/src/acsl_flight/include/utils/adaptive_laws/operators/projection_operator.hpp
@@ -219,6 +219,28 @@
   Eigen::Map<Eigen::Matrix<double, Rows1, Cols1>> projected_matrix(vector_projection_output.projected_vector.data());

   return {projected_matrix, vector_projection_output.projection_operator_activated};
+}
+
+/* Apply ball projection in the adaptive-gain metric. Gamma must be symmetric positive definite. */
+template <typename Derived1, typename Derived2, typename Derived3>
+inline MatrixProjectionOutput<Derived1> projectionMatrix(
+  const Eigen::MatrixBase<Derived1>& matrix,
+  const Eigen::MatrixBase<Derived2>& matrix_d,
+  const double x_max, const double epsilon,
+  const Eigen::MatrixBase<Derived3>& Gamma)
+{
+  MatrixProjectionOutput<Derived1> output{matrix_d, false};
+  const double h_function = (matrix.squaredNorm() - x_max) / epsilon;
+  const double outward_rate = (matrix.cwiseProduct(matrix_d)).sum();
+  if (h_function > 0.0 && outward_rate > 0.0) {
+    const Eigen::Matrix<double, Derived1::RowsAtCompileTime, Derived1::ColsAtCompileTime>
+      weighted_normal = Gamma * matrix;
+    const double normal_metric = (matrix.cwiseProduct(weighted_normal)).sum();
+    output.projected_matrix = matrix_d
+      - h_function * weighted_normal * outward_rate / normal_metric;
+    output.projection_operator_activated = true;
+  }
+  return output;
 }
 } // namespace _ball_

@@ -357,7 +379,8 @@
   const Eigen::MatrixBase<Derived3>& y,
   const double mu,
   const double x_max,
-  const double epsilon)
+  const double epsilon,
+  const Eigen::Matrix<double, Derived1::RowsAtCompileTime, Derived1::RowsAtCompileTime>& Gamma)
 {
   constexpr int Rows1 = Eigen::internal::traits<Derived1>::RowsAtCompileTime;
   constexpr int Cols1 = Eigen::internal::traits<Derived1>::ColsAtCompileTime;
@@ -390,9 +413,10 @@
     const double outward_rate = (gradient * theta_d_j)(0, 0);

     if (convex_output.h_function > 0.0 && outward_rate > 0.0) {
-      const double gradient_norm_squared = gradient.squaredNorm();
+      const Eigen::Matrix<double, Rows1, 1> weighted_normal = Gamma * gradient.transpose();
+      const double normal_metric = (gradient * weighted_normal)(0, 0);
       output.projected_matrix.col(j) = theta_d_j
-        - convex_output.h_function * gradient.transpose() * outward_rate / gradient_norm_squared;
+        - convex_output.h_function * weighted_normal * outward_rate / normal_metric;
       output.projection_operator_activated = true;
     }
   }
--- a/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp
+++ b/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp
@@ -440,7 +440,8 @@
       _ball_::projectionMatrix(csm.K_hat_x_tran,
                               cim.K_hat_x_tran_dot,
                               cip.projection_x_max_x_translational,
-                              cip.projection_epsilon_x_translational);
+                              cip.projection_epsilon_x_translational,
+                              cip.Gamma_x_tran);

   cim.K_hat_x_tran_dot = proj_op_output_K_hat_x_translational.projected_matrix;
   cim.proj_op_activated_K_hat_x_translational = proj_op_output_K_hat_x_translational.projection_operator_activated;
@@ -450,7 +451,8 @@
       _ball_::projectionMatrix(csm.K_hat_r_tran,
                               cim.K_hat_r_tran_dot,
                               cip.projection_x_max_r_translational,
-                              cip.projection_epsilon_r_translational);
+                              cip.projection_epsilon_r_translational,
+                              cip.Gamma_r_tran);

   cim.K_hat_r_tran_dot = proj_op_output_K_hat_r_translational.projected_matrix;
   cim.proj_op_activated_K_hat_r_translational = proj_op_output_K_hat_r_translational.projection_operator_activated;
@@ -643,7 +645,8 @@
             cim.log_Q_vee,
             cip.robust_mu,
             cip.projection_x_max_Theta_rotational,
-            cip.projection_epsilon_Theta_rotational);
+            cip.projection_epsilon_Theta_rotational,
+            cip.Gamma_adap);

     cim.Theta_hat_rot_dot = projection_output.projected_matrix;
     cim.proj_op_activated_Theta_hat_rotational = projection_output.projection_operator_activated;
~~~

The column helper has only one production caller in this revision. The new matrix overload leaves existing callers in other controller groups unchanged. Shared rollout beyond CS-05 remains a separate implementation step.

**Assumptions and limit:** This corrects the left Gamma metric. With diagonal positive input effectiveness Lambda, the full parameter-energy projection term is a positive weighted sum of these column inequalities. For a full non-diagonal physical inverse inertia, the trace contains cross-column terms. The complete proof must either account for those terms or explicitly bound the difference from a diagonal effectiveness model. This implementation alone does not settle that FS-032 question. It also retains the existing projection gate and does not fix FS-028.

**Impact:** No gain, rate, state layout, projection radius or nominal inward-update change. Outward adaptation in a projection shell changes. The extra work is a fixed-size Gamma-times-normal product in active branches: a 6-by-6 by 6-by-3 product, a 3-by-3 by 3-by-3 product, and at most three 9-by-9 matrix-vector products. There is no matrix inverse or dynamic allocation. Target execution time has not been measured.

**Verification after implementation:** The actual modified repository header compiled as C++17 with -O2 -Wall -Wextra -Werror -pedantic. The test seed was 20261209. All assertions passed for 10,000 cases each of the shipped 6-by-3 Kx matrix projection, 3-by-3 Kr matrix projection, and 9-by-3 rotational column projection, plus 10,000 matrix cases using a dense symmetric positive-definite metric. Checks covered the weighted inequality, continuous boundary tangency, scalar-gain equivalence, unchanged legacy overload, independent columns, inactive projection and unchanged gate behavior. All projection checks ran with Eigen heap allocation disabled.

The three exact changed production call expressions were extracted and compiled using their actual fixed-size member types and the gains loaded from the unchanged JSON file. The original rotational counterexample changed from +96.6545457296 to -0.4000235830. Git diff --check passed. Every parameter file was compared byte-for-byte to the base revision; controller_rate remains 10 ms, or 100 Hz.

**Remaining validation:** The environment has no colcon, so no production ROS/PX4 build was run. Giri should run colcon build --packages-select acsl_flight and the existing 100 Hz SIL cases, checking parameter norms, projection activation, tracking and requested torque. No SIL, HIL or flight validation was performed here.

**Confidence:** Confirmed algebraic defect; the weighted correction is implemented under the stated metric assumptions.

**Implemented:** Yes, for CS-05 only, with permission from Dr. L’Afflitto in this conversation. Authorization was recorded on December 9, 2026 at 21:08 EST:

> Go ahead and implement the WNG-003 correction for CS-05 on dev. Keep the control rate at 100 Hz and leave the gains unchanged.

Source files changed:

- src/acsl_flight/include/utils/adaptive_laws/operators/projection_operator.hpp
- src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp

The rotational helper receives Gamma_adap; the two affected translational calls receive Gamma_x_tran and Gamma_r_tran. The scalar-gain translational Theta path and the other controllers continue to use the existing matrix overload. The projection gate, radii and state integration are unchanged. WNG-002's unused-code proposal was not implemented. The shared WNG-003 register entry remains open for other controller groups and Giri's disposition.


### FS-028 — sampled parameter containment and the barrier

**Severity:** High for claims of guaranteed containment.

**Locations:** [barrier and update](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/2da0f6cac1f13c053f18963b5f70c62f05cb9465/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp#L580-L649); [held derivatives](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/2da0f6cac1f13c053f18963b5f70c62f05cb9465/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp#L343-L363); [integration](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/2da0f6cac1f13c053f18963b5f70c62f05cb9465/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp#L694-L696).

**Code:**

~~~cpp
cim.V_s = cim.s_backstepping.squaredNorm() / (2.0 * cim.barrier_h);
cim.adaptive_scale = 1.0 / cim.barrier_h;
cim.adaptive_metric = Eigen::Matrix3d::Identity() + 2.0 * cim.V_s * cip.M_constraint;
~~~

**Concrete case using the shipped parameters:** Take a stationary desired attitude and desired rate, phi=(0.1,0,0), omega=(29.5,0,0), and all rotational estimates zero. Then s=(30,0,0) and

\[
H=0.25-0.00015625(30)^2=0.109375>0.
\]

The implemented rotational law gives a first-column raw derivative norm of 61.7933136136. At zero estimate, the convex projection is inactive. Since all integrator stages reuse that derivative, the next column norm is

\[
\|\hat\theta_1^+\|=0.01(61.7933136136)
=0.6179331361>0.25.
\]

This was reproduced using the production column helper and the source update equations. The same step also passes through the weighted helper unchanged, so the WNG-003 implementation does not resolve FS-028.

This is a high-rate algebraic stress state admitted by the configured barrier, not a representative mission sample. Its requested roll torque is about -21.83 N m, outside the actuator capability. No claim is made that the operational trajectories reach this state. Its role is to refute an unconditional parameter-containment claim over the whole configured barrier interior.

Even at a parameter boundary where a continuous projection makes the derivative tangent, an explicit step generally moves outside the ball because of the positive squared-step term. For an Euler state prediction the analogous barrier identity is

\[
H(s+\Delta t\,a)
=H(s)-2\Delta t\,s^{\mathsf T}Ma
       -\Delta t^2a^{\mathsf T}Ma.
\]

The flight controller measures s rather than integrating that Euler prediction. Its all-time barrier claim therefore requires the actual plant evolution and moving command over the held-input interval, including behavior between samples.

**Implemented correction, CS-05 only:** Apply a discrete weighted projection to the completed adaptive step, after the existing Boost integration and before the next controller tick. The three translational estimates retain whole-matrix Frobenius balls. The rotational estimate retains three independent column balls. The outer radius remains sqrt(x_max + epsilon), which is 0.25 for every shipped block. The derivative projection, robust state gate and held-derivative integrator remain in place.

The finite-step correction is independent of the robust state gate: disabling a derivative correction must not allow a completed estimate to escape its set. Feasible completed updates pass through without a write. Filters, reference and integral states are not projected. The torque-hold response to a nonpositive barrier remains unchanged.

#### Discrete update and its metric

Let D_k be the derivative after the existing continuous projection, and let Z_k be the completed integration result. In exact arithmetic, the held-derivative scheme gives

\[
Z_k=\widehat\Theta_k+\Delta t D_k,\qquad \Delta t=0.01\ {
m s}.
\]

Use the existing positive-definite adaptive gain Gamma and the weighted norm

\[
\|E\|_{\Gamma^{-1},F}^2
=\operatorname{tr}(E^{\mathsf T}\Gamma^{-1}E).
\]

If norm(Z_k) <= R, leave Z_k unchanged. Otherwise set

\[
\widehat\Theta_{k+1}
=\underset{\|X\|_F\le\rho}{\operatorname{argmin}}\,
\frac12\|X-Z_k\|_{\Gamma^{-1},F}^2,
\qquad R=\sqrt{x_{\max}+\epsilon}.
\]

For a rotational column, use the same expression with the vector norm. In the mathematical construction rho may equal R. The implementation uses rho = R(1 - 32 epsilon_machine) only in the active branch, leaving room for roundoff in the final coordinate transformation. With the shipped values, rho is approximately 0.2499999999999982. Initialization checks that the ideal-parameter inner radius sqrt(x_max) is strictly smaller than rho.

The minimizer is unique. Its stationarity condition gives

\[
\Gamma^{-1}(X-Z_k)+\lambda X=0,
\qquad
X=(I+\lambda\Gamma)^{-1}Z_k,\quad \lambda>0.
\]

For Gamma = U diag(gamma_i) U^T and C = U^T Z_k, determine lambda from

\[
\sum_i\frac{\|C_{i,:}\|^2}{(1+\lambda\gamma_i)^2}=\rho^2.
\]

The left side is strictly decreasing. Factor Gamma once at initialization. In the control loop use the dimensionless multiplier beta = lambda gamma_min, relative eigenvalues g_i = gamma_i/gamma_min, and the bracket

\[
a=\frac{\|C\|_F}{\rho}-1>0,
\qquad \frac{a}{g_{\max}}\le\beta\le a.
\]

The upper endpoint is feasible. At most 64 geometric bisections refine this bracket; the upper endpoint is retained, and the loop stops when the midpoint can no longer separate the endpoints. Reconstruct X by row scaling in the eigenbasis. There is no matrix inverse, factorization, allocation or unbounded iteration in the control loop. Keeping a feasible endpoint gives containment in exact arithmetic even before the scalar solve converges. The minimizer and energy statement are evaluated to floating-point precision, not as an exact-arithmetic software guarantee for overflowing or non-finite computations.

#### Parameter-energy property and its limits

For any fixed ideal parameter Theta-star in the inner ball, the metric projection satisfies the variational inequality

\[
\left\langle X-\Theta^\star,\Gamma^{-1}(Z_k-X)\right\rangle_F\ge0.
\]

Expanding the squared distance gives

\[
\|X-\Theta^\star\|_{\Gamma^{-1},F}^2
\le\|Z_k-\Theta^\star\|_{\Gamma^{-1},F}^2
 -\|Z_k-X\|_{\Gamma^{-1},F}^2.
\]

Thus the discrete correction cannot increase this parameter-error energy relative to the uncorrected candidate. Ordinary Euclidean radial clipping need not have that property for unequal gains. The implemented correction uses Gamma_x_tran, Gamma_r_tran, Gamma_Theta_tran and Gamma_adap, respectively.

This inequality compares the corrected and uncorrected candidates. It does **not** prove decrease relative to the preceding tick: the held update still contributes the positive term Delta-t squared times norm(D_k) squared in a one-step energy expansion. It also does not resolve the unknown non-diagonal effectiveness cross-column terms in FS-032, matching conditions, between-sample plant motion, or invariance of H(s) > 0. Those qualifications and Giri's 100 Hz nonlinear tuning remain open.

#### Implementation and verification

**Authorization:** Dr. L’Afflitto requested FS-028 within CS-05 and confirmed “Changed model. Go ahead.” in this conversation on December 9, 2026 (America/New_York). This authorizes the scoped source correction and its derivation. No other controller group was changed.

**Code locations:** DiscreteProjection in the existing projection_operator.hpp; four cached projection metrics in BACKSTEPPING_GEOMETRIC_TD_members.hpp; metric initialization and post-integration projection in BACKSTEPPING_GEOMETRIC_TD.cpp. The adaptive tail uses indices 24–95 of the unchanged 96-state array: Kx at 24, Kr at 42, translational Theta at 51, rotational Theta at 69. The offsets in the code are derived from member sizes.

The existing projection flags now report whether either derivative projection or completed-step projection activated during that tick. The rotational flag is reset before the barrier branch, so a held step cannot inherit an uninitialized or stale flag. Parameter logs continue to show the estimate used for that tick's control; the corrected next estimate appears on the following tick. No logger columns or integrated states were added.

Startup validates the finite ball data and symmetric positive-definite gain metrics needed by the algorithm. Zero, indefinite and nonsymmetric adaptive-gain matrices are rejected before control starts. All shipped gains and parameter files remain unchanged. The added per-tick work is six norm tests (three matrices and three rotational columns); an escaping block also uses two fixed-size coordinate products and at most 64 scalar bracket iterations. Four fixed eigendecompositions run only at initialization. Target execution time has not been measured.

**Validation performed:** Standalone C++17 harnesses compiled with -O2 -Wall -Wextra -Werror -pedantic, using Eigen 3.4 and Boost 1.83 headers as system includes. No test framework or dependency was added to the repository. Seed 20261209 was used for 60,000 randomized projection cases: 10,000 each for the four shipped block metrics and two dense positive-definite metrics. Checks covered containment, the weighted variational/energy inequalities, stationarity residuals, scalar-gain radial equivalence, exact preservation of feasible inputs, tangential overshoot and invalid startup settings. The WNG-003 counterexample still gives -0.400023582996.

A separate harness compiled the actual member header and the extracted production read_params, assign_from_rk4, model, compute_rotational_control and run methods, using the actual Boost RK4 stepper and command-filter class. The unrelated translational/control-output and logging functions were stubbed; this was not a full controller or ROS executable. The production rotational counterexample changed from 0.6179331361356389 to at most 0.25. Checks also passed for gate-inactive overshoot, unchanged barrier torque hold, all four state blocks, untouched nonadaptive states, flag behavior, bitwise-identical feasible integrated updates and 10,000 repeated completed steps. Eigen heap allocation was disabled during runtime tests.

Gain/configuration files and the controller period match the base commit 98f14ae byte-for-byte. Git diff --check passed. No production ROS/PX4 build, SIL, HIL or flight validation was performed; colcon and ROS are unavailable in this environment.

**Giri's remaining checks:** Run colcon build --packages-select acsl_flight, then the existing 100 Hz SIL workflow. Record the three translational Frobenius norms, three rotational column norms, projection flags, minimum H (including simulator states between ticks), tracking, requested torque and execution time. Continue nonlinear retuning separately. The new projection bounds stored parameters; it does not bound the requested actuator input or certify the vehicle-state constraint.

**Confidence:** The sampled overshoot is reproduced, and the scoped discrete correction passes the stated algebraic and integration checks. **Implemented:** Yes, on the local dev branch for CS-05 parameter containment. Other controllers' FS-028 entries and the plant-barrier qualification remain open.

#### Implemented source diff relative to 98f14ae

Zero-context diff; use git apply --unidiff-zero if applying this excerpt.

~~~diff
diff --git a/src/acsl_flight/include/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD_members.hpp b/src/acsl_flight/include/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD_members.hpp
index 8c426af..4199b1c 100644
--- a/src/acsl_flight/include/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD_members.hpp
+++ b/src/acsl_flight/include/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD_members.hpp
@@ -53,0 +54 @@ $$ $$\$$ |$$ |  $$ |$$ |  $$ |$$ |  $$ |$$ |\$  /$$ |
+#include "projection_operator.hpp"           // Parameter projection
@@ -113,0 +115,6 @@ struct controller_internal_parameters {
+
+    // Fixed metrics for completed parameter steps
+    _projection_operator_::_ball_::DiscreteProjection<6> discrete_projection_x_tran;
+    _projection_operator_::_ball_::DiscreteProjection<3> discrete_projection_r_tran;
+    _projection_operator_::_ball_::DiscreteProjection<6> discrete_projection_Theta_tran;
+    _projection_operator_::_ball_::DiscreteProjection<9> discrete_projection_Theta_rot;
diff --git a/src/acsl_flight/include/utils/adaptive_laws/operators/projection_operator.hpp b/src/acsl_flight/include/utils/adaptive_laws/operators/projection_operator.hpp
index 06d6b89..11406d0 100644
--- a/src/acsl_flight/include/utils/adaptive_laws/operators/projection_operator.hpp
+++ b/src/acsl_flight/include/utils/adaptive_laws/operators/projection_operator.hpp
@@ -46,0 +47,2 @@
+#include <cmath>
+#include <limits>
@@ -129,0 +132,67 @@ namespace _ball_
+/* Project completed parameter steps onto a ball in the Gamma-inverse metric. */
+template <int Rows>
+class DiscreteProjection
+{
+public:
+  // Factor the fixed metric and validate the set once, before control starts.
+  void initialize(const Eigen::Matrix<double, Rows, Rows>& Gamma,
+                  const double x_max, const double epsilon)
+  {
+    if (!std::isfinite(x_max) || !std::isfinite(epsilon)
+        || x_max < 0.0 || epsilon <= 0.0 || !std::isfinite(x_max + epsilon)
+        || !Gamma.allFinite() || !Gamma.isApprox(Gamma.transpose())) {
+      throw std::invalid_argument("Discrete projection requires a finite ball and symmetric positive-definite Gamma.");
+    }
+    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, Rows, Rows>> metric(Gamma);
+    if (metric.info() != Eigen::Success || !metric.eigenvalues().allFinite()
+        || metric.eigenvalues().minCoeff() <= 0.0) {
+      throw std::invalid_argument("Discrete projection requires positive-definite Gamma.");
+    }
+    eigenvectors_ = metric.eigenvectors();
+    relative_eigenvalues_ = metric.eigenvalues() / metric.eigenvalues().minCoeff();
+    radius_squared_ = x_max + epsilon;
+    // Leave a roundoff margin when reconstructing an active boundary projection.
+    boundary_radius_ = std::sqrt(radius_squared_) * (1.0 - 32.0 * std::numeric_limits<double>::epsilon());
+    if (!relative_eigenvalues_.allFinite() || boundary_radius_ <= std::sqrt(x_max)) {
+      throw std::invalid_argument("Discrete projection metric or shell cannot be resolved in double precision.");
+    }
+  }
+
+  template <typename Derived>
+  bool project(Eigen::MatrixBase<Derived>& matrix) const
+  {
+    static_assert(Derived::RowsAtCompileTime == Rows, "The metric and estimate must have the same row count.");
+    if (matrix.squaredNorm() <= radius_squared_) {
+      return false;
+    }
+
+    const Eigen::Matrix<double, Rows, Derived::ColsAtCompileTime> coordinates = eigenvectors_.transpose() * matrix;
+    const Eigen::Array<double, Rows, 1> row_norms_squared = coordinates.rowwise().squaredNorm().array();
+    double upper = coordinates.norm() / boundary_radius_ - 1.0;
+    double lower = upper / relative_eigenvalues_.maxCoeff();
+    // Bracket the multiplier using the extreme eigenvalues; retain the feasible upper endpoint.
+    for (int iteration = 0; iteration < 64; ++iteration) {
+      const double midpoint = std::sqrt(lower) * std::sqrt(upper);
+      if (midpoint <= lower || midpoint >= upper) {
+        break;
+      }
+      const double norm_squared =
+          (row_norms_squared / (1.0 + midpoint * relative_eigenvalues_.array()).square()).sum();
+      if (norm_squared > boundary_radius_ * boundary_radius_) {
+        lower = midpoint;
+      } else {
+        upper = midpoint;
+      }
+    }
+    const Eigen::Matrix<double, Rows, 1> scale = (1.0 + upper * relative_eigenvalues_.array()).inverse().matrix();
+    matrix.derived() = eigenvectors_ * (scale.asDiagonal() * coordinates);
+    return true;
+  }
+
+private:
+  Eigen::Matrix<double, Rows, Rows> eigenvectors_;
+  Eigen::Matrix<double, Rows, 1> relative_eigenvalues_;
+  double radius_squared_;
+  double boundary_radius_;
+};
+
diff --git a/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp b/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp
index f10035e..d9f3653 100644
--- a/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp
+++ b/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp
@@ -230,0 +231,10 @@ void backstepping_geometric::init() {
+  // Prepare the metrics for finite-step parameter containment.
+  cip.discrete_projection_x_tran.initialize(cip.Gamma_x_tran,
+      cip.projection_x_max_x_translational, cip.projection_epsilon_x_translational);
+  cip.discrete_projection_r_tran.initialize(cip.Gamma_r_tran,
+      cip.projection_x_max_r_translational, cip.projection_epsilon_r_translational);
+  cip.discrete_projection_Theta_tran.initialize(cip.Gamma_Theta_tran,
+      cip.projection_x_max_Theta_translational, cip.projection_epsilon_Theta_translational);
+  cip.discrete_projection_Theta_rot.initialize(cip.Gamma_adap,
+      cip.projection_x_max_Theta_rotational, cip.projection_epsilon_Theta_rotational);
+
@@ -561,0 +572,2 @@ void backstepping_geometric::compute_rotational_control()
+    cim.proj_op_activated_Theta_hat_rotational = false;
+
@@ -700,0 +713,23 @@ void backstepping_geometric::run(const double time_step_rk4_) {
+  // Project the adaptive tail of y before these estimates are used on the next tick.
+  int index = NSI - csm.K_hat_x_tran.size() - csm.K_hat_r_tran.size()
+                  - csm.Theta_hat_tran.size() - csm.Theta_hat_rot.size();
+  Eigen::Map<decltype(csm.K_hat_x_tran)> K_hat_x_next(y.data() + index);
+  index += csm.K_hat_x_tran.size();
+  Eigen::Map<decltype(csm.K_hat_r_tran)> K_hat_r_next(y.data() + index);
+  index += csm.K_hat_r_tran.size();
+  Eigen::Map<decltype(csm.Theta_hat_tran)> Theta_hat_tran_next(y.data() + index);
+  index += csm.Theta_hat_tran.size();
+  Eigen::Map<decltype(csm.Theta_hat_rot)> Theta_hat_rot_next(y.data() + index);
+
+  cim.proj_op_activated_K_hat_x_translational = cip.discrete_projection_x_tran.project(K_hat_x_next)
+      || cim.proj_op_activated_K_hat_x_translational;
+  cim.proj_op_activated_K_hat_r_translational = cip.discrete_projection_r_tran.project(K_hat_r_next)
+      || cim.proj_op_activated_K_hat_r_translational;
+  cim.proj_op_activated_Theta_hat_translational = cip.discrete_projection_Theta_tran.project(Theta_hat_tran_next)
+      || cim.proj_op_activated_Theta_hat_translational;
+  for (int column = 0; column < Theta_hat_rot_next.cols(); ++column) {
+    auto theta_next = Theta_hat_rot_next.col(column);
+    cim.proj_op_activated_Theta_hat_rotational = cip.discrete_projection_Theta_rot.project(theta_next)
+        || cim.proj_op_activated_Theta_hat_rotational;
+  }
+
~~~

### FS-032 — matching and uncertainty assumptions

**Detailed review:** December 9, 2026 (America/New_York). **Scope:** CS-05 only. **Base:** [dev f2b2e02](https://github.com/andrealaffly/ACSL-flightstack-winged/commit/f2b2e02b48ad99273702a2a9c2d97e3480857dc3), including the WNG-003 and FS-028 corrections. **Severity:** High for an unqualified adaptive guarantee; no additional flight instability demonstrated. **Disposition:** Partly resolved analytically, with the authorized parameter sanity checker and startup gate implemented below. Keep FS-032 open for the actual uncertainty specification and complete robust/cascade argument.

**Locations:** [reference-model P](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/f2b2e02b48ad99273702a2a9c2d97e3480857dc3/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp#L268), [outer-loop baseline, regressor and update](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/f2b2e02b48ad99273702a2a9c2d97e3480857dc3/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp#L401), [rotational regressor and update](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/f2b2e02b48ad99273702a2a9c2d97e3480857dc3/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp#L626), [gains](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/f2b2e02b48ad99273702a2a9c2d97e3480857dc3/src/acsl_flight/params/control_algorithms/quadm/BACKSTEPPING_GEOMETRIC/gains_BACKSTEPPING_GEOMETRIC.json), [nominal inertia](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/f2b2e02b48ad99273702a2a9c2d97e3480857dc3/src/acsl_flight/include/control/platforms/quadm/quadm.hpp#L231).

**Code, unchanged:**

~~~cpp
cip.P_tran = RealContinuousLyapunovEquation(cip.A_ref_tran, cip.Q_tran);
Matrix<double, 1, 3> e_transpose_p_b = cim.e_tran.transpose() * cip.P_tran * cip.B_tran;
Matrix<double, 3, 1> v_J = cim.Rij * cim.x_tran_vel;
cim.outer_loop_regressor << -0.5 * v_J * v_J_norm;
~~~

| Part | Result of this review | Remaining work |
|---|---|---|
| Outer PID and adaptive multiplier | An explicit augmented storage function includes the integral state and gives exactly the multiplier used by the code. Its required inequalities hold for the shipped gains. | Include dead zone, leakage, residual forces and the attitude interconnection in the complete guarantee. |
| Outer ideal parameters | Scalar mass uncertainty has a feasible direct adaptive representation without cancelling the integral feedback. | Declare the allowed mass/drag coefficients and check their joint projection-set membership. |
| Drag coordinates | A constant body-frame drag matrix generally becomes an attitude-dependent matrix in the inertial force equation. | Bound this residual on the intended domain, or agree on a correction that rotates the learned body force and its adaptation consistently. |
| Rotational uncertainty/projection | Exact matching for diagonal inertia uncertainty plus linear body moments; a bound covers the omitted off-diagonal gyro terms. A strict coefficient margin gives a sufficient full-inverse-inertia projection inequality. | Verify the bounds and damping inequality for the actual uncertainty set, and include filter and sampled-system effects. |

#### Outer-loop result: retain the integral state and the implemented update

**Correction to the earlier assessment:** The previously reported eigenvalue +538.305548 of `A_baseline^T P_tran + P_tran A_baseline` is correct. It rules out using that six-state quadratic function as the baseline Lyapunov function. It does **not** establish that the implemented adaptive multiplier needs to change. The construction below resolves this particular proof gap for the shipped diagonal gains.

Let `z = e_tran_pos_I`, `e_p = e_tran_pos`, `e_v = e_tran_vel`, and let `K_p`, `K_i`, `K_d` denote the actual scaled baseline gains. For the nominal mass, exact virtual-force realization and no unmodeled force, the augmented dynamics are

\[
\zeta=\begin{bmatrix}z\\e_p\\e_v\end{bmatrix},\qquad
\dot\zeta=A_a\zeta+B_a\frac{u_a}{m_0},\qquad
A_a=\begin{bmatrix}0&I&0\\0&0&I\\-K_i&-K_p&-K_d\end{bmatrix},\qquad
B_a=\begin{bmatrix}0\\0\\I\end{bmatrix}.
\]

Here `u_a = mu_tran_adaptive`. The reference acceleration cancels through the feedforward actually computed by the code; no assumption that the baseline gains equal the reference-model gains is required.

Partition the current `P_tran` into position and velocity blocks and set `D = P_pv`, `F = P_vv`. Both are diagonal for these gains. Define, for analysis only,

\[
P_a=\begin{bmatrix}
K_iD&K_iF&0\\
FK_i&DK_d+FK_p&D\\
0&D&F
\end{bmatrix}.
\]

The two exact identities are

\[
\zeta^{\mathsf T}P_aB_a
=e_p^{\mathsf T}D+e_v^{\mathsf T}F
=e^{\mathsf T}P_{\rm tran}B_{\rm tran},
\]

\[
A_a^{\mathsf T}P_a+P_aA_a
=-\operatorname{diag}(0,Q_p,Q_v),\qquad
Q_p=2(DK_p-FK_i),\quad Q_v=2(FK_d-D).
\]

Using the current JSON scaling gives:

| Quantity | Value |
|---|---|
| `diag(D)` | (0.375, 0.3333333333, 0.3333333333) |
| `diag(F)` | (4.8425, 2.9166666667, 2.6333333333) |
| Minimum eigenvalue of `P_a` | 0.0314178114 |
| `diag(Q_p)` | (99.78722547, 141.88258290, 41.26661419) |
| `diag(Q_v)` | (141.12791584, 171.41638789, 59.05733333) |

Thus `P_a > 0`, `Q_p > 0` and `Q_v > 0`. The derivative is semidefinite in the integral coordinate; it must not be reported as a negative-definite nine-state inequality. For the nominal baseline, `e_p = e_v = 0` can remain invariant only if `K_i z = 0`, hence `z = 0`. All three integral gains are positive. This establishes the continuous nominal PID result.

With exact constant-parameter matching, the unmodified gradient terms also cancel using `P_a`: the sensitivity is exactly the existing `e_transpose_p_b`. A parameter energy scaled by the positive inverse true mass supplies the usual cancellation. The whole-matrix weighted projections are compatible with this scalar input effectiveness. There is no need to store `P_a`, change `P_tran`, add controller states or replace the adaptive multiplier for this result.

The actual dead-zone factor multiplies adaptation, not the entire plant error equation. Where it is below one, an uncancelled parameter-error term remains; leakage and force residuals add further terms. This construction alone does not establish uniform ultimate boundedness of the full augmented state under those terms, the boundedness of the command signals, or a sampled nonlinear flight guarantee.

#### Outer ideal coefficients and the force-frame qualification

Assume constant true mass `m > 0`, unsaturated force realization and the nominal mass `m_0 = 1.28941154 kg`. Split the 6-by-3 translational Theta into its baseline-force and drag blocks, `Theta_b` and `Theta_d`. To retain the same PID dynamics for the mass uncertainty alone, a valid ideal choice is

\[
K_x^*=0,\qquad K_r^*=0,\qquad
\Theta_b^*=\left(1-\frac{m}{m_0}\right)I_3.
\]

Indeed, the total virtual force is then `(m/m_0) mu_baseline`, and gravity and reference acceleration cancel as in the nominal equation. Cancelling the independent integral state with `Theta_b = I` is neither needed nor proposed. That identity would only be required by the earlier attempted reduction that removed the integral dynamics altogether.

If a constant inertial drag coefficient `D_I` satisfies `f_I = D_I phi_b`, then `Theta_d^{*T} = D_I`. The joint inner-ball condition is

\[
3\left(1-\frac{m}{m_0}\right)^2+\|D_I\|_F^2\leq 0.0225.
\]

With no drag coefficients, this permits at most **8.6603%** mass mismatch for the inner-set continuous projection argument. The stored outer radius 0.25 would allow **14.4338%** for mass alone, but that larger value is not a substitute for inner-set membership. These are consequences of the existing coefficient coordinates and ball, not newly selected flight tolerances or proposed gain changes. Drag uses part of the same norm allowance.

The code instead builds `phi_b = -0.5 ||v_b|| v_b` in body coordinates and subtracts `Theta_d^T phi_b` directly in inertial coordinates. For a body-fixed quadratic drag model,

\[
f_I=R D_B\phi_b,
\]

so the required inertial coefficient is `R D_B`. It is generally time dependent. Even isotropic body drag does not make the current unrotated body regressor an exact constant inertial parametrization.

**Concrete case:** With `D_B = d I` and the same body velocity `(v,0,0)` at zero and 90-degree yaw, the regressor is identical but the inertial drag points along different axes. Considering more than one speed separates this quadratic term from the other linear velocity terms; the extra state and baseline-force regressors do not provide a general constant-matrix remedy.

For a fixed reference attitude `R_0`, the residual left by choosing `D_I = R_0 D_B` is

\[
r_f=(R-R_0)D_B\phi_b,\qquad
\|r_f\|\leq \sin(\vartheta/2)\,\|D_B\|\,\|v_b\|^2,
\]

where `vartheta` is the relative rotation angle between `R` and `R_0`, and the matrix norm is spectral. This bound assumes that the velocity in the drag model is the measured velocity used by the code. Wind or another drag model needs its own residual term. A bounded-residual interpretation therefore needs limits on attitude change, speed and drag coefficients. Small tracking-attitude error does not imply small rotation relative to a fixed inertial frame.

**Proposed disposition:** Prefer specifying and checking the intended residual model before changing the flight law. If exact body-fixed drag compensation is required instead, both the control term and its gradient must use the rotation: `-R Theta_d^T phi_b` and an error multiplier containing `e^T P B R`. Merely changing the control term or swapping velocity frames does not establish the general anisotropic-drag result. No source diff is proposed until that model choice is agreed.

#### Rotational matching: what the present nine terms represent

Write `J = J_0 + Delta J` for the constant symmetric positive-definite true inertia and the nominal full inertia. Let `Delta J_d = diag(delta_1,delta_2,delta_3)` be the diagonal part of the uncertainty and `Delta J_o = Delta J - Delta J_d`. Suppose the modeled body disturbance moment is `C omega`; other moments belong in a residual. With `h` equal to the acceleration command used in both the code's baseline and regressor, define

\[
\Phi=\begin{bmatrix}\omega_2\omega_3\\\omega_1\omega_3\\\omega_1\omega_2\\\omega\\h\end{bmatrix},\qquad
\Theta^*=\begin{bmatrix}
\operatorname{diag}(\delta_2-\delta_3,\delta_3-\delta_1,\delta_1-\delta_2)\\
C^{\mathsf T}\\
\Delta J
\end{bmatrix}.
\]

Then

\[
\Delta J h-\omega\times\Delta J\omega+C\omega
=\Theta^{*\mathsf T}\Phi+r_o,\qquad
r_o=-\omega\times\Delta J_o\omega,
\]

\[
\|r_o\|\leq\|\Delta J_o\|\,\|\omega\|^2.
\]

The `h` block handles full residual inertia multiplying that command. The missing terms concern the off-diagonal **uncertain gyroscopic** moment. For `omega = (p,0,0)`, all three gyro products vanish while `r_o = (0, Delta J_xz p^2, -Delta J_xy p^2)`. The nominal off-diagonal moment is already present in `omega cross (J_0 omega)`; it is not missing. The adaptive coefficients need not converge to physical inertia parameters.

An explicit coefficient bound follows from this choice:

\[
\|\theta_j^*\|^2
=c_j^2+\|C_{j,:}\|^2+\|\Delta J_{:,j}\|^2,
\quad
(c_1,c_2,c_3)=(\delta_2-\delta_3,\delta_3-\delta_1,\delta_1-\delta_2).
\]

No mass, inertia-uncertainty, body-moment or angular-rate range has been declared for this review. Consequently this identity does not certify that the actual ideal columns fit the projection sets or that the residual is small enough.

#### Full-inertia projection: a sufficient condition without a source change

Let `Lambda = J^{-1}`, `E = Theta_hat - Theta_star`, and let `g` be the implemented gradient of the rate-error energy. The raw update is `Y = Gamma_adap Phi g^T`. The full-matrix parameter energy

\[
V_\Theta=\frac12\operatorname{tr}
\left(\Lambda E^{\mathsf T}\Gamma_{\rm adap}^{-1}E\right)
\]

cancels the rotational plant cross term exactly before projection. `Lambda` is used only in this analysis; no inverse-inertia estimate or new runtime calculation is needed.

Independent column projections do not automatically preserve this inequality when `Lambda` is non-diagonal. However, let all ideal-column norms be at most `rho < a`, where `a = 0.15` is the inner radius and `b = 0.25` is the stored outer radius. A sufficient condition for each column is

\[
\Lambda_{jj}(a-\rho)
\geq (b+\rho)\sum_{k\ne j}|\Lambda_{jk}|.
\tag{FS032-P}
\]

**Derivation:** An active continuous correction has the form `Delta Y_j = -beta_j Gamma_adap theta_hat_j`, with `beta_j >= 0`. Its full-metric trace is bounded above by

\[
-\beta_j\|\hat\theta_j\|
\left[\Lambda_{jj}(a-\rho)
-(b+\rho)\sum_{k\ne j}|\Lambda_{jk}|\right]\leq0.
\]

Inactive columns and an inactive robust projection gate add zero. The bound uses the FS-028 containment of each stored column and a strict margin for the ideal coefficients; it does not extend an unqualified diagonal-effectiveness theorem to every SPD matrix.

For the completed-step projection, write `Delta = Theta_plus - Theta_candidate`, `E_plus = Theta_plus - Theta_star`, and `W(E) = tr(Lambda E^T Gamma_adap^{-1} E)`. The optimality condition gives `Delta_j = -lambda_j Gamma_adap theta_plus_j` on an active boundary. The same bound with `a` replaced by `b` gives

\[
W(E_+)-W(E_{\rm candidate})
=2\operatorname{tr}(\Lambda E_+^{\mathsf T}\Gamma^{-1}\Delta)
-\operatorname{tr}(\Lambda\Delta^{\mathsf T}\Gamma^{-1}\Delta)\leq0.
\]

Condition (FS032-P) is stronger and suffices for both projections in exact arithmetic. The implementation's tiny inward roundoff margin was included in the numerical checks. This compares a projected candidate with the same unprojected candidate; it does not assert that integration itself decreases total closed-loop energy.

For the **nominal** QUADM inertia, the largest off-diagonal row sum divided by the corresponding diagonal entry of `J_0^{-1}` is 0.00168472. Condition (FS032-P) permits `rho` up to **0.14932725** when the same bound is used for all columns. These are bounds in the existing coefficient coordinates, not allowable inertia percentages. The condition must hold for every true inertia and associated ideal coefficient matrix in the eventual uncertainty set.

The shipped constraint matrix is scalar, `M = m_c I`. Thus `g = (s_max^2/H^2) s`, and the rate damping is dissipative if

\[
S(J)=K_d^{\rm att}+\tfrac12(J^{-1}K+KJ^{-1})>0.
\]

The nominal minimum eigenvalue is **102.43334443**. Positivity must again hold over the true inertia set. This scalar-M argument must not be reused unchanged for arbitrary unequal diagonal constraint weights.

With exact command derivatives, modeled moments and the conditions above, the continuous rotational energy has the bound

\[
\dot V\leq
-\frac{\kappa}{s_{\max}^2}\phi^{\mathsf T}K_p^{\rm att}\phi
-\frac{s_{\max}^2}{H^2}s^{\mathsf T}S(J)s
+\frac{s_{\max}^2}{H^2}s^{\mathsf T}J^{-1}r_o.
\]

Other body moments and both FS-026 filter residuals require additional terms. Their size, the logarithm domain, thrust-direction error and the 100 Hz implementation remain necessary to a complete guarantee. The nominal projection and damping results alone do not establish barrier invariance in flight.

#### Checks, proposed disposition and handoff

**Checks performed:** JSON gains were loaded with their scaling factors. Independent algebraic/numerical checks reproduced the previous +538.305548 eigenvalue and verified the augmented-storage identity to 2.85e-14, with the positive eigenvalues stated above. Two thousand randomized substitutions checked scalar-mass matching, the full-inertia residual identity and raw full-metric gradient cancellation; maximum absolute residuals were 1.80e-13, 1.97e-18 and 1.37e-12 respectively.

A standalone C++17 harness compiled the actual production projection header using Eigen 3.4, with `-O2 -Wall -Wextra -Werror -pedantic`. Ten thousand continuous-projection cases and ten thousand completed-step cases passed the full-`J_0^{-1}` inequality with a conservative test coefficient bound `rho = 0.14`. That value is a test input, not an approved flight uncertainty specification. The same helper gives a positive full-metric correction, 1.89452608e-7, for a constructed ideal-column example at the unrestricted inner boundary: the strict-margin assumption matters. That operator example does not assert physical realizability of those ideal columns or reachability in flight. Random tests support the algebra; they do not replace a uniform proof over an uncertainty set.

**Remaining audit work, within FS-032:**

1. Specify constant-mass and inertia ranges, linear body-moment coefficients and the force/moment residual model. Verify both the joint translational ball and rotational ideal-column bounds.
2. Decide whether body-fixed drag is treated as a bounded residual or compensated exactly with consistent frame transport. For the former, supply attitude, speed and wind limits; for the latter, derive a minimal control/update diff before implementation.
3. Check (FS032-P) and `S(J) > 0` over the declared inertia set. Combine the resulting bounds with dead zone, leakage, both filter residuals and the thrust-direction interconnection.
4. Retain Giri's nonlinear tuning and acceptance at **100 Hz**. In the existing SIL cases, inspect `H`, state and parameter norms, torque, the actual modeled uncertainty residuals and execution time. A production `colcon build --packages-select acsl_flight`, SIL/HIL and flight validation were not performed in this review.

**Proposed fix:** The verified nominal matching issue is corrected in the analysis above; no source fix is required for that result. General frame compensation or a wider exact uncertainty basis would change the modeled control law, so no unagreed replacement law or speculative source diff is supplied. Giri's original register dispositions remain unchanged. FS-032 in other controller groups, including the CS-07 regressor reduction, remains separate.

**Initial analytical-review impact:** Documentation only. The subsequent authorized parameter/startup implementation is recorded below; it preserves the flight law and adds no control-loop computation.

**Confidence:** The stated identities and conditional inequalities are established for their explicit assumptions and checked against the shipped data. Full robust/cascade closure remains open. **Initial analytical review:** No source change at that stage; the subsequent authorized implementation is recorded below.


#### Authorized parameter validation and startup gate

**Authorization:** On December 9, 2026 (America/New_York), Dr. L'Afflitto requested guidelines beside every free JSON input, an offline check identifying unmet conditions, and then explicitly required: “Make sure the control system can not be initiated if the sanity check is not cleared.” This authorizes the shared checker, offline executable, regression test and minimal CMake wiring for CS-05 on dev. No replacement drag law or tuning change was requested.

**Implemented:** The controller calls the shared `validate` function immediately after reading its JSON, then calls `requireCleared()` before loading its internal gains or entering `init()`. The offline executable uses the same function and the same compiled `MASS` and `inertia_matrix_q`. There is no cached clearance file, environment override or bypass flag. `FAIL`, `UNRESOLVED`, missing/null inputs, malformed files and unreadable files all deny startup. Failure reports identify the condition and the computed bound where available. Validation is outside the control loop.

`controlNode` constructs its `controller_` member before creating its timer, actuator/vehicle-command/offboard publishers or subscription. `lockstepNode` constructs the same controller before creating its handshake and step services. An exception from the controller constructor prevents either node from completing construction. Logger and trajectory objects can be constructed earlier; neither creates control commands. The gate is specific to QUADM BACKSTEPPING_GEOMETRIC, including its ordinary and SIL/HIL launch paths.

All editable bounds are in `OFFLINE_VALIDATION` in `gains_BACKSTEPPING_GEOMETRIC.json`. Standard JSON `_comment` strings provide the formulas and selection guidance; `//` comments are not used. The model identifier is set to the implemented `current_unrotated_total`; the other seventeen values are `null`. Therefore the supplied configuration intentionally cannot initialize this controller until the user supplies supported bounds and clears every check. The existing numerical gains, physical constants, filter coefficients, projection parameters and 100 Hz period are preserved.

**Selection/checking algorithm:**

1. Declare one operating domain, including payload, physical uncertainty, initial conditions, speed, body rate, wind, tracking tolerances and all residual bounds. Record their derivation in `residual_bound_basis`. A maximum observed in finitely many samples is not by itself a uniform bound.
2. Form the symmetric inertia interval box using `E_ij=|J0_ij|*relative_ij+absolute_ij`. Verify `J>0` and `trace(J)/2*I-J>=0` at every distinct affine vertex. These cones are convex, so vertex checks establish these two conditions over the entire box, not merely at samples. Correlated uncertainty that does not fit a physically valid box needs a different representation.
3. Form the analogous symmetric drag box `|D-D0|<=E_D`, and check positive semidefiniteness at all its vertices. Use `D_bar=max_i sum_j(|D0_ij|+E_Dij)` as a uniform spectral-norm upper bound. Here `D0` contains the aggregate `rho_air*C_d*A` coefficient, in kg/m; it is not a dimensionless drag coefficient or implemented feedforward.
4. Let `eta=max(|1-m_min/m0|,|1-m_max/m0|)`. Check the joint current-law inner-set inequality `3*eta^2+||abs(D0)+E_D||_F^2<=a_t^2`. The actual `projection_x_max_Theta_translational` supplies `a_t^2`. Mass and drag cannot each consume the full ball independently. The ideal Kx and Kr matrices for this representation are zero.
5. For each cyclic triple `(i,j,k)`, form `rho_i^2=(E_jj+E_kk)^2+c_i^2+sum_l E_li^2`, where `c_i` bounds the norm of row i of the linear body-moment matrix. Test each ideal column against `a_r^2=projection_x_max_Theta_rotational`, then apply the stronger full-inverse-inertia projection condition below. The shell determines `b_r=sqrt(a_r^2+epsilon_r)`; it is not additional allowed ideal uncertainty.
6. Establish a uniform positive rotational damping bound, then test the gyro/filter/other residual budget and the requested rate-error tolerance. Check the principal-logarithm, force-direction, heading-construction and scalar-barrier domain assumptions.
7. Add the drag-frame, wind and other force bounds. Compare the sum against an independently justified admissible outer-loop force budget. Re-run the checker whenever parameters, the declared domain, physical constants or the control model change. Startup always repeats the check on its own loaded JSON.

**Uniform projection bound:** Let `l_i=J0_ii-E_ii`, `u_i=J0_ii+E_ii` and `B_ij=|J0_ij|+E_ij` for `i!=j`, with zero diagonal. The cofactor formulas for a symmetric 3-by-3 inverse give

\[
\frac{|(J^{-1})_{ij}|}{(J^{-1})_{ii}}
\le q_{ij}
=\frac{B_{ik}B_{jk}+B_{ij}u_k}{l_jl_k-B_{jk}^2},\qquad i,j,k\text{ distinct},
\]

provided the denominator is positive. The implemented sufficient condition is

\[
a_r-\rho_i-\sum_{j\ne i}q_{ij}(b_r+\rho_j)\ge0.
\]

A nonpositive denominator or a negative sufficient margin is reported as `UNRESOLVED`: this conservative bound cannot establish the condition. It is not an assertion of instability. The formula accounts for different ideal-column bounds and the full nominal off-diagonal inertia.

**Uniform damping and residual bounds:** Set `d=min_i l_i`, `o=max_i sum_j B_ij`, and `k_max=max_i K_ii`. If `d>o`, the inverse perturbation bound gives

\[
\|J^{-1}-\operatorname{diag}(J)^{-1}\|_2
\le\frac{o}{d(d-o)},\qquad
\underline\sigma
=\min_i\left(K_{d,ii}^{\rm att}+\frac{K_{ii}}{u_i}\right)
-\frac{k_{\max}o}{d(d-o)}.
\]

The checker requires `sigma_lower>0`; otherwise it reports `UNRESOLVED`. A positive lower bound on `lambda_min(J)` is obtained by rational bisection and positive-definiteness tests of every vertex minus the trial bound times I. Concavity of the minimum eigenvalue makes this uniform over the box. Its reciprocal is `L_bar`. With `E_off_bar=max_i sum_{j!=i}E_ij`, the rate-budget test is

\[
\bar L\,\bar E_{\rm off}\,\bar\omega^2+\bar a_{\rm other}
<\underline\sigma s_{\rm tol}.
\]

This is the rotational residual budget for the stated continuous core. In the constrained case, the proof requires `M=m_c I`, and the requested tolerance must satisfy `m_c*s_tol^2<s_max^2`. The other angular-acceleration bound includes command-derivative mismatch and other rate-equation errors. It does not independently settle the attitude-kinematic filter residual or its interconnection.

For the implemented unrotated drag regressor, choosing the fixed coefficient `D` leaves `(R-I)D*phi_B`. The checker uses the arbitrary-attitude bound `D_bar*v_bar^2`; a small attitude tracking error is not substituted for absolute attitude. Wind adds the bound from the Jacobian norm of `v -> ||v||v`:

\[
\bar f_{\rm total}
=\bar D\bar v^2
+\tfrac12\bar D(2\bar v+\bar w)\bar w
+\bar f_{\rm other}
\le\bar f_{\rm admissible}.
\]

The admissible force budget must come from the outer robust/cascade analysis. The checker cannot certify that an entered budget or supporting text is physically justified. `body_residual_candidate` computes residual-only coefficient bounds for design comparison, but returns `UNRESOLVED` for model implementation and cannot clear startup. No nominal/rotated drag compensation has been added to the flight law.

**Other conditions:** Scaled matrix dimensions, finiteness, symmetry, positivity and diagonal/scalar restrictions are checked; the augmented outer storage and integral reference inequalities are reported per axis. Filter matrices are checked for finite dimensions and continuous Hurwitz A matrices. The actual production discrete-projection initializer checks the adaptive metrics and numerical shell resolvability. These tests do not claim sampled nonlinear filter/controller stability. The new checker uses the existing Eigen, JSON and Boost dependencies. Its inequalities use exact rational arithmetic for the parsed binary-double inputs and scaled gains, with enclosing square-root bounds; it does not round a negative margin into a pass.

**Implementation verification:** The offline validator and regression target compile as C++17 with warnings treated as errors. All 84 parameter/clearance regression cases, nine extracted-production-constructor cases and six CLI/file/exit-status cases pass. The supplied null configuration is blocked. Existing JSON numerical data and the control-loop implementation match the base; original audit-register text is preserved. The constructor harness uses actual parameter members and extracted production constructor/reader/initializer methods with trajectory/logger/ROS surroundings stubbed. No full ROS/PX4 build, SIL/HIL or flight validation was performed because ROS/colcon are unavailable.

**Impact and remaining work:** Startup is now denied unless the declared parameter conditions clear. There is no extra control-loop work, gain adjustment, rate change, actuator-policy change or drag-law correction. Clearance is conditional on the supplied domain and evidence. Dead zone, leakage, filter/interconnection effects, sampled vehicle-state barrier invariance and Giri's 100 Hz nonlinear acceptance remain open under FS-032 and the existing related items. This parameter gate does not close those audit items.

### FS-026 — include both command-filter residuals

**Severity:** Medium; tuning ownership and filter choices are unchanged.

**Locations:** [force filter and attitude construction](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/2da0f6cac1f13c053f18963b5f70c62f05cb9465/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp#L478-L554); [shipped filter gains](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/2da0f6cac1f13c053f18963b5f70c62f05cb9465/src/acsl_flight/params/control_algorithms/quadm/BACKSTEPPING_GEOMETRIC/gains_BACKSTEPPING_GEOMETRIC.json).

The continuous filter transfer functions, with Laplace variable p, are

\[
G_\mu(p)=\frac{800p}{p^2+72p+1600},
\qquad
G_\Omega(p)=\frac{250p}{p^2+50p+2500}.
\]

Their ratios to an ideal differentiator approach 0.5 and 0.1 at low frequency. Their held-derivative discrete state matrices at 10 ms are stable, with spectral radii 0.663325 and 0.866025 respectively. Stable filters still have scale and phase error.

The commanded R_d uses the instantaneous force, while the quantity called R_d_dot uses its filtered derivative. Consequently Omega_f from the code need not equal Omega_star=(R_d^T dR_d/dt)^vee. With e_Omega=Omega_f-Omega_star, the actual logarithm dynamics are

\[
\dot\phi=J_r^{-1}(\phi)
   \left(s-\kappa\phi+Q^{\mathsf T}e_\Omega\right).
\]

A proof must also include the difference between the implemented alpha_dot and the true derivative of alpha=Q^T Omega_f-kappa phi. Treating only the angular-acceleration filter as a disturbance misses the kinematic residual above.

**Concrete low-frequency substitution:** At a vertical force of magnitude 12.65 N and zero heading rate, a horizontal force derivative of 12.65 N/s gives an actual desired pitch rate -1 rad/s. Substituting the force filter's 0.5 derivative scale gives -0.5 rad/s. This is an algebraic derivative comparison, not a simulated maneuver.

**Question retained for Duy Ahn/Giri:** Are both attenuations intentional command shaping? If so, what bounds on the resulting desired-rate and virtual-control-derivative errors should the constrained-controller analysis and 100 Hz tuning use?

**Proposed disposition:** Keep the filter parameters for the assigned tuning work; account for the two residuals in the proof and comparisons. Do not silently normalize the filters. **Confidence:** Scale and kinematic mismatch confirmed; intentionality and acceptable bounds remain for the tuning owners. **Implemented:** No.

### FS-017 / YAW-06 — rotation-log and command domains

**Severity:** Medium within the intended local attitude envelope; severe numerical failure is possible outside it.

**Location:** [logarithm helper](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/2da0f6cac1f13c053f18963b5f70c62f05cb9465/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp#L74-L99); [desired-axis construction](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/2da0f6cac1f13c053f18963b5f70c62f05cb9465/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp#L498-L534).

**Code:**

~~~cpp
return (theta / (2.0 * std::sin(theta))) * vee(R - R.transpose());
~~~

For Q=diag(1,-1,-1), the copied production helper returns exactly zero although the relative angle is pi. At a rotation angle pi-10^-8 about the first axis, the standalone double-precision check returned a log norm of approximately 2.5653e8; the exact magnitude depends on floating-point rounding. The correct norm is approximately pi.

This is a logarithm-domain and numerical limitation, not evidence that the logarithm law has the same smooth half-turn equilibria as another geometric controller. The code operates on the chart with relative angle less than pi and needs a meaningful numerical margin from its boundary.

The desired axes also require nonzero force and nonzero norm(b3d cross c1). A domain statement should bound these away from zero; merely excluding exact zero does not bound their derivative amplification.

**Proposed disposition:** Document and test these domain limits under the existing FS-017 and YAW-06 entries. No hybrid attitude law, fallback, abort or unapproved singular-case handling is proposed. **Confidence:** Exact half-turn failure confirmed with the production helper. **Implemented:** No.

### FS-025 — retain the 100 Hz tuning task

The fixed-rate decision remains accepted. This review does not propose measuring the step or increasing the controller rate.

For a stationary desired attitude, exact nominal dynamics, zero adaptation, inactive actuator limits and infinitesimal errors, let

\[
D=K_d+J_0^{-1}K,\quad C=K_p+\kappa D,\quad D_t=D+\kappa I.
\]

The held-torque linearized plant has the sample map

\[
\begin{bmatrix}\phi^+\\\omega^+\end{bmatrix}
=
\begin{bmatrix}
I-\tfrac12\Delta t^2 C & \Delta t I-\tfrac12\Delta t^2D_t\\
-\Delta t C & I-\Delta t D_t
\end{bmatrix}
\begin{bmatrix}\phi\\\omega\end{bmatrix}.
\]

At Delta t=0.01 s its spectral radius is **0.9493619604**. This establishes local stability only for that restricted nominal model. It neither contradicts Giri's reported nonlinear 100 Hz divergence nor validates adaptation, the outer loop, moving-reference filters, the barrier transient, or motor-fault cases. The smallest eigenvalue of the symmetric part of the nominal D is about 102.4333; uncertainty still needs its own analysis.

**Disposition:** Giri retains the full nonlinear tuning and acceptance task at 100 Hz. The earlier 1 kHz/200 Hz results do not close it. No gains are changed.

### WNG-002 — unused desired-yaw computation; correction to the prior audit

**Severity:** Low; no effect on CS-05 control output or logged yaw was found.

**Locations:** [unwrapPsiSimple and its call](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/2da0f6cac1f13c053f18963b5f70c62f05cb9465/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp#L120-L144); [actual logged heading](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/2da0f6cac1f13c053f18963b5f70c62f05cb9465/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD_logger.cpp#L333-L334).

The helper uses an accumulated unwrapped value and removes at most one revolution. On wrapped samples of psi_k=0.01 k, it first returns the wrong value at 9.43 rad: 3.1468146928 rad. **However, psi_user_unwrapped is assigned and never read in this controller. The logger writes CIM->psi_user.** The earlier CS-05 statement that this corrupts desired-yaw logging was incorrect and is withdrawn.

A source-wide reference check found the same unused desired-yaw field pattern in CS-02, CS-03, CS-04, CS-08 and CS-10. Their logging-impact wording is corrected explicitly in this report. This does not close the separate active observer-input use of yaw unwrapping in CS-09. Giri's original register row 39 is preserved as instructed; this paragraph records the correction to its six-copy logging description.

**Minimal proposed disposition:** Remove the unused CS-05 calculation, helper, state structure and member fields. Repairing an unconsumed value would add no behavior benefit. No new logging requirement is introduced.

**Proposed diff, not applied (zero context; use git apply --unidiff-zero):**

~~~diff
--- a/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp
+++ b/src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp
@@ -120,27 +119,0 @@
-// Incrementally unwrap yaw by removing ±2*pi jumps in the difference.
-double backstepping_geometric::unwrapPsiSimple(double psi_wrapped, ::_quadm_::_backstepping_geometric_::SimplePsiUnwrapState &state)
-{
-    constexpr double pi    = M_PI;
-    constexpr double twoPi = 2.0 * M_PI;
-
-    // First sample: just pass through
-    if (!state.initialized) {
-        state.prevUnwrapped = psi_wrapped;
-        state.initialized   = true;
-        return psi_wrapped;
-    }
-
-    double dp = psi_wrapped - state.prevUnwrapped;
-
-    // Bring the increment into [-pi, pi]
-    if (dp > pi) {
-        dp -= twoPi;
-    } else if (dp < -pi) {
-        dp += twoPi;
-    }
-
-    double psi_unwrapped = state.prevUnwrapped + dp;
-    state.prevUnwrapped  = psi_unwrapped;
-    return psi_unwrapped;
-}
-
@@ -308 +280,0 @@
-  cim.psi_user_unwrapped = unwrapPsiSimple(cim.psi_user, this->psiState);
--- a/src/acsl_flight/include/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.hpp
+++ b/src/acsl_flight/include/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.hpp
@@ -70,15 +69,0 @@
-
-/**
- * @brief State for simple incremental yaw unwrapping.
- *
- * Maintains the last unwrapped yaw and an initialization flag.
- */
-struct SimplePsiUnwrapState {
-    double prevUnwrapped;
-    bool   initialized;
-
-    SimplePsiUnwrapState()
-        : prevUnwrapped(0.0),
-        initialized(false)
-    {}
-};
@@ -159,2 +143,0 @@
-      // Member to unwrap the heading for heading command
-      ::_quadm_::_backstepping_geometric_::SimplePsiUnwrapState psiState;
@@ -178,2 +160,0 @@
-      // Incrementally unwrap yaw by removing ±2*pi jumps in the difference.
-      double unwrapPsiSimple(double psi_wrapped, ::_quadm_::_backstepping_geometric_::SimplePsiUnwrapState &state);
--- a/src/acsl_flight/include/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD_members.hpp
+++ b/src/acsl_flight/include/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD_members.hpp
@@ -135 +134,0 @@
-    double psi_user_unwrapped;                                     // Rotational command for psi without the -pi to pi jumps but as a continuous signal
~~~

**Impact:** Removes unused computation and ordinary member storage; leaves the integrated state array, torque, desired attitude and log columns unchanged. No gain or runtime cost is added. **How to check:** The proposed diff passes git apply --check --unidiff-zero and removes all four related symbols from the three CS-05 files in the temporary comparison. Giri should run colcon build --packages-select acsl_flight before accepting a source change. **Confidence:** Confirmed by complete symbol-use search and the logger source. **Implemented:** No.

### Nominal barrier cancellation and its limits

This derivation explains the accepted scaling; it does not close the residual, projection or sampled-data questions.

Assume a continuous-time, exactly differentiated reference; relative angle below pi; H>0; a diagonal positive effectiveness model Lambda; constant matched ideal parameters; and applied torque equal to requested torque. Write

\[
V_\phi=\tfrac12\phi^{\mathsf T}K_p\phi,\quad
c=J_r^{-\mathsf T}K_p\phi,\quad
A_s=I+2V_sM,\quad L=A_s/H,
\]
\[
V_s=\frac{s^{\mathsf T}s}{2H},\qquad
c_b=\frac{H}{s_{\max}^2}A_s^{-1}c.
\]

Then the implemented ideal inner-loop error equations have the form

\[
\dot\phi=J_r^{-1}(s-\kappa\phi),\qquad
\dot s=-c_b-K_ds-\Lambda Ks
       -\Lambda\widetilde\Theta^{\mathsf T}\Phi.
\]

For the candidate unprojected update Y=Gamma Phi s^T L, use

\[
V=\frac{V_\phi}{s_{\max}^2}+V_s+
 \tfrac12\operatorname{tr}
 \left(\widetilde\Theta^{\mathsf T}\Gamma^{-1}
       \widetilde\Theta\Lambda\right).
\]

Since J_r^{-1}phi=phi and L c_b=c/s_max^2, both the attitude/rate coupling and parameter cross term cancel:

\[
\dot V
=-\frac{\kappa}{s_{\max}^2}\phi^{\mathsf T}K_p\phi
 -s^{\mathsf T}L(K_d+\Lambda K)s.
\]

For the positive diagonal matrices in this ideal model, the damping term is nonnegative before the minus sign. In the unconstrained branch, use V_phi+norm(s)^2/2 plus the parameter energy and c_b=c. A compatible weighted projection adds a nonpositive term under its inner-set assumptions. Filters, residual uncertainty, non-diagonal effectiveness, actuator mismatch and holding the torque between samples require the additional arguments discussed above.

### Verification and review limits

| Check | Result |
|---|---|
| Reviewed baseline projection helper | Reproduced the positive weighted residual before the correction. |
| Modified production projection header | C++17 compilation passed with warnings treated as errors; 40,000 randomized cases and boundary, gate and unchanged-overload checks passed with Eigen heap allocation disabled. |
| Production logarithm and right-Jacobian helper bodies | Exact half-turn failure reproduced. Away from the chart boundary, 1,000 directional differences gave maximum Jacobian error below 3.3e-10. |
| Corrected alpha_dot transport | 1,000 moving-reference directional differences gave maximum error below 2.1e-9. |
| Barrier gradient | 1,000 finite-difference checks gave maximum absolute error below 3.8e-7. |
| Held parameter update using current gains | Reproduced norm 0.617933 from zero in 10 ms at the stated admissible stress state. |
| Filter scale and discrete poles; nominal held-torque linearization | Values reported above were recomputed from the current scaled gains. |
| Diffs | The reviewed WNG-003 diff is applied exactly to the two authorized source files; git diff --check passes. The WNG-002 removal remains unapplied. |

The checks are isolated C++ helper tests and independent numerical substitutions. They are not a production controller executable or a flight simulation. The available environment has no colcon, so no ROS/PX4 production build was run. No SIL, HIL or flight validation was performed. The authorized WNG-003 source change is limited to the two files listed above. Gains, rate, controller selection and saturation policy remain unchanged. Giri's original register rows and notes are preserved; a later implementation note records this scoped change.

## CS-06 — QRBP / PID_OMEGA

**Priority:** Medium; finite-angle formulation and filter question.\
**Retained issue IDs:** YAW-07, FS-026, FS-017.\
**Location:** [PID_OMEGA.cpp, desired rates and torque](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/2da0f6cac1f13c053f18963b5f70c62f05cb9465/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/PID_OMEGA/PID_OMEGA.cpp#L250).

**Relevant code:**

~~~cpp
cim.omega_rot_d << cim.Jacobian * cim.eta_rot_rate_d;
cim.e_rot_omega << cim.omega_rot - cim.omega_rot_d;
~~~

**Audit work and evidence:**

- **YAW-07 — qualification, not the same defect as CS-01:** This controller feeds back body-rate error and filters the derivative of the body-rate command. It should not be accused of directly substituting Euler acceleration into body dynamics. However, it combines Euler-angle proportional/integral error with body-rate dynamics; its finite-angle stability argument must account for `e_eta_dot = T(eta)^-1 e_omega` when the desired rate is constructed as in the code.
- **FS-026:** The angular-acceleration filter scale is 0.15, so the feedforward is not an exact derivative cancellation.
- **FS-017:** State the Euler-coordinate operating domain, particularly near pitch ±pi/2.
- Nominal aerodynamic inversion is deliberately omitted from this PID torque. Its absence is not labeled a porting defect.

**Next work:** Establish the intended local or finite-angle tracking result and include the filter residual. Use coupled roll/pitch/yaw cases when later checking it.

**Confidence / impact:** Confirmed formulation and filter facts; no separate algebraic torque bug or closed-loop instability established here. **Implemented: No.**

## CS-07 — QRBP / MRAC_OMEGA

**Priority:** High for matching/projection; Low for the gain-file shape mismatch.\
**Retained issue IDs:** FS-032, YAW-07, FS-026, FS-028, FS-017, FS-024.\
**New shared issue:** WNG-003.\
**Location:** [MRAC_OMEGA.cpp, regressors](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/2da0f6cac1f13c053f18963b5f70c62f05cb9465/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp#L311), [rotational loop](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/2da0f6cac1f13c053f18963b5f70c62f05cb9465/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp#L533), [gain loader](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/2da0f6cac1f13c053f18963b5f70c62f05cb9465/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp#L75).

**Relevant code:**

~~~cpp
-v_norm_sq*(cb*(cph*sps - cps*sph*sth) + ca*sb*(sph*sps + cph*cps*sth) - cb*cps*sa*cth)
~~~

**Audit work and evidence:**

- **FS-032:** The outer aerodynamic regressor contains three identical nine-element blocks. Only combinations of their coefficients are identifiable. This is not, on its own, proof of incorrect control.
- The apparent side-force basis also differs from the wind-to-inertial DCM used by the aerodynamic model. At zero attitude, alpha = 0.3 rad, beta = 0 and `v^2 = 1`, its first side-force component is **0.295520**, whereas the DCM gives **0**. The quoted expression contains the relevant term. Confirm whether a physical DCM basis or a deliberately different function basis was intended. The nominal wing model has zero side force, so this example does not show an error in nominal drag/lift inversion.
- Match the retained Euler-attitude/integral feedback, rate reference model and aerodynamic residuals to the adaptive laws. The six-state outer reference model does not include the independent baseline integral state; E3 applies.
- **WNG-003 / FS-028:** Weighted projection and finite-step bounds remain separate concerns.
- **YAW-07 / FS-026 / FS-017:** Apply the body-rate/Euler-coordinate qualification of CS-06 and the 0.15 derivative-scale question.
- **FS-024 — confirmed schema mismatch:** The rotational `Gamma_Theta` loader requests 12×12, but the shipped JSON supplies 30×30. The loader silently uses the leading 12×12 block. The current repeated diagonal values mean this does not change today's loaded gain, but edits to the unused remainder would have no effect.

**Next work:** Derive the intended aerodynamic basis and matching equation, document coefficient redundancy, and reconcile the gain-file shape. Do not transfer the historical MRAC_PID FS-003/FS-039 defects to this implementation.

**Confidence / impact:** High for duplication, the DCM comparison and schema mismatch; intended basis and closed-loop implications remain to be established. **Implemented: No.**

## CS-08 — QRBP / MRAC_GEOMETRIC

**Priority:** High for shared geometric MRAC/projection questions.\
**Retained issue IDs:** FS-004, FS-032, YAW-13, FS-026, FS-028, FS-017, YAW-06, WNG-002.\
**New shared issue:** WNG-003.\
**Location:** [MRAC_GEOMETRIC.cpp, aerodynamic transformation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/2da0f6cac1f13c053f18963b5f70c62f05cb9465/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC.cpp#L271), [aerodynamic adaptive law](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/2da0f6cac1f13c053f18963b5f70c62f05cb9465/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC.cpp#L455).

**Relevant code:**

~~~cpp
cim.R_I_W = cim.Rji * cim.R_W_J;
~~~

The aerodynamic adaptive correction includes `-R_I_W Theta1_hat^T Phi_DCM`.

**Audit work and evidence:**

- The explicit wind-to-inertial transport and corresponding aerodynamic adaptation sign are consistent with one another. The positive gradient sign on this subtractive aerodynamic correction is not the old e-modification anti-leakage bug.
- The shared attitude/rate matching, exact potential conventions, integral-state matching, weighted projection, sampled parameter bounds, command-filter scaling and geometric-domain questions remain. See E1–E4.
- **FS-032:** Keep the uncertainty model consistent with the wing-only nominal aerodynamic model, the current coefficient-dependent regressors, and the allowed off-diagonal inertia residual. Do not copy CS-07's duplicated 27-element-regressor finding here: this implementation uses a different aerodynamic regressor structure.
- WNG-002 concerns an unused desired-yaw result here; the earlier logging-impact claim was corrected during the CS-05 review.

**Next work:** Complete the joint geometric/adaptive derivation using the implemented aerodynamic transformation and uncertainty structure, preserving the corrections Giri has already made.

**Confidence / impact:** High for the implementation distinctions and shared mathematical counterexamples; no additional aerodynamic sign defect found. **Implemented: No.**

## CS-09 — QRBP / MRAC_OBSERVER

**Priority:** High for estimator-model consistency; Medium for the dormant Theta-gradient sign issue.\
**Retained issue IDs:** WNG-001, WNG-002, FS-032, YAW-07, FS-026, FS-028, FS-017, FS-024.\
**New shared issue:** WNG-003. **New estimator issue:** WNG-004.\
**Historical cross-reference:** FS-038, completed observer port/capability work.\
**Location:** [MRAC_OBSERVER.cpp, observer equations](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/2da0f6cac1f13c053f18963b5f70c62f05cb9465/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L941), [differentiator equations](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/2da0f6cac1f13c053f18963b5f70c62f05cb9465/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L1101), [yaw unwrapping](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/2da0f6cac1f13c053f18963b5f70c62f05cb9465/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OBSERVER/MRAC_OBSERVER.cpp#L1273).

**Variants reviewed within this single entry:** MRAO, 2L MRAO, VS MRAO, VS 2L MRAO, and the corresponding four MRAD differentiators.

**Relevant code:**

~~~cpp
m.obs_error_mrao << m.y_measured_mrao - oip.C_observer * s.x_hat_mrao;
m.u_mrao << cim.mu_tran_I - s.K_hat_y_mrao.transpose() * m.y_measured_mrao
              + s.Theta_hat_mrao.transpose() * m.Phi_y_mrao;
m.Theta_hat_mrao_dot << -oip.Gamma_Theta_observer * m.Phi_y_mrao * m.obs_error_mrao.transpose();
~~~

**Audit work and evidence:**

- **WNG-001 — confirmed zero-error model inconsistency:** All four observers estimate position/velocity from measured velocity and force. At an exactly estimated stationary horizontal position x = 1 m, v = 0, horizontal force = 0, their current reference model initially gives `xhat_ddot = -3.58 m/s^2`. Output-error, two-layer and variable-structure corrections are zero at that instant. The model contains a position spring without a matching measured-position term.
- The differentiators have a related matching problem. For constant roll 0.1 rad, exact initial `[integral eta; eta]` and the current gains, the estimated angle derivative starts at **-0.168 rad/s**, although the true derivative is zero. All four variants share this initial residual.
- Both observer and differentiator `Gamma_Theta` and initial `Theta` are zero in the supplied configuration. This is not automatically a defect, but their contribution cannot be invoked to justify the present model matching.
- **WNG-004 — conditional active defect:** With error defined as measured minus estimated output and a plus `Theta^T Phi` in the estimator, the usual positive parameter-energy cancellation requires the opposite Theta-update sign from the implemented negative sign; E6 gives the derivation. The identical sign pattern appears in all eight variants. It is dormant while the corresponding adaptation gains are zero. This is distinct from the already corrected controller e-modification leakage issue FS-005.
- **WNG-002 — confirmed:** A smooth multi-turn yaw sweep causes a spurious 2pi jump after the accumulated angle passes approximately 3pi. Here the unwrapped yaw is consumed by the differentiators, unlike the unused desired-yaw copies identified during the CS-05 review.
- **FS-032 — estimator qualifications:** The two-layer transient states are initialized to zero and have unforced linear dynamics, so they remain zero; the distinct two-layer behavior then comes from the additional output-error feedback gain. Verify that this is the intended realization. Also include the hard-coded factors **0.01** (observer VS term) and **0.002** (differentiator VS term) in any claimed disturbance-dominance bound.
- The underlying MRAC control law also carries CS-07's regressor, matching, projection, finite-angle/filter and 30×30-versus-12×12 configuration questions.

**Impact:** All observer and differentiator estimates are currently logged, not used by the feedback controller. The new estimator findings therefore challenge those estimates and their claimed properties; they are not evidence that estimator feedback destabilizes the present vehicle.

**Next work:** Agree the exact estimated plant/signal models, exhibit feasible matching coefficients, then reconcile gradient signs and variable-structure bounds before any future estimator feedback use or nonzero Theta-adaptation tuning.

**Confidence:** High for the static model counterexamples and unwrap failure; high for the sign mismatch under the stated standard error/parameter-energy convention. A different intended theorem or variable definition must be shown explicitly. **Implemented: No.**

## CS-10 — X8 / MRAC_GEOMETRIC

**Priority:** High for shared geometric MRAC/projection questions.\
**Retained issue IDs:** FS-004, FS-032, YAW-13, FS-026, FS-028, FS-017, YAW-06, WNG-002.\
**New shared issue:** WNG-003.\
**Location:** [MRAC_GEOMETRIC_X8.cpp](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/2da0f6cac1f13c053f18963b5f70c62f05cb9465/src/acsl_flight/src/control/platforms/x8/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_X8.cpp), [X8 inertia and allocation](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/2da0f6cac1f13c053f18963b5f70c62f05cb9465/src/acsl_flight/include/control/platforms/x8/x8.hpp#L180).

**Audit work and evidence:**

- The equations were compared with the QUADM geometric implementation, not assumed identical from the name. The shared matching, body-drag-frame, attitude-potential, weighted-projection, sampled-bound, filter and geometric-domain questions apply.
- **FS-032 — X8 emphasis:** The nominal inertia includes `J_xz = 0.00071388 kg m^2`. The three adaptive gyro products cannot represent arbitrary off-diagonal *uncertainty*. For example, a pure x-axis rate makes all three regressor products zero, while an off-diagonal inertia perturbation can produce a nonzero gyro residual. The nominal full-inertia feedforward already accounts for the nominal off-diagonal entries; that is not missing.
- Giri explicitly treats the unrepresented part as a bounded disturbance. Retain that design choice and state the associated rate/uncertainty domain and bound, rather than requiring a replacement full-SPD direct-MRAC controller.
- The implementation computes and publishes eight motor outputs. No dimension mismatch was found. Physical motor ordering/calibration was not validated by this source review.
- WNG-002 concerns an unused desired-yaw result here; the earlier logging-impact claim was corrected during the CS-05 review.

**Next work:** Complete the common derivation and quantify the X8-specific residual uncertainty. Keep actuator saturation redesign outside the agreed scope.

**Confidence / impact:** High for the model limitations and shared mathematical counterexamples; no X8-specific instability or motor-order defect demonstrated. **Implemented: No.**

## Supporting evidence shared by the controller entries

### E1 — WNG-003: projection and the adaptive-gain metric

**Location:** [projection_operator.hpp, vector/matrix ball projection](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/2da0f6cac1f13c053f18963b5f70c62f05cb9465/src/acsl_flight/include/utils/adaptive_laws/operators/projection_operator.hpp#L150), [columnwise version](https://github.com/andrealaffly/ACSL-flightstack-winged/blob/2da0f6cac1f13c053f18963b5f70c62f05cb9465/src/acsl_flight/include/utils/adaptive_laws/operators/projection_operator.hpp#L340).

For an outward update in the projection shell, the implementation is

\[
\operatorname{Proj}(\theta,v)
= v-h\theta\frac{\theta^{\mathsf T}v}{\|\theta\|^2},
\qquad h=\frac{\|\theta\|^2-x_{\max}}{\epsilon}.
\]

The caller has already multiplied the adaptive gradient by \(\Gamma\). A parameter-error energy weighted by \(\Gamma^{-1}\) needs the corresponding weighted projection inequality, not merely the Euclidean one.

Using the current QUADM translational \(\Gamma_r=\operatorname{diag}(0.5,0.6,0.05)\), one column of the gain matrix can be chosen as

\[
\theta=(0.113137085,0,0.113137085)^{\mathsf T},\quad
\theta^\star=(0.014925558,0,0.149255579)^{\mathsf T},\quad v=\theta.
\]

All other columns are zero. The norms are 0.16 and 0.15, the inner radius is 0.15, the outer radius 0.25, and \(h=0.0775\). Direct evaluation gives

\[
(\theta-\theta^\star)^{\mathsf T}\Gamma^{-1}
 [\operatorname{Proj}(\theta,v)-v]
=+0.00461156695,
\]

whereas the Euclidean expression is \(-0.00054443942\). Thus the usual weighted nonpositivity property does not hold generally for this ordering of gain scaling and projection.

**Scope and distinction:** All eight adaptive controller implementations have affected anisotropic-gain paths. Scalar-gain paths are not implicated by this particular counterexample. This is a continuous-time proof issue, distinct from FS-028 and from the repaired leakage sign. It does not prove closed-loop instability or that this particular gain state is reached in flight.

**Future work:** Reconcile the projection geometry with the actual Lyapunov metric, or provide a proof that covers the existing operator. No replacement formula or gain change is implemented.

### E2 — FS-028: derivative projection does not ensure finite-step containment

With \(\theta=0.24\), raw derivative 100, \(x_{\max}=0.0225\), \(\epsilon=0.04\), the helper gives \(h=0.8775\) and projected derivative 12.25. The controller's held-derivative 0.01 s update yields

\[
\theta^+=0.24+0.01(12.25)=0.3625>0.25.
\]

This is a counterexample to an unconditional sampled containment claim, not a claim that current trajectories produce that derivative. The accepted held-derivative integration scheme is not re-reported as an FS-006 implementation defect. The observers' stage-evaluated RK4 substeps are a separate numerical scheme and likewise require their own containment argument if one is claimed.

### E3 — FS-004 / FS-032: matching must include the feedback actually retained

The ordinary outer MRAC reference matrix is built from reference gains, while the nominal tracking dynamics include the separately tuned baseline proportional/derivative gains and the independent integral error state. The two-layer variant uses its auxiliary matrix for the Lyapunov equation. These are not automatically the same error generator.

For example, using the current QUADM geometric gains, \(P\) obtained from \(A_{\rm ref}^{\mathsf T}P+PA_{\rm ref}=-Q\) gives a largest eigenvalue about **+1.11727** for \(A_{\rm baseline}^{\mathsf T}P+PA_{\rm baseline}\), considering the six-state proportional/derivative block alone. This refutes substitution of one matrix identity for the other. It does not refute stability of the baseline or of a correctly derived adaptive system.

There is also a direct structural qualification. If a derivation tries to match a pure six-state reference-error model by cancelling the independent outer integral term through the adaptive block multiplying the baseline force, the full-rank integral gain requires that block to equal the identity. A pure rotational rate-error matching argument that removes the independent attitude term through the baseline-torque block has the analogous condition. The identity has Frobenius norm \(\sqrt{3}\), whereas the configured outer ball radius for those complete Theta matrices is 0.25.

This is a reason to derive a joint system that **retains** the stabilizing attitude/integral feedback and bounded residuals. It is not a recommendation to cancel that feedback, enlarge the bounds, or port the rejected replacement controller.

### E4 — YAW-13: distinguish the published expression from a particular gradient identity

The code computes

\[
\Xi_{\rm code}(Q)=\sum_i a_i e_i\times(Qe_i),\qquad Q=R_d^{\mathsf T}R.
\]

This agrees with the expression Giri cites from Eq. (23) of [Chaturvedi, Sanyal and McClamroch, “Rigid-Body Attitude Control,” 2011](https://www.cs.cmu.edu/~cga/dynopt-20/readings/Chaturvedi11-attitidecontrol.pdf). It is not reported as a transcription error.

For the specific potential \(\Psi(Q)=\operatorname{tr}[A(I-Q)]\) and body/right-trivialized motion \(\dot Q=Q\widehat w\), however, the derivative is represented by

\[
g_{\rm body}(Q)=\sum_i a_i(Q^{\mathsf T}e_i)\times e_i.
\]

With \(a=(2,2.4,3.5)\), \(Q=\exp(\widehat{(0.4,-0.5,0.7)})\) and \(w=(0.8,-0.4,0.6)\), a central directional difference gives approximately **4.055394045** for \(\dot\Psi\); \(g_{\rm body}^{\mathsf T}w\) agrees, while \(\Xi_{\rm code}^{\mathsf T}w\) gives **4.229710314**.

The unresolved task is to reconcile the full implemented equations, anisotropic gains, moving reference and cited theorem. This calculation neither proves the published law unstable nor authorizes transposing the implemented expression.

### E5 — WNG-001 / WNG-002: reproducible estimator counterexamples

The static model substitutions in CS-09 use the shipped gains, exact initial estimates, and zero output error. Consequently the injection, two-layer-error and variable-structure terms cannot remove the initial residual.

For the yaw test, supply the wrapped form of the smooth sequence \(\psi_k=0.01k\) from 0 to \(4\pi\). The first mismatch occurs at approximately **9.43 rad**: the routine returns about **3.14681 rad**, losing \(2\pi\). The increment is formed from wrapped input minus the previous *unwrapped* value and corrected by at most one revolution. Preserve WNG-002 for every copy rather than creating a new ID per controller.

### E6 — WNG-004: estimator Theta-gradient sign

Let \(e=x-\hat x\), \(\tilde\Theta=\hat\Theta-\Theta^\star\), and suppose the intended positive parameter-energy proof supplies the usual output-error matching identity \(PB=C^{\mathsf T}\). The implemented \(+B\hat\Theta^{\mathsf T}\Phi\) estimator term contributes

\[
-2e_y^{\mathsf T}\tilde\Theta^{\mathsf T}\Phi
\]

to the error-energy derivative. The parameter energy contributes

\[
2\operatorname{tr}(\tilde\Theta^{\mathsf T}\Gamma_\Theta^{-1}\dot{\hat\Theta}).
\]

Cancellation requires the positive update \(+\Gamma_\Theta\Phi e_y^{\mathsf T}\); the implemented negative update doubles that cross term. The subtractive \(K_y\) term has the opposite sign in the error dynamics, so assigning the same update sign to both is not justified by that convention.

This is an algebraic diagnostic conditional on the intended matching theorem. The existence of the necessary matching/Lyapunov identities is itself part of WNG-001. With the current zero Theta adaptation gains, no active Theta drift is asserted.

## Review checks completed and limits

These were source inspections and independent numerical substitutions of the implemented equations. No production ROS/PX4 build, actual-controller executable test, SIL/HIL run or flight was performed in this review.

| Implementation | Declared controller states | Unpack / derivative count |
|---|---:|---:|
| QUADM PID | 14 | 14 / 14 |
| QUADM MRAC_GEOMETRIC | 111 | 111 / 111 |
| QUADM MRAC_GEOMETRIC_2L | 135 | 135 / 135 |
| QUADM MRAC_GEOMETRIC_NA_EBCI | 111 | 111 / 111 |
| QUADM BACKSTEPPING_GEOMETRIC | 96 | 96 / 96 |
| QRBP PID_OMEGA | 16 | 16 / 16 |
| QRBP MRAC_OMEGA | 202 | 202 / 202 |
| QRBP MRAC_GEOMETRIC | 120 | 120 / 120 |
| QRBP MRAC_OBSERVER | 202 | 202 / 202 |
| X8 MRAC_GEOMETRIC | 111 | 111 / 111 |

MRAC_OBSERVER's additional estimator vector has **267** declared states, with matching pack, unpack and derivative counts. These are static size checks, not a compiled memory-safety certification.

The gain-schema comparison covered **216** statically named matrix loads. It found the two 30×30-versus-12×12 rotational-Gamma mismatches described above. Low-frequency filter gains, the finite-angle PID mapping, the projection inequalities, the observer/differentiator stationary cases, the yaw unwrap sequence, the geometric potential derivative and the isolated backstepping small-signal calculation were independently evaluated.

The review does not claim that every possible inconsistency has been exhausted, or that a controller without a new algebraic finding has received a complete nonlinear stability proof. Source-confirmed inconsistencies, proof questions, accepted approximations and operating-domain limitations are distinguished throughout.

## Relationship to the rest of the audit

The non-controller work from the preceding audit remains separate: FS-024 configuration work beyond the two controller-specific shape findings, FS-035 log labels/units, FS-034 run-provenance procedure, and FS-040/FS-041/FS-042 wiki navigation/publications/citation. These were not re-audited by the controller consistency pass.

FS-002/FS-003/FS-039 remain historical/not applicable to absent MRAC_PID. FS-022/FS-027/FS-029/FS-030 remain deferred with NMPC. FS-031 actuator-saturation redesign remains outside the requested scope. The current YAW-06 disposition is documentation/testing of limitations, superseding the older register's broader redesign wording.
