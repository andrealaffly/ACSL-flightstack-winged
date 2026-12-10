# Authorized implementation findings — December 10, 2026

Base: `dev` at `d229b06c29bf49a2527c715cb2616d2b29cc4df2`. Repository: `andrealaffly/ACSL-flightstack-winged`. This round proposes three alternatives: single-layer direct quaternion MRAC, both-loop two-layer MRAC, and a Theorem 10.2 outer-loop version; it does not reopen Giri's historical status rows.

**Current increment:** The [CS-07 / FS-032 QRBP review](#cs-07--fs-032--qrbp-reduced-regressor-and-matching) below starts at `1237648`. It implements the scoped Euler regressor correction and the subsequently authorized [WNG-005 airflow-table fix](#wng-005-authorized-implementation-and-comments-for-giri), [FS-028 completed-step containment](#fs-028-qrbp-completed-step-parameter-containment) and [WNG-003 weighted continuous projection](#wng-003-qrbp-weighted-continuous-projection), reports other non-pitch issues for joint decision, and proposes a separate quaternion alternative. Comments throughout the current increment explain the implementation for Giri. The earlier sections retain their historical bases.

## YAW-06 / CS-02, CS-03, CS-08, CS-10: direct hybrid MRAC replacement

**Severity:** High for recovery from a large initial attitude error.

**Location:** The `compute_rotational_control()` methods of QUADM, QRBP and X8 `MRAC_GEOMETRIC`, and QUADM `MRAC_GEOMETRIC_2L`; the shared implementation is in `src/acsl_flight/include/utils/flightstack_helpers/control_law_helpers.hpp`.

**Code:** The base implementation uses the weighted cross-product error and its baseline torque:

```cpp
cim.Xi_e = a1e1.cross(r1) + a2e2.cross(r2) + a3e3.cross(r3);
cim.tau_rot_baseline << inertia_matrix_q * ( - cip.Kp_att * cim.Xi_e        // Proportional term
                                                - cip.Kd_att * cim.omega_e)    // Derivative term
                                                + fft;                         // Feedforward term
```

**Problem:** At an exact stationary half-turn about a weighted principal axis, the weighted error is zero. Positive distinct weights do not eliminate this unwanted equilibrium. With stationary commands and zero regressors, the adaptive terms also give no restoring action.

**When it fails:** Zero measured/desired angular velocity, zero reference-rate state, zero nominal aerodynamic moment and an attitude differing by exactly 180° in yaw. Near the half-turn the old restoring term is also weak. This limitation is distinct from a badly evaluated SO(3) logarithm.

**Proposed fix:** Replace the selected rotational law with the direct hybrid MRAC derived in [derivation.md](derivation.md), including its ordinary quaternion reference, full-inertia gyro basis, explicit frame transports, rate-dependent branch switching, independent adaptive gains and complete storage identity. Add the autonomous geometric error-transient model for the two-layer instance. The representative call is:

```diff
-  // Weighted smooth-error baseline and its adaptive augmentation.
+  cim.rotation = _hybrid_mrac_::evaluate(cip.rotation, csm.rotation,
+      cim.Rji, cim.omega, cim.R_d, cim.omega_d, cim.alpha_d, phi, known_moment);
+  cim.u.tail<3>() = cim.rotation.torque;
```

The actual platform call supplies zero known moment on QUADM/X8 and the existing nominal wing moment on QRBP. The cumulative patch contains the complete source diff, including state packing, parameter reading and logger updates.

**Impact:** Changes the attitude control law and requires new gains. It supports QUADM, QRBP and X8; the dedicated QUADM two-layer entry shares the same new code. The independent NA/EBCI controller is unchanged. The control period, actuator policy, default selector and build dependencies are unchanged. Extra runtime work consists of fixed-size matrix products and reference/transient quaternion updates; there are no runtime parameter validators, heap-dependent matrix sizes or online matrix inverses in the new kernel. Logger cost and real-time timing need vehicle measurement.

**How to check:** Run the reproducible host tests below, then `colcon build --packages-select acsl_flight` in the ROS/PX4 workspace for each selected platform/controller configuration. Use near/exact half-turns, nonzero angular-rate errors and moving commands in Chrono SIL at 100 Hz; inspect branch, transient, deviation and gain logs before HIL/flight acceptance. The host tests passed; the production build, full simulator and vehicle tests were unavailable here and are not claimed.

**Confidence:** The equilibrium is confirmed algebraically in the source. The replacement's exact-matching flow/jump identities and frame transports are derived and tested. Full sampled-vehicle/cascade robustness remains conditional as stated in Section 8 of the derivation.

**Implemented:** Yes, locally on `dev`, with Dr. L'Afflitto's explicit instructions in this conversation to “Code this result,” propose it for “all platforms, not just QUADM,” and “create also the two-layer version.” On December 10, 2026, the scope was clarified as “Both position and attitude control on all three platforms.” Individual message timestamps are not supplied. The separate upload-file list is in [README.md](README.md#files-to-upload). No push or message to Giri was performed.

## CS-03 / FS-032: two-layer position matching on all platforms

**Severity:** High for the consistency of the proposed complete MRAC architecture.

**Location:** The same four controllers' `compute_translational_control_in_I()` paths; `evaluateTranslation`, `readTranslationParameters` and `advanceTranslation` in the shared helper.

**Code:** The existing dedicated QUADM controller includes:

```cpp
cim.e_aux_tran_dot << cip.A_aux_tran * csm.e_aux_tran;
cim.eps_tran << cim.e_tran - csm.e_aux_tran;
cim.mu_tran_two_layer << csm.K_hat_g_tran.transpose() * cim.e_tran;
```

Its old outer law also contains integral feedback. The existing base QUADM/X8 drag regressor is expressed in the body frame, while its original matrix compensation is added as an inertial vector without the matching rotation.

**Problem:** The classical two-layer matching equation must account for all feedback states and for the frame of the unknown force coefficients. Extending the attitude proposal alone would not implement the user's requested both-loop two-layer architecture. A six-state matching proof does not silently include an extra integral state, and a changing body-to-inertial rotation cannot be absorbed into a constant inertial coefficient matrix.

**When it fails:** Nonzero integral feedback under a six-state proof, or a constant anisotropic body-drag model while the vehicle changes attitude. These are the existing CS-03/FS-032 matching qualifications, not newly assigned issues.

**Proposed fix:** Implement the explicitly derived six-state direct two-layer law, with an independent ordinary model, $e_t(0)=e(0)$, $\dot e_t=A_te_t$, $\varepsilon=e-e_t$, adaptive $K_g^\top e$, gravity inside the reference regressor, and frame-consistent force adaptation. The new law has no integral feedback. It replaces the dedicated QUADM two-layer outer law and is selected together with the new attitude layer by `MRAC_VARIANT: "two_layer"` in all three base controllers. Single-layer base outer-law bodies remain unchanged.

```diff
+  cim.translation = _hybrid_mrac_::evaluateTranslation(cip.translation, csm.translation,
+      cim.x_tran, cim.r_user, cim.r_dot_user, cim.r_ddot_user,
+      G * e3_basis, uncertainty_frame, phi, known_force);
+  cim.mu_tran_I = cim.translation.force;
```

**Impact:** New position gains and reference initial conditions on the selected two-layer paths. QUADM/X8 use three body-drag functions; QRBP uses two wind-frame wing functions and its known aerodynamic inversion. The raw adaptive laws replace the previous dedicated two-layer robustification. Old numeric JSON values remain for comparison; they are not active new-law gains. No physical mass identification is introduced.

**How to check:** Validate the full matching and Lyapunov identity with nonzero errors, unequal mass and rotating force coordinates. Check nonzero initial transients and zero initial second-layer deviations. The tests exercise 6,000 randomized identities, 24 virtual-force trajectories and 48 coupled runs using production adapters. Production timing, actuator realization, filter residuals and full-vehicle acceptance remain to be checked by Giri.

**Confidence:** Exact scalar-mass matching and the conditional force-loop theorem are derived and checked. The full cascade residual is explicit; global underactuated-vehicle stability is not asserted.

**Implemented:** Yes, with the same December 10 authorization above, specifically the user's selection of both loops on all platforms. Files are listed separately in the README.

## Authorized third alternative: Theorem 10.2 outer loop on all platforms

**Severity:** High for correct implementation of the proposed robust MRAC architecture. This is a requested design alternative under the existing YAW-06/CS-02/03/08/10 scope, not a newly numbered defect in Giri's NA/EBCI implementation.

**Location:** `readVSTranslationParameters`, `evaluateVSTranslation` and `advanceVSTranslation` in `control_law_helpers.hpp`; the base QUADM, QRBP and X8 `MRAC_GEOMETRIC` parameter readers, outer-law branches, state advance and loggers.

**Code:** The new mode selects

```cpp
cip.vs_translation = _hybrid_mrac_::readVSTranslationParameters<3>(j.at("VS_TRANSLATIONAL"), MASS);
```

for QUADM/X8, with `<2>` for QRBP's aerodynamic functions. The inner law still calls the same direct quaternion MRAC with `two_layer == false`.

**Problem:** The user requested a third alternative based on the book's Theorem 10.2, restricted to the outer loop. That theorem uses continuous clamping and weighted projection. Applying an attitude switch, the two-layer transient, a normalized adaptive multiplier, or a force saturation in their place would implement a different result. A rotating body/wind force model also requires the corresponding rotation in its adaptive update.

**When it fails:** Using only one clamp width; dividing by zero at $s=0$; using $\|s\|$ instead of $\|s\|^2$ in (10.36); replacing the full $\|Pe\|_1$ with a three-vector norm; omitting the force-coordinate rotation; applying Euclidean projection to a non-scalar-$\Gamma$ derivative; or declaring an uncertainty bound that omits the force-realization error. These are implementation cases covered by this derivation/tests, not allegations that every one occurs in the old NA/EBCI code.

**Proposed fix:** Use the book's continuous-clamping force exactly, with a positive inner width and a larger outer width. Project the direct-gain derivatives by column in the correct adaptation metric. Derive the frame-correct adjoint update for scalar-mass force dynamics rather than treating rotating uncertainty coefficients as constants. Initialize at nominal direct gains and contain completed sampled updates with the existing weighted discrete projector.

```diff
+ "MRAC_VARIANT": "theorem_10_2"
+ cim.vs_translation = _hybrid_mrac_::evaluateVSTranslation(cip.vs_translation,
+     csm.vs_translation, cim.x_tran, cim.r_user, cim.r_dot_user, cim.r_ddot_user,
+     G * e3_basis, uncertainty_frame, phi, known_force);
+ cim.mu_tran_I = cim.vs_translation.force;
```

The exact equations, source edition/pages, set-containment inequality, conditional ultimate bound and sampled update are in **Section 11 of [derivation.md](derivation.md)**. The structured rotating-frame specialization is proved there; it is not passed off as an unchanged canonical regressor.

**Impact:** All three base entries support the third architecture. The inner law remains the single-layer direct quaternion MRAC. The dedicated two-layer entry retains its forced architecture, and the old `MRAC_GEOMETRIC_NA_EBCI` source remains available for comparison; it is not silently reinterpreted as this option. New production gains and uncertainty bounds are null, requiring Giri's choices before startup. Old numeric gains, default selectors, actuator handling, dependencies and 100 Hz timing are unchanged.

Runtime cost is fixed-size matrix products with 11 or 12 parameter rows, norms, three continuous column projections, and up to three bounded scalar searches when a completed parameter step leaves its outer ball. The metric factorizations and consistency checks occur during construction. There are no new runtime validators, aborts, matrix inverses, dynamic allocations or physical-parameter estimators. Vehicle timing remains to be measured.

**How to check:** The new kernel passed **799,841 checks**, including 6,000 randomized full matching/storage cases, active weighted projections, clamp boundaries/zero, invalid startup settings and sampled gain containment with full adaptation blocks. Twenty-four disturbed virtual-force simulations at 100 Hz passed with largest final position error 0.00883 m at 80 s. Thirty-six new coupled runs through extracted production methods passed for QUADM, QRBP and X8 at ±179°/±180°, with 0.8/1.0/1.2 mass/inertia scaling and off-diagonal inertia mismatch. Largest final errors were 0.0187 m and 0.0973° at 60 s. The suite checked 11 selected entry/mode combinations, rechecked the earlier attitude/two-layer laws and verified preservation of legacy paths. Test gains are synthetic and separate from production JSON.

The virtual-force tests include a residual bounded by their configured $\bar\xi$. The coupled tests exercise recovery but do not certify the same bound throughout the thrust-direction transient. A production `colcon build --packages-select acsl_flight`, Chrono SIL, HIL and vehicle acceptance remain required; none is claimed here.

**Confidence:** The structured scalar-mass matching and weighted storage inequality are derived and tested. The theorem gives a continuous-time outer-loop result under its assumptions. Sampled parameter containment is checked separately. No global cascade, finite-time tracking, zero-measure target or robust inner-loop parameter bound is asserted.

**Implemented:** Yes, locally on `dev`, under Dr. L'Afflitto's December 10, 2026 instruction to create the Theorem 10.2 version “only [for] the outer loop” for “all UAVs surveyed so far,” retain the proposed MRAC inner loop, and clarify three alternatives to Giri's geometric/two-layer/NA/EBCI family. Individual message timestamps are not supplied. The cumulative upload-file list remains separate in the README. No push or external message to Giri was performed.

## Item 25 / FS-017: numerical logarithm component only

**Severity:** High near a half-turn if the log evaluates to zero or loses its axis.

**Location:** `so3LogVee` in QUADM `BACKSTEPPING_GEOMETRIC_TD.cpp`.

**Code:** The original routine uses the antisymmetric rotation part and the factor $\theta/(2\sin\theta)$, with a near-singular fallback. At a symmetric half-turn the antisymmetric part vanishes even though the logarithm's norm must be $\pi$.

**Problem / when it fails:** Exact or nearly 180° rotations. This is a numerical logarithm problem, separate from the geometric MRAC equilibrium and from construction of undefined desired axes.

**Proposed fix:** Use a principal-hemisphere quaternion, `2*atan2(norm(q.vec()), q.w())`, and the small-vector limit. The mathematical domain and cut-locus qualification remain. No backstepping control-law, gain, constraint or projection changes are included.

**Impact:** Changes only the value returned by the log near its numerically difficult angles; all other backstepping code is preserved.

**How to check:** The extracted production function passed 100,000 rotation/exponential round trips, including exact symmetric half-turn matrices, both sides of the cut and tiny angles. Maximum reconstruction error was $2.14384\times10^{-15}$ in Frobenius norm. The source scope check verifies that this is the only change in the backstepping file. Perform the production build and normal backstepping 100 Hz tuning separately.

**Confidence:** Numerical behavior confirmed. This does not close item 25's zero-thrust or parallel-heading command cases.

**Implemented:** Yes, under Dr. L'Afflitto's earlier instruction in this conversation to correct the backstepping logarithm on dev and test near 180° without changing its control law. Included in this cumulative handoff so it is not lost when the earlier proposal is superseded.

<a id="item-25-fs-017-desired-attitude-generator-proposal-theory-only"></a>

## Item 25 (FS-017): common reference generator integrated with all three alternatives

**Severity:** High when a force command is zero or its thrust axis aligns with the requested heading.

**Location:** The existing shared `control_law_helpers.hpp` and `compute_u1_R_d()` in QUADM, QRBP and X8 base `MRAC_GEOMETRIC`, plus QUADM `MRAC_GEOMETRIC_2L`. The separate backstepping desired-axis construction is unchanged by this integration.

**Code / problem:** The former path divided the force by its norm and the thrust/heading cross product by its norm. It was undefined at zero force or parallel/antiparallel heading. It then filtered the calculated desired rate independently to obtain acceleration. These command-construction issues are distinct from the corrected logarithm and from the old smooth MRAC half-turn equilibrium.

**Implemented change:** The four adapters now call the same stateful generator and pass its attitude, rate and acceleration directly to the existing MRAC. The representative interface is:

```cpp
  cim.generator = _hybrid_mrac_::evaluateGenerator(cip.generator, csm.generator, cim.mu_tran_I, cim.psi_user);
  cim.u(0) = cim.generator.thrust;
  cim.R_d = cim.generator.R;
  cim.R_d_dot = cim.generator.R_dot;
  cim.omega_d = cim.generator.omega;
  cim.alpha_d = cim.generator.alpha;
```

Each production `run()` advances the previous generator derivative once, before the current force and torque evaluations. Unit quaternion/half-angle increments preserve the orientation manifolds. Mode thresholds prevent evaluation of singular directions; a retained two-leg rotation resolves antipodal transport. The initial command is independent of the measured attitude, so the two-layer error transient is preserved. Section 12 of [derivation.md](derivation.md#12-fs-017-proposed-attitude-reference-generator-and-its-mrac-coupling) contains the complete formulation, with the implemented sampled contract in Section 12.13.

**Impact:** This connects the generator to all three alternatives on all three platforms; the dedicated QUADM entry continues forcing the two-layer architecture under all three accepted selector strings. The four entries no longer run the six superseded differentiators. Base RK packing falls from 69 to 57 legacy position states; the dedicated entry no longer needs its former twelve-state RK array. The adaptive laws, force/moment regressors, commanded thrust norm, actuator mapping, default selector, dependencies and 100 Hz rate are preserved. New generator settings are null and must be selected before startup. Runtime work uses fixed-size rotations, vector products, norms and trigonometric functions; no dynamic allocation or matrix inverse is introduced. Vehicle timing has not been measured.

**Validation:** The generator passed **1,204,844** checks, including zero and tiny force, exact/near heading alignment and force reversal, nonzero reference rates, both quaternion lifts, explicit branch and activity switches, transport charts, manifold preservation, force-residual accounting and rate/acceleration bounds. Finite-difference vector-field residuals were below $1.2\times10^{-9}$. The moving-reference refinement error against a 4000 Hz solution fell from 0.000207933 at 100 Hz to 0.000101452 at 200 Hz, consistent with the stated first-order scheme. Runtime Eigen allocation was disabled and undefined-behavior sanitization was enabled.

All **12 production entry/mode combinations** passed parameter-reader, initial-state, interface, current/previous-sample ordering, singular-input and logger checks. These compile the actual member definitions, `init()`, `run()`, force/attitude methods and logger bodies. The production Lyapunov solver is linked for legacy position initialization. ROS, actuator publication, logging output and the Boost stepping driver are replaced by host fixtures; the held step is algebraically equivalent here because the production legacy model evaluates stored derivatives rather than the stage state. This is not a full production build.

The coupled suite passed **210** rigid-body runs at 100 Hz: 168 stress runs across the twelve combinations, including 24 moving position/heading references, plus 42 Theorem 10.2 runs that check their declared residual bound at every sample. The cases include yaw errors of -180°, -179°, +179° and +180°, nominal and ±20% mass/inertia scaling, a nonzero inertia cross term and matched force functions. The largest final position error was 0.0218893 m and largest final generated-attitude error was 0.0261118°. The 42 bounded cases had geometric residual acceleration at most 0.126025 m/s², below their declared 0.2 m/s² bound. These sampled observations do not establish the continuous theorem between samples or a full flight envelope.

**Observed limits:** The larger-error Theorem 10.2 stress cases recovered but exceeded that 0.2 m/s² test bound; they are recovery evidence outside the declared residual envelope, not validation of that theorem. The bounded cases use a separately declared smaller initial-position/trajectory envelope while retaining the large yaw errors and mass/inertia uncertainty. Separately, the slower generator fixture $D_F=\operatorname{diag}(6,7,8)$, $k_F=24$ passes the local 100 Hz gain conditions but leaves 0.09934 m position error after 60 s in the QUADM two-layer 1.2-mass/inertia case, missing the 0.06 m test criterion. This does not prove instability; it demonstrates that local generator conditions do not guarantee the chosen coupled settling performance. The passing coupled fixture uses $D_F=\operatorname{diag}(12,13,14)$, $k_F=120$. These are test settings only, not flight gains.

**Confidence / remaining work:** The continuous identities, sampled generator behavior and host integration are checked. Production ROS/PX4 build, real-time vehicle timing, full Chrono SIL, HIL and flights were not run. The raw MRAC residual/drift qualifications and Theorem 10.2's need for an independently justified bound remain. Zero-force command tests check finite reference/control calculations, not the ability of zero-thrust rotors to deliver torque. The CSV “Total force realization residual” is the complete geometric term `-T*R*e3 - mu`; actuator/allocation and other unmodeled force errors are additional terms in the theoretical budget.

**Authorization:** Implemented locally on `dev` after Dr. L'Afflitto asked on December 10, 2026: “Can you code this integrator and make sure it works with the three MRAC-like control systems we designed in this session?” This follows his earlier instruction to derive it before coding. No individual message timestamp is supplied. No push or external message to Giri was performed. The audit work list and upload-file list remain separate in the README.

## Implementation review: comments and Eigen

**Authorization:** On December 10, 2026, Dr. L'Afflitto relayed Giri's request that code be duly commented and instructed that Eigen be used, with both requirements applying to future work.

**Review and changes:** The shared numerical kernels already use fixed-size Eigen matrices, vectors and quaternions, including matrix products, cross products, norms and Cholesky checks. Comments were expanded to identify frames/units, direct-gain and regressor layouts, the reference/transient states, adaptive and projection terms, hybrid branches, singular-direction handling and sample ordering. The four platform adapters, their member/header/logger descriptions and the corrected backstepping logarithm now explain their corresponding interface conventions. Existing Boost.Odeint packing arrays remain interface storage, and the projection-object array holds three Eigen-based solver objects; neither is a custom numerical algebra implementation.

**Verification:** All 18 changed C++ files were compared with the preceding tested handoff after tokenizing away comments and whitespace; their remaining code tokens are identical. All four gain JSON files remain byte-identical. The 46 scope/order checks and `git diff --check` pass. No control law, numerical method, gain, runtime behavior or test fixture was changed, and the existing numerical suites were not rerun for this comment-only revision. The cumulative patch is rechecked against its recorded base when exported.

**Standing conventions:** Future code must explain nontrivial mathematical logic, frames, units, assumptions and state/update ordering in concise comments, and use Eigen for numerical vectors, matrices, quaternion operations and factorizations. Preserve the established no-heap-allocation runtime constraint by using fixed dimensions where the platform dimensions are known.

**Mission-envelope decision:** Dr. L'Afflitto also confirmed that missions using Euler-based controllers avoid near-vertical pitch. The ±90° pitch singularity is an accepted applicability restriction, with separation ensured by mission design; no corrective implementation is requested for that limitation. This note preserves existing audit history and statuses.

## Reproducing the host checks

The following source blocks are the exact host checks used for this handoff. They are embedded here rather than adding a test framework or new production source files. Run from the repository root on the patched tree. The scope comparison uses the recorded base commit, so it remains meaningful after this patch is committed. The log test's production function is refreshed from the current source when extracted.

```bash
git submodule update --init --depth 1 src/acsl_flight/include/utils/eigen src/acsl_flight/include/utils/json
python3 - <<'PY'
from pathlib import Path
import re, subprocess, tempfile
repo=Path.cwd().resolve()
text=(repo/'docs/audit-review/2026-12-10/Findings.md').read_text()
work=Path(tempfile.mkdtemp(prefix='mrac-host-'))
(work/'flightstack').symlink_to(repo, target_is_directory=True)
out=work/'validation';out.mkdir()
for name,body in re.findall(r'<!-- host-check: ([a-z_.]+) -->\n```[^\n]*\n(.*?)\n```',text,re.S):
    (out/name).write_text(body+'\n')
path=repo/'src/acsl_flight/src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp'
production=path.read_text()
a=production.index('Eigen::Vector3d so3LogVee(')
b=production.index('// Inverse of the right Jacobian',a)
log=(out/'log.cpp').read_text()
c=log.index('Eigen::Vector3d so3LogVee(')
d=log.index('int main()',c)
(out/'log.cpp').write_text(log[:c]+production[a:b]+log[d:])
include=repo/'src/acsl_flight/include/utils'
flags=['g++','-std=c++17','-O1','-g0','-Wall','-Wextra','-Werror',
       '-fsanitize=undefined','-fno-sanitize-recover=all',
       '-I'+str(include/'eigen'),'-I'+str(include/'json/include'),
       '-I'+str(include/'flightstack_helpers')]
for name in ['kernel','translation','vs','log','generator']:
    subprocess.run(flags+[str(out/(name+'.cpp')),'-o',str(out/name)],check=True)
    subprocess.run([str(out/name)],check=True,cwd=work)
subprocess.run(['python3',str(out/'adapters.py')],check=True,cwd=work)
subprocess.run(['python3',str(out/'scope.py')],check=True,cwd=work)
print('Host checks completed in',work)
PY
```

The checks use the repository's pinned Eigen and nlohmann JSON submodules. ROS and Boost runtime drivers are not required. The updated adapter harness compiles the actual initialization and run bodies, links the production Lyapunov solver, aliases `boost::array` to `std::array`, substitutes a held-derivative step and captures the logger strings. No test gain is written into production JSON. The generator and coupled results, their bounds and the bandwidth counterexample are recorded above. The 46 scope checks verify preserved allocation, legacy position laws/gains, defaults/build/rate, the unchanged backstepping-log scope, removal of obsolete filters and the generator's integration order. Direct comparison against the pre-generator workspace also confirmed that all four torque laws, all four position laws and every existing shared MRAC kernel remained unchanged.

Earlier controller-only results remain supporting evidence for the unchanged kernels: 2,002,243 attitude checks, 228,120 two-layer position checks, 799,841 Theorem 10.2 checks and 100,000 logarithm cases. The earlier 11 adapter combinations and 96 coupled runs are superseded by the current twelve-combination, 210-run generator suite. Finite regression coverage is not an exhaustive flight envelope or a sampled stability proof.

<!-- host-check: kernel.cpp -->
```cpp
#define EIGEN_RUNTIME_NO_MALLOC
#include "control_law_helpers.hpp"
#include <nlohmann/json.hpp>
#include <random>
#include <iostream>
#include <fstream>
#include <iomanip>
#include <limits>
#include <cstdlib>
using namespace Eigen;
using namespace _hybrid_mrac_;
using json=nlohmann::json;
static size_t checks=0, jumps_c=0,jumps_t=0,jumps_m=0;
void require(bool yes,const char* msg) { ++checks; if(!yes){std::cerr<<"FAIL: "<<msg<<" check "<<checks<<'\n';std::exit(1);} }
void near(double a,double b,double tol,const char* msg){require(std::abs(a-b)<=tol*(1.+std::abs(a)+std::abs(b)),msg);}
template<class A,class B> void matrixNear(const MatrixBase<A>& a,const MatrixBase<B>& b,double tol,const char* msg){require((a-b).norm()<=tol*(1.+a.norm()+b.norm()),msg);}
std::mt19937_64 rng(17);
std::normal_distribution<double> normal;
Vector3d vec(){return Vector3d(normal(rng),normal(rng),normal(rng));}
Matrix3d spd(){Matrix3d a;for(int i=0;i<9;i++)a.data()[i]=normal(rng);return a.transpose()*a+Matrix3d::Identity();}
Quaterniond quat(){Quaterniond q(normal(rng),normal(rng),normal(rng),normal(rng));return q.normalized();}
Matrix3d skew(const Vector3d& a){Matrix3d S;S<<0,-a.z(),a.y(),a.z(),0,-a.x(),-a.y(),a.x(),0;return S;}
template<int N> Parameters<N> fixture(const Matrix3d& J,bool two){Parameters<N> p;p.J_0=J;p.D_m=Vector3d(4,5,3).asDiagonal();p.D_s=Vector3d(6,7,4).asDiagonal();p.k_m=6;p.k=3;p.lambda=2;p.delta_m=.15;p.delta=.2;p.Gamma_s=1e-6*Matrix3d::Identity();p.Gamma_r=1e-8*Matrix3d::Identity();p.Gamma_Theta=1e-7*Matrix<double,N,N>::Identity();p.two_layer=two;return p;}
double storage(const Quaterniond& q,const Vector3d& e,int h,double k,double lambda){return 2*k*(1-h*q.w())+.5*(e+lambda*h*q.vec()).squaredNorm();}
template<int N> void identities(){
  for(bool two:{false,true})for(int i=0;i<3000;++i){
    const Matrix3d J=spd(),B=J.inverse();auto p=fixture<N>(spd(),two);
    p.Gamma_s=spd();p.Gamma_r=spd();
    Matrix<double,N,N> G;for(int j=0;j<N*N;j++)G.data()[j]=normal(rng);
    p.Gamma_Theta=G.transpose()*G+Matrix<double,N,N>::Identity();
    State<N> x;x.initialized=true;x.q_m=quat();x.omega_m=vec();x.q_t=quat();x.e_t=vec()*5;
    for(int j=0;j<9;j++){x.K_s.data()[j]=normal(rng);x.K_r.data()[j]=normal(rng);}
    for(int j=0;j<N*3;j++)x.Theta.data()[j]=normal(rng);
    x.previous_error=quat();x.previous_reference_error=quat();x.h=i%2?1:-1;x.h_m=i%3?1:-1;x.h_t=i%5?1:-1;
    const auto before=x;
    const Matrix3d R=quat().toRotationMatrix(),Rd=quat().toRotationMatrix();
    const Vector3d w=5*vec(),wd=vec(),ad=vec(),m0=vec();
    Matrix<double,N,1> phi;phi.template head<5>()=gyroscopicRegressor(w);
    Matrix<double,N,3> W=Matrix<double,N,3>::Zero();W.template topRows<5>()=gyroscopicCoefficients(J);
    for(int j=5;j<N;j++){phi(j)=normal(rng);W.row(j)=vec().transpose();}
    matrixNear(W.template topRows<5>().transpose()*phi.template head<5>(),-w.cross(J*w),1e-12,"five monomials span full gyroscopic moment");
    Eigen::internal::set_is_malloc_allowed(false);
    const auto o=evaluate(p,x,R,w,Rd,wd,ad,phi,m0);
    Eigen::internal::set_is_malloc_allowed(true);
    const Matrix3d Q=o.q_target.toRotationMatrix().transpose()*R;
    const Vector3d nu=Q.transpose()*o.target_omega;
    const Vector3d wdot=B*(o.torque+m0+W.transpose()*phi);
    const Vector3d edot=wdot+w.cross(nu)-Q.transpose()*o.target_alpha;
    const Vector3d epsdot=.5*(o.q_error.w()*o.e_omega+o.q_error.vec().cross(o.e_omega));
    const Vector3d sdot=edot+p.lambda*x.h*epsdot;
    const Matrix3d ksStar=-p.D_s*J,krStar=J;
    const Matrix3d ts=x.K_s-ksStar,tr=x.K_r-krStar;
    const Matrix<double,N,3> tt=x.Theta-W;
    const double par=(B*ts.transpose()*p.Gamma_s.inverse()*o.K_s_dot).trace()+(B*tr.transpose()*p.Gamma_r.inverse()*o.K_r_dot).trace()+(B*tt.transpose()*p.Gamma_Theta.inverse()*o.Theta_dot).trace();
    const double Vdot=p.k*x.h*o.q_error.vec().dot(o.e_omega)+o.s.dot(sdot)+par;
    near(Vdot,-o.s.dot(p.D_s*o.s)-p.k*p.lambda*o.q_error.vec().squaredNorm(),2e-10,"complete MRAC Lyapunov flow identity");
    const Vector3d emdot=o.a_m+x.omega_m.cross(x.q_m.toRotationMatrix().transpose()*Rd*wd)-x.q_m.toRotationMatrix().transpose()*Rd*ad;
    near(p.k_m*x.h_m*o.q_reference_error.vec().dot(o.e_m)+o.e_m.dot(emdot),-o.e_m.dot(p.D_m*o.e_m),1e-12,"ordinary reference flow identity");
    near(o.state_storage-storage(o.q_error,o.e_omega,before.h,p.k,p.lambda),o.jump_storage_change,1e-12,"tracking jump energy");
    near(o.reference_storage-(2*p.k_m*(1-before.h_m*o.q_reference_error.w())+.5*o.e_m.squaredNorm()),o.reference_jump_storage_change,1e-12,"reference jump energy");
    if(o.jumped){++jumps_c;require(o.jump_storage_change<=-4*p.k*p.delta+1e-12,"tracking jump margin");}
    if(o.reference_jumped){++jumps_m;require(o.reference_jump_storage_change<=-4*p.k_m*p.delta_m+1e-12,"reference jump margin");}
    matrixNear(x.K_s,before.K_s,0,"tracking gain not reset");matrixNear(x.K_r,before.K_r,0,"feedforward gain not reset");matrixNear(x.Theta,before.Theta,0,"uncertainty gain not reset");
    matrixNear(x.q_m.coeffs(),before.q_m.coeffs(),0,"reference position continuous at jumps");matrixNear(x.omega_m,before.omega_m,0,"reference velocity continuous at jumps");
    if(two){
      matrixNear(x.q_t.coeffs(),before.q_t.coeffs(),0,"transient position continuous at jumps");matrixNear(x.e_t,before.e_t,0,"transient velocity continuous at jumps");
      const Vector3d tdot=.5*(x.q_t.w()*x.e_t+x.q_t.vec().cross(x.e_t));
      const double vtDot=p.k*x.h_t*x.q_t.vec().dot(x.e_t)+o.s_t.dot(o.e_t_dot+p.lambda*x.h_t*tdot);
      near(vtDot,-o.s_t.dot(p.D_s*o.s_t)-p.k*p.lambda*x.q_t.vec().squaredNorm(),1e-12,"autonomous transient flow identity");
      near(o.transient_storage-storage(x.q_t,x.e_t,before.h_t,p.k,p.lambda),o.transient_jump_storage_change,1e-12,"transient jump energy");
      if(o.transient_jumped){++jumps_t;require(o.transient_jump_storage_change<=-4*p.k*p.delta+1e-12,"transient jump margin");}
      const double Ce=std::max(4*p.k,6*p.lambda*p.lambda)/(1-p.delta),Cs=.5+2/(1-p.delta);
      require(o.transient_storage<=Ce*x.q_t.vec().squaredNorm()+Cs*o.s_t.squaredNorm()+1e-10,"global transient flow-set upper bound");
      require(vtDot<=-std::min(p.k*p.lambda/Ce,p.D_s.diagonal().minCoeff()/Cs)*o.transient_storage+1e-10,"transient exponential storage bound");
      const Matrix3d Qt=x.q_t.toRotationMatrix(),Qe=x.q_m.toRotationMatrix().transpose()*R;
      matrixNear(Qe,Qt*Q,1e-12,"geometric attitude error decomposition");
      matrixNear(w-Qe.transpose()*x.omega_m,o.e_omega+Q.transpose()*x.e_t,1e-12,"geometric rate error decomposition");
      const double dt=1e-7;
      const Quaterniond qmNext=x.q_m*rotationIncrement(dt*x.omega_m),qtNext=x.q_t*rotationIncrement(dt*x.e_t);
      matrixNear(((qmNext*qtNext).toRotationMatrix()-o.q_target.toRotationMatrix())/dt,o.q_target.toRotationMatrix()*skew(o.target_omega),2e-6,"composite target attitude kinematics");
      const Vector3d wcNext=qtNext.toRotationMatrix().transpose()*(x.omega_m+dt*o.a_m)+x.e_t+dt*o.e_t_dot;
      matrixNear((wcNext-o.target_omega)/dt,o.target_alpha,2e-6,"composite target acceleration kinematics");
      auto antipodal=x;antipodal.q_t.coeffs()*=-1;antipodal.h_t*=-1;
      const auto o2=evaluate(p,antipodal,R,w,Rd,wd,ad,phi,m0);
      matrixNear(o.torque,o2.torque,1e-12,"transient lift covariance");matrixNear(o.e_t_dot,o2.e_t_dot,1e-12,"transient derivative lift covariance");
      auto autonomous=x;const Matrix<double,N,1> otherphi=Matrix<double,N,1>::Zero();
      const auto oa=evaluate(p,autonomous,Matrix3d::Identity(),vec(),Rd,wd,ad,otherphi,m0);
      matrixNear(o.e_t_dot,oa.e_t_dot,0,"transient independent of plant after initialization");
    }
    auto antipodal=x;antipodal.previous_error.coeffs()*=-1;antipodal.h*=-1;
    const auto o2=evaluate(p,antipodal,R,w,Rd,wd,ad,phi,m0);matrixNear(o.torque,o2.torque,1e-12,"tracking lift covariance");
    antipodal=x;antipodal.previous_reference_error.coeffs()*=-1;antipodal.h_m*=-1;
    const auto o3=evaluate(p,antipodal,R,w,Rd,wd,ad,phi,m0);matrixNear(o.torque,o3.torque,1e-12,"reference lift covariance");
    auto integrated=x;
    Eigen::internal::set_is_malloc_allowed(false);advance(integrated,o,.01);Eigen::internal::set_is_malloc_allowed(true);
    matrixNear(integrated.K_s,x.K_s+.01*o.K_s_dot,1e-12,"sampled gain update once");
    near(integrated.q_m.norm(),1,1e-14,"reference quaternion norm");near(integrated.q_t.norm(),1,1e-14,"transient quaternion norm");
  }
}
template<int N> void initTests(){for(bool two:{false,true})for(int i=0;i<100;++i){
  auto p=fixture<N>(Matrix3d::Identity(),two);State<N>x;
  Matrix3d R=quat().toRotationMatrix(),Rd=quat().toRotationMatrix();Vector3d w=vec(),wd=vec();
  if(i<3){R=2*Vector3d::Unit(i)*Vector3d::Unit(i).transpose()-Matrix3d::Identity();Rd=Matrix3d::Identity();w.setZero();wd.setZero();}
  Matrix<double,N,1> phi=Matrix<double,N,1>::Zero();phi.template head<5>()=gyroscopicRegressor(w);
  auto o=evaluate(p,x,R,w,Rd,wd,Vector3d::Zero(),phi,Vector3d::Zero());
  matrixNear(o.q_target.toRotationMatrix(),R,1e-12,"initial composite attitude equals plant");matrixNear(o.target_omega,w,1e-12,"initial composite velocity equals plant");
  require(o.s.norm()<1e-12,"second-layer initial error zero");
  matrixNear(x.q_m.toRotationMatrix(),two?Rd:R,1e-12,"ordinary reference initialization differs by architecture");
  if(two){matrixNear(x.q_t.toRotationMatrix(),Rd.transpose()*R,1e-12,"nonzero transient initialized from true attitude error");matrixNear(x.e_t,w-R.transpose()*Rd*wd,1e-12,"nonzero transient initialized from true velocity error");}
  if(i<3){require(o.torque.norm()>1,"exact symmetric half-turn has nonzero nominal torque");if(two)require(o.e_t_dot.norm()>1,"exact half-turn transient not an equilibrium");}
}}
json eye(int n,double scale){json r=json::array();for(int i=0;i<n;i++){json row=json::array();for(int j=0;j<n;j++)row.push_back(i==j?scale:0.0);r.push_back(row);}return r;}
json config(int n){return {{"reference_damping",{4,5,3}},{"tracking_damping",{6,7,4}},{"reference_stiffness",6},{"tracking_stiffness",3},{"attitude_rate_gain",2},{"reference_hysteresis",.15},{"tracking_hysteresis",.2},{"Gamma_s",eye(3,1e-6)},{"Gamma_r",eye(3,1e-8)},{"Gamma_Theta",eye(n,1e-7)}};}
template<class F>void rejects(F fn){bool threw=false;try{fn();}catch(const std::exception&){threw=true;}require(threw,"invalid startup configuration rejected");}
template<int N>void configTests(){
  json root={{"HYBRID_ROTATIONAL",config(N)},{"HYBRID_ROTATIONAL_2L",config(N)}};
  require(!readControllerParameters<N>(root,Matrix3d::Identity()).two_layer,"default single layer");
  require(readControllerParameters<N>(root,Matrix3d::Identity(),true).two_layer,"dedicated 2L forced");
  root["MRAC_VARIANT"]="two_layer";root["HYBRID_ROTATIONAL"]=nullptr;
  require(readControllerParameters<N>(root,Matrix3d::Identity()).two_layer,"unselected null allowed");
  const json valid=config(N);
  for(const auto& it:valid.items()){auto bad=root;bad["HYBRID_ROTATIONAL_2L"][it.key()]=nullptr;rejects([&]{readControllerParameters<N>(bad,Matrix3d::Identity());});}
  for(json v:{json("invalid"),json(1),json(false),json(nullptr)}){auto bad=root;bad["MRAC_VARIANT"]=v;rejects([&]{readControllerParameters<N>(bad,Matrix3d::Identity());});}
  for(auto field:{"reference_stiffness","tracking_stiffness","attitude_rate_gain","reference_hysteresis","tracking_hysteresis"})for(double v:{0.,-1.,std::numeric_limits<double>::infinity(),std::numeric_limits<double>::quiet_NaN()}){auto bad=root;bad["HYBRID_ROTATIONAL_2L"][field]=v;rejects([&]{readControllerParameters<N>(bad,Matrix3d::Identity());});}
  for(auto field:{"Gamma_s","Gamma_r","Gamma_Theta"}){auto bad=root;bad["HYBRID_ROTATIONAL_2L"][field][0][1]=1.;rejects([&]{readControllerParameters<N>(bad,Matrix3d::Identity());});bad=root;bad["HYBRID_ROTATIONAL_2L"][field][0][0]=-1.;rejects([&]{readControllerParameters<N>(bad,Matrix3d::Identity());});bad=root;bad["HYBRID_ROTATIONAL_2L"][field]=eye(2,1);rejects([&]{readControllerParameters<N>(bad,Matrix3d::Identity());});}
  for(auto field:{"reference_hysteresis","tracking_hysteresis"}){auto bad=root;bad["HYBRID_ROTATIONAL_2L"][field]=1.;rejects([&]{readControllerParameters<N>(bad,Matrix3d::Identity());});}
  Matrix3d badJ=Matrix3d::Identity();badJ(0,0)=-1;rejects([&]{readControllerParameters<N>(root,badJ);});
}
Matrix3d inertia(int i){Matrix3d J;if(i==0)J<<.00677586,.00000121,.00000914,.00000121,.00639639,.00000215,.00000914,.00000215,.01061757;else if(i==1)J<<.02353227,-.00000011,.00047910,-.00000011,.01623841,-.00000128,.00047910,-.00000128,.02753728;else J<<.01589049,-.00001170,.00071388,-.00001170,.01390128,.00001036,.00071388,.00001036,.01399882;return J;}
double angle(const Quaterniond& q){return 2*std::atan2(q.vec().norm(),std::abs(q.w()));}
template<int N> void simulations(int platform){
  const Matrix3d J0=inertia(platform);const char* name=platform==0?"QUADM":platform==1?"QRBP":"X8";
  double worst=0,worstdev=0,maxnorm=0;int count=0;
  for(bool two:{false,true})for(double factor:{.8,1.,1.2})for(double deg:{-180.,-179.,179.,180.})for(bool moving:{false,true}){
    Matrix3d J=factor*J0;J(0,1)+=.0001;J(1,0)+=.0001;const Matrix3d invJ=J.inverse();
    auto p=fixture<N>(J0,two);State<N>x;Output<N>o;
    Quaterniond q(AngleAxisd(deg*M_PI/180.,Vector3d::UnitZ()));Vector3d w=Vector3d::Zero();
    Matrix<double,N,3> W=Matrix<double,N,3>::Zero();W.template topRows<5>()=gyroscopicCoefficients(J);
    if constexpr(N==8){W.template bottomRows<3>()<<.00001,-.00002,.00003,.00002,.00001,0,-.00001,0,.00001;}
    for(int step=0;step<=4000;++step){
      const double t=step*.01;const double rate=moving?.12:0.;const Matrix3d Rd=AngleAxisd(rate*t,Vector3d::UnitZ()).toRotationMatrix();
      Matrix<double,N,1> phi=Matrix<double,N,1>::Zero();phi.template head<5>()=gyroscopicRegressor(w);
      if constexpr(N==8){phi.template tail<3>()<<std::sin(t),.5*std::cos(t),.3;}
      const Vector3d m0=N==8?Vector3d(.001*std::sin(t),-.0005*std::cos(t),.0003):Vector3d::Zero();
      Eigen::internal::set_is_malloc_allowed(false);
      if(x.initialized)advance(x,o,.01);
      o=evaluate(p,x,q.toRotationMatrix(),w,Rd,Vector3d(0,0,rate),Vector3d::Zero(),phi,m0);
      Eigen::internal::set_is_malloc_allowed(true);
      require(o.torque.allFinite()&&x.K_s.allFinite()&&x.K_r.allFinite()&&x.Theta.allFinite(),"sampled simulation finite");
      near(x.q_m.norm(),1,1e-13,"sampled reference normalized");near(x.q_t.norm(),1,1e-13,"sampled transient normalized");
      maxnorm=std::max(maxnorm,x.K_s.norm()+x.K_r.norm()+x.Theta.norm());
      if(step==0)require(o.torque.norm()>.005,"near/exact half-turn initial torque nonzero");
      if(step==4000){double err=angle(Quaterniond(Rd.transpose()*q.toRotationMatrix()));worst=std::max(worst,err);worstdev=std::max(worstdev,angle(o.q_error));require(err<.005,"sampled final desired attitude error below .005 rad");require(o.e_omega.norm()<.01,"sampled final target velocity error below .01 rad/s");break;}
      for(int sub=0;sub<10;++sub){
        auto acc=[&](const Vector3d& ww){Matrix<double,N,1> ph=phi;ph.template head<5>()=gyroscopicRegressor(ww);return Vector3d(invJ*(o.torque+m0+W.transpose()*ph));};
        const Vector3d mid=w+.0005*acc(w);q=(q*rotationIncrement(.001*mid)).normalized();w+=.001*acc(mid);
      }
    }
    ++count;
  }
  std::cout<<name<<": "<<count<<" runs, max final desired attitude error "<<worst*180/M_PI<<" deg, max final target error "<<worstdev*180/M_PI<<" deg, max summed gain norms "<<maxnorm<<'\n';
}
int main(){identities<5>();identities<8>();initTests<5>();initTests<8>();configTests<5>();configTests<8>();simulations<5>(0);simulations<8>(1);simulations<5>(2);require(jumps_c>0&&jumps_t>0&&jumps_m>0,"all switch kinds exercised");std::cout<<"PASS "<<checks<<" checks; jumps tracking/transient/reference "<<jumps_c<<'/'<<jumps_t<<'/'<<jumps_m<<'\n';}
```

<!-- host-check: translation.cpp -->
```cpp
#define EIGEN_RUNTIME_NO_MALLOC
#include "control_law_helpers.hpp"
#include <nlohmann/json.hpp>
#include <random>
#include <iostream>
#include <stdexcept>
using namespace Eigen;using namespace _hybrid_mrac_;using json=nlohmann::json;
static size_t checks=0;
void require(bool yes,const char* message){++checks;if(!yes)throw std::runtime_error(message);}
void near(double a,double b,double tol,const char* msg){require(std::abs(a-b)<=tol*(1+std::abs(a)+std::abs(b)),msg);}
std::mt19937_64 rng(6);std::normal_distribution<double> normal;
Vector3d vec(){return Vector3d(normal(rng),normal(rng),normal(rng));}
Matrix3d rotation(){Quaterniond q(normal(rng),normal(rng),normal(rng),normal(rng));return q.normalized().toRotationMatrix();}
template<int N> Matrix<double,N,N> spd(){Matrix<double,N,N>a;for(int j=0;j<N*N;j++)a.data()[j]=normal(rng);return a.transpose()*a+Matrix<double,N,N>::Identity();}
json eye(int n,double scale){json rows=json::array();for(int i=0;i<n;i++){json row=json::array();for(int j=0;j<n;j++)row.push_back(i==j?scale:0.);rows.push_back(row);}return rows;}
json config(int n){return {{"reference_position_gain",{.4,.5,.6}},{"reference_velocity_gain",{1.2,1.3,1.4}},{"transient_position_gain",{.8,1.,1.2}},{"transient_velocity_gain",{1.8,2.,2.2}},{"position_error_weight",{1,1,1}},{"velocity_error_weight",{1,1,1}},{"Gamma_x",eye(6,.001)},{"Gamma_r",eye(3,.02)},{"Gamma_g",eye(6,.001)},{"Gamma_Theta",eye(n,.001)}};}
template<class F> void rejects(F f){bool thrown=false;try{f();}catch(const std::exception&){thrown=true;}require(thrown,"bad position configuration accepted");}
template<int N>void identities(){auto p=readTranslationParameters<N>(config(N),1.3);
 require((p.A_t.transpose()*p.P+p.P*p.A_t+Matrix<double,6,6>::Identity()).norm()<1e-12,"position Lyapunov equation");
 for(int i=0;i<3000;++i){
  p.Gamma_x=spd<6>();p.Gamma_g=spd<6>();p.Gamma_r=spd<3>();p.Gamma_Theta=spd<N>();
  const double mass=1+std::abs(normal(rng));TranslationState<N>s;s.initialized=true;s.x_m<<vec(),vec();s.e_t<<vec(),vec();
  for(int j=0;j<18;j++){s.K_x.data()[j]=normal(rng);s.K_g.data()[j]=normal(rng);}for(int j=0;j<9;j++)s.K_r.data()[j]=normal(rng);
  Matrix<double,N,3> W;for(int j=0;j<N*3;j++){s.Theta.data()[j]=normal(rng);W.data()[j]=normal(rng);}
  Matrix<double,6,1>x;x<<vec(),vec();const Vector3d pd=vec(),vd=vec(),ad=vec(),grav(0,0,9.81),f0=vec();const Matrix3d S=rotation();
  Matrix<double,N,1>phi;for(int j=0;j<N;j++)phi(j)=normal(rng);
  const auto before=s;
  Eigen::internal::set_is_malloc_allowed(false);auto o=evaluateTranslation(p,s,x,pd,vd,ad,grav,S,phi,f0);Eigen::internal::set_is_malloc_allowed(true);
  Matrix<double,6,1>xdot;xdot<<x.template tail<3>(),grav+(o.force+f0+S*W.transpose()*phi)/mass;
  Matrix<double,6,3>Kx,Kg;Kx.template topRows<3>()=-mass*p.K_p_m;Kx.template bottomRows<3>()=-mass*p.K_d_m;
  Kg.template topRows<3>()=mass*(p.K_p_m-p.K_p_t);Kg.template bottomRows<3>()=mass*(p.K_d_m-p.K_d_t);
  const Matrix<double,6,3>tx=s.K_x-Kx,tg=s.K_g-Kg;const Matrix3d tr=s.K_r-mass*Matrix3d::Identity();const Matrix<double,N,3>tt=s.Theta-W;
  const Vector3d mismatch=tx.transpose()*x+tr.transpose()*o.r+tg.transpose()*o.e-S*tt.transpose()*phi;
  Matrix<double,6,1>expected=p.A_t*o.epsilon;expected.template tail<3>()+=mismatch/mass;
  require((xdot-o.x_m_dot-o.e_t_dot-expected).norm()<1e-11,"classical two-layer matching");
  const double param=2/mass*((tx.transpose()*p.Gamma_x.inverse()*o.K_x_dot).trace()+(tr.transpose()*p.Gamma_r.inverse()*o.K_r_dot).trace()+(tg.transpose()*p.Gamma_g.inverse()*o.K_g_dot).trace()+(tt.transpose()*p.Gamma_Theta.inverse()*o.Theta_dot).trace());
  near(2*o.epsilon.dot(p.P*(xdot-o.x_m_dot-o.e_t_dot))+param,-o.epsilon.squaredNorm(),1e-10,"position complete Lyapunov identity");
  near(2*s.e_t.dot(p.P*o.e_t_dot),-s.e_t.squaredNorm(),1e-12,"position error-transient Lyapunov identity");
  Eigen::internal::set_is_malloc_allowed(false);advanceTranslation(s,o,.01);Eigen::internal::set_is_malloc_allowed(true);
  require((s.e_t-before.e_t-.01*o.e_t_dot).norm()<1e-12,"transient sampled update once");
  auto fresh=TranslationState<N>{};const auto init=evaluateTranslation(p,fresh,x,pd,vd,ad,grav,S,phi,f0);
  require(init.epsilon.norm()<1e-13 && fresh.e_t.norm()>0,"nonzero position transient, zero initial deviation");
  require((init.force-init.nominal_force).norm()<1e-12,"nominal direct-gain initialization");
 }
 const json valid=config(N);for(const auto& entry:valid.items()){json bad=valid;bad[entry.key()]=nullptr;rejects([&]{readTranslationParameters<N>(bad,1);});}
 for(auto key:{"reference_position_gain","reference_velocity_gain","transient_position_gain","transient_velocity_gain","position_error_weight","velocity_error_weight"}){auto bad=valid;bad[key][0]=0.;rejects([&]{readTranslationParameters<N>(bad,1);});bad=valid;bad[key][0]=-1.;rejects([&]{readTranslationParameters<N>(bad,1);});}
 for(auto key:{"Gamma_x","Gamma_r","Gamma_g","Gamma_Theta"}){auto bad=valid;bad[key][0][0]=-1.;rejects([&]{readTranslationParameters<N>(bad,1);});bad=valid;bad[key][0][1]=3.;rejects([&]{readTranslationParameters<N>(bad,1);});}
 for(auto key:{"reference_velocity_gain","transient_velocity_gain"}){auto bad=valid;bad[key][0]=300.;rejects([&]{readTranslationParameters<N>(bad,1);});bad=valid;bad[key][0]=1e-5;rejects([&]{readTranslationParameters<N>(bad,1);});}
 rejects([&]{readTranslationParameters<N>(valid,0);});
}
template<int N>void simulations(){double worst=0;int cases=0;
 for(double factor:{.8,1.,1.2})for(double sign:{-1.,1.})for(bool moving:{false,true}){
  auto p=readTranslationParameters<N>(config(N),1.5);const double mass=1.5*factor;TranslationState<N>s;TranslationOutput<N>o;
  Matrix<double,6,1>x;x<<sign*.5,-.3,.2,.1,0,0;
  Matrix<double,N,3>W;for(int i=0;i<N*3;i++)W.data()[i]=.01*normal(rng);
  for(int step=0;step<=8000;++step){const double t=step*.01;Vector3d pd=Vector3d::Zero(),vd=Vector3d::Zero(),ad=Vector3d::Zero();if(moving){pd.x()=.2*std::sin(.2*t);vd.x()=.04*std::cos(.2*t);ad.x()=-.008*std::sin(.2*t);}
   const Matrix3d S=AngleAxisd(.3*t,Vector3d::UnitZ()).toRotationMatrix();Matrix<double,N,1>phi;for(int i=0;i<N;i++)phi(i)=.2*std::sin(t+i);
   const Vector3d grav(0,0,9.81),f0(.01,-.02,.03);
   Eigen::internal::set_is_malloc_allowed(false);if(s.initialized)advanceTranslation(s,o,.01);o=evaluateTranslation(p,s,x,pd,vd,ad,grav,S,phi,f0);Eigen::internal::set_is_malloc_allowed(true);
   require(o.force.allFinite()&&s.K_r.allFinite(),"position sampled finite");
   if(step==8000){double e=(x.template head<3>()-pd).norm();worst=std::max(worst,e);require(e<.03,"position sampled final error");break;}
   const Vector3d a=grav+(o.force+f0+S*W.transpose()*phi)/mass;x.template head<3>()+=.01*x.template tail<3>()+.00005*a;x.template tail<3>()+=.01*a;
  }++cases;
 }
 std::cout<<"N="<<N<<": "<<cases<<" position runs; max final position error "<<worst<<" m\n";
}
int main(){identities<2>();identities<3>();simulations<2>();simulations<3>();std::cout<<"PASS "<<checks<<" position checks\n";}
```

<!-- host-check: log.cpp -->
```cpp
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <random>
#include <iostream>
#include <stdexcept>
using namespace Eigen;
Eigen::Vector3d so3LogVee(const Eigen::Matrix3d& R)
{
    // R must be a rotation matrix. Select the principal quaternion hemisphere.
    Eigen::Quaterniond q(R);
    if (q.w() < 0.0) {
        q.coeffs() *= -1.0;
    }
    const double vector_norm = q.vec().norm();
    if (vector_norm < 1e-8) {
        return (2.0 / q.w()) * q.vec();
    }
    const double theta = 2.0 * std::atan2(vector_norm, q.w());
    return (theta / vector_norm) * q.vec();
}


int main(){std::mt19937_64 gen(17);std::normal_distribution<double> normal;int cases=0;double worst=0;
for(int i=0;i<10000;++i){Vector3d axis(normal(gen),normal(gen),normal(gen));axis.normalize();
for(double theta:{0.,1e-12,1e-7,M_PI/2,M_PI-1e-5,M_PI-1e-10,M_PI,M_PI+1e-10,-M_PI,-M_PI+1e-10}){
Matrix3d R=AngleAxisd(theta,axis).toRotationMatrix();if(i<3 && theta==M_PI)R=2*Vector3d::Unit(i)*Vector3d::Unit(i).transpose()-Matrix3d::Identity();
Vector3d phi=so3LogVee(R);Matrix3d rebuilt=Matrix3d::Identity();if(phi.norm()>0)rebuilt=AngleAxisd(phi.norm(),phi.normalized()).toRotationMatrix();
double e=(R-rebuilt).norm();worst=std::max(worst,e);if(!phi.allFinite()||phi.norm()>M_PI+1e-12||e>1e-12)throw std::runtime_error("principal logarithm round trip");
if(std::abs(std::abs(theta)-M_PI)<1e-5 && phi.norm()<3.14)throw std::runtime_error("log collapses at half-turn");
++cases;}}
std::cout<<"PASS "<<cases<<" SO(3) log cases; max round-trip Frobenius error "<<worst<<"\n";}
```

<!-- host-check: adapters.py -->
```python
from pathlib import Path
import re, subprocess
root=Path('flightstack').resolve();out=Path('validation').resolve();src=root/'src/acsl_flight'
def fn(s,token):
    i=s.index(token);a=s.index('{',i);n=1;b=a+1
    while n:
        if s[b]=='{':n+=1
        elif s[b]=='}':n-=1
        b+=1
    return s[i:b]
helper=(src/'include/utils/flightstack_helpers/helper_functions.hpp').read_text()
helpers='\n'.join(fn(helper,t) for t in ['template<typename Scalar, int Rows, int Cols>\n    inline Eigen::Matrix<Scalar, Rows, Cols> jsonToScaledMatrix','template<typename T, int Rows, int Cols, std::size_t N>\n    inline void assignElementsToDxdt','template<typename T, int Rows, int Cols, std::size_t N>\n    inline void assignElementsToMembers'])
loghelper=(src/'include/utils/flight_log/flight_log.hpp').read_text()
laws=(src/'include/utils/adaptive_laws/adaptive_laws.hpp').read_text()
helpers+='\n'+fn(laws,'template <typename Der1, typename Der2, typename Der3, typename Der4>\ninline auto AdaptiveLawDeadZoneEMod')+'\n'+fn(laws,'template <typename Der1, typename Der2, typename Der3, typename Der4>\ninline auto AdaptiveLawDCMDeadZone')
helpers+='\n'+ '\n'.join(fn(loghelper,t).replace('blackbox::','') for t in ['template <typename Derived>\ninline void blackbox::appendEigenData','template <typename Derived>\ninline void blackbox::generateMatrixHeaders'])
(out/'boost').mkdir(exist_ok=True)
(out/'boost/array.hpp').write_text('#pragma once\n#include <array>\nnamespace boost { template<class T, std::size_t N> using array=std::array<T,N>; }\n')
variants=[('quadm','MRAC_GEOMETRIC','MRAC_GEOMETRIC_TD','mrac_geometric',5,57),('qrbp','MRAC_GEOMETRIC','MRAC_GEOMETRIC','mrac_geometric',8,57),('x8','MRAC_GEOMETRIC','MRAC_GEOMETRIC_X8','mrac_geometric',5,57),('quadm','MRAC_GEOMETRIC_2L','MRAC_GEOMETRIC_2L_TD','mrac_geometric_2l',5,0)]
subprocess.run(['g++','-std=c++17','-O1','-g0','-I'+str(src/'include/utils/eigen'),'-c',str(src/'include/utils/lyapunov_solver/continuous_lyapunov_equation.cpp'),'-o',str(out/'lyapunov.o')],check=True)
for platform,folder,stem,cls,N,nsi in variants:
    relative=Path('control/platforms')/platform/'control_algorithms'/folder
    members=(src/'include'/relative/(stem+'_members.hpp')).read_text()
    members=re.sub(r'#include "(?:quadm|qrbp|x8|aero_qrbp)\.hpp"[^\n]*','',members)
    if platform=='qrbp':
        aero=(src/'include/control/platforms/qrbp/aerodynamics/aero_qrbp.hpp').read_text()
        members='namespace _qrbp_ {\n'+'\n'.join(fn(aero,'struct '+name)+';' for name in ['AeroStates','AeroCoeff','AeroDynamicMembers'])+'\n}\n'+members
    vehicle=(src/'include/control/platforms'/platform/(platform+'.hpp')).read_text()
    inertia=re.search(r'const Eigen::Matrix3d inertia_matrix_q[\s\S]*?\.finished\(\);',vehicle).group(0)
    source=(src/'src'/relative/(stem+'.cpp')).read_text();logger=(src/'src'/relative/(stem+'_logger.cpp')).read_text()
    functions=[]
    for name in ['read_params','init','run','assign_from_rk4','model','compute_translational_control_in_I','compute_u1_R_d','compute_rotational_control']:
        if folder.endswith('_2L') and name in ['assign_from_rk4','model']: continue
        f=fn(source,'void '+cls+'::'+name).replace(cls+'::','Harness::')
        f=f.replace('boost::bind(&Harness::model, this, bph::_1, bph::_2, bph::_3)', '[this](const auto& state,auto& derivative,double time){model(state,derivative,time);}')
        functions.append(f)
    logfunctions=[]
    for name in ['logInitHeaders','logLogData']:
        f=fn(logger,'void '+cls+'_logger::'+name).replace('void '+cls+'_logger::','std::string Log::')
        f=f.replace('BOOST_LOG(logger_logdata) << oss.str();','return oss.str();');logfunctions.append(f)
    code=r'''
#define EIGEN_RUNTIME_NO_MALLOC
#define EIGEN_INITIALIZE_MATRICES_BY_ZERO
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <nlohmann/json.hpp>
#include <fstream>
#include <sstream>
#include <iostream>
#include <string>
#include <chrono>
#include <algorithm>
#include <limits>
#include <boost/array.hpp>
#include "control_law_helpers.hpp"
#include "continuous_lyapunov_equation.hpp"
using namespace _lyapunov_solver_;
template<class M>void initMat(M& matrix){matrix.setZero();}
#include "projection_operator.hpp"
#include "deadzone_opertator.hpp"
using namespace _projection_operator_;
using namespace _deadzone_operator_;
#define FLIGHTSTACK_FATAL(...) throw std::runtime_error("startup rejected")
using namespace Eigen;
using json=nlohmann::json;
template<class T,std::size_t N>using rk4_array=boost::array<T,N>;
'''+helpers+'\n'+members+f'\nusing namespace _{platform}_;\nusing namespace _{platform}_::_{cls}_;\n'+inertia+re.search(r'inline constexpr double MASS[^;]*;',vehicle).group(0)+'\nconst Vector3d e3_basis(0,0,1);const double G=9.81;'+f'\nconstexpr size_t NSI={nsi};\n'+r'''
struct HeldStepper {
 template<class F,class A>void do_step(F f,A& x,double t,double dt){A dx;f(x,dx,t);for(size_t i=0;i<x.size();++i)x[i]+=dt*dx[i];}
};
struct QuietLogger {void logLogData(){}};
struct Harness {
 HeldStepper rk4;QuietLogger logger;
 void init();void run(double);void compute_normalized_thrusts(){};

 controller_internal_parameters cip{};
 controller_internal_members cim{};
 controller_integrated_state_members csm{};
 rk4_array<double,NSI>y{},dy{};
 void read_params(const std::string&);PACKING_METHODS
 void compute_translational_control_in_I();void compute_u1_R_d();void compute_rotational_control();
};
struct Log {
 controller_internal_members* CIM;controller_integrated_state_members* CSM;
 Matrix<float,8,1> control=Matrix<float,8,1>::Zero();Matrix<float,8,1>* cntrl_input=&control;
 std::string logInitHeaders();std::string logLogData();
};
'''+ '\n'.join(functions+logfunctions)+Path('validation/coupled.fragment').read_text()+r'''
int main(int argc,char**argv){
 if(argc!=3)return 2;
 Harness bad;bool rejected=false;try{bad.read_params(argv[1]);}catch(const std::exception&){rejected=true;}if(!rejected)throw std::runtime_error("null gains accepted");
 Harness h;h.read_params(argv[2]);h.init();
 for(size_t i=0;i<NSI;i++)h.y[i]=i+.25;
 h.assign_from_rk4();
 START_PACK_CHECK
 END_PACK_CHECK
 h.y.fill(0);h.assign_from_rk4();
 h.cim.mu_tran_I<<0,0,-10;h.cim.psi_user=.7;h.cim.psi_dot_user=.2;
 h.cim.Rji=AngleAxisd(M_PI,Vector3d::UnitZ()).toRotationMatrix();h.cim.omega<<.1,-.2,.3;
 AERO_SET
 Eigen::internal::set_is_malloc_allowed(false);
 h.compute_u1_R_d();h.compute_rotational_control();h.dy.fill(std::numeric_limits<double>::quiet_NaN());h.model(h.y,h.dy,0.0);
 Eigen::internal::set_is_malloc_allowed(true);
 for(double x:h.dy)if(!std::isfinite(x))throw std::runtime_error("state packing derivative");
 if((h.cim.u.tail<3>()-h.cim.rotation.torque).norm()>1e-14)throw std::runtime_error("torque interface");
 if((h.cim.tau_rot_baseline+h.cim.tau_rot_adaptive-h.cim.tau_rot).norm()>1e-14)throw std::runtime_error("torque logging split");
 if((h.cim.omega_d-h.cim.omega_d_in_K).norm()>1e-14)throw std::runtime_error("desired rate frame");
 auto expected=h.csm.rotation;
 Matrix<double,REGRESSOR_N,1> phi;phi.head<5>()=_hybrid_mrac_::gyroscopicRegressor(h.cim.omega);
 AERO_PHI
 const auto direct=_hybrid_mrac_::evaluate(h.cip.rotation,expected,h.cim.Rji,h.cim.omega,h.cim.R_d,h.cim.omega_d,h.cim.alpha_d,phi,KNOWN_MOMENT);
 if((direct.torque-h.cim.rotation.torque).norm()>1e-14)throw std::runtime_error("production adapter equals shared law");
 Log logger{&h.cim,&h.csm};const auto headers=logger.logInitHeaders(),data=logger.logLogData();
 if(std::count(headers.begin(),headers.end(),',')!=std::count(data.begin(),data.end(),','))throw std::runtime_error("logger columns differ");
 for(auto key:{"Transient branch h_t","Transient quaternion","Transient rate derivative","Target angular acceleration","MRAC law version","Attitude generator version","Generator force residual","Total force realization residual"})if(headers.find(key)==std::string::npos)throw std::runtime_error("new log label missing");
 if(h.csm.rotation.q_t.norm()<.999999)throw std::runtime_error("initialized transient quaternion");
 auto generated=h.csm.generator;_hybrid_mrac_::advanceGenerator(generated,h.cim.generator,.01);
 h.run(.01);
 if((generated.q_H.coeffs()-h.csm.generator.q_H.coeffs()).norm()>1e-14||(generated.omega_F-h.csm.generator.omega_F).norm()>1e-14||(generated.z-h.csm.generator.z).norm()>1e-14)throw std::runtime_error("run advances generator incorrectly");

 for(int command=0;command<10;++command) {
  Harness probe;probe.read_params(argv[2]);probe.init();
  probe.cim.Rji=AngleAxisd(M_PI,Vector3d::UnitZ()).toRotationMatrix();probe.cim.Rij=probe.cim.Rji.transpose();probe.cim.omega.setZero();
  for(int phase=0;phase<3;++phase) {
   if(probe.csm.generator.initialized)_hybrid_mrac_::advanceGenerator(probe.csm.generator,probe.cim.generator,.01);
   if(probe.csm.rotation.initialized)_hybrid_mrac_::advance(probe.csm.rotation,probe.cim.rotation,.01);
   probe.cim.psi_user=command<8 ? 0. : (command==8 ? M_PI : -M_PI);
   if(command==0)probe.cim.mu_tran_I.setZero();
   else if(command==1)probe.cim.mu_tran_I<<0,0,-1e-30;
   else if(command==2)probe.cim.mu_tran_I<<0,0,-10;
   else if(command==3)probe.cim.mu_tran_I<<0,0,10;
   else if(command==4)probe.cim.mu_tran_I<<-10,0,0;
   else if(command==5)probe.cim.mu_tran_I<<10,0,0;
   else if(command==6)probe.cim.mu_tran_I<<-10,0,1e-12;
   else if(command==7)probe.cim.mu_tran_I<<10,0,-1e-12;
   else probe.cim.mu_tran_I<<0,0,-10;
   if(phase==1)probe.cim.mu_tran_I*=-1;
   Eigen::internal::set_is_malloc_allowed(false);probe.compute_u1_R_d();probe.compute_rotational_control();Eigen::internal::set_is_malloc_allowed(true);
   if(!probe.cim.tau_rot.allFinite()||!probe.cim.R_d.allFinite()||!probe.cim.alpha_d.allFinite())throw std::runtime_error("singular command reaches MRAC");
   if(std::abs(probe.cim.u(0)-probe.cim.mu_tran_I.norm())>1e-14)throw std::runtime_error("changed commanded thrust");
  }
 }
 coupled(argv[2]);
 if(h.cip.rotation.variable_structure_outer)coupled(argv[2],true);
 std::cout<<"PASS production adapter, selected two_layer="<<h.cip.rotation.two_layer<<", packed states="<<NSI<<", CSV columns="<<std::count(headers.begin(),headers.end(),',')<<"\n";
}
'''
    code=code.replace('REGRESSOR_N',str(N))
    code=code.replace('RESIDUAL_BOUND_CHECK', '' if folder.endswith('_2L') else 'if(h.cip.rotation.variable_structure_outer && residual>h.cip.vs_translation.xi_bar+1e-12)++bound_exceedances;')
    code=code.replace('PACKING_METHODS', 'void assign_from_rk4(){} void model(const rk4_array<double,NSI>&,rk4_array<double,NSI>&,double){}' if nsi==0 else 'void assign_from_rk4();void model(const rk4_array<double,NSI>&,rk4_array<double,NSI>&,double);')
    vs_advance='' if folder.endswith('_2L') else 'if(h.csm.vs_translation.initialized)_hybrid_mrac_::advanceVSTranslation(h.cip.vs_translation,h.csm.vs_translation,h.cim.vs_translation,.01);'
    code=code.replace('VS_ADVANCE',vs_advance)
    if folder.endswith('_2L'):check='if(NSI!=0)throw std::runtime_error("2L has obsolete RK packing");'
    elif platform=='qrbp':check='if(h.csm.Theta1_hat_tran(1,2)!=56.25)throw std::runtime_error("QRBP state packing tail");'
    else:check='if(h.csm.Theta_hat_tran(5,2)!=56.25)throw std::runtime_error("state packing tail");'
    code=code.replace('END_PACK_CHECK',check).replace('START_PACK_CHECK','' if folder.endswith('_2L') else 'if(h.csm.e_tran_pos_I(0)!=.25)throw std::runtime_error("state packing start");')
    if N==8:
        code=code.replace('COUPLED_AERO','h.cim.R_I_W=h.cim.Rji;h.cim.aero_states.v_norm_sq=velocity.squaredNorm();h.cim.aero_states.alpha=0;h.cim.aero_states.beta=0;h.cim.aero_coeff.Cd_up=.05;h.cim.aero_coeff.Cd_lw=.05;h.cim.aero_coeff.Cl_up=.1;h.cim.aero_coeff.Cl_lw=.1;').replace('COUPLED_FORCE','R*Vector3d(-.0005*vbody.squaredNorm(),0,-.0006*vbody.squaredNorm())')
        code=code.replace('AERO_SET','h.cim.aero_states.v_norm_sq=9;h.cim.aero_states.alpha=.3;h.cim.aero_states.beta=-.2;h.cim.aero_coeff.Cl_up=.2;h.cim.aero_coeff.Cl_lw=.1;h.cim.aero_coeff.Cd_up=.04;h.cim.aero_coeff.Cd_lw=.05;h.cim.aero_coeff.Cm_up=.02;h.cim.aero_coeff.Cm_lw=-.01;h.cim.aero_dyn.inner_loop_dynamic_inv<<.01,-.02,.03;')
        code=code.replace('AERO_PHI','phi.tail<3>()<<.09,9*std::sin(-.2)*.09,9*(std::cos(.3)*.3+std::cos(-.2)*std::sin(.3)*.09);').replace('KNOWN_MOMENT','h.cim.aero_dyn.inner_loop_dynamic_inv')
    else:code=code.replace('COUPLED_AERO','').replace('COUPLED_FORCE','R*Vector3d(-.015*vbody.x()*vbody.norm(),-.02*vbody.y()*vbody.norm(),-.025*vbody.z()*vbody.norm())').replace('AERO_SET','').replace('AERO_PHI','').replace('KNOWN_MOMENT','Vector3d::Zero()')
    target=out/(platform+'_'+folder+'.cpp');target.write_text(code)
    flags=['g++','-std=c++17','-O1','-g0','-Wall','-Wextra','-Werror','-fsanitize=undefined','-fno-sanitize-recover=all','-I'+str(out),'-I'+str(src/'include/utils/eigen'),'-I'+str(src/'include/utils/json/include'),'-I'+str(src/'include/utils/flightstack_helpers'),'-I'+str(src/'include/utils/adaptive_laws/operators'),'-I'+str(src/'include/utils/lyapunov_solver')]
    subprocess.run(flags+[str(target),str(out/'lyapunov.o'),'-o',str(target.with_suffix(''))],check=True)
    import json
    original=src/'params/control_algorithms'/platform/folder/('gains_'+folder+'.json')
    data=json.loads(original.read_text())
    def eye(n,x):return [[x if i==j else 0 for j in range(n)]for i in range(n)]
    block=dict(reference_damping=[4,5,3],tracking_damping=[6,7,4],reference_stiffness=6,tracking_stiffness=3,attitude_rate_gain=2,reference_hysteresis=.15,tracking_hysteresis=.2,Gamma_s=eye(3,1e-6),Gamma_r=eye(3,1e-8),Gamma_Theta=eye(N,1e-7))
    for variant in ['single_layer','two_layer','theorem_10_2']:
        data['ATTITUDE_GENERATOR']=dict(force_damping=[12,13,14],force_stiffness=120,heading_damping=6,heading_stiffness=24,force_off=.1,force_on=.2,force_full=1,heading_off=.05,heading_on=.1,heading_full=.3,force_hysteresis=.15,heading_hysteresis=.15,antipodal_chart_on=-.95,antipodal_chart_off=-.9,initial_reference_quaternion=[1,0,0,0],initial_reference_rate=[0,0,0])
        if variant=='single_layer' and not folder.endswith('_2L'):
            for key,val in [('KP_refmod_translational',.5),('KD_refmod_translational',1.4),('KI_refmod_translational',0),('KP_translational',1.2),('KD_translational',2.4),('KI_translational',.2)]: data['TRANSLATIONAL'][key]=dict(scaling_coef=1,matrix=eye(3,val))
            for key,block0 in data['TRANSLATIONAL'].items():
                if key.startswith('Gamma_'): block0['scaling_coef']=1e-6
        data['FILTERS']=None
        data['MRAC_VARIANT']=variant;data['HYBRID_ROTATIONAL']=block;data['HYBRID_ROTATIONAL_2L']=block
        npos=2 if N==8 else 3
        data['TWO_LAYER_TRANSLATIONAL']=dict(reference_position_gain=[.4,.5,.6],reference_velocity_gain=[1.2,1.3,1.4],transient_position_gain=[.8,1.,1.2],transient_velocity_gain=[1.8,2.,2.2],position_error_weight=[1]*3,velocity_error_weight=[1]*3,Gamma_x=eye(6,.001),Gamma_r=eye(3,.02),Gamma_g=eye(6,.001),Gamma_Theta=eye(npos,.001))
        if variant=='theorem_10_2' and not folder.endswith('_2L'):
            mass=float(re.search(r'inline constexpr double MASS[^=]*=\s*([0-9.]+)',vehicle).group(1))
            radius=mass+2
            data['VS_TRANSLATIONAL']=dict(reference_position_gain=[.4,.5,.6],reference_velocity_gain=[1.2,1.3,1.4],position_error_weight=[1]*3,velocity_error_weight=[1]*3,Gamma_x=eye(6,.001),Gamma_r=eye(3,.02),Gamma_Theta=eye(npos,.001),mass_min=.75*mass,mass_max=1.25*mass,residual_acceleration_bound=.2,clamp_inner_width=.05,clamp_outer_width=.2,force_coefficient_column_bounds=[.3]*3,projection_inner_radius=[radius]*3,projection_outer_radius=[radius+1]*3)
            data['TRANSLATIONAL']=None;data['ROBUSTIFICATION']=None;data['TWO_LAYER_TRANSLATIONAL']=None;data['HYBRID_ROTATIONAL_2L']=None
        filled=out/(platform+'_'+folder+'_'+variant+'.json');filled.write_text(json.dumps(data))
        subprocess.run([str(target.with_suffix('')),str(original),str(filled)],check=True)
```

<!-- host-check: coupled.fragment -->
```cpp
void coupled(const char* configfile,bool bounded_case=false) {
 double worst_position=0, worst_attitude=0, worst_residual=0;int cases=0, bound_exceedances=0;
 for(double factor:{.8,1.,1.2})for(double degrees:{-180.,-179.,179.,180.})for(bool moving:{false,true}) {
  if(moving && (factor<1. || degrees!=180.))continue;
  Harness h;h.read_params(configfile);h.init();
  Matrix3d J=factor*inertia_matrix_q;J(0,1)+=.0001;J(1,0)+=.0001;const Matrix3d inverse=J.inverse();const double mass=factor*MASS;
  Quaterniond q(AngleAxisd(degrees*M_PI/180.,Vector3d::UnitZ()));Vector3d w=Vector3d::Zero(),position(.4,-.2,.3),velocity(.05,-.04,.02);
  if(bounded_case){position*=.05;velocity*=.05;}
  for(int step=0;step<=6000;++step) {
   h.assign_from_rk4();h.cim.x_tran<<position,velocity;h.cim.x_tran_pos=position;h.cim.x_tran_vel=velocity;
   h.cim.Rji=q.toRotationMatrix();h.cim.Rij=h.cim.Rji.transpose();h.cim.omega=w;h.cim.r_user.setZero();h.cim.r_dot_user.setZero();h.cim.r_ddot_user.setZero();h.cim.psi_user=0;h.cim.psi_dot_user=0;
   if(moving){double t=step*.01;h.cim.r_user<<.3*std::sin(.3*t),.2*std::cos(.4*t),.15*std::sin(.2*t);h.cim.r_dot_user<<.09*std::cos(.3*t),-.08*std::sin(.4*t),.03*std::cos(.2*t);h.cim.r_ddot_user<<-.027*std::sin(.3*t),-.032*std::cos(.4*t),-.006*std::sin(.2*t);h.cim.psi_user=.4*std::sin(.2*t);h.cim.psi_dot_user=.08*std::cos(.2*t);}
   if(bounded_case){h.cim.r_user*=.05;h.cim.r_dot_user*=.05;h.cim.r_ddot_user*=.05;}
   COUPLED_AERO
   Eigen::internal::set_is_malloc_allowed(false);
   h.run(.01);
   Eigen::internal::set_is_malloc_allowed(true);
   if(!h.cim.mu_tran_I.allFinite()||!h.cim.tau_rot.allFinite()||!position.allFinite())throw std::runtime_error("coupled simulation nonfinite");
   const double residual=(-h.cim.u(0)*h.cim.Rji.col(2)-h.cim.mu_tran_I).norm()/mass;
   worst_residual=std::max(worst_residual,residual);
   RESIDUAL_BOUND_CHECK
   if(step==0 && h.cip.rotation.two_layer && h.csm.rotation.q_t.vec().norm()<.99)throw std::runtime_error("initial attitude transient erased");
   if(step==0 && h.cip.rotation.two_layer && (h.cim.translation.epsilon.norm()>1e-12 || h.csm.translation.e_t.norm()<.1))throw std::runtime_error("coupled initial position transient");
   if(step==6000){const Quaterniond error(h.cim.R_d.transpose()*q.toRotationMatrix());double angle=2*std::atan2(error.vec().norm(),std::abs(error.w()));worst_position=std::max(worst_position,(position-h.cim.r_user).norm());worst_attitude=std::max(worst_attitude,angle);if((position-h.cim.r_user).norm()>.06 || angle>.02){std::cerr<<"Failed case: mass/inertia factor "<<factor<<", yaw "<<degrees<<", moving "<<moving<<", position "<<position.transpose()<<", angle "<<angle<<", generator residual "<<h.cim.generator.force_residual.norm()<<"\n";throw std::runtime_error("coupled final tracking bound");}break;}
   for(int sub=0;sub<10;++sub){
    const Vector3d a_w=inverse*(h.cim.tau_rot-w.cross(J*w));const Vector3d wmid=w+.0005*a_w;
    const Quaterniond qmid=q*_hybrid_mrac_::rotationIncrement(.0005*wmid);
    const Matrix3d R=qmid.toRotationMatrix();const Vector3d vbody=R.transpose()*velocity;
    const Vector3d disturbance=COUPLED_FORCE;
    const Vector3d acceleration=G*e3_basis+(-h.cim.u(0)*R.col(2)+disturbance)/mass;
    position+=.001*velocity+.0000005*acceleration;velocity+=.001*acceleration;
    q=(q*_hybrid_mrac_::rotationIncrement(.001*wmid)).normalized();w+=.001*inverse*(h.cim.tau_rot-wmid.cross(J*wmid));
   }
  }++cases;
 }
 if(bounded_case && bound_exceedances)throw std::runtime_error("declared residual bound exceeded in bounded case");
 std::cout<<"PASS "<<(bounded_case ? "bounded " : "stress ")<<cases<<" coupled position/attitude runs; max final position "<<worst_position<<" m, max final attitude "<<worst_attitude*180/M_PI<<" deg; max geometric residual "<<worst_residual<<" m/s^2, VS bound exceedances "<<bound_exceedances<<"\n";
}
```

<!-- host-check: scope.py -->
```python
from pathlib import Path
import subprocess,re,json
root=Path('flightstack');src=root/'src/acsl_flight'
def old(path):return subprocess.check_output(['git','show','d229b06c29bf49a2527c715cb2616d2b29cc4df2:'+str(path.relative_to(root))],cwd=root,text=True)
def fn(s,token):
 i=s.index(token);a=s.index('{',i);n=1;b=a+1
 while n:n+=(s[b]=='{')-(s[b]=='}');b+=1
 return s[i:b]
variants=[('quadm','MRAC_GEOMETRIC','MRAC_GEOMETRIC_TD','mrac_geometric'),('qrbp','MRAC_GEOMETRIC','MRAC_GEOMETRIC','mrac_geometric'),('x8','MRAC_GEOMETRIC','MRAC_GEOMETRIC_X8','mrac_geometric'),('quadm','MRAC_GEOMETRIC_2L','MRAC_GEOMETRIC_2L_TD','mrac_geometric_2l')]
checks=0
for platform,folder,stem,cls in variants:
 rel=Path('control/platforms')/platform/'control_algorithms'/folder
 path=src/'src'/rel/(stem+'.cpp');a=old(path);b=path.read_text()
 assert fn(a,'void '+cls+'::compute_normalized_thrusts')==fn(b,'void '+cls+'::compute_normalized_thrusts');checks+=1
 if not folder.endswith('_2L'):
  assert fn(a,'void '+cls+'::update')==fn(b,'void '+cls+'::update');checks+=1
  oldlaw=fn(a,'void '+cls+'::compute_translational_control_in_I');newlaw=fn(b,'void '+cls+'::compute_translational_control_in_I')
  assert newlaw.endswith(oldlaw[oldlaw.index('{')+1:]);checks+=1
 assert 'compute_translational_control_rate' not in b and 'cim.filter_' not in b;checks+=1
 run=fn(b,'void '+cls+'::run')
 assert run.count('_hybrid_mrac_::advanceGenerator(')==1;checks+=1
 assert run.index('advanceGenerator(')<run.index('compute_translational_control_in_I();')<run.index('compute_u1_R_d();')<run.index('compute_rotational_control();')<run.index('compute_normalized_thrusts();');checks+=1
 gen=fn(b,'void '+cls+'::compute_u1_R_d')
 assert gen.count('evaluateGenerator(')==1 and 'cim.alpha_d = cim.generator.alpha;' in gen and 'cim.omega_d = cim.generator.omega;' in gen;checks+=1
 path=src/'params/control_algorithms'/platform/folder/('gains_'+folder+'.json');a=json.loads(old(path));c=json.loads(path.read_text())
 assert all(k in c and c[k]==v for k,v in a.items());checks+=1
 assert all(v is None or isinstance(v,list) and all(x is None for x in v) for v in c['ATTITUDE_GENERATOR'].values());checks+=1
 path=src/'include'/rel/(stem+'.hpp');s=path.read_text();assert s.index('controller_integrated_state_members csm;')<s.index(cls+'_logger logger;');checks+=1
 assert ('#define NSI 57' in s) if not folder.endswith('_2L') else ('NSI' not in s and 'assign_from_rk4' not in s and 'rk4;' not in s);checks+=1
p=src/'include/utils/flightstack_helpers/control_law_helpers.hpp'
for name in ['inline EulerThrustCommand forceToEuler','inline Eigen::Vector3d bodyRateFeedforward']:
 assert fn(old(p),name)==fn(p.read_text(),name);checks+=1
p=src/'src/control/platforms/quadm/control_algorithms/BACKSTEPPING_GEOMETRIC/BACKSTEPPING_GEOMETRIC_TD.cpp';a=old(p);b=p.read_text();name='Eigen::Vector3d so3LogVee';assert a.replace(fn(a,name),'LOG')==b.replace(fn(b,name),'LOG');checks+=1
changed=subprocess.check_output(['git','diff','d229b06c29bf49a2527c715cb2616d2b29cc4df2','--name-only'],cwd=root,text=True).splitlines();assert not any('CMake' in p or 'control_config' in p or 'flight_main_params' in p or 'NA_EBCI' in p for p in changed);checks+=1
print(f'PASS {checks} scope and integration-order checks: allocation, update, legacy outer laws and gains, generator activation/ordering, obsolete filters removed, defaults/build/rate and backstepping log scope.')
```


<!-- host-check: vs.cpp -->
```cpp
#define EIGEN_RUNTIME_NO_MALLOC
#include "control_law_helpers.hpp"
#include <nlohmann/json.hpp>
#include <random>
#include <iostream>
#include <stdexcept>
using namespace Eigen;using namespace _hybrid_mrac_;using json=nlohmann::json;
static size_t checks=0, continuous_active=0, sampled_active=0;
void require(bool yes,const char* message){++checks;if(!yes)throw std::runtime_error(message);}
void near(double a,double b,double tol,const char* msg){require(std::abs(a-b)<=tol*(1+std::abs(a)+std::abs(b)),msg);}
std::mt19937_64 rng(102);std::normal_distribution<double> normal;
Vector3d vec(){return Vector3d(normal(rng),normal(rng),normal(rng));}
Matrix3d rotation(){Quaterniond q(normal(rng),normal(rng),normal(rng),normal(rng));return q.normalized().toRotationMatrix();}
template<int N> Matrix<double,N,N> spd(){Matrix<double,N,N>a;for(int j=0;j<N*N;j++)a.data()[j]=normal(rng);return a.transpose()*a+Matrix<double,N,N>::Identity();}
json eye(int n,double scale){json rows=json::array();for(int i=0;i<n;i++){json row=json::array();for(int j=0;j<n;j++)row.push_back(i==j?scale:0.);rows.push_back(row);}return rows;}
json config(int n){return {{"reference_position_gain",{.4,.5,.6}},{"reference_velocity_gain",{1.2,1.3,1.4}},{"position_error_weight",{1,1,1}},{"velocity_error_weight",{1,1,1}},{"Gamma_x",eye(6,.001)},{"Gamma_r",eye(3,.02)},{"Gamma_Theta",eye(n,.001)},{"mass_min",1.125},{"mass_max",1.875},{"residual_acceleration_bound",.2},{"clamp_inner_width",.05},{"clamp_outer_width",.2},{"force_coefficient_column_bounds",{.3,.3,.3}},{"projection_inner_radius",{2.,2.,2.}},{"projection_outer_radius",{3.,3.,3.}}};}
template<class F> void rejects(F f){bool thrown=false;try{f();}catch(const std::exception&){thrown=true;}require(thrown,"bad VS configuration accepted");}
template<int N>void identities(){constexpr int D=9+N;auto p=readVSTranslationParameters<N>(config(N),1.5);
 require((p.A_m.transpose()*p.P+p.P*p.A_m+Matrix<double,6,6>::Identity()).norm()<1e-12,"VS Lyapunov equation");
 near(p.lambda_lower,1/1.875,1e-15,"effectiveness lower bound from maximum mass");
 for(int i=0;i<3000;++i){
  p.Gamma.setZero();p.Gamma.template topLeftCorner<6,6>()=spd<6>();p.Gamma.template block<3,3>(6,6)=spd<3>();p.Gamma.template bottomRightCorner<N,N>()=spd<N>();
  const Matrix<double,D,D> Ginv=p.Gamma.inverse();
  const double mass=1.125+.75*(i%101)/100.;VSTranslationState<N>s;s.initialized=true;s.x_m<<vec(),vec();
  Matrix<double,D,3> ideal=p.center;ideal.template topRows<3>()=-mass*p.K_p;ideal.template block<3,3>(3,0)=-mass*p.K_d;ideal.template block<3,3>(6,0)=mass*Matrix3d::Identity();
  for(int col=0;col<3;++col){
   Matrix<double,D,1> v;for(int j=0;j<D;j++)v(j)=normal(rng);
   s.K.col(col)=p.center.col(col)+v.normalized()*(i%4==0?0.:(i%4==1?1.5:(i%4==2?2.5:3.)));
   Matrix<double,N,1>w;for(int j=0;j<N;j++)w(j)=normal(rng);ideal.template bottomRows<N>().col(col)=.25*w.normalized();
  }
  Matrix<double,6,1>x;x<<vec(),vec();const Vector3d pd=vec(),vd=vec(),ad=vec(),grav(0,0,9.81),f0=vec();const Matrix3d S=rotation();
  Matrix<double,N,1>phi;for(int j=0;j<N;j++)phi(j)=normal(rng);
  Matrix<double,6,1>xi;xi<<vec(),vec();xi*=p.xi_bar/(1+xi.norm());
  Eigen::internal::set_is_malloc_allowed(false);const auto o=evaluateVSTranslation(p,s,x,pd,vd,ad,grav,S,phi,f0);Eigen::internal::set_is_malloc_allowed(true);
  Matrix<double,6,1>xdot;xdot<<x.template tail<3>(),grav+(o.force+f0+S*ideal.template bottomRows<N>().transpose()*phi)/mass;xdot+=xi;
  const Matrix<double,D,3> diff=s.K-ideal;
  const Vector3d mismatch=diff.template topRows<6>().transpose()*x+diff.template block<3,3>(6,0).transpose()*o.r-S*diff.template bottomRows<N>().transpose()*phi;
  Matrix<double,6,1>expected=p.A_m*o.e+xi;expected.template tail<3>()+=(mismatch+o.psi)/mass;
  require((xdot-o.x_m_dot-expected).norm()<1e-10,"VS full frame-aware matching");
  const double Vdot=2*o.e.dot(p.P*(xdot-o.x_m_dot))+2/mass*(diff.transpose()*Ginv*o.K_dot).trace();
  const double rhs=-o.e.squaredNorm()+2*o.e.dot(p.P*xi)+2/mass*o.s.dot(o.psi);
  require(Vdot<=rhs+1e-9*(1+std::abs(rhs)+std::abs(Vdot)),"VS weighted projection Lyapunov inequality");
  if(o.projected.sum()==0)near(Vdot,rhs,1e-9,"VS cancellation identity without projection");
  require(o.s.dot(o.psi)/mass<=-o.clamp*p.xi_bar*(p.P*o.e).template lpNorm<1>()+1e-11,"clamp dominates declared disturbance with uncertain mass");
  const double w=o.e.squaredNorm()-2*p.xi_bar*SelfAdjointEigenSolver<Matrix<double,6,6>>(p.P).eigenvalues().maxCoeff()*(1-o.clamp)*o.e.norm();
  require(Vdot<=-w+1e-9*(1+std::abs(w)+std::abs(Vdot)),"Theorem 10.2 dissipation bound");
  continuous_active+=static_cast<size_t>(o.projected.sum());
  if(i<300){
   for(int col=0;col<3;col++)p.step_projection[col].initialize(p.Gamma,p.inner_squared(col),p.shell_squared(col));
   auto stress=o;stress.K_dot*=1000;const auto before=s;const Matrix<double,D,3> proposed=before.K+.01*stress.K_dot;
   Eigen::internal::set_is_malloc_allowed(false);advanceVSTranslation(p,s,stress,.01);Eigen::internal::set_is_malloc_allowed(true);
   require((s.x_m-before.x_m-.01*o.x_m_dot).norm()<1e-12,"VS reference sampled once");
   for(int col=0;col<3;col++){
    require((s.K.col(col)-p.center.col(col)).squaredNorm()<=9+1e-11,"sampled column containment");
    const Matrix<double,D,1>a=s.K.col(col)-ideal.col(col),b=proposed.col(col)-ideal.col(col);
    require(a.dot(Ginv*a)<=b.dot(Ginv*b)+1e-8*(1+b.dot(Ginv*b)),"sampled projection cannot increase parameter storage");
    sampled_active+=static_cast<size_t>(s.step_projected(col));
   }
  }
 }
 auto clean=readVSTranslationParameters<N>(config(N),1.5);const Matrix<double,6,6> Pinv=clean.P.inverse();
 for(double norm:{0.,1e-300,clean.delta_in-1e-9,clean.delta_in,clean.delta_in+1e-9,clean.delta-1e-9,clean.delta,clean.delta+1e-9,1.}){
  VSTranslationState<N>s;s.initialized=true;s.K=clean.center;Matrix<double,6,1>Pe;Pe<<.3,-.4,.2,norm,0,0;const Matrix<double,6,1>x=Pinv*Pe;
  const auto o=evaluateVSTranslation<N>(clean,s,x,Vector3d::Zero(),Vector3d::Zero(),Vector3d::Zero(),Vector3d(0,0,9.81),Matrix3d::Identity(),Matrix<double,N,1>::Zero(),Vector3d::Zero());
  require(o.psi.allFinite(),"clamp finite at zero and both boundaries");
  const double mu=std::clamp((norm-clean.delta_in)/(clean.delta-clean.delta_in),0.,1.);
  near(o.clamp,mu,1e-12,"clamp piecewise value");
  if(norm<=clean.delta_in)require(o.psi.norm()<1e-10,"inner clamp is zero");
  else near(o.psi.x(),-mu*clean.xi_bar/clean.lambda_lower*Pe.template lpNorm<1>()/norm,1e-10,"exact book clamping force");
 }
 const json valid=config(N);for(const auto& entry:valid.items()){json bad=valid;bad[entry.key()]=nullptr;rejects([&]{readVSTranslationParameters<N>(bad,1.5);});}
 for(auto key:{"Gamma_x","Gamma_r","Gamma_Theta"}){auto bad=valid;bad[key][0][0]=-1.;rejects([&]{readVSTranslationParameters<N>(bad,1.5);});bad=valid;bad[key][0][1]=3.;rejects([&]{readVSTranslationParameters<N>(bad,1.5);});}
 for(auto key:{"reference_velocity_gain","reference_position_gain","position_error_weight","velocity_error_weight","projection_inner_radius","projection_outer_radius"}){auto bad=valid;bad[key][0]=0.;rejects([&]{readVSTranslationParameters<N>(bad,1.5);});}
 for(auto key:{"mass_min","mass_max","clamp_inner_width","clamp_outer_width"}){auto bad=valid;bad[key]=0.;rejects([&]{readVSTranslationParameters<N>(bad,1.5);});}
 auto bad=valid;bad["mass_min"]=2.;rejects([&]{readVSTranslationParameters<N>(bad,1.5);});bad=valid;bad["mass_max"]=1.;rejects([&]{readVSTranslationParameters<N>(bad,1.5);});
 bad=valid;bad["projection_inner_radius"]={.1,.1,.1};rejects([&]{readVSTranslationParameters<N>(bad,1.5);});bad=valid;bad["projection_outer_radius"]={2.,2.,2.};rejects([&]{readVSTranslationParameters<N>(bad,1.5);});
 bad=valid;bad["clamp_outer_width"]=.05;rejects([&]{readVSTranslationParameters<N>(bad,1.5);});bad=valid;bad["residual_acceleration_bound"]=-1.;rejects([&]{readVSTranslationParameters<N>(bad,1.5);});
 bad=valid;bad["force_coefficient_column_bounds"]={-1,0,0};rejects([&]{readVSTranslationParameters<N>(bad,1.5);});bad=valid;bad["force_coefficient_column_bounds"]={3,3,3};rejects([&]{readVSTranslationParameters<N>(bad,1.5);});
 bad=valid;bad["reference_velocity_gain"]={300,300,300};rejects([&]{readVSTranslationParameters<N>(bad,1.5);});
 bad=valid;bad["residual_acceleration_bound"]=0.;bad["force_coefficient_column_bounds"]={0,0,0};readVSTranslationParameters<N>(bad,1.5);
}
template<int N>void simulations(){double worst=0;int cases=0;size_t clamped=0;
 for(double factor:{.8,1.,1.2})for(double sign:{-1.,1.})for(bool moving:{false,true}){
  auto p=readVSTranslationParameters<N>(config(N),1.5);const double mass=1.5*factor;VSTranslationState<N>s;VSTranslationOutput<N>o;
  Matrix<double,6,1>x;x<<sign*.5,-.3,.2,.1,0,0;Matrix<double,N,3>W;for(int i=0;i<N*3;i++)W.data()[i]=.01*normal(rng);
  for(int step=0;step<=8000;step++){
   const double t=step*.01;Vector3d pd=Vector3d::Zero(),vd=Vector3d::Zero(),ad=Vector3d::Zero();
   if(moving){pd<<.3*std::sin(.3*t),.2*std::cos(.4*t),.15*std::sin(.2*t);vd<<.09*std::cos(.3*t),-.08*std::sin(.4*t),.03*std::cos(.2*t);ad<<-.027*std::sin(.3*t),-.032*std::cos(.4*t),-.006*std::sin(.2*t);}
   const Matrix3d S=AngleAxisd(.5*t,Vector3d::UnitZ()).toRotationMatrix();Matrix<double,N,1>phi;for(int j=0;j<N;j++)phi(j)=.1*std::sin(t+j);
   const Vector3d xi(.03*std::sin(.7*t),.02*std::cos(.6*t),.015*std::sin(.4*t));
   Eigen::internal::set_is_malloc_allowed(false);o=evaluateVSTranslation(p,s,x,pd,vd,ad,Vector3d(0,0,9.81),S,phi,Vector3d::Zero());Eigen::internal::set_is_malloc_allowed(true);
   require(o.force.allFinite()&&x.allFinite(),"VS trajectory finite");clamped+=(o.clamp>0);
   for(int col=0;col<3;col++)require((s.K.col(col)-p.center.col(col)).squaredNorm()<=9+1e-11,"VS trajectory parameters stay bounded");
   if(step==8000){double error=(x.template head<3>()-pd).norm();worst=std::max(worst,error);require(error<.06,"VS final position tracking with disturbance");break;}
   const Vector3d a=Vector3d(0,0,9.81)+(o.force+S*W.transpose()*phi)/mass+xi;
   x.template head<3>()+=.01*x.template tail<3>()+.00005*a;x.template tail<3>()+=.01*a;
   Eigen::internal::set_is_malloc_allowed(false);advanceVSTranslation(p,s,o,.01);Eigen::internal::set_is_malloc_allowed(true);
  }++cases;
 }
 require(clamped>0,"VS simulation exercises clamping");std::cout<<"PASS "<<cases<<" VS 100 Hz virtual-force runs N="<<N<<" max final position "<<worst<<" m; clamping samples "<<clamped<<"\n";
}
int main(){identities<2>();identities<3>();simulations<2>();simulations<3>();require(continuous_active>0&&sampled_active>0,"both projection paths exercised");std::cout<<"PASS "<<checks<<" VS checks, continuous column projections "<<continuous_active<<", sampled column projections "<<sampled_active<<"\n";}
```

<!-- host-check: generator.cpp -->
```cpp
#define EIGEN_RUNTIME_NO_MALLOC
#include "control_law_helpers.hpp"
#include <nlohmann/json.hpp>
#include <random>
#include <iostream>
#include <limits>
#include <string>
using namespace Eigen;using namespace _hybrid_mrac_;using json=nlohmann::json;
long checks=0;double max_kinematics=0,max_acceleration=0;
void check(bool good,const char* msg){++checks;if(!good)throw std::runtime_error(msg);}
json configuration(){return json{{"force_damping",{6.,7.,8.}},{"force_stiffness",24.},{"heading_damping",6.},{"heading_stiffness",24.},{"force_off",.1},{"force_on",.2},{"force_full",1.},{"heading_off",.05},{"heading_on",.1},{"heading_full",.3},{"force_hysteresis",.15},{"heading_hysteresis",.15},{"antipodal_chart_on",-.95},{"antipodal_chart_off",-.9},{"initial_reference_quaternion",{1.,0.,0.,0.}},{"initial_reference_rate",{0.,0.,0.}}};}
Matrix3d skew(const Vector3d& w){Matrix3d A;A<<0,-w.z(),w.y(),w.z(),0,-w.x(),-w.y(),w.x(),0;return A;}
Matrix3d attitude(const GeneratorState& s){return s.q_H.toRotationMatrix()*Quaterniond(s.z.x(),0,0,s.z.y()).toRotationMatrix();}
Vector3d rate(const GeneratorState& s){return Quaterniond(s.z.x(),0,0,s.z.y()).toRotationMatrix().transpose()*s.omega_F+s.nu*Vector3d::UnitZ();}
void invariant(const GeneratorParameters&p,const GeneratorState&s,const GeneratorOutput&o,const Vector3d& force,double W,double N){
 check(o.R.allFinite()&&o.alpha.allFinite()&&o.omega.allFinite()&&o.R_dot.allFinite(),"finite reference");
 check((o.R.transpose()*o.R-Matrix3d::Identity()).norm()<3e-14&&std::abs(o.R.determinant()-1)<2e-14,"SO3 invariant");
 check(std::abs(s.q_H.norm()-1)<1e-14&&std::abs(s.z.norm()-1)<1e-14&&std::abs(s.q_M.norm()-1)<1e-14,"unit state");
 check((o.R_dot-o.R*skew(o.omega)).norm()<1e-13,"kinematic algebra");
 check((o.force_residual+o.thrust*o.R.col(2)+force).norm()<1e-12,"force residual equality");
 check(o.force_residual.norm()<=2*force.norm()+1e-12,"force residual bound");
 check(s.omega_F.norm()<=W+1e-12&&std::abs(s.nu)<=N+1e-12,"discrete rate bound");
 check(o.alpha.norm()<=p.D_F.diagonal().maxCoeff()*W+p.k_F+N*W+p.d_heading*N+p.k_heading+1e-10,"acceleration bound");
 if(s.force_active)check((s.q_M*Vector3d::UnitZ()+force/force.norm()).norm()<2e-12,"transported force direction");
 if(o.force_jumped)check(o.force_jump_storage<=-4*p.k_F*o.rho_F*p.delta_F+1e-12,"force jump storage");
 if(o.heading_jumped)check(o.heading_jump_storage<=-4*p.k_heading*o.rho_heading*p.delta_heading+1e-12,"heading jump storage");
}
int main(){
 auto data=configuration();auto p=readGeneratorParameters(data);
 for(const auto& key:{"force_damping","force_stiffness","heading_damping","heading_stiffness","force_off","force_on","force_full","heading_off","heading_on","heading_full","force_hysteresis","heading_hysteresis","antipodal_chart_on","antipodal_chart_off","initial_reference_quaternion","initial_reference_rate"}){
  for(bool missing:{false,true}){auto bad=data;if(missing)bad.erase(key);else bad[key]=nullptr;bool rejected=false;try{readGeneratorParameters(bad);}catch(const std::exception&){rejected=true;}check(rejected,"missing/null input accepted");}}
 for(auto kv:{std::pair<const char*,double>{"force_off",0.},{"force_on",.05},{"force_full",.2},{"heading_off",.2},{"heading_on",.4},{"heading_full",1.},{"force_hysteresis",1.},{"heading_hysteresis",-1.},{"antipodal_chart_on",-1.},{"antipodal_chart_off",0.},{"antipodal_chart_on",std::nextafter(-1.,0.)},{"antipodal_chart_off",-1e-100},{"force_stiffness",2400.},{"heading_damping",101.},{"heading_stiffness",2400.}}){auto bad=data;bad[kv.first]=kv.second;bool rejected=false;try{readGeneratorParameters(bad);}catch(const std::exception&){rejected=true;}check(rejected,"bad scalar accepted");}
 for(auto key:{"initial_reference_rate","initial_reference_quaternion","force_damping"}){auto bad=data;bad[key][0]=std::numeric_limits<double>::infinity();bool rejected=false;try{readGeneratorParameters(bad);}catch(const std::exception&){rejected=true;}check(rejected,"nonfinite vector accepted");}
 {auto bad=data;bad["initial_reference_quaternion"]={0,0,0,0};bool rejected=false;try{readGeneratorParameters(bad);}catch(const std::exception&){rejected=true;}check(rejected,"zero quaternion accepted");}

 {GeneratorState s;s.initialized=true;s.force_active=true;s.q_H=Quaterniond(AngleAxisd(4*M_PI/3,Vector3d::UnitX()));s.previous_force_error.coeffs()*=-1;
  auto q=s.q_H;auto o=evaluateGenerator(p,s,Vector3d(0,0,-10),0);
  check(o.force_jumped&&s.h_F==-1&&o.force_jump_storage<0,"explicit force branch switch");check((q.coeffs()-s.q_H.coeffs()).norm()==0,"force switch resets frame");}
 {GeneratorState s;s.initialized=true;s.force_active=true;s.heading_active=true;s.z=Vector2d(-.5,std::sqrt(.75));s.previous_heading_error=Vector2d(-1,0);
  auto z=s.z;auto o=evaluateGenerator(p,s,Vector3d(0,0,-10),0);
  check(o.heading_jumped&&s.h_heading==-1&&o.heading_jump_storage<0,"explicit heading branch switch");check((z-s.z).norm()==0,"heading switch resets state");}
 {bool bridge=false;for(double dot:{-.99,-.925,-.85}){Vector3d n(-std::sqrt(1-dot*dot),0,dot);auto q=transportGeneratorFrame(p,Quaterniond::Identity(),n,bridge);check(bridge==(dot<-.9),"antipodal chart hysteresis");check((q*Vector3d::UnitZ()-n).norm()<1e-12,"antipodal chart mapping");}}
 {GeneratorState s;s.initialized=true;s.force_active=true;int i=0;for(double sigma:{.09,.11,.075,.049}){s.q_H=Quaterniond(AngleAxisd(std::acos(sigma),Vector3d::UnitY()));Vector3d force=-10*(s.q_H*Vector3d::UnitZ());auto o=evaluateGenerator(p,s,force,0);check(s.heading_active==(i==1||i==2),"heading activity hysteresis");check(o.alpha.allFinite(),"heading boundary finite");++i;}}
 std::mt19937_64 rng(170610);std::normal_distribution<double> normal;std::uniform_real_distribution<double> uni(-1,1);
 auto vec=[&](){return Vector3d(normal(rng),normal(rng),normal(rng));};
 Eigen::internal::set_is_malloc_allowed(false);
 for(int i=0;i<20000;++i){
  GeneratorState s;s.initialized=true;s.q_H=rotationIncrement(vec()*3);s.q_M=rotationIncrement(vec()*3);s.omega_F=vec();s.nu=uni(rng)*2;double phase=uni(rng)*M_PI;s.z=Vector2d(std::cos(phase),std::sin(phase));s.force_active=i%2;s.heading_active=i%3==0;s.bridge=i%7==0;
  Vector3d force=vec()*10;if(i%5==0)force*=.001;if(i%13==0)force.setZero();
  double heading=uni(rng)*8;auto before=s;auto o=evaluateGenerator(p,s,force,heading);
  check((s.q_H.coeffs()-before.q_H.coeffs()).norm()==0&&(s.z-before.z).norm()==0&&(s.omega_F-before.omega_F).norm()==0&&s.nu==before.nu,"evaluation resets physical reference state");
  double W=std::max(s.omega_F.norm(),p.k_F/p.D_F.diagonal().minCoeff()),N=std::max(std::abs(s.nu),p.k_heading/p.d_heading);
  invariant(p,s,o,force,W,N);
  auto plus=s,minus=s;double h=1e-6;advanceGenerator(plus,o,h);advanceGenerator(minus,o,-h);
  double kr=((attitude(plus)-attitude(minus))/(2*h)-o.R_dot).norm();
  double ar=((rate(plus)-rate(minus))/(2*h)-o.alpha).norm();max_kinematics=std::max(max_kinematics,kr);max_acceleration=std::max(max_acceleration,ar);
  check(kr<1e-7&&ar<1e-7,"reference derivative consistency");
  auto lifted=s;lifted.q_H.coeffs()*=-1;lifted.q_M.coeffs()*=-1;lifted.z*=-1;
  auto ol=evaluateGenerator(p,lifted,force,heading);check((ol.R-o.R).norm()<2e-12&&(ol.alpha-o.alpha).norm()<2e-11,"lift covariance");
  advanceGenerator(s,o,.01);invariant(p,s,evaluateGenerator(p,s,force,heading),force,W,N);
 }
 for(double sign:{-1.,1.})for(double offset:{0.,1e-9,1e-4}){
  GeneratorState s;auto o=evaluateGenerator(p,s,Vector3d(0,0,-10),0);
  Vector3d f(10*std::sin(offset),0,10*std::cos(offset));o=evaluateGenerator(p,s,f,sign*M_PI);
  check(o.alpha_F.norm()>20,"force reversal stalls");
  for(int i=0;i<4000;++i){advanceGenerator(s,o,.01);o=evaluateGenerator(p,s,f,sign*M_PI);invariant(p,s,o,f,4,4);}
  check((o.R.col(2)+f.normalized()).norm()<1e-9,"force reversal convergence");
  Vector3d c(-1,0,0),expected=c-o.R.col(2)*o.R.col(2).dot(c);expected.normalize();
  check((o.R.col(0)-expected).norm()<1e-8,"reversal heading convergence");
 }
 for(double yaw:{-M_PI,M_PI,-M_PI+1e-8,M_PI-1e-8}){
  GeneratorState s;auto o=evaluateGenerator(p,s,Vector3d(0,0,-10),0);o=evaluateGenerator(p,s,Vector3d(0,0,-10),yaw);check(std::abs(o.nu_dot)>20,"heading half-turn stalls");
  for(int i=0;i<3000;++i){advanceGenerator(s,o,.01);o=evaluateGenerator(p,s,Vector3d(0,0,-10),yaw);}
  check((o.R-AngleAxisd(yaw,Vector3d::UnitZ()).toRotationMatrix()).norm()<1e-9,"heading half-turn convergence");
 }
 {auto pp=p;pp.initial_rate=Vector3d(1,-2,3);GeneratorState s;auto o=evaluateGenerator(pp,s,Vector3d::Zero(),M_PI);check(!s.force_active&&!s.heading_active&&o.thrust==0,"cold zero force");
  for(int i=0;i<2000;++i){advanceGenerator(s,o,.01);o=evaluateGenerator(pp,s,Vector3d::Zero(),i*.1);invariant(pp,s,o,Vector3d::Zero(),4,4);}check(o.omega.norm()<1e-20,"zero force damping");}
 for(double sign:{-1.,1.}){GeneratorState s;Vector3d f(sign*10,0,0);auto o=evaluateGenerator(p,s,f,0);check(!s.heading_active&&o.rho_heading==0,"cold heading alignment");check((o.R.col(2)+f.normalized()).norm()<1e-12,"aligned initialization");}
 {GeneratorState s;auto o=evaluateGenerator(p,s,Vector3d(0,0,-.19),0);check(!s.force_active,"force activates too soon");o=evaluateGenerator(p,s,Vector3d(0,0,-.2),0);check(s.force_active&&o.rho_F==0,"force activation boundary");o=evaluateGenerator(p,s,Vector3d(0,0,-.15),0);check(s.force_active,"force hysteresis hold");o=evaluateGenerator(p,s,Vector3d(0,0,-.1),0);check(!s.force_active&&!s.heading_active,"force deactivation boundary");}
 {GeneratorState a,b;auto oa=evaluateGenerator(p,a,Vector3d(0,0,-10),0);b=a;auto ob=oa;
  for(int i=0;i<30000;++i){advanceGenerator(a,oa,.01);advanceGenerator(b,ob,.01);double t=.01*i;Vector3d force(8*std::sin(.7*t),0,-8*std::cos(.7*t));if(i%900<50)force*=1e-10;if(i%900>=50&&i%900<100)force.setZero();
   oa=evaluateGenerator(p,a,force,.2*t);ob=evaluateGenerator(p,b,force,-1.3*t);
   invariant(p,a,oa,force,4,4);invariant(p,b,ob,force,4,4);
   check((a.q_H.coeffs()-b.q_H.coeffs()).norm()<1e-12&&(oa.R.col(2)-ob.R.col(2)).norm()<1e-12,"heading changes force generator");
  }}

 auto trajectory=[&](double dt){
  GeneratorState s;GeneratorOutput out;const int steps=static_cast<int>(12.0/dt+.5);
  for(int i=0;i<=steps;++i){if(i)advanceGenerator(s,out,dt);const double t=i*dt;Vector3d n(std::sin(.5*t),.25*std::sin(.7*t),1.);n.normalize();out=evaluateGenerator(p,s,-8*n,.3*t);}
  return out;
 };
 const auto fine=trajectory(.00025),coarse=trajectory(.01),medium=trajectory(.005);
 const double coarse_error=(coarse.R-fine.R).norm()+(coarse.omega-fine.omega).norm();
 const double medium_error=(medium.R-fine.R).norm()+(medium.omega-fine.omega).norm();
 check(medium_error<.6*coarse_error,"generator step refinement");
 std::cout<<"PASS 100 Hz / 200 Hz refinement errors relative to 4000 Hz: "<<coarse_error<<" / "<<medium_error<<"\n";
 Eigen::internal::set_is_malloc_allowed(true);
 std::cout<<"PASS "<<checks<<" generator checks; maximum derivative residuals "<<max_kinematics<<" / "<<max_acceleration<<"; no runtime Eigen allocation\n";
}
```

## CS-07 / FS-032 — QRBP reduced regressor and matching

**Severity:** High for a claimed matching theorem; the duplicate storage and gain-file shape errors alone do not demonstrate a flight instability.

**Base:** `dev` commit `1237648180cc24bea6815498a11790b27315673c`, verified against the remote `dev` head on December 10, 2026. This is an incremental review after the FS-017/YAW-06 handoff.

**Authorization and scope:** On December 10, 2026 (America/New_York), Dr. L'Afflitto requested the reduced regressor, matching equations and reconciliation of adaptive laws and gain dimensions. He specified that QRBP must have no attitude restrictions, takes off vertically, cruises horizontally, has small vertical surfaces and can have large heading angles. He then allowed a separate quaternion alternative based on the FS-017/YAW-06 inner loops and clarified: **“In the Euler formulation just fix the regressor vector problem.”** The implemented change is limited to QRBP `MRAC_OMEGA`'s force regressor and the dimensions needed to use it, plus the requested rotational gain-file shape reconciliation. Its attitude law, filters, adaptation signs, leakage, projection operator, reference models and actuator handling are retained. The quaternion alternative below is a proposal, not an additional source change.

**Location:** `MRAC_OMEGA.cpp::compute_outer_loop_regressor`, its parameter reader and member declarations, `MRAC_OMEGA.hpp::NSI`, and `qrbp/MRAC_OMEGA/gains_MRAC_OMEGA.json`. The shared aerodynamic model is `aero_qrbp.hpp`; the wind-to-body matrix is `helper_functions.hpp::aeroDCMQuadNED`.

**Code at the base:**

```cpp
Matrix<double, 27, 1> outer_loop_regressor;
Matrix<double, 30, 1> augmented_outer_loop_regressor;
Matrix<double, 30, 3> Theta_hat_tran;
// The same nine expressions are repeated three times in compute_outer_loop_regressor().
```

The rotational loader already requested a 12-by-12 matrix, while its JSON supplied a 30-by-30 identity. The helper read only the leading requested block.

### 1. Correct wind-force basis without an attitude approximation

Let $R=R_{I\leftarrow J}$, let $D=R_{J\leftarrow W}$ be the existing `aeroDCMQuadNED(alpha,beta)`, and define $C=RD$. These subscripts state the mapping explicitly; the source names are `R_J_I`, `R_W_J` and their product. Write $s_\alpha=\sin\alpha$, $c_\alpha=\cos\alpha$, and similarly for $\beta$.

$$
D(\alpha,\beta)=
\begin{bmatrix}
-c_\beta s_\alpha&s_\alpha s_\beta&-c_\alpha\\
s_\beta&c_\beta&0\\
c_\alpha c_\beta&-c_\alpha s_\beta&-s_\alpha
\end{bmatrix},\qquad
C=[c_D\ c_Y\ c_L].
$$

The labels drag, side force and lift follow this repository's force signs. They must not be replaced with another wind-frame convention without changing the plant equations too. For $V^2=\|v_J\|^2$, the independent scalar-function basis is

$$
g=V^2\begin{bmatrix}c_D\\c_Y\\c_L\end{bmatrix}\in\mathbb R^9.
$$

This stacks columns, not rows. Nine functions are linearly independent over unrestricted rotations in the generic constant-matrix function class; the nonlinear orthogonality identities of a DCM do not give a constant linear relation permitting deletion of another row. A more restrictive physical coefficient model can use fewer adaptive coefficients, but that would change the model class and its adaptive law.

The original drag and lift triplets agree with this matrix expression. The original side-force triplet has the exact error

$$
g_{Y,\rm old}-g_Y
=V^2\sin\alpha(\cos\beta-\sin\beta)R e_1.
$$

**When it fails:** At $R=I$, $\alpha=0.3$, $\beta=0$ and $V^2=1$, the first old side-force entry is $\sin(0.3)=0.2955202067$; the correct entry is zero. All three copies have the same error. This changes the available adaptive side-force functions; it is distinct from nominal wing force inversion, whose side-force coefficient is zero.

The implementation now forms $V^2RD$ using fixed-size Eigen products and takes its three columns. No attitude small-angle approximation, heading limit, pitch clip or lateral-force deletion is introduced. The retained Euler attitude controller still has coordinate limitations; finite evaluation of this matrix product at a singular Euler chart is not a proof that the complete Euler controller can fly through that chart.

### 2. Exact reduction and why the normalization matters

Let $\mu_0$ be the baseline force and first consider the common corrected basis $g$ in both representations. The repeated regressor and coefficients are

$$
\Phi_o=\begin{bmatrix}\mu_0\\g\\g\\g\end{bmatrix},\qquad
\widehat\Theta_o=\begin{bmatrix}\widehat\Theta_b\\\widehat T_1\\\widehat T_2\\\widehat T_3\end{bmatrix}.
$$

Only $\widehat T_1+\widehat T_2+\widehat T_3$ affects the force. Deleting two blocks and leaving the remaining function and gain unchanged would reduce the aggregate gradient by a factor of three. An unnormalized coefficient sum would also change the leakage and spherical projection coordinates.

Use the orthonormal injection

$$
U=\begin{bmatrix}
I_3&0\\0&I_9/\sqrt3\\0&I_9/\sqrt3\\0&I_9/\sqrt3
\end{bmatrix},\qquad U^\top U=I_{12},
$$

and define

$$
\boxed{\Phi=\begin{bmatrix}\mu_0\\\sqrt3\,g\end{bmatrix}\in\mathbb R^{12},\qquad
\widehat\Theta=U^\top\widehat\Theta_o
=\begin{bmatrix}\widehat\Theta_b\\(\widehat T_1+\widehat T_2+\widehat T_3)/\sqrt3\end{bmatrix}.}
$$

Then $\Phi_o=U\Phi$ and $\widehat\Theta_o^\top\Phi_o=\widehat\Theta^\top\Phi$. With the shipped scalar gain $\Gamma_o=0.01I_{30}$ and zero initial estimates, the old estimates and derivatives stay in the range of $U$. Hence

$$
\widehat\Theta_o=U\widehat\Theta,\qquad
\Gamma=U^\top\Gamma_oU=0.01I_{12},\qquad
\|\widehat\Theta_o\|_F=\|\widehat\Theta\|_F.
$$

The gradient, leakage, dead-zone multiplier and whole-matrix Euclidean projection commute with this injection. For projection this follows because both the squared norm and outward inner product are preserved. The same held-derivative 0.01 s update also commutes with $U$. The extra 54 adaptive states can therefore be removed without retuning the duplicate channels.

This equivalence compares the **same aerodynamic functions** before and after reduction. The side-force correction in Section 1 deliberately changes the old erroneous function, so the complete patch is not asserted to preserve every old flight trajectory. No equivalence is claimed for arbitrary historical nonzero parameter initializations or arbitrary old 30-by-30 gain matrices. Old logs are interpreted using the coefficient map above; the controller does not load old log coefficients at startup.

### 3. Dimensions and serialization

| Quantity | Base implementation | Corrected Euler implementation |
|---|---:|---:|
| Aerodynamic force regressor | 27-by-1, three copies | 9-by-1, normalized independent columns |
| Augmented force regressor | 30-by-1 | 12-by-1 |
| Translational `Theta_hat` and derivative | 30-by-3 | 12-by-3 |
| Translational `Gamma_Theta` | 30-by-30, $0.01I$ | 12-by-12, $0.01I$ |
| Rotational aerodynamic/gyro regressor | 9-by-1 | 9-by-1 |
| Augmented rotational regressor / `Theta_hat` | 12-by-1 / 12-by-3 | 12-by-1 / 12-by-3 |
| Rotational `Gamma_Theta` in source | 12-by-12 | 12-by-12 |
| Rotational `Gamma_Theta` in JSON | 30-by-30, leading block consumed | 12-by-12, same consumed values |
| Packed integrated state count | 202 | 148 |
| Logged translational Theta coefficients | 90 | 36 |

`K_hat_x_tran` remains 6-by-3, `K_hat_r_tran` remains 3-by-3, with 6-by-6 and 3-by-3 adaptation gains. Both rotational K matrices and their gains remain 3-by-3. All scalar adaptation gains, leakage values, projection settings and other numeric configuration values are preserved.

Packing is derived from the actual matrix sizes. The reduced translational Theta occupies zero-based indices 49–84; the rotational states begin at 85; the rotational Theta occupies 112–147. The logger already generates labels and values from matrix dimensions and needs no source edit. Consumers must use the new header labels rather than old column offsets. The logged coefficient values use the normalized coordinates in Section 2.

### 4. Matching equations for the retained outer PID law

This derivation preserves the actual integral feedback. It does not silently substitute a six-state reference-model proof for a nine-state baseline.

Let $m_0$ be the nominal mass, $m>0$ the constant true mass, $\rho=m/m_0$, $e_p=p-p_m$, $e_v=v-v_m$, $z=\int e_p$, and $a_m=\dot v_m$. Let $F_0$ be the nominal inertial aerodynamic inversion and $F_a$ the true aerodynamic force. The baseline and virtual-force plant are

$$
\mu_0=m_0(a_m-K_pe_p-K_de_v-K_iz-ge_3)-F_0,
\qquad
\dot v=ge_3+\frac{\mu+F_a+\delta_F}{m},
$$

where $\delta_F$ includes force-realization and other unmodeled force contributions. The implemented adaptive force is

$$
\mu=\mu_0+\widehat K_x^\top x+\widehat K_r^\top r
-\widehat\Theta_b^\top\mu_0-\widehat\Theta_a^\top(\sqrt3 g).
$$

An exact constant matching condition is

$$
F_a-\rho F_0=\Theta_a^{*\top}(\sqrt3 g).
\tag{CS07-F}
$$

With that condition, a valid ideal choice is

$$
\boxed{K_x^*=0,\qquad K_r^*=0,\qquad
\Theta_b^*=(1-\rho)I_3.}
$$

For the structured example $F_a-\rho F_0=V^2 C a$ with a constant vector $a=(a_D,a_Y,a_L)^\top$, the ideal aerodynamic block is

$$
\Theta_a^*=\frac1{\sqrt3}\begin{bmatrix}a_DI_3\\a_YI_3\\a_LI_3\end{bmatrix}.
$$

Substitution gives $\dot e_p=e_v$, $\dot z=e_p$ and

$$
\dot e_v=-K_pe_p-K_de_v-K_iz+\frac1m\left(
\widetilde K_x^\top x+\widetilde K_r^\top r-\widetilde\Theta^\top\Phi+\delta_F\right).
$$

The ideal coefficients are a proof device; no mass or aerodynamic coefficient estimator is added. For the structured example, membership in the existing inner projection ball requires

$$
3(1-\rho)^2+\|a\|^2\le0.0225.
$$

The current numeric parameter coordinates, which mix physically different units, determine this norm. It is not a dimensional physical-force norm or a newly chosen uncertainty limit. With zero aerodynamic residual coefficients, the inner ball allows $|1-\rho|\le0.15/\sqrt3=0.08660254$. The stored outer radius 0.25 does not replace inner-set membership in the usual projection inequality.

**Aerodynamic qualification:** The nominal model uses angle-dependent upper/lower wing coefficients and sets nominal side force to zero. For a general physical QRBP, (CS07-F) is an assumption to verify, not a consequence of using a DCM. In particular, mass scaling introduces $(1-\rho)F_0$, which need not have constant coefficients in the $V^2C$ basis. Variable wing coefficients, unmodeled vertical surfaces, wind, and aerodynamic moments can leave residuals. The corrected basis retains the side-force direction, but does not create an identified model of the vertical surfaces. Large heading and sideslip are different quantities; no small-heading or small-sideslip assumption follows from their small size. Model residuals must be established over the intended transition/cruise conditions, without imposing an attitude restriction to conceal this gap.

### 5. Reconciliation with the implemented adaptation and integral state

Set $s^\top=e^\top P_{\rm tran}B_{\rm tran}$, where $e=[e_p^\top\ e_v^\top]^\top$. Let $d\in[0,1]$ be the existing dead-zone output. Before projection the code implements

$$
\begin{aligned}
\dot{\widehat K}_x&=-d\Gamma_x\big(x s^\top+\sigma_x\|s\|\widehat K_x\big),\\
\dot{\widehat K}_r&=-d\Gamma_r\big(r s^\top+\sigma_r\|s\|\widehat K_r\big),\\
\dot{\widehat\Theta}&=d\Gamma_\Theta\Phi s^\top
-d\sigma_\Theta\|s\|\Gamma_\Theta\widehat\Theta.
\end{aligned}
$$

The positive Theta gradient is correct for its subtractive control term. The source already passes `-Gamma` and `-Phi` to the helper; the leakage is negative. No sign change is required or made.

For these diagonal gains write $D_p=(P_{\rm tran})_{pv}$ and $F_p=(P_{\rm tran})_{vv}$. With $\zeta=[z^\top\ e_p^\top\ e_v^\top]^\top$, define

$$
A_a=\begin{bmatrix}0&I&0\\0&0&I\\-K_i&-K_p&-K_d\end{bmatrix},\quad
B_a=\begin{bmatrix}0\\0\\I\end{bmatrix},\quad
P_a=\begin{bmatrix}
K_iD_p&K_iF_p&0\\F_pK_i&D_pK_d+F_pK_p&D_p\\0&D_p&F_p
\end{bmatrix}.
$$

Then

$$
\zeta^\top P_aB_a=e^\top P_{\rm tran}B_{\rm tran}=s^\top,
\quad
A_a^\top P_a+P_aA_a=-\operatorname{diag}(0,Q_p,Q_v),
$$

$$
Q_p=2(D_pK_p-F_pK_i),\qquad Q_v=2(F_pK_d-D_p).
$$

Using the shipped QRBP gains, including JSON scaling:

| Quantity | Computed value |
|---|---|
| $\operatorname{diag}D_p$ | $(0.0375,\ 0.0333333333,\ 0.0333333333)$ |
| $\operatorname{diag}F_p$ | $(0.14675,\ 0.1416666667,\ 0.1433333333)$ |
| $\lambda_{\min}(P_a)$ | $0.03939901786$ |
| $\operatorname{diag}Q_p$ | $(0.8577,\ 0.85,\ 1.46)$ |
| $\operatorname{diag}Q_v$ | $(2.71325,\ 2.625,\ 3.5453333333)$ |

The baseline storage is positive definite, with semidefinite dissipation in the integral coordinate. For the nominal nonadaptive baseline the invariant zero-dissipation set also has $K_i z=0$, so $z=0$. With exact matching, $d=1$, zero leakage and inactive projection, the parameter storage

$$
V=\tfrac12\zeta^\top P_a\zeta+
\frac1{2m}\sum_{X\in\{K_x,K_r,\Theta\}}
\operatorname{tr}(\widetilde X^\top\Gamma_X^{-1}\widetilde X)
$$

gives

$$
\dot V=-\tfrac12e_p^\top Q_pe_p-\tfrac12e_v^\top Q_ve_v+\frac1m s^\top\delta_F.
$$

Thus the existing multiplier can be reconciled with the retained integral feedback; changing it is not required by the regressor reduction. With a nonunit dead zone, the uncancelled term is $(1-d)s^\top(\widetilde K_x^\top x+\widetilde K_r^\top r-\widetilde\Theta^\top\Phi)/m$. Leakage adds $-d\sum_X\sigma_X\|s\|\langle\widetilde X,\widehat X\rangle_F/m$. These terms and physical residuals require a separate robust argument. They cannot simply be dropped to assert the raw-law identity for the shipped robust controller.

The scalar Theta gain makes its existing Euclidean continuous projection compatible with the Gamma-inverse metric. The unequal `Gamma_x_tran` and `Gamma_r_tran` retain WNG-003's qualification for a general nonzero ideal K matrix. For the specific zero ideal K choices above, their radial corrections are dissipative in the weighted metric; the generic counterexample does not invalidate that special case. Finite-step containment remains FS-028. Neither issue is silently corrected by deleting regressor duplicates.

**Later implementation:** The separately authorized [FS-028](#fs-028-qrbp-completed-step-parameter-containment) and [WNG-003](#wng-003-qrbp-weighted-continuous-projection) follow-ups below address these two operator properties for QRBP MRAC_OMEGA. The matching and robust/cascade qualifications above remain. The historical regressor derivation and its zero-ideal special case are retained for review.

### 6. Euler rotational loop and the separate quaternion proposal

The Euler inner regressor has three gyro products and six distinct aerodynamic scalar functions. There are no three repeated blocks to delete from it. Its augmented size remains twelve, so FS-024 is resolved by storing exactly twelve rows and columns in the rotational JSON; the effective loaded gain remains $0.01I_{12}$.

The Euler rate-reference matching argument still has to account for the retained attitude/integral torque and finite-angle kinematics. For example, forcing a pure autonomous rate-error equation by cancelling the independent attitude-integral term would require $(I-\Theta_b^\top)J_0K_i=0$, hence $\Theta_b=I$ for invertible $J_0K_i$. That coefficient is outside the existing small projection ball. This refutes that attempted cancellation argument, not every possible augmented proof of the retained controller. No Euler attitude redesign is implemented in this patch.

**Proposed unrestricted-attitude alternative:** Reuse Sections 3–6 and 12 of [derivation.md](derivation.md): the quaternion reference model, direct adaptive tracking law, complete-storage branch switch and common attitude-reference generator. The current shared kernel is already parameterized by regressor length. A concrete candidate retaining the six existing empirical aerodynamic moment functions uses

$$
\phi_R=\begin{bmatrix}\phi_g\\\phi_a\end{bmatrix}\in\mathbb R^{11},\qquad
\phi_g=\begin{bmatrix}\omega_1^2-\omega_3^2\\\omega_2^2-\omega_3^2\\\omega_1\omega_2\\\omega_1\omega_3\\\omega_2\omega_3\end{bmatrix},
$$

$$
\phi_a=V^2\begin{bmatrix}1\\\cos\alpha\\\sin\beta\\\cos\beta\\\sin\alpha\sin\beta\\\sin\alpha\cos\beta\end{bmatrix}.
$$

All eleven functions are independent as global scalar functions. The five gyro functions span $-\omega\times J\omega$ for every symmetric constant inertia; the three old mixed products only span the diagonal-inertia case. The six aerodynamic functions preserve the existing empirical moment space, including lateral terms. Their adequacy for the actual vertical surfaces is still a physical modeling question. Here $\alpha,\beta$ describe airflow, not an Euler attitude chart. Aerodynamic angles derived from ground-relative velocity need a wind-residual qualification.

For $J\dot\omega=\tau+\tau_0+W_*^\top\phi_R+d_R$, with $\tau_0$ the existing nominal wing moment, the reused law is

$$
\tau=\widehat K_s^\top s_c+\widehat K_r^\top r_c-\widehat\Theta_R^\top\phi_R-\tau_0,
\qquad K_s^*=-D_sJ,\quad K_r^*=J,\quad\Theta_R^*=W_*.
$$

The target, $s_c,r_c$ and hybrid switching rule are exactly those derived in Section 4 of the earlier review. The independent direct updates are

$$
\dot{\widehat K}_s=-\Gamma_s s_cs_c^\top,\quad
\dot{\widehat K}_r=-\Gamma_r r_cs_c^\top,\quad
\dot{\widehat\Theta}_R=\Gamma_R\phi_Rs_c^\top.
$$

Here $\widehat\Theta_R$ is 11-by-3 and $\Gamma_R$ is 11-by-11; the two K estimates and gains are 3-by-3. No baseline-torque copy is appended. The shared proof yields $\dot V_c=-s_c^\top D_ss_c-k\lambda\|\epsilon_c\|^2+s_c^\top J^{-1}d_R$ and a decrease at the specified branch jumps. Old Euler dead-zone/leakage/projection settings cannot be pasted onto this proof unchanged.

This proposal is distinct from the already integrated QRBP geometric entry, which currently uses eight rotational functions (five gyro and three wing functions). Neither that entry nor the shared quaternion kernel is changed here. The eleven-function candidate has matching and dimension consistency, but has not been instantiated or flight-tested in this review. Selection and tuning remain separate from this regressor correction.

**No QRBP attitude constraint:** The earlier blanket mission instruction to avoid pitch near ±90° is superseded for QRBP by the user's current requirement. The proposed formulation must accommodate vertical takeoff, horizontal cruise and large headings. At zero force or heading/thrust alignment the reference generator must retain a valid orientation or relax heading priority as already derived; that is a command-geometry issue, not an attitude prohibition. No mathematical statement here promises arbitrary maneuver feasibility beyond the vehicle's physical control authority.

### 7. Implemented fix, cost and validation

The replacement function is:

```cpp
void mrac_omega::compute_outer_loop_regressor()
{
    const Matrix3d force_basis = cim.aero.states.v_norm_sq * cim.R_J_I * cim.R_W_J;
    const double basis_scale = std::sqrt(3.0);
    cim.outer_loop_regressor << basis_scale * force_basis.col(0),
                                basis_scale * force_basis.col(1),
                                basis_scale * force_basis.col(2);
}
```

The regressor correction changes the four MRAC_OMEGA implementation/configuration files listed in the current README; the later WNG-005 follow-up adds the two shared aerodynamic/platform headers. Runtime uses one fixed 3-by-3 product and fixed-size scaling/stacking, and removes repeated trigonometric expansion and 54 integrated coefficients. No allocation, inversion, loop validator, flight abort, new dependency or integration-rate change is added. Target execution time has not been measured.

**Validation:** A C++17 harness compiled the actual member definitions, parameter reader, regressor methods, translational force method, packing methods, projection/adaptive helpers and CSV logger bodies with `-Wall -Wextra -Werror -pedantic` and undefined-behavior sanitization. All **44,162 checks** passed, including 4,000 randomized basis/reduction cases, 654 active projection cases, zero force, pitch ±90° for the basis only, large heading values, the side-force counterexample, every state-buffer slot, the positive Theta gradient and 259 matching CSV fields. The largest absolute comparison residual was $4.323\times10^{-14}$. Runtime Eigen allocation was disabled. A standard-array alias replaces Boost array storage in the host harness; ROS, publication and the Boost stepping driver are not compiled. The held-step algebra is tested explicitly, not claimed as a full production build. Separately, 2,000 randomized scalar-mass/aerodynamic substitutions passed with maximum residual $5.83\times10^{-14}$; the augmented-storage identity residual was $4.45\times10^{-16}$. Exact symbolic checks confirmed rank nine for the force functions, the five-function full-inertia gyro identity, and rank six for the proposed aerodynamic moment functions. JSON comparison confirmed every value outside the two reshaped arrays is unchanged. The separate non-pitch harness reproduced both projection counterexamples, the sampled overshoot and WNG-005 using production functions. No ROS/PX4 build, SIL, HIL or flight test was run; ROS/colcon are unavailable here.

**How Giri should check:** Build with `colcon build --packages-select acsl_flight`; run the normal Chrono SIL workflow at 100 Hz, including hover, transition, cruise, nonzero sideslip and large headings. Compare force terms in the documented coefficient coordinates and use the new CSV header. Include the corrected zero-beta side-force example. Coordinate-singularity acceptance belongs to the separate quaternion proposal, not to a claim that this Euler-only patch meets the unrestricted-attitude requirement.

**Audit disposition:** CS-07 regressor duplication, its side-force direction error and FS-024's gain-file shape mismatch are implemented. FS-032's physical residual model, joint attitude argument and full robust/cascade proof remain open. WNG-003, FS-028, FS-026 and FS-017 retain their separate scopes. CS-09/MRAC_OBSERVER has its own matching/estimator review and is not modified by this patch. Original register rows and Giri's statuses remain intact.

**Implemented:** Yes, for the authorized `MRAC_OMEGA` regressor and dimension changes on local `dev`, December 10, 2026. The separate quaternion alternative is derived/proposed only. No remote push or message to Giri was performed.


### 8. Other Euler issues reported for joint decision

Dr. L'Afflitto subsequently requested that non-pitch issues be reported and that further fixes be decided together. The following table records that initial report. WNG-005, FS-028 and WNG-003 were later authorized and implemented as documented in [the airflow update](#wng-005-authorized-implementation-and-comments-for-giri), [the parameter-containment update](#fs-028-qrbp-completed-step-parameter-containment) and [the continuous-projection update](#wng-003-qrbp-weighted-continuous-projection); the other entries remain reported only. Existing identifiers are retained; the only new issue is WNG-005 below.

| Issue | Evidence and classification | Decision still needed |
|---|---|---|
| **WNG-005 — aerodynamic angle-table coverage** | Confirmed implementation defect: the truncated pi constant leaves reachable `atan2` values outside every airfoil interval, returning zero lift, drag and moment coefficients. It occurs at zero vehicle pitch too. | Approve a precise pi constant and a consistent endpoint convention; do not silently refit the coefficient curves. |
| **FS-028 — sampled parameter containment** | Confirmed limitation of the current derivative projection: a parameter norm can step from 0.24 to 0.25500625 at 100 Hz despite an outer radius of 0.25. This is a constructed operator case, not an observed flight event. | Decide whether to extend completed-step containment to this controller. |
| **WNG-003 — unequal-gain projection** | The actual projector violates the generic Gamma-inverse inequality for some nonzero ideal K matrices inside the inner ball. However, the specific outer matching above uses zero ideal K matrices; radial projection is dissipative in that special case. | Decide which matching model and guarantee are intended before treating a metric change as necessary. |
| **FS-032 — aerodynamic and inertia matching** | Constant $V^2C$ coefficients do not automatically represent angle-dependent wing/vertical-surface uncertainty. The three gyro products also omit square-rate terms from general off-diagonal inertia uncertainty. Nominal full-inertia feedforward is already present. | Establish the residual model and bounds, or agree a larger function space. Do not assume small heading, zero side force or exact cancellation from the vehicle geometry. |
| **YAW-07 / FS-032 — finite-angle body/Euler coupling** | Proof qualification independent of pitch singularity: at pitch zero and roll 60°, the body-z restoring acceleration from a 0.1 rad yaw error has an Euler pitch component of $3\sin60^\circ=2.5981$ rad/s² and a yaw component of $-3\cos60^\circ=-1.5$ rad/s² under the shipped $K_{p,\psi}=30$. This is not the decoupled Euler acceleration $[0,0,-3]^\top$. | Decide whether a finite-angle Euler proof is worth pursuing, or address this in the separate quaternion formulation. No instability is inferred from this instantaneous coupling alone. |
| **FS-026 — acceleration-filter scaling** | Confirmed tuning choice: all three body-rate derivative filters have $H(s)=375s/(s^2+50s+2500)$, so their low-frequency output is approximately $0.15\dot\omega_d$. They are not exact acceleration cancellation. | Include the residual in the analysis and let Giri determine whether the existing attenuation should change. |

For the WNG-003 test, put 0.12 in rows 1 and 5 of the first column of $\widehat K_x$ (zero-based), and choose $K_x^*=0.149\,\Gamma_x^{-1}\widehat K_x/\|\Gamma_x^{-1}\widehat K_x\|_F$. With outward derivative $Y=\widehat K_x$, the actual production projector gives

$$
\langle\widehat K_x-K_x^*,\Gamma_x^{-1}(\operatorname{Proj}(\widehat K_x,Y)-Y)\rangle_F
=0.001596032638>0.
$$

The corresponding three-row Kr example, using rows 1 and 2 and its shipped gain, gives 0.3688612078. The ideal norm is 0.149, inside the inner radius 0.15. These demonstrate the generic operator issue; they do not establish that these nonzero ideal gains are required by the restricted matching model above.

For FS-028, set only one element of the 12-by-3 Theta matrix to 0.24 and its raw derivative to 12.25. The implemented scalar radial projection multiplies the outward derivative by

$$
1-\frac{0.24^2-0.0225}{0.04}=0.1225.
$$

The projected derivative is 1.500625, hence the completed sample is $0.24+0.01(1.500625)=0.25500625$. The rate remains 100 Hz; no rate increase is proposed.

The five-function gyro basis of the separate quaternion proposal is exact for full symmetric inertia. The retained Euler three-product basis is not: at $\omega=(p,0,0)$ its gyro entries vanish, whereas the unrepresented uncertain gyro term can be $(0,\Delta J_{xz}p^2,-\Delta J_{xy}p^2)$. This extends the existing FS-032 residual qualification without reopening Giri's decision to treat small off-diagonal effects as a disturbance; the bound still needs substantiation for the intended rates.

## WNG-005 — QRBP airfoil tables exclude valid airflow angles

**Status update:** The following diagnosis/proposal records the initial report at `d3e9451`. Dr. L'Afflitto subsequently approved the fix; [the implementation and comment review](#wng-005-authorized-implementation-and-comments-for-giri) supersede its unapplied disposition.

**Severity:** Medium. The affected airflow band is narrow, but the resulting zero aerodynamic coefficients contradict both the table coverage and the minimum-drag handling. No flight instability has been demonstrated.

**Location:** `src/acsl_flight/include/control/platforms/qrbp/qrbp.hpp` constants; `aero_qrbp.hpp::compute_cl`, `compute_cd`, `compute_cm`. All four QRBP controllers evaluate these coefficients. MRAC_OMEGA, MRAC_OBSERVER and MRAC_GEOMETRIC use the aerodynamic inversion; PID_OMEGA computes/logs it but deliberately omits it from its control force and torque.

**Code:**

```cpp
inline constexpr double PI = 3.1415;
inline constexpr double DEG2RAD = (PI/180);
inline constexpr double RAD2DEG = (180/PI);
// Each coefficient function selects intervals this way:
if (angle >= entry.min_angle && angle < entry.max_angle) { /* fitted value */ }
return 0.0; // Default return if no range matches
```

**Problem:** `computeAeroStatesNACA0012Quad` uses `atan2`, whose output extends to the actual ±pi. The airfoil intervals end at ±3.1415 because they use the truncated platform constant. Thus valid inputs near both ends miss every interval. Correcting pi alone would still leave the exact positive endpoint uncovered by the half-open intervals; both aspects require an explicit convention. This is an airflow-domain defect, unrelated to the Euler pitch singularity. It is distinct from WNG-002's multi-turn yaw unwrap and FS-032's uncertainty-model qualifications.

**When it fails:** At zero vehicle pitch, body velocity $(u,v,w)=(0.0001,0,10)$ m/s and zero body rate gives angle of attack $\operatorname{atan2}(0.0001,-10)=\pi-10^{-5}$ rad. Both wings have this same angle, and the production functions return $C_d=C_l=C_m=0$. At $\alpha=3.141499$ rad, immediately inside the table, they return $C_d=0.004705434$, $C_l\approx0.07599276$ and $C_m=-0.3$. The approximately 0.00531° excluded band at each end is reachable without any pitch singularity. The functions also return zero at the actual positive and negative pi values.

**Proposed fix, not applied:** Use a precise C++17-compatible pi constant and canonicalize the exact positive endpoint to negative pi in each coefficient evaluator. This is an endpoint/domain proposal; it does not fit new aerodynamic data or claim that the existing curves become continuous across the reversed-flow boundary.

```diff
--- a/src/acsl_flight/include/control/platforms/qrbp/qrbp.hpp
+++ b/src/acsl_flight/include/control/platforms/qrbp/qrbp.hpp
@@
-    inline constexpr double PI = 3.1415;
+    inline constexpr double PI = 3.141592653589793238462643383279502884;
--- a/src/acsl_flight/include/control/platforms/qrbp/aerodynamics/aero_qrbp.hpp
+++ b/src/acsl_flight/include/control/platforms/qrbp/aerodynamics/aero_qrbp.hpp
@@
 inline double compute_cl(double angle)
 {
+    if (angle == PI) angle = -PI;
@@
 inline double compute_cd(double angle)
 {
+    if (angle == PI) angle = -PI;
@@
 inline double compute_cm(double angle)
 {
+    if (angle == PI) angle = -PI;
```

**Impact:** The precise constant also slightly changes existing degree/radian conversions wherever this platform constant is used. Review that shared effect before implementation. Endpoint handling adds one comparison per coefficient evaluation, with no allocation or model extension. The existing fitted endpoint values have their own asymmetry; smoothing or refitting them would be a separate design decision.

**How to check:** The host counterexample compiles and calls the actual three coefficient functions. If a fix is authorized, add checks at both exact endpoints, adjacent representable values, the two narrow uncovered bands, ordinary table boundaries and the real `atan2`/wing pipeline. Then run the production build and the relevant QRBP SIL cases. No production source was changed for this finding.

**Confidence:** Confirmed from source and a compiled reproduction using the current platform constants. **Implemented:** No. Reported for joint decision as requested on December 10, 2026.

### CS-07 implemented source diff relative to 1237648

This historical zero-context display records the regressor/dimension change committed at `d3e9451`, with trailing whitespace omitted. The later WNG-005 implementation and comment additions are documented below. Use the updated packaged patch/bundle for the complete current increment.

```diff
diff --git a/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.hpp b/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.hpp
index 8cf862e..c6830ed 100644
--- a/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.hpp
+++ b/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.hpp
@@ -67 +67 @@ using namespace _adaptive_laws_;
-#define NSI 202
+#define NSI 148
diff --git a/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA_members.hpp b/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA_members.hpp
index 394d530..4d3c6f6 100644
--- a/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA_members.hpp
+++ b/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA_members.hpp
@@ -82 +82 @@ struct controller_internal_paramters
-    Matrix<double, 30, 30> Gamma_Theta_tran;
+    Matrix<double, 12, 12> Gamma_Theta_tran;
@@ -187 +187 @@ struct controller_integrated_state_members
-    Matrix<double, 30, 3> Theta_hat_tran;
+    Matrix<double, 12, 3> Theta_hat_tran;
@@ -254 +254 @@ struct controller_internal_members
-    Matrix<double, 30, 3> Theta_hat_tran_dot;
+    Matrix<double, 12, 3> Theta_hat_tran_dot;
@@ -256,3 +256,4 @@ struct controller_internal_members
-    // Translational regressor vector
-    Matrix<double, 27, 1> outer_loop_regressor;
-    Matrix<double, 30, 1> augmented_outer_loop_regressor;
+    // Translational basis: sqrt(3) times the stacked inertial drag/side/lift columns.
+    Matrix<double, 9, 1> outer_loop_regressor;
+    // Baseline force followed by the nine aerodynamic entries.
+    Matrix<double, 12, 1> augmented_outer_loop_regressor;
diff --git a/src/acsl_flight/params/control_algorithms/qrbp/MRAC_OMEGA/gains_MRAC_OMEGA.json b/src/acsl_flight/params/control_algorithms/qrbp/MRAC_OMEGA/gains_MRAC_OMEGA.json
index 076342d..a450901 100644
--- a/src/acsl_flight/params/control_algorithms/qrbp/MRAC_OMEGA/gains_MRAC_OMEGA.json
+++ b/src/acsl_flight/params/control_algorithms/qrbp/MRAC_OMEGA/gains_MRAC_OMEGA.json
@@ -73,30 +73,12 @@
-          [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-          [0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-          [0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-          [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-          [0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-          [0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
-          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
-          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
-          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
-          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]
+          [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
+          [0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
+          [0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
+          [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
+          [0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
+          [0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
+          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
+          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
+          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
+          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
+          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
+          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]
@@ -175,34 +157,16 @@
-          "scaling_coef": 0.01,
-          "matrix": [
-            [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-            [0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-            [0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-            [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-            [0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-            [0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
-            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
-            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
-            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
-            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]
-          ]
-        },
+        "scaling_coef": 0.01,
+        "matrix": [
+          [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
+          [0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
+          [0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
+          [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
+          [0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
+          [0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
+          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
+          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
+          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
+          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
+          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
+          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]
+        ]
+      },
diff --git a/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp b/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp
index b2d8279..f1f8644 100644
--- a/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp
+++ b/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp
@@ -91 +91 @@ void mrac_omega::read_params(const std::string& jsonFile) {
-	cip.Gamma_Theta_tran = jsonToScaledMatrix<double, 30, 30>(j["TRANSLATIONAL"]["Gamma_Theta_translational"]);
+	cip.Gamma_Theta_tran = jsonToScaledMatrix<double, 12, 12>(j["TRANSLATIONAL"]["Gamma_Theta_translational"]);
@@ -310 +310 @@ void mrac_omega::model([[maybe_unused]] const rk4_array<double, NSI> &y, rk4_arr
-// Function to compute the outerloop regressor vector
+// Inertial aerodynamic basis, ordered by wind drag, side force and lift columns.
@@ -313,40 +313,9 @@ void mrac_omega::compute_outer_loop_regressor()
-    // cache the variables
-    double sph = sin(cim.eta_rot(0));
-    double cph = cos(cim.eta_rot(0));
-    double sth = sin(cim.eta_rot(1));
-    double cth = cos(cim.eta_rot(1));
-    double sps = sin(cim.eta_rot(2));
-    double cps = cos(cim.eta_rot(2));
-    double sa = sin(cim.aero.states.alpha);
-    double ca = cos(cim.aero.states.alpha);
-    double sb = sin(cim.aero.states.beta);
-    double cb = cos(cim.aero.states.beta);
-    double v_norm_sq = cim.aero.states.v_norm_sq;
-
-    cim.outer_loop_regressor << -v_norm_sq*(sb*(cph*sps - cps*sph*sth) - ca*cb*(sph*sps + cph*cps*sth) + cb*cps*sa*cth),
-                                -v_norm_sq*(ca*cb*(cps*sph - cph*sps*sth) - sb*(cph*cps + sph*sps*sth) + cb*sa*cth*sps),
-                                                                     v_norm_sq*(cb*sa*sth + sb*cth*sph + ca*cb*cph*cth),
-                                -v_norm_sq*(cb*(cph*sps - cps*sph*sth) + ca*sb*(sph*sps + cph*cps*sth) - cb*cps*sa*cth),
-                                 v_norm_sq*(cb*(cph*cps + sph*sps*sth) + ca*sb*(cps*sph - cph*sps*sth) + cb*sa*cth*sps),
-                                                                    -v_norm_sq*(cb*sa*sth - cb*cth*sph + ca*cph*sb*cth),
-                                                                   -v_norm_sq*(sa*(sph*sps + cph*cps*sth) + ca*cps*cth),
-                                                                    v_norm_sq*(sa*(cps*sph - cph*sps*sth) - ca*cth*sps),
-                                                                                        v_norm_sq*(ca*sth - cph*sa*cth),
-                                -v_norm_sq*(sb*(cph*sps - cps*sph*sth) - ca*cb*(sph*sps + cph*cps*sth) + cb*cps*sa*cth),
-                                -v_norm_sq*(ca*cb*(cps*sph - cph*sps*sth) - sb*(cph*cps + sph*sps*sth) + cb*sa*cth*sps),
-                                                                     v_norm_sq*(cb*sa*sth + sb*cth*sph + ca*cb*cph*cth),
-                                -v_norm_sq*(cb*(cph*sps - cps*sph*sth) + ca*sb*(sph*sps + cph*cps*sth) - cb*cps*sa*cth),
-                                 v_norm_sq*(cb*(cph*cps + sph*sps*sth) + ca*sb*(cps*sph - cph*sps*sth) + cb*sa*cth*sps),
-                                                                    -v_norm_sq*(cb*sa*sth - cb*cth*sph + ca*cph*sb*cth),
-                                                                   -v_norm_sq*(sa*(sph*sps + cph*cps*sth) + ca*cps*cth),
-                                                                    v_norm_sq*(sa*(cps*sph - cph*sps*sth) - ca*cth*sps),
-                                                                                        v_norm_sq*(ca*sth - cph*sa*cth),
-                                -v_norm_sq*(sb*(cph*sps - cps*sph*sth) - ca*cb*(sph*sps + cph*cps*sth) + cb*cps*sa*cth),
-                                -v_norm_sq*(ca*cb*(cps*sph - cph*sps*sth) - sb*(cph*cps + sph*sps*sth) + cb*sa*cth*sps),
-                                                                     v_norm_sq*(cb*sa*sth + sb*cth*sph + ca*cb*cph*cth),
-                                -v_norm_sq*(cb*(cph*sps - cps*sph*sth) + ca*sb*(sph*sps + cph*cps*sth) - cb*cps*sa*cth),
-                                 v_norm_sq*(cb*(cph*cps + sph*sps*sth) + ca*sb*(cps*sph - cph*sps*sth) + cb*sa*cth*sps),
-                                                                    -v_norm_sq*(cb*sa*sth - cb*cth*sph + ca*cph*sb*cth),
-                                                                   -v_norm_sq*(sa*(sph*sps + cph*cps*sth) + ca*cps*cth),
-                                                                    v_norm_sq*(sa*(cps*sph - cph*sps*sth) - ca*cth*sps),
-                                                                                        v_norm_sq*(ca*sth - cph*sa*cth);
+    // R_J_I maps body to inertial; R_W_J maps wind force coordinates to body.
+    const Matrix3d force_basis = cim.aero.states.v_norm_sq * cim.R_J_I * cim.R_W_J;
+
+    // The orthonormal reduction retains the effective update and parameter norm
+    // of three identical coefficient blocks with equal gains and zero initialization.
+    const double basis_scale = std::sqrt(3.0);
+    cim.outer_loop_regressor << basis_scale * force_basis.col(0),
+                                basis_scale * force_basis.col(1),
+                                basis_scale * force_basis.col(2);
```

### Reproduce the regressor checks

Save this block as `check_qrbp.py` outside the repository and run `python check_qrbp.py /absolute/path/to/checkout`. The checkout needs its existing Eigen/JSON dependency files. An optional second argument selects another existing `src/acsl_flight/include/utils` dependency directory. The script extracts production functions and creates only temporary host fixtures beside itself; it does not edit the repository.

```python
from pathlib import Path
import re, subprocess, sys, json
root=Path(sys.argv[1]).resolve(); out=Path(__file__).resolve().parent
inc=root/'src/acsl_flight/include'; rel=Path('control/platforms/qrbp/control_algorithms/MRAC_OMEGA')
source=(root/'src/acsl_flight/src'/rel/'MRAC_OMEGA.cpp').read_text()
old=subprocess.check_output(['git','show','1237648:src/acsl_flight/src/'+str(rel)+'/MRAC_OMEGA.cpp'],cwd=root,text=True)
def fn(s,token):
 i=s.index(token);a=s.index('{',i);n=1;b=a+1
 while n:
  n+=(s[b]=='{')-(s[b]=='}');b+=1
 return s[i:b]
helper=(inc/'utils/flightstack_helpers/helper_functions.hpp').read_text()
helpers=''
for t in ['template<typename Scalar, int Rows, int Cols>\n    inline Eigen::Matrix<Scalar, Rows, Cols> jsonToScaledMatrix', 'template<typename T, int Rows, int Cols, std::size_t N>\n    inline void assignElementsToDxdt', 'template<typename T, int Rows, int Cols, std::size_t N>\n    inline void assignElementsToMembers', 'template <typename Scalar>\n    inline Eigen::Matrix<Scalar, 3, 3> aeroDCMQuadNED', 'template <typename Scalar>\n    inline Eigen::Matrix<Scalar, 3, 3> rotationMatrix321LocalToGlobal']:
 helpers+='\n'+fn(helper,t)
laws=(inc/'utils/adaptive_laws/adaptive_laws.hpp').read_text()
helpers+='\n'+fn(laws,'template <typename Der1, typename Der2, typename Der3, typename Der4>\ninline auto AdaptiveLawDeadZoneEMod')
loghelpers=(inc/'utils/flight_log/flight_log.hpp').read_text()
for name in ['appendEigenData','generateMatrixHeaders']:
 helpers+='\n'+fn(loghelpers,'template <typename Derived>\ninline void blackbox::'+name).replace('blackbox::','')
aero=(inc/'control/platforms/qrbp/aerodynamics/aero_qrbp.hpp').read_text()
members=(inc/rel/'MRAC_OMEGA_members.hpp').read_text()
members=re.sub(r'#include "(?:qrbp|aero_qrbp)\.hpp"[^\n]*','',members)
members='namespace _qrbp_ {\n'+'\n'.join(fn(aero,'struct '+n)+';' for n in ['AeroStates','AeroCoeff','AeroDynamicMembers'])+'\n}\n'+members
oldbasis=fn(old,'void mrac_omega::compute_outer_loop_regressor()')
oldbasis=oldbasis[oldbasis.index('{'):].replace('cim.outer_loop_regressor <<','Matrix<double,27,1> result; result <<')
oldbasis=oldbasis[:-1]+'return result;}'
oldbasis='Matrix<double,27,1> oldBasis(const controller_internal_members& cim)'+oldbasis
methods='\n'.join(fn(source,'void mrac_omega::'+n).replace('mrac_omega::','Harness::') for n in ['read_params','assign_from_rk4','model','compute_outer_loop_regressor','compute_innner_loop_regressor','compute_translational_control_in_I'])
logger=(root/'src/acsl_flight/src'/rel/'MRAC_OMEGA_logger.cpp').read_text()
for name in ['logInitHeaders','logLogData']:
 f=fn(logger,'void mrac_omega_logger::'+name).replace('void mrac_omega_logger::','std::string Log::').replace('BOOST_LOG(logger_logdata) << oss.str();','return oss.str();')
 methods+='\n'+f
(out/'boost').mkdir(exist_ok=True)
(out/'boost/array.hpp').write_text('#pragma once\n#include <array>\nnamespace boost {template<class T,std::size_t N>using array=std::array<T,N>;}\n')
nsi=int(re.search(r'#define NSI (\d+)',(inc/rel/'MRAC_OMEGA.hpp').read_text()).group(1))
code=r'''
#define EIGEN_RUNTIME_NO_MALLOC
#define EIGEN_INITIALIZE_MATRICES_BY_ZERO
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <nlohmann/json.hpp>
#include <boost/array.hpp>
#include <fstream>
#include <sstream>
#include <iostream>
#include <random>
#include <string>
#include <chrono>
#include <limits>
#include "projection_operator.hpp"
#include "deadzone_opertator.hpp"
using namespace Eigen;
using namespace _deadzone_operator_;
namespace _config_param_ {constexpr bool USE_PROJECTION_OPERATOR=true;}
template<class T,std::size_t N>using rk4_array=boost::array<T,N>;
'''+helpers+'\n'+members+'\nusing namespace _qrbp_::_mrac_omega_;\n'+f'constexpr size_t NSI={nsi};\n'+r'''
const double MASS=1.68817748,G=9.81;const Vector3d e3_basis(0,0,1);
struct Harness {
 controller_internal_paramters cip{};controller_internal_members cim{};controller_integrated_state_members csm{};
 rk4_array<double,NSI> y{},dy{};
 void read_params(const std::string&);void assign_from_rk4();void model(const rk4_array<double,NSI>&,rk4_array<double,NSI>&,double);
 void compute_outer_loop_regressor();void compute_innner_loop_regressor();void compute_translational_control_in_I();
};
struct Log {controller_internal_members* CIM;controller_integrated_state_members* CSM;
 Matrix<float,8,1> control=Matrix<float,8,1>::Zero();Matrix<float,8,1>* cntrl_input=&control;
 std::string logInitHeaders();std::string logLogData();};
'''+oldbasis+'\n'+methods+r'''
int checks=0,active=0;double worst=0;
void check(bool value,const char* msg){++checks;if(!value)throw std::runtime_error(msg);}
template<class A,class B>void close(const A& a,const B& b,const char* msg,double tol=2e-11){double d=(a-b).norm();worst=std::max(worst,d);check(d<=tol*(1+a.norm()+b.norm()),msg);}
int main(int argc,char**argv){
 if(argc!=2)return 2;
 Harness h;h.read_params(argv[1]);
 check(h.cip.Gamma_Theta_tran.rows()==12&&h.cip.Gamma_Theta_rot.rows()==12,"gain dimensions");
 close(h.cip.Gamma_Theta_tran,0.01*Matrix<double,12,12>::Identity(),"trans gain unchanged");
 close(h.cip.Gamma_Theta_rot,0.01*Matrix<double,12,12>::Identity(),"rot gain unchanged");
 static_assert(NSI==148);static_assert(decltype(h.csm.Theta_hat_tran)::RowsAtCompileTime==12);
 Matrix<double,30,12> U=Matrix<double,30,12>::Zero();U.topLeftCorner<3,3>().setIdentity();
 for(int k=0;k<3;++k)U.block<9,9>(3+9*k,3)=Matrix<double,9,9>::Identity()/std::sqrt(3.0);
 close(U.transpose()*U,Matrix<double,12,12>::Identity(),"orthonormal reduction");
 std::mt19937_64 gen(20261210);std::uniform_real_distribution<double>d(-1,1);
 Eigen::internal::set_is_malloc_allowed(false);
 for(int n=0;n<4000;++n){
  h.cim.eta_rot<<3.14*d(gen),1.7*d(gen),10*d(gen);
  if(n<3)h.cim.eta_rot(1)=(n-1)*std::acos(-1.)/2;
  h.cim.R_J_I=rotationMatrix321LocalToGlobal(h.cim.eta_rot(0),h.cim.eta_rot(1),h.cim.eta_rot(2));
  h.cim.aero.states.alpha=3.14*d(gen);h.cim.aero.states.beta=1.57*d(gen);h.cim.aero.states.v_norm_sq=n==0?0:100*std::abs(d(gen));
  h.cim.R_W_J=aeroDCMQuadNED(h.cim.aero.states.alpha,h.cim.aero.states.beta);
  h.compute_outer_loop_regressor();Matrix<double,27,1> old=oldBasis(h.cim);
  close(old.head<9>(),old.segment<9>(9),"duplicate block two");close(old.head<9>(),old.tail<9>(),"duplicate block three");
  close(h.cim.outer_loop_regressor.head<3>()/std::sqrt(3.),old.head<3>(),"drag preserved");
  close(h.cim.outer_loop_regressor.tail<3>()/std::sqrt(3.),old.segment<3>(6),"lift preserved");
  Vector3d defect=h.cim.aero.states.v_norm_sq*std::sin(h.cim.aero.states.alpha)*(std::cos(h.cim.aero.states.beta)-std::sin(h.cim.aero.states.beta))*h.cim.R_J_I.col(0);
  close(old.segment<3>(3)-h.cim.outer_loop_regressor.segment<3>(3)/std::sqrt(3.),defect,"side basis correction");
  Vector3d a(d(gen),d(gen),d(gen));Matrix<double,9,3> ideal;
  for(int k=0;k<3;++k)ideal.block<3,3>(3*k,0)=a(k)/std::sqrt(3.)*Matrix3d::Identity();
  close(ideal.transpose()*h.cim.outer_loop_regressor,h.cim.aero.states.v_norm_sq*h.cim.R_J_I*h.cim.R_W_J*a,"physical matching all attitudes");
  Matrix<double,12,3> th=Matrix<double,12,3>::Random();th*=((n%2==0)?.20:.1)/th.norm();
  Matrix<double,30,3> oldth=U*th;Matrix<double,12,1> phi;phi<<Vector3d(d(gen),d(gen),d(gen)),h.cim.outer_loop_regressor;
  Matrix<double,30,1> oldphi=U*phi;RowVector3d s(d(gen),d(gen),d(gen));
  Matrix<double,12,12> gam=.01*Matrix<double,12,12>::Identity();Matrix<double,30,30> oldgam=.01*Matrix<double,30,30>::Identity();
  double dz=(n%3)/2.;
  Matrix<double,12,3> upd=AdaptiveLawDeadZoneEMod(-gam,dz,-phi,s,.5,th);
  Matrix<double,30,3> oldupd=AdaptiveLawDeadZoneEMod(-oldgam,dz,-oldphi,s,.5,oldth);
  close(oldupd,U*upd,"gradient and leakage reduction");
  const auto pn=_projection_operator_::_ball_::projectionMatrix(th,upd,.0225,.04);
  const auto po=_projection_operator_::_ball_::projectionMatrix(oldth,oldupd,.0225,.04);
  active+=pn.projection_operator_activated;
  check(pn.projection_operator_activated==po.projection_operator_activated,"projection flag reduction");
  close(po.projected_matrix,U*pn.projected_matrix,"projected update reduction");
  close(oldth.transpose()*oldphi,th.transpose()*phi,"force reduction");
  close(oldth+.01*po.projected_matrix,U*(th+.01*pn.projected_matrix),"100 Hz held-step reduction");
 }
 check(active>0,"projection active cases exercised");
 h.cim.eta_rot.setZero();h.cim.R_J_I.setIdentity();h.cim.aero.states.alpha=.3;h.cim.aero.states.beta=0;h.cim.aero.states.v_norm_sq=1;
 h.cim.R_W_J=aeroDCMQuadNED(.3,0.);h.compute_outer_loop_regressor();
 check(std::abs(oldBasis(h.cim)(3)-std::sin(.3))<1e-14,"reproduced old side defect");
 check(h.cim.outer_loop_regressor(3)==0,"corrected zero side x");
 for(auto f:{&h.cim.filter_roll_d,&h.cim.filter_pitch_d,&h.cim.filter_omega_x_d,&h.cim.filter_omega_y_d,&h.cim.filter_omega_z_d}){
  Matrix2d A;A<<0,1,-4,-3;Vector2d B(0,4);RowVector2d C(0,1);f->setMatrices(A,B,C);
 }
 for(size_t k=0;k<NSI;++k)h.y[k]=k+.25;
 h.assign_from_rk4();check(h.csm.Theta_hat_tran(0,0)==49.25&&h.csm.Theta_hat_tran(11,2)==84.25,"new theta packing");
 check(h.csm.e_rot_omega_ref_I(0)==85.25&&h.csm.Theta_hat_rot(11,2)==147.25,"tail packing");
 h.cim.e_tran_pos.setConstant(1);h.cim.e_tran_pos_ref.setConstant(2);h.cim.x_tran_ref_dot.setConstant(3);
 h.cim.K_hat_x_tran_dot.setConstant(4);h.cim.K_hat_r_tran_dot.setConstant(5);h.cim.Theta_hat_tran_dot.setConstant(6);
 h.cim.e_rot_omega_ref.setConstant(7);h.cim.e_rot_eta.setConstant(8);h.cim.omega_rot_ref_dot.setConstant(9);
 h.cim.K_hat_x_rot_dot.setConstant(10);h.cim.K_hat_r_rot_dot.setConstant(11);h.cim.Theta_hat_rot_dot.setConstant(12);
 h.dy.fill(std::numeric_limits<double>::quiet_NaN());h.model(h.y,h.dy,0);
 for(double v:h.dy)check(std::isfinite(v),"all derivative slots assigned");
 check(h.dy[49]==6&&h.dy[84]==6&&h.dy[85]==7&&h.dy[147]==12,"derivative block endpoints");
 h.y.fill(0.);h.assign_from_rk4();h.cim.PACK_PLACEHOLDER;
 Eigen::internal::set_is_malloc_allowed(true);
 Log log{&h.cim,&h.csm};std::string headers=log.logInitHeaders(),data=log.logLogData();
 check(std::count(headers.begin(),headers.end(),',')==std::count(data.begin(),data.end(),','),"CSV columns match");
 int count=0;size_t pos=0;while((pos=headers.find("Theta_hat_translational index-(",pos))!=std::string::npos){++count;pos+=24;}
 check(count==36,"36 reduced translational theta columns");
 std::cout<<"PASS "<<checks<<" checks; "<<active<<" active projection cases; max absolute comparison residual "<<worst<<"; CSV fields "<<std::count(headers.begin(),headers.end(),',')<<"\n";
}
'''
# Execute the actual translational method with its production reduced state and gains.
code=code.replace('h.cim.PACK_PLACEHOLDER;', '''h.cip.P_tran.setIdentity();h.cip.B_tran.setZero();h.cip.B_tran.bottomRows<3>().setIdentity();
 h.cip.A_ref_tran.setZero();h.cip.A_ref_tran.topRightCorner<3,3>().setIdentity();h.cip.A_ref_tran.bottomLeftCorner<3,3>()=-h.cip.Kp_refmod_tran;h.cip.A_ref_tran.bottomRightCorner<3,3>()=-h.cip.Kd_refmod_tran;
 h.cip.B_ref_tran.setZero();h.cip.B_ref_tran.bottomRows<3>()=Matrix3d::Identity()/MASS;
 h.cim.x_tran<<.1,-.2,.3,.05,-.04,.02;h.compute_translational_control_in_I();
 check(h.cim.mu_tran_I.allFinite()&&h.cim.Theta_hat_tran_dot.allFinite(),"production force and derivative finite");
 Matrix<double,12,3> expected=h.cip.Gamma_Theta_tran*h.cim.dead_zone_value_translational*h.cim.augmented_outer_loop_regressor*(h.cim.e_tran.transpose()*h.cip.P_tran*h.cip.B_tran);
 close(h.cim.Theta_hat_tran_dot,expected,"production positive Theta gradient");''')
(out/'qrbp_test.cpp').write_text(code)
deps=Path(sys.argv[2]).resolve() if len(sys.argv)>2 else inc/'utils'
cmd=['g++','-std=c++17','-O1','-g0','-Wall','-Wextra','-Werror','-pedantic','-fsanitize=undefined','-fno-sanitize-recover=all','-isystem',str(deps/'eigen'),'-isystem',str(deps/'json/single_include'),'-I'+str(out),'-I'+str(inc/'utils/flightstack_helpers'),'-I'+str(inc/'utils/adaptive_laws/operators'),str(out/'qrbp_test.cpp'),'-o',str(out/'qrbp_test')]
subprocess.run(cmd,check=True)
subprocess.run([str(out/'qrbp_test'),str(root/'src/acsl_flight/params/control_algorithms/qrbp/MRAC_OMEGA/gains_MRAC_OMEGA.json')],check=True)
```

### Reproduce the non-pitch counterexamples

This is the historical pre-fix reproduction: use a separate checkout at `d3e9451`. Its WNG-005 assertion deliberately expects the defect, so it is not a passing regression test for the corrected tree. Save this block as `check_other_issues.py` outside the repository and run `python check_other_issues.py /absolute/path/to/checkout`. The checkout needs its existing Eigen/JSON dependency files. An optional second argument selects another existing `src/acsl_flight/include/utils` dependency directory. The script extracts production functions and creates only temporary host fixtures beside itself; it does not edit the repository.

```python
from pathlib import Path
import re,subprocess,sys
root=Path(sys.argv[1]).resolve();out=Path(__file__).resolve().parent;inc=root/'src/acsl_flight/include'
def fn(s,token):
 i=s.index(token);a=s.index('{',i);n=1;b=a+1
 while n:n+=(s[b]=='{')-(s[b]=='}');b+=1
 return s[i:b]
aero=(inc/'control/platforms/qrbp/aerodynamics/aero_qrbp.hpp').read_text();vehicle=(inc/'control/platforms/qrbp/qrbp.hpp').read_text()
const='\n'.join(re.search('inline constexpr double '+n+r'\s*=[^;]+;',vehicle).group() for n in ['PI','DEG2RAD','RAD2DEG'])
func='\n'.join(fn(aero,'inline double '+n) for n in ['compute_cl','compute_cd','compute_cm'])
code=r'''
#define EIGEN_RUNTIME_NO_MALLOC
#include <Eigen/Dense>
#include <iostream>
#include <iomanip>
#include <cmath>
#include "projection_operator.hpp"
'''+const+'\n'+func+r'''
template<int N>void project(const Eigen::Matrix<double,N,N>& g,int i,int j){
 Eigen::Matrix<double,N,3>x=Eigen::Matrix<double,N,3>::Zero();x(i,0)=.12;x(j,0)=.12;
 Eigen::Matrix<double,N,3>star=g.llt().solve(x);star*=.149/star.norm();
 auto projected=_projection_operator_::_ball_::projectionMatrix(x,x,.0225,.04);
 double extra=((x-star).cwiseProduct(g.llt().solve(projected.projected_matrix-x))).sum();
 if(extra<=0)throw std::runtime_error("counterexample did not reproduce");
 std::cout<<"N="<<N<<" weighted projection contribution "<<extra<<"\n";
}
int main(){
 std::cout<<std::setprecision(14);
 Eigen::internal::set_is_malloc_allowed(false);
 Eigen::Matrix<double,6,6>gx=Eigen::Matrix<double,6,6>::Zero();gx.diagonal()<<.5,1.,.625,.25,.4,.15;project<6>(gx,1,5);
 Eigen::Matrix3d gr=Eigen::Matrix3d::Zero();gr.diagonal()<<.01,.012,.001;project<3>(gr,1,2);
 Eigen::Matrix<double,12,3>x=Eigen::Matrix<double,12,3>::Zero(),y=x;x(0,0)=.24;y(0,0)=12.25;
 auto p=_projection_operator_::_ball_::projectionMatrix(x,y,.0225,.04);double next=(x+.01*p.projected_matrix).norm();
 if(next<=.25)throw std::runtime_error("sampled overshoot did not reproduce");
 std::cout<<"Sampled parameter norm "<<next<<"\n";
 double pi=std::acos(-1.);
 for(double a:{PI-1e-6,pi-1e-5,pi,-pi+1e-5,-pi}){
  std::cout<<"alpha="<<a<<" Cd="<<compute_cd(a)<<" Cl="<<compute_cl(a)<<" Cm="<<compute_cm(a)<<"\n";
 }
 const double attack=std::atan2(.0001,-10.);
 if(attack<=PI||compute_cd(attack)!=0.||compute_cm(attack)!=0.)throw std::runtime_error("airflow endpoint failure did not reproduce");
 std::cout<<"PASS: actual coefficient functions return zero for reachable near-reversed flow.\n";
}
'''
(out/'other_issues.cpp').write_text(code)
deps=Path(sys.argv[2]).resolve() if len(sys.argv)>2 else inc/'utils'
subprocess.run(['g++','-std=c++17','-O1','-Wall','-Wextra','-Werror','-pedantic','-fsanitize=undefined','-fno-sanitize-recover=all','-isystem',str(deps/'eigen'),'-I'+str(inc/'utils/adaptive_laws/operators'),str(out/'other_issues.cpp'),'-o',str(out/'other_issues')],check=True)
subprocess.run([str(out/'other_issues')],check=True)
```


## WNG-005 authorized implementation and comments for Giri

**Authorization and status:** Implemented locally on dev, December 10, 2026 (America/New_York). After the precise-pi/endpoint proposal, Dr. L'Afflitto replied: “Ok. But make sure that this and all other edits are duly commented for Giri's review”. Individual message times are not supplied. This supersedes the initial unapplied WNG-005 disposition above. Other reported issues still require joint decisions, and the original audit register rows/statuses remain intact.

**Implementation:** `qrbp.hpp` now uses `PI = 3.14159265358979323846`, which rounds to the double-precision pi value. In `aero_qrbp.hpp`, all three coefficient evaluators identify the exact +pi endpoint with -pi before selecting a fitted interval. `atan2` returns angles in the closed interval $[-\pi,\pi]$; the existing tables partition $[-\pi,\pi)$. The mapping reconciles these conventions without clipping nearby angles. Every empirical coefficient and interval breakpoint in degrees is preserved.

This change addresses an airflow-domain defect and introduces no vehicle-attitude restriction. All four QRBP controllers receive the shared coefficient correction. Their distinct use of aerodynamic inversion remains as described in the diagnosis. No observer-specific regressor, attitude law, numerical gain or integration rate is changed in this follow-up.

**Comments for review:** All six production/configuration files in the cumulative increment were checked. Comments at the pi constant identify its shared geometry/conversion uses. Each aerodynamic evaluator explains its radians/endpoints convention. The MRAC source and declarations explain wind/body/inertial mappings, drag/side-force/lift order, the sqrt(3) normalization and its equal-gain/zero-initialization conditions, twelve-row estimates/gains, and the 148-state buffer. JSON `_comment` fields describe both Theta arrays without changing their values. Audit IDs and implementation history remain in these documents rather than source comments. These conventions also apply to subsequent changes.

**Shared-constant effects:** The 70-degree mode-switch angle increases by $3.60319515861907\times10^{-5}$ rad relative to the truncated constant. The 90-degree angle increases by $4.63267948964674\times10^{-5}$ rad. The exact signed-permutation frame matrices are unchanged; the pitch quaternion now agrees with them to floating-point precision. Degree/radian conversions and airfoil polynomial arguments consistently use the precise constant. This small numerical change is part of the approved shared-constant correction, not gain retuning.

**Model qualification:** The existing lift fit has one-sided values approximately -0.076 and +0.076 at opposite ends of the airflow interval. Canonicalizing the endpoint makes its two representations agree, but does not remove that 0.152 one-sided jump. Smoothing or refitting the empirical model remains a separate decision. Drag is still bounded below by the existing 0.004705434 rule; the near-reversed-flow moment coefficient is -0.3.

**Verification:** The new C++17 harness passed **600,235 checks** over **200,065 angle samples**, with **zero coefficient-table fallbacks**. It covers a uniform full-domain sweep, every table breakpoint and its adjacent representable values, both previously excluded bands, exact endpoints and signed-zero `atan2` cases. Eight actual wing-state/coefficient/force cases exercise reversed flow with both signs of small forward velocity and with pitch rate. The pre-fix functions reproduce zero drag/moment for $\operatorname{atan2}(0.0001,-10)$; the corrected functions return 0.004705434 and -0.3. Shared 70-degree switching, quaternion normalization, 90-degree quaternion/DCM agreement and inverse rotations also pass. The harness uses the actual aerodynamic header with a minimal dependency header containing the exact production constants/geometry, and the production wind-to-body DCM helper. It compiles with `-Wall -Wextra -Werror -pedantic`, undefined-behavior sanitization and runtime Eigen allocation disabled.

The three MRAC C++ files have identical non-comment tokens to `d3e9451`; the JSON data are identical after excluding the new descriptions. A token comparison of the two aerodynamic/platform files permits only the pi replacement and three endpoint mappings, confirming that fitted coefficients are unchanged. The previously compiled regressor harness was rerun with the annotated gain file and again passed all **44,162 checks**, including 654 active projection cases and 259 CSV fields. No production ROS/PX4 build, SIL, HIL or flight test was run; ROS/colcon remain unavailable in this environment.

**Runtime cost and review:** The endpoint convention adds one equality comparison per coefficient call, plus a sign assignment only at +pi; no allocation, inversion, normalization loop or new runtime validator is introduced. Giri should review the shared conversion effects and retained lift discontinuity, run `colcon build --packages-select acsl_flight`, then compare the QRBP aerodynamic logs in relevant SIL transition/reversed-flow cases. Source comments explain the implementation; this finding supplies the rationale, authorization and verification limits.

### Implemented follow-up diff relative to d3e9451

The zero-context display includes WNG-005 and the comment additions to the earlier regressor patch, with trailing whitespace omitted. Use the updated bundle/patch for application.

```diff
diff --git a/src/acsl_flight/include/control/platforms/qrbp/aerodynamics/aero_qrbp.hpp b/src/acsl_flight/include/control/platforms/qrbp/aerodynamics/aero_qrbp.hpp
index 716382f..5bef624 100644
--- a/src/acsl_flight/include/control/platforms/qrbp/aerodynamics/aero_qrbp.hpp
+++ b/src/acsl_flight/include/control/platforms/qrbp/aerodynamics/aero_qrbp.hpp
@@ -128,0 +129,4 @@ inline double compute_cl(double angle)
+    // atan2 supplies radians in [-pi, pi]; the fitted intervals use [-pi, pi).
+    // Identify the equivalent endpoint without clipping or smoothing the lift fit.
+    if (angle == PI) angle = -PI;
+
@@ -163,0 +168,4 @@ inline double compute_cd(double angle)
+    // Map the equivalent +pi endpoint into the half-open fitted interval [-pi, pi).
+    // This keeps reversed airflow inside the fit and its minimum-drag rule.
+    if (angle == PI) angle = -PI;
+
@@ -190,0 +199,4 @@ inline double compute_cm(double angle)
+    // Use the same [-pi, pi) airflow convention as the lift and drag coefficients.
+    // The endpoint mapping leaves the empirical moment polynomials unchanged.
+    if (angle == PI) angle = -PI;
+
diff --git a/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.hpp b/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.hpp
index c6830ed..9b2fd52 100644
--- a/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.hpp
+++ b/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.hpp
@@ -66 +66,2 @@ using namespace _adaptive_laws_;
-// Define the number of states in the boost array for integration
+// Packed states: 10 filters + 39 translational reference/integral/K states + 36 force coefficients
+//              + 27 rotational reference/integral/K states + 36 moment coefficients.
diff --git a/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA_members.hpp b/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA_members.hpp
index 4d3c6f6..7b8fdff 100644
--- a/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA_members.hpp
+++ b/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA_members.hpp
@@ -81,0 +82 @@ struct controller_internal_paramters
+    // Row gain for three baseline-force entries and nine normalized aerodynamic entries.
@@ -186 +187,2 @@ struct controller_integrated_state_members
-    // Translational Adaptive gains for Theta
+    // Direct force gains: rows 0-2 multiply the baseline force; rows 3-11 multiply
+    // the sqrt(3)-scaled drag, side-force and lift columns. Columns are inertial outputs.
@@ -253 +255 @@ struct controller_internal_members
-    // Translational Adaptive gains for Theta for integration
+    // Derivative in the same normalized row coordinates as Theta_hat_tran.
diff --git a/src/acsl_flight/include/control/platforms/qrbp/qrbp.hpp b/src/acsl_flight/include/control/platforms/qrbp/qrbp.hpp
index ce4d0ae..0ce6ee7 100644
--- a/src/acsl_flight/include/control/platforms/qrbp/qrbp.hpp
+++ b/src/acsl_flight/include/control/platforms/qrbp/qrbp.hpp
@@ -119 +119,2 @@ namespace _qrbp_{
-    inline constexpr double PI = 3.1415;
+    // Use the double-precision pi value for atan2 endpoints and degree-based geometry.
+    inline constexpr double PI = 3.14159265358979323846;
@@ -120,0 +122 @@ namespace _qrbp_{
+    // Airfoil fits, the mode-switch angle and frame rotations share these conversions.
diff --git a/src/acsl_flight/params/control_algorithms/qrbp/MRAC_OMEGA/gains_MRAC_OMEGA.json b/src/acsl_flight/params/control_algorithms/qrbp/MRAC_OMEGA/gains_MRAC_OMEGA.json
index a450901..b137625 100644
--- a/src/acsl_flight/params/control_algorithms/qrbp/MRAC_OMEGA/gains_MRAC_OMEGA.json
+++ b/src/acsl_flight/params/control_algorithms/qrbp/MRAC_OMEGA/gains_MRAC_OMEGA.json
@@ -70,0 +71 @@
+        "_comment": "12x12 row gain: 3 baseline-force entries followed by 9 sqrt(3)-normalized drag/side-force/lift entries. With equal scalar gains and zero initialization, this normalization preserves aggregate adaptation and the parameter norm of three identical aerodynamic blocks.",
@@ -156,0 +158 @@
+        "_comment": "12x12 row gain matching the 3 baseline-torque entries and 9 gyro/aerodynamic functions. Every matrix entry is consumed by the rotational parameter reader.",
diff --git a/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp b/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp
index f1f8644..7f704ef 100644
--- a/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp
+++ b/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp
@@ -90,0 +91 @@ void mrac_omega::read_params(const std::string& jsonFile) {
+	// Twelve rows match the baseline-force triplet and normalized aerodynamic basis.
@@ -101,0 +103 @@ void mrac_omega::read_params(const std::string& jsonFile) {
+	// Three baseline-torque entries plus nine gyro/aerodynamic functions.
@@ -313,0 +316 @@ void mrac_omega::compute_outer_loop_regressor()
+    // Stack columns in drag/side-force/lift order; the learned gains supply force scaling.
```

### Reproduce the WNG-005 regression checks

Save the following as `check_wng005.py` outside the repository and run `python check_wng005.py /absolute/path/to/patched/checkout`. The existing Eigen dependency must be present. An optional second argument selects another existing `src/acsl_flight/include/utils` dependency directory. The script uses `git show d3e9451` only for the historical comparison and creates temporary host fixtures beside itself. The updated bundle includes that commit. It does not modify the repository.

```python
from pathlib import Path
import re,subprocess,sys
root=Path(sys.argv[1]).resolve();out=Path(__file__).resolve().parent/'wng005_validation';out.mkdir(exist_ok=True)
inc=root/'src/acsl_flight/include';vehicle=inc/'control/platforms/qrbp/qrbp.hpp';aero=inc/'control/platforms/qrbp/aerodynamics/aero_qrbp.hpp'
v=vehicle.read_text();a=aero.read_text()
def constants(s):
 start=s.index('inline constexpr double G =');end=s.index('// Roll Rate Filter',start)
 return s[start:end]
old_v=subprocess.check_output(['git','show','d3e9451:'+str(vehicle.relative_to(root))],cwd=root,text=True)
old_a=subprocess.check_output(['git','show','d3e9451:'+str(aero.relative_to(root))],cwd=root,text=True)
(out/'qrbp.hpp').write_text('#pragma once\n#include <Eigen/Dense>\n#include <Eigen/Geometry>\n#include <cmath>\nnamespace _qrbp_ {\n'+constants(v)+'\n}\n')
old_body=old_a[old_a.index('namespace _qrbp_'):old_a.index('#endif')].replace('_qrbp_','legacy')
probe_body=a[a.index('namespace _qrbp_'):a.index('#endif')].replace('_qrbp_','coverage')
assert probe_body.count('return 0.0; // Default return if no range matches')==3
probe_body=probe_body.replace('return 0.0; // Default return if no range matches','++fallbacks; return 0.0; // Count a table-domain miss in this host copy.')
helper=(inc/'utils/flightstack_helpers/helper_functions.hpp').read_text()
def fn(s,token):
 i=s.index(token);start=s.index('{',i);end=start+1;depth=1
 while depth:depth+=(s[end]=='{')-(s[end]=='}');end+=1
 return s[i:end]
dcm=fn(helper,'template <typename Scalar>\n    inline Eigen::Matrix<Scalar, 3, 3> aeroDCMQuadNED')
# Exercise all coefficient-table breakpoints and immediate representable neighbors.
degrees=sorted({float(m.group(1).replace(' ','')) for m in re.finditer(r'(-?\s*\d+(?:\.\d+)?)\s*\*\s*DEG2RAD',a)})
code=r'''
#define EIGEN_RUNTIME_NO_MALLOC
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <iostream>
#include <iomanip>
#include <cmath>
#include <limits>
#include <stdexcept>
#include "aero_qrbp.hpp"
'''+dcm+'\nnamespace legacy {\n'+constants(old_v)+'\n}\n'+old_body+'\nnamespace coverage {int fallbacks=0;\n'+constants(v)+'\n}\n'+probe_body+r'''
int checks=0,angles=0;
void check(bool ok,const char* label){++checks;if(!ok)throw std::runtime_error(label);}
void angle(double a){
 using namespace _qrbp_;
 if(a < -PI || a > PI)return;
 const double cl=compute_cl(a),cd=compute_cd(a),cm=compute_cm(a);
 check(std::isfinite(cl)&&std::isfinite(cd)&&std::isfinite(cm),"finite coefficients");
 check(cd>=.004705434,"minimum drag over the complete domain");
 check(cl==coverage::compute_cl(a)&&cd==coverage::compute_cd(a)&&cm==coverage::compute_cm(a),"instrumented values agree");
 ++angles;
}
int main(){
 using namespace _qrbp_;using Eigen::Matrix3d;using Eigen::Vector3d;
 std::cout<<std::setprecision(15);
 Eigen::internal::set_is_malloc_allowed(false);
 check(PI==std::acos(-1.),"full precision endpoint");
 check(180*DEG2RAD==PI,"degree interval endpoint");
 for(int n=0;n<=200000;++n)angle(-PI+2*PI*(double(n)/200000.));
 for(double deg:BOUNDARIES){const double a=deg*DEG2RAD;angle(a);angle(std::nextafter(a,-std::numeric_limits<double>::infinity()));angle(std::nextafter(a,std::numeric_limits<double>::infinity()));}
 for(double x:{-PI,PI,legacy::PI,legacy::PI+1e-6,-legacy::PI,-legacy::PI-1e-6}){angle(x);angle(std::nextafter(x,0.));}
 check(coverage::fallbacks==0,"no coefficient table fallback in the atan2 domain");
 check(compute_cl(PI)==compute_cl(-PI)&&compute_cd(PI)==compute_cd(-PI)&&compute_cm(PI)==compute_cm(-PI),"equivalent endpoints");
 check(std::abs((compute_cl(std::nextafter(PI,0.))-compute_cl(std::nextafter(-PI,0.)))-.152)<1e-10,"existing fitted lift jump retained");
 for(double u:{0.,-0.,.0001,-.0001})for(double wy:{0.,.02}){
  auto states=computeAeroStatesNACA0012Quad(u,0.,10.,0.,wy,0.);
  auto c=compute_aero_coefficients(states);
  check(c.Cd_up>=.004705434&&c.Cd_lw>=.004705434,"wing pipeline drag coverage");
  check(c.Cm_up==-.3&&c.Cm_lw==-.3,"wing pipeline moment coverage");
  auto forces=compute_aero_forces_moments(states,c,Matrix3d::Identity(),aeroDCMQuadNED(states.alpha,states.beta));
  check(forces.F_aero.x()>0&&forces.outer_loop_dynamic_inv.allFinite()&&forces.M_aero.allFinite(),"nonzero drag reaches aerodynamic inversion");
 }
 const double failed=std::atan2(.0001,-10.);
 check(legacy::compute_cd(failed)==0&&legacy::compute_cm(failed)==0,"base defect reproduced");
 check(compute_cd(failed)>=.004705434&&compute_cm(failed)==-.3,"base defect corrected");
 for(double u:{0.,-0.}){
  const double endpoint=std::atan2(u,-10.);check(compute_cd(endpoint)>=.004705434&&compute_cm(endpoint)==-.3,"signed zero atan2 endpoint");
 }
 check(std::abs(AoS-70*std::acos(-1.)/180)<1e-15,"70 degree mode angle");
 check(std::abs(PIHALF-std::acos(-1.)/2)<1e-15,"half pi");
 check(std::abs(PITCH_90.norm()-1)<1e-15,"unit pitch quaternion");
 check((PITCH_90.toRotationMatrix()-R_Jq_Jb).norm()<1e-15,"90 degree quaternion and frame matrix");
 check((PITCH_90_INV.toRotationMatrix()-R_Jb_Jq).norm()<1e-15,"inverse quaternion and frame matrix");
 check((R_Jq_Jb*R_Jb_Jq-Matrix3d::Identity()).norm()<1e-15,"frame inverse identity");
 check((PITCH_90*PITCH_90_INV).vec().norm()<1e-15,"quaternion inverse identity");
 std::cout<<"PASS "<<checks<<" checks, "<<angles<<" angle samples, "<<coverage::fallbacks<<" table fallbacks.\n";
 std::cout<<"Near reversed flow: Cd "<<legacy::compute_cd(failed)<<" -> "<<compute_cd(failed)<<", Cm "<<legacy::compute_cm(failed)<<" -> "<<compute_cm(failed)<<"\n";
 std::cout<<"Mode angle change [rad] "<<AoS-legacy::AoS<<"; 90-degree angle change [rad] "<<PIHALF-legacy::PIHALF<<"\n";
}
'''
code=code.replace('BOUNDARIES','{'+','.join(str(d) for d in degrees)+'}')
(out/'check.cpp').write_text(code)
deps=Path(sys.argv[2]).resolve() if len(sys.argv)>2 else inc/'utils'
subprocess.run(['g++','-std=c++17','-O1','-g0','-Wall','-Wextra','-Werror','-pedantic','-fsanitize=undefined','-fno-sanitize-recover=all','-isystem',str(deps/'eigen'),'-I'+str(out),'-I'+str(aero.parent),str(out/'check.cpp'),'-o',str(out/'check')],check=True)
subprocess.run([str(out/'check')],check=True)
```


## FS-028 QRBP completed-step parameter containment

**Severity:** High for a claim of guaranteed parameter containment. This is a numerical implementation defect, not evidence of an observed flight instability.

**Authorization and implementation:** On December 10, 2026 (America/New_York), Dr. L'Afflitto instructed: “Go ahead and implement FS-028 for QRBP MRAC_OMEGA. Make sure the changes are duly commented for Giri’s review and update the audit documentation.” Individual message times are not supplied. Implemented locally on dev, starting from `a950269`. This is a scoped extension of the completed CS-05 correction. The shared projection helper and other controllers are unchanged; the original audit register rows/statuses remain intact.

**Location:** `MRAC_OMEGA.cpp::init()` initializes six fixed metrics; `MRAC_OMEGA.cpp::run()` corrects the completed buffer after `rk54.do_step()`. `MRAC_OMEGA_members.hpp` declares the six fixed-size objects and describes the matrix sets. These are the only two production files changed in this follow-up.

**Problem and concrete case:** The continuous operator limits a derivative, whereas the held 0.01 s update can still cross the outer parameter ball. With one estimate entry 0.24 and its raw derivative 12.25, the current operator yields 1.500625; the candidate becomes 0.25500625, outside the configured radius 0.25. A tangential derivative can also escape after integration although its instantaneous outward component is zero. Re-evaluating or retaining the continuous operator alone does not enforce the completed-step bound.

**Implemented handling:** With projection enabled, compute the existing update, then project each completed matrix in the Gamma-inverse metric:

$$
Z_k=\widehat M_k+hD_k,\qquad h=0.01,
\qquad r_M=\sqrt{x_{\max,M}+\epsilon_M},
$$

$$
\widehat M_{k+1}
=\underset{\|X\|_F\le r_M}{\operatorname{argmin}}
\;\frac12\operatorname{tr}\!\left[(X-Z_k)^\top\Gamma_M^{-1}(X-Z_k)\right].
$$

Here $D_k$ includes the existing adaptive law, leakage, dead zone and continuous projection. The production `model()` uses held derivatives; the integration scheme and 100 Hz period are retained. A feasible candidate is unchanged. Each set is one ball for the entire matrix, not three independent column balls. The six existing outer radii are 0.25 and inner radii are 0.15; no gain or bound is retuned.

| Estimate | Shape | Row metric | Zero-based buffer slots |
|---|---|---|---|
| $\widehat K_{x,\mathrm{tran}}$ | 6 by 3 | `Gamma_x_tran` | 22–39 |
| $\widehat K_{r,\mathrm{tran}}$ | 3 by 3 | `Gamma_r_tran` | 40–48 |
| $\widehat\Theta_{\mathrm{tran}}$ | 12 by 3 | `Gamma_Theta_tran` | 49–84 |
| $\widehat K_{x,\mathrm{rot}}$ | 3 by 3 | `Gamma_x_rot` | 94–102 |
| $\widehat K_{r,\mathrm{rot}}$ | 3 by 3 | `Gamma_r_rot` | 103–111 |
| $\widehat\Theta_{\mathrm{rot}}$ | 12 by 3 | `Gamma_Theta_rot` | 112–147 |

The implementation maps these regions of `y` directly and skips the nine rotational integral/reference entries at 85–93. Prefix states 0–21 also retain their ordinary integrated updates. `assign_from_rk4()` reads the corrected estimates on the next tick. The buffer remains 148 states. The existing `USE_PROJECTION_OPERATOR` switch, currently true, controls both metric initialization and completed-step correction. When false, no projector is initialized or called and the legacy candidates are retained.

**Derivation and numerical implementation:** For an active constraint, stationarity gives

$$
\Gamma_M^{-1}(X-Z_k)+\lambda X=0,
\qquad X=(I+\lambda\Gamma_M)^{-1}Z_k,\qquad \lambda\ge0.
$$

The existing `_ball_::DiscreteProjection` evaluates this using an eigenbasis factored at initialization and a bounded scalar search. It retains a feasible endpoint and includes its existing inward roundoff margin for an active boundary. No new solver or runtime matrix inverse is introduced. Startup uses the helper's existing checks for finite valid radii and symmetric positive-definite gains; invalid settings are rejected before control begins. These checks are skipped when projection is disabled.

For any fixed $M^\star$ in the inner ball, the exact metric projection satisfies

$$
\|X-M^\star\|_{\Gamma_M^{-1},F}^2
\le \|Z_k-M^\star\|_{\Gamma_M^{-1},F}^2
-\|Z_k-X\|_{\Gamma_M^{-1},F}^2,
\qquad
\|E\|_{\Gamma^{-1},F}^2=\operatorname{tr}(E^\top\Gamma^{-1}E).
$$

The inner ball remains inside the numerically inset boundary. The implementation approximates the minimizer to floating-point precision; overflow/non-finite arithmetic is not covered by this statement. This comparison is against the same uncorrected candidate. It does not prove a decrease relative to the preceding tick, establish that the ideal gains lie inside the configured sets, or supply the full uncertain-inertia/cascade Lyapunov argument. FS-032 and continuous-projection WNG-003 remain separate. No vehicle-state or attitude constraint is introduced.

**Comments and logging for Giri:** Source comments explain the metric initialization, whole-matrix geometry, row dimensions, column-major buffer maps, skipped states and projection-call ordering. Existing activity flags become the OR of continuous and completed-step activation; `project()` is evaluated first so an already-true flag cannot suppress the correction. No CSV column is added. The existing logger still records current-tick `csm` estimates; the corrected buffer supplies the next tick, while the activity flag can report the completed update. The audit history and proof qualifications are recorded here rather than in code comments.

**Verification:** The dedicated extracted-production harness passed **576,190 checks with projection enabled** and **540,172 with it disabled**. It covers the recorded overshoot, tangential crossing, a candidate whose columns individually fit but whose whole-matrix norm exceeds the bound, 2,000 randomized sets of all six matrices with distinct bounds/full SPD gains (9,000 active matrices), and 10,000 repeated updates in each mode. It checks the weighted energy inequality, feasible-candidate byte preservation, flags, all 31 nonadaptive buffer entries, next-tick copies and the order of integration/projection/log calls. The largest normalized weighted-optimality residual was $5.39\times10^{-15}$. Invalid-metric startup checks exercise each of the six bindings and verify the disabled path skips them.

The harness compiles the actual parameter/member definitions, parameter reader, new startup block, `run()`, `model()`, buffer-copy helpers and shared projection implementation. Unchanged aerodynamic/control computations and the logging sink are stubbed; Boost storage is represented by `std::array` and its driver by the held-derivative step. It is an adapter/parameter test, not a full controller simulation or production Boost/ROS build. Both modes compile with `-Wall -Wextra -Werror -pedantic` and undefined-behavior sanitization. Eigen runtime allocation is disabled during all step checks. The earlier regressor harness was rebuilt against this tree and again passed **44,162 checks**, including 654 active projection cases and 259 CSV fields.

A source-token comparison confirms that removing the two added projection blocks restores the previous controller expressions exactly. Only the two authorized QRBP source files change; gains, shared helper, adaptive derivative laws, packing methods, filters, attitude law, actuator policy and integration rate are preserved. The code retains concise purpose/layout comments throughout.

**Runtime cost and remaining acceptance:** An inactive matrix needs its squared-norm check. An active matrix uses fixed-size Eigen products and at most 64 scalar-search iterations in the existing helper; at most six matrices are processed per tick. All factorizations occur at startup. There is no heap allocation, new runtime validator, abort or new dependency in the added control-loop path. Giri should review the mapped buffer layout and combined flag semantics, run `colcon build --packages-select acsl_flight`, check target timing at 100 Hz, and perform the relevant SIL/HIL/flight acceptance. Those production checks remain unperformed because ROS/colcon are unavailable here. No remote push or message to Giri was performed.

### Implemented FS-028 source diff relative to a950269

This zero-context display omits trailing whitespace. Use the cumulative handoff bundle/patch for application.

```diff
diff --git a/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA_members.hpp b/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA_members.hpp
index 7b8fdff..14cb87d 100644
--- a/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA_members.hpp
+++ b/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA_members.hpp
@@ -53,0 +54 @@ ________/\\\__________/\\\\\\\\\______/\\\\\\\\\\\\\____/\\\\\\\\\\\\\___
+#include "projection_operator.hpp"           // Completed-step parameter projection
@@ -141 +142 @@ struct controller_internal_paramters
-    // Ellipsoid projection operator
+    // Whole-matrix balls: inner radius sqrt(x_max), outer radius sqrt(x_max + epsilon).
@@ -158,0 +160,9 @@ struct controller_internal_paramters
+
+    // Cached Gamma-inverse metrics for completed steps, with one Frobenius ball per matrix.
+    // Template dimensions count parameter rows; each estimate has three output columns.
+    _projection_operator_::_ball_::DiscreteProjection<6> discrete_projection_x_tran;
+    _projection_operator_::_ball_::DiscreteProjection<3> discrete_projection_r_tran;
+    _projection_operator_::_ball_::DiscreteProjection<12> discrete_projection_Theta_tran;
+    _projection_operator_::_ball_::DiscreteProjection<3> discrete_projection_x_rot;
+    _projection_operator_::_ball_::DiscreteProjection<3> discrete_projection_r_rot;
+    _projection_operator_::_ball_::DiscreteProjection<12> discrete_projection_Theta_rot;
diff --git a/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp b/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp
index 7f704ef..ceaa62b 100644
--- a/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp
+++ b/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp
@@ -148,0 +149,18 @@ void mrac_omega::init() {
+	// Factor each fixed adaptive metric before control starts. The completed-step
+	// correction uses the same whole-matrix ball and switch as derivative projection.
+	if constexpr (_config_param_::USE_PROJECTION_OPERATOR)
+	{
+		cip.discrete_projection_x_tran.initialize(cip.Gamma_x_tran,
+			cip.projection_x_max_x_translational, cip.projection_epsilon_x_translational);
+		cip.discrete_projection_r_tran.initialize(cip.Gamma_r_tran,
+			cip.projection_x_max_r_translational, cip.projection_epsilon_r_translational);
+		cip.discrete_projection_Theta_tran.initialize(cip.Gamma_Theta_tran,
+			cip.projection_x_max_Theta_translational, cip.projection_epsilon_Theta_translational);
+		cip.discrete_projection_x_rot.initialize(cip.Gamma_x_rot,
+			cip.projection_x_max_x_rotational, cip.projection_epsilon_x_rotational);
+		cip.discrete_projection_r_rot.initialize(cip.Gamma_r_rot,
+			cip.projection_x_max_r_rotational, cip.projection_epsilon_r_rotational);
+		cip.discrete_projection_Theta_rot.initialize(cip.Gamma_Theta_rot,
+			cip.projection_x_max_Theta_rotational, cip.projection_epsilon_Theta_rotational);
+	}
+
@@ -664,0 +683,39 @@ void mrac_omega::run(const double time_step_rk4_) {
+
+	// Contain the completed parameter steps in y before the next update reads them.
+	// Each map preserves the column-major packing used by assign_from_rk4().
+	if constexpr (_config_param_::USE_PROJECTION_OPERATOR)
+	{
+		int index = NSI - csm.K_hat_x_tran.size() - csm.K_hat_r_tran.size()
+			- csm.Theta_hat_tran.size() - csm.e_rot_omega_ref_I.size()
+			- csm.e_rot_eta_I.size() - csm.omega_rot_ref.size()
+			- csm.K_hat_x_rot.size() - csm.K_hat_r_rot.size() - csm.Theta_hat_rot.size();
+		Eigen::Map<decltype(csm.K_hat_x_tran)> K_hat_x_next(y.data() + index);
+		index += csm.K_hat_x_tran.size();
+		Eigen::Map<decltype(csm.K_hat_r_tran)> K_hat_r_next(y.data() + index);
+		index += csm.K_hat_r_tran.size();
+		Eigen::Map<decltype(csm.Theta_hat_tran)> Theta_hat_tran_next(y.data() + index);
+
+		// Skip the rotational integral and reference states between the adaptive blocks.
+		index += csm.Theta_hat_tran.size() + csm.e_rot_omega_ref_I.size()
+			+ csm.e_rot_eta_I.size() + csm.omega_rot_ref.size();
+		Eigen::Map<decltype(csm.K_hat_x_rot)> K_hat_x_rot_next(y.data() + index);
+		index += csm.K_hat_x_rot.size();
+		Eigen::Map<decltype(csm.K_hat_r_rot)> K_hat_r_rot_next(y.data() + index);
+		index += csm.K_hat_r_rot.size();
+		Eigen::Map<decltype(csm.Theta_hat_rot)> Theta_hat_rot_next(y.data() + index);
+
+		// Preserve continuous-projection activity while also reporting step corrections.
+		// Invoke project first so an existing activity flag cannot skip containment.
+		cim.proj_op_activated_K_hat_x_translational = cip.discrete_projection_x_tran.project(K_hat_x_next)
+			|| cim.proj_op_activated_K_hat_x_translational;
+		cim.proj_op_activated_K_hat_r_translational = cip.discrete_projection_r_tran.project(K_hat_r_next)
+			|| cim.proj_op_activated_K_hat_r_translational;
+		cim.proj_op_activated_Theta_hat_translational = cip.discrete_projection_Theta_tran.project(Theta_hat_tran_next)
+			|| cim.proj_op_activated_Theta_hat_translational;
+		cim.proj_op_activated_K_hat_x_rotational = cip.discrete_projection_x_rot.project(K_hat_x_rot_next)
+			|| cim.proj_op_activated_K_hat_x_rotational;
+		cim.proj_op_activated_K_hat_r_rotational = cip.discrete_projection_r_rot.project(K_hat_r_rot_next)
+			|| cim.proj_op_activated_K_hat_r_rotational;
+		cim.proj_op_activated_Theta_hat_rotational = cip.discrete_projection_Theta_rot.project(Theta_hat_rot_next)
+			|| cim.proj_op_activated_Theta_hat_rotational;
+	}
```

### Reproduce the QRBP FS-028 checks

Save this as `check_fs028_qrbp.py` outside the repository and run `python check_fs028_qrbp.py /absolute/path/to/patched/checkout`. The checkout needs its existing Eigen/JSON dependencies and a C++17 compiler. An optional second argument selects another existing `src/acsl_flight/include/utils` dependency directory. The script builds enabled/disabled fixtures beside itself without changing the repository. Its stated substitutions delimit the host evidence; it does not claim a production build.

```python
from pathlib import Path
import re, subprocess, sys

root = Path(sys.argv[1]).resolve()
out = Path(__file__).resolve().parent / 'fs028_qrbp_validation'
out.mkdir(exist_ok=True)
inc = root / 'src/acsl_flight/include'
rel = Path('control/platforms/qrbp/control_algorithms/MRAC_OMEGA')
source = (root / 'src/acsl_flight/src' / rel / 'MRAC_OMEGA.cpp').read_text()

def fn(s, token):
    i = s.index(token); start = s.index('{', i); end = start + 1; depth = 1
    while depth:
        depth += (s[end] == '{') - (s[end] == '}'); end += 1
    return s[i:end]

helper = (inc / 'utils/flightstack_helpers/helper_functions.hpp').read_text()
helpers = '\n'.join(fn(helper, token) for token in [
    'template<typename Scalar, int Rows, int Cols>\n    inline Eigen::Matrix<Scalar, Rows, Cols> jsonToScaledMatrix',
    'template<typename T, int Rows, int Cols, std::size_t N>\n    inline void assignElementsToDxdt',
    'template<typename T, int Rows, int Cols, std::size_t N>\n    inline void assignElementsToMembers'])
aero = (inc / 'control/platforms/qrbp/aerodynamics/aero_qrbp.hpp').read_text()
types = 'namespace _qrbp_ {\n' + '\n'.join(fn(aero, 'struct ' + n) + ';' for n in ['AeroStates', 'AeroCoeff', 'AeroDynamicMembers']) + '\n}\n'
members = (inc / rel / 'MRAC_OMEGA_members.hpp').read_text()
members = re.sub(r'#include "(?:qrbp|aero_qrbp)\.hpp"[^\n]*', '', members)
methods = '\n'.join(fn(source, 'void mrac_omega::' + n).replace('mrac_omega::', 'Harness::') for n in ['read_params', 'assign_from_rk4', 'model', 'run'])
init = fn(source, 'void mrac_omega::init()')
startup = fn(init, 'if constexpr (_config_param_::USE_PROJECTION_OPERATOR)')
assert startup.count('.initialize(') == 6
nsi = int(re.search(r'#define NSI (\d+)', (inc / rel / 'MRAC_OMEGA.hpp').read_text()).group(1))
assert nsi == 148
run = fn(source, 'void mrac_omega::run(')
assert run.index('rk54.do_step') < run.index('discrete_projection_x_tran.project') < run.index('logger.logLogData')
assert run.count('.project(') == 6
(out / 'boost').mkdir(exist_ok=True)
(out / 'boost/array.hpp').write_text('#pragma once\n#include <array>\nnamespace boost {template<class T,std::size_t N>using array=std::array<T,N>;}\n')
code = r'''
#define EIGEN_RUNTIME_NO_MALLOC
#define EIGEN_INITIALIZE_MATRICES_BY_ZERO
#include <Eigen/Dense>
#include <nlohmann/json.hpp>
#include <boost/array.hpp>
#include <fstream>
#include <iostream>
#include <random>
#include <chrono>
#include <cstring>
#include <stdexcept>
#include "projection_operator.hpp"
using namespace Eigen;
namespace _config_param_ {constexpr bool USE_PROJECTION_OPERATOR=PROJECTION_ENABLED;}
namespace bph {constexpr int _1=1,_2=2,_3=3;}
namespace boost {template<class F,class T>auto bind(F member,T* object,int,int,int){
 return [member,object](const auto& y,auto& dy,double t){(object->*member)(y,dy,t);};}}
template<class T,std::size_t N>using rk4_array=boost::array<T,N>;
''' + helpers + '\n' + types + members + r'''
using namespace _qrbp_;using namespace _qrbp_::_mrac_omega_;
constexpr int NSI=148;
using State=rk4_array<double,NSI>;
// Model() holds its derivatives; this driver exercises the resulting exact held-step algebra.
struct HeldStep {int calls=0;template<class F>void do_step(F model,State& y,double t,double dt){
 ++calls;State dy{};model(y,dy,t);for(int i=0;i<NSI;++i)y[i]+=dt*dy[i];}};
struct Logger {State* state=nullptr;State seen{};int calls=0;
 void logLogData(){seen=*state;++calls;}};
// Aerodynamics/control calculations are unchanged and outside this adapter fixture.
AeroDynamicMembers compute_aero_forces_moments(const AeroStates&,const AeroCoeff&,const Matrix3d&,const Matrix3d&){return {};}
struct Harness {
 controller_internal_paramters cip{};controller_internal_members cim{};controller_integrated_state_members csm{};
 State y{},dy{};HeldStep rk54;Logger logger{&y,{},0};
 void read_params(const std::string&);void assign_from_rk4();void model(const State&,State&,double);void run(double);
 void initialize_projection(){STARTUP}
 void compute_outer_loop_regressor(){} void compute_translational_control_in_I(){} void compute_u1_eta_d(){}
 void compute_innner_loop_regressor(){} void compute_rotational_control(){} void compute_normalized_thrusts(){}
 void debug2terminal(){}
};
''' + methods + r'''
int checks=0,active=0;double worst_kkt=0;
void check(bool ok,const char* msg){++checks;if(!ok)throw std::runtime_error(msg);}
template<class F>void each(Harness& h,F&& f){
#define BLOCK(M,G,S,O,FLAG,DOT) {Map<decltype(h.csm.M)> value(h.y.data()+O);f(value,h.cip.G,h.cip.projection_x_max_##S,h.cip.projection_epsilon_##S,h.cim.FLAG,h.cim.DOT,h.csm.M,O);}
 BLOCK(K_hat_x_tran,Gamma_x_tran,x_translational,22,proj_op_activated_K_hat_x_translational,K_hat_x_tran_dot)
 BLOCK(K_hat_r_tran,Gamma_r_tran,r_translational,40,proj_op_activated_K_hat_r_translational,K_hat_r_tran_dot)
 BLOCK(Theta_hat_tran,Gamma_Theta_tran,Theta_translational,49,proj_op_activated_Theta_hat_translational,Theta_hat_tran_dot)
 BLOCK(K_hat_x_rot,Gamma_x_rot,x_rotational,94,proj_op_activated_K_hat_x_rotational,K_hat_x_rot_dot)
 BLOCK(K_hat_r_rot,Gamma_r_rot,r_rotational,103,proj_op_activated_K_hat_r_rotational,K_hat_r_rot_dot)
 BLOCK(Theta_hat_rot,Gamma_Theta_rot,Theta_rotational,112,proj_op_activated_Theta_hat_rotational,Theta_hat_rot_dot)
#undef BLOCK
}
bool adaptive(int i){return (i>=22&&i<85)||(i>=94&&i<148);}
void prepare(Harness& h){
 h.cim.e_tran_pos.setConstant(.1);h.cim.e_tran_pos_ref.setConstant(.2);h.cim.x_tran_ref_dot.setConstant(.3);
 h.cim.e_rot_omega_ref.setConstant(.4);h.cim.e_rot_eta.setConstant(.5);h.cim.omega_rot_ref_dot.setConstant(.6);
 for(auto f:{&h.cim.filter_roll_d,&h.cim.filter_pitch_d,&h.cim.filter_omega_x_d,&h.cim.filter_omega_y_d,&h.cim.filter_omega_z_d}){
  Matrix2d a;a<<0,1,-4,-3;f->setMatrices(a,Vector2d(0,4),RowVector2d(0,1));
 }
}
State advance(Harness& h){
 h.assign_from_rk4();State derivative{},candidate=h.y;h.model(h.y,derivative,h.cim.t);
 for(int i=0;i<NSI;++i)candidate[i]+=.01*derivative[i];
 const int steps=h.rk54.calls,logs=h.logger.calls;h.cim.alg_start_time=std::chrono::high_resolution_clock::now();
 h.run(.01);check(h.rk54.calls==steps+1&&h.logger.calls==logs+1,"one integration and log per tick");
 check(h.logger.seen==h.y,"projection precedes log call");
 for(int i=0;i<NSI;++i)if(!adaptive(i))check(h.y[i]==candidate[i],"nonadaptive integrated state preserved");
 h.assign_from_rk4();
 each(h,[&](auto& x,auto&,double,double,bool&,auto&,auto& stored,int){check(x==stored,"next update reads corrected buffer");});
 return candidate;
}
int main(int argc,char**argv){
 if(argc!=2)return 2;
 Harness h;h.read_params(argv[1]);h.initialize_projection();prepare(h);
 static_assert(decltype(h.csm.Theta_hat_tran)::RowsAtCompileTime==12);
 Eigen::internal::set_is_malloc_allowed(false);
 // Reproduce the recorded overshoot, a tangential crossing and a whole-matrix crossing.
 for(int scenario=0;scenario<3;++scenario){
  h.y.fill(0.);
  each(h,[&](auto& x,auto&,double a,double eps,bool& flag,auto& d,auto&,int){
   d.setZero();flag=false;
   if(scenario==0){x(0,0)=.24;d(0,0)=12.25;
    auto projected=_projection_operator_::_ball_::projectionMatrix(x,d,a,eps);d=projected.projected_matrix;flag=projected.projection_operator_activated;
    check(std::abs(d(0,0)-1.500625)<1e-12,"continuous overshoot derivative");
   }else if(scenario==1){x(0,0)=.25;d(1,0)=1.;
    auto projected=_projection_operator_::_ball_::projectionMatrix(x,d,a,eps);d=projected.projected_matrix;
    check(!projected.projection_operator_activated,"tangential derivative passes through");
   }else{d.row(0).setConstant(20.);}
  });
  const State candidate=advance(h);
  each(h,[&](auto& x,auto&,double a,double eps,bool& flag,auto&,auto&,int offset){
   using M=typename std::decay_t<decltype(x)>::PlainObject;Map<const M> z(candidate.data()+offset);
   check(z.norm()>.25,"counterexample escapes before step projection");
   if constexpr(PROJECTION_ENABLED){check(x.squaredNorm()<=a+eps,"counterexample contained");check(flag,"step activity reported");}
   else check(x==z,"disabled switch preserves candidate");
  });
 }
 Eigen::internal::set_is_malloc_allowed(true);
 std::srand(281210);std::mt19937 gen(281210);std::uniform_real_distribution<double> u(0.,1.);
 for(int sample=0;sample<2000;++sample){
  for(int i=0;i<NSI;++i)h.y[i]=10.+.001*i;
  int block=0;
  each(h,[&](auto& x,auto& gamma,double& a,double& eps,bool& flag,auto& d,auto&,int){
   using G=std::decay_t<decltype(gamma)>;using M=typename std::decay_t<decltype(x)>::PlainObject;
   const G seed=G::Random();gamma=seed*seed.transpose()+.2*G::Identity();
   const double radius=.13+.025*block++;a=.36*radius*radius;eps=radius*radius-a;
   x.setRandom();x*=.95*radius/x.norm();M z=M::Random();z*=(sample%4==0?.7:1.1+4*u(gen))*radius/z.norm();
   d=(z-x)/.01;flag=(sample%3==0);
  });
  h.initialize_projection();Eigen::internal::set_is_malloc_allowed(false);
  const State candidate=advance(h);
  each(h,[&](auto& x,auto& gamma,double a,double eps,bool& flag,auto&,auto&,int offset){
   using M=typename std::decay_t<decltype(x)>::PlainObject;
   const M z=Map<const M>(candidate.data()+offset);
   if constexpr(PROJECTION_ENABLED){
    const bool outside=z.squaredNorm()>a+eps;active+=outside;
    check(x.squaredNorm()<=a+eps,"random matrix containment");check(flag==(outside||sample%3==0),"combined activity flag");
    if(!outside)check(std::memcmp(x.data(),z.data(),sizeof(double)*x.size())==0,"feasible candidate unchanged bitwise");
    const auto solver=gamma.ldlt();M ideal=M::Random();ideal*=.8*std::sqrt(a)/ideal.norm();
    const M before=z-ideal,after=x-ideal,difference=z-x;
    const double wb=before.cwiseProduct(solver.solve(before)).sum();
    const double wa=after.cwiseProduct(solver.solve(after)).sum();
    const double correction=difference.cwiseProduct(solver.solve(difference)).sum();
    check(wa<=wb-correction+2e-11*(1+wb),"weighted parameter-energy inequality");
    if(outside){const M normal=solver.solve(difference);const double lambda=normal.cwiseProduct(x).sum()/x.squaredNorm();
     const double residual=(normal-lambda*x).norm()/(1+normal.norm());worst_kkt=std::max(worst_kkt,residual);
     check(lambda>=0&&residual<2e-11,"weighted optimality with full SPD gain");
    }
   }else check(std::memcmp(x.data(),z.data(),sizeof(double)*x.size())==0,"disabled path preserves all parameter bytes");
  });
  Eigen::internal::set_is_malloc_allowed(true);
 }
 // Persistent excitation of every stored block at the shipped 100 Hz step.
 h.read_params(argv[1]);h.initialize_projection();h.y.fill(0.);Eigen::internal::set_is_malloc_allowed(false);
 for(int k=0;k<10000;++k){
  each(h,[&](auto&,auto&,double,double,bool& flag,auto& d,auto&,int){d.setRandom();d*=30.;flag=k%2==0;});
  const State candidate=advance(h);
  each(h,[&](auto& x,auto&,double a,double eps,bool&,auto&,auto&,int offset){
   if constexpr(PROJECTION_ENABLED)check(x.squaredNorm()<=a+eps,"repeated-step containment");
   else {using M=typename std::decay_t<decltype(x)>::PlainObject;check(x==Map<const M>(candidate.data()+offset),"disabled repeated-step behavior");}
  });
 }
 Eigen::internal::set_is_malloc_allowed(true);
 // The reused startup validation applies only when projection is enabled.
 for(int bad=0;bad<6;++bad){h.read_params(argv[1]);int block=0;
  each(h,[&](auto&,auto& gamma,double&,double&,bool&,auto&,auto&,int){if(block++==bad)gamma.setZero();});
  bool rejected=false;try{h.initialize_projection();}catch(const std::invalid_argument&){rejected=true;}
  check(rejected==bool(PROJECTION_ENABLED),"startup metric validation follows projection switch");
 }
 check(!PROJECTION_ENABLED||active>0,"active randomized cases covered");
 std::cout<<"PASS enabled="<<PROJECTION_ENABLED<<": "<<checks<<" checks, "<<active<<" random active matrices, max KKT residual "<<worst_kkt<<", 10000 repeated steps\n";
}
'''
code = code.replace('STARTUP', startup)
(out / 'check.cpp').write_text(code)
deps = Path(sys.argv[2]).resolve() if len(sys.argv)>2 else inc / 'utils'
for enabled in [1, 0]:
    binary = out / ('check_enabled' if enabled else 'check_disabled')
    command = ['g++', '-std=c++17', '-O1', '-g0', '-Wall', '-Wextra', '-Werror', '-pedantic', '-fsanitize=undefined', '-fno-sanitize-recover=all', '-DPROJECTION_ENABLED='+str(enabled), '-isystem', str(deps/'eigen'), '-isystem', str(deps/'json/single_include'), '-I'+str(out), '-I'+str(inc/'utils/flightstack_helpers'), '-I'+str(inc/'utils/adaptive_laws/operators'), str(out/'check.cpp'), '-o', str(binary)]
    subprocess.run(command, check=True)
    subprocess.run([str(binary), str(root/'src/acsl_flight/params/control_algorithms/qrbp/MRAC_OMEGA/gains_MRAC_OMEGA.json')], check=True)
```


## WNG-003 QRBP weighted continuous projection

**Severity:** High for a general Gamma-inverse projection proof. The original counterexamples demonstrate failure of the operator inequality, not observed flight instability.

**Authorization and implementation:** On December 10, 2026 (America/New_York), Dr. L'Afflitto instructed: “Go ahead and fix WNG-003 in QRBP MRAC_OMEGA using the weighted continuous projection. Keep the gains unchanged, comment the changes for Giri’s review, and update the audit documentation.” Individual message times are not supplied. Implemented locally on dev from `df64c1f`. Only `MRAC_OMEGA.cpp` changes in production; the shared helper, all gain files and other controllers are unchanged. This is a scoped update to existing WNG-003, not a new audit item.

**Problem:** The four-argument continuous projector uses a Euclidean normal after the derivative has already been scaled by Gamma. For unequal gains and nonzero ideal matrices, its correction can contribute positively to the Gamma-inverse parameter-error energy. The scalar-gain paths and the previously derived zero-ideal outer matching are compatible special cases; neither supplies the general operator property requested here.

**Implemented correction:** Each of the six continuous calls now supplies its corresponding positive adaptive gain as the fifth argument. For an estimate $M$, its already-scaled candidate derivative $Y$, and a symmetric positive-definite row gain $\Gamma$, define

$$
h=\frac{\|M\|_F^2-x_{\max}}{\epsilon},\qquad
q=\langle M,Y\rangle_F,\qquad
n=\langle M,\Gamma M\rangle_F.
$$

The reused helper returns

$$
\operatorname{Proj}_{\Gamma}(M,Y)=
\begin{cases}
Y-h\,\Gamma M\,q/n,&h>0\ \text{and}\ q>0,\\
Y,&\text{otherwise}.
\end{cases}
$$

Gamma weights the normal $M$; it does not multiply $Y$ again. Thus this is a projection correction, not a second application of the adaptive gain. The activation test, inner/outer whole-matrix balls, derivative laws, leakage/dead zones and projection switch are retained.

| Estimate | Shape | Positive gain passed to continuous projection |
|---|---|---|
| $\widehat K_{x,\mathrm{tran}}$ | 6 by 3 | `Gamma_x_tran` |
| $\widehat K_{r,\mathrm{tran}}$ | 3 by 3 | `Gamma_r_tran` |
| $\widehat\Theta_{\mathrm{tran}}$ | 12 by 3 | `Gamma_Theta_tran` |
| $\widehat K_{x,\mathrm{rot}}$ | 3 by 3 | `Gamma_x_rot` |
| $\widehat K_{r,\mathrm{rot}}$ | 3 by 3 | `Gamma_r_rot` |
| $\widehat\Theta_{\mathrm{rot}}$ | 12 by 3 | `Gamma_Theta_rot` |

The gains are the same matrices used by the existing adaptive laws and FS-028 projectors. For $\Gamma=\gamma I$, cancellation of $\gamma$ gives the Euclidean correction exactly in real arithmetic. This covers the shipped translational Theta gain and all three rotational gains. The unequal translational K gains now use the correct weighted normal. Passing Gamma consistently for all six also preserves the intended metric if Giri later chooses unequal gains.

**Projection inequality:** Let $\|M^\star\|_F\le\sqrt{x_{\max}}$. In the active case, $\|M\|_F>\sqrt{x_{\max}}$, and

$$
\begin{aligned}
\langle M-M^\star,\Gamma^{-1}[\operatorname{Proj}_{\Gamma}(M,Y)-Y]\rangle_F
&=-\frac{hq}{n}\langle M-M^\star,M\rangle_F\\
&\le0,
\end{aligned}
$$

because $hq/n>0$ and

$$
\langle M-M^\star,M\rangle_F
\ge\|M\|_F\bigl(\|M\|_F-\|M^\star\|_F\bigr)>0.
$$

In the inactive case the correction is zero. The normal component satisfies $\langle M,\operatorname{Proj}_{\Gamma}(M,Y)\rangle_F=(1-h)q$ when active; at the outer boundary $h=1$ it is zero. These identities establish the continuous row-metric operator property. They do not establish physical matching, containment of unknown ideal gains in the chosen sets, the full uncertain-inertia energy with possible output-column coupling, or sampled closed-loop stability; those remain under FS-032 and the existing cascade qualifications.

**Counterexamples corrected:** With the shipped gains, the recorded first-column examples give:

| Matrix | Euclidean projection contribution | Weighted projection contribution |
|---|---:|---:|
| Translational Kx | +0.001596032638246 | -0.002318808325549 |
| Translational Kr | +0.3688612077781 | -0.2301174022139 |

Both ideal matrix norms are 0.149, inside the inner radius 0.15. The values compare the projection correction with the same unprojected derivative. They are not total Lyapunov derivatives or flight results.

**Interaction with FS-028 and comments for Giri:** The continuous operator acts before integration. The unchanged FS-028 Gamma-inverse projection contains completed steps afterward; continuous tangency alone does not ensure finite-step containment. Both use the same positive gains and configured whole-matrix bounds. Existing startup validation checks those metrics when projection is enabled. No additional runtime validator, parameter set, state or CSV field is introduced. Source comments identify the metric, explain why Gamma is not applied twice to the derivative, and record scalar-gain equivalence. Existing completed-step buffer comments and combined activity flags remain intact.

**Verification:** The dedicated harness passed **265,821 checks with projection enabled** and **108,005 with it disabled**. It compiled the actual six continuous call blocks, startup projector initialization, parameter reader, member definitions and shared projection operators. Four thousand trials across all six bindings used configured, scalar, unequal-diagonal and full SPD metrics, with zero/inner/shell/outer estimates, inward/outward/tangential derivatives and nonzero admissible ideal matrices. There were **7,812 active randomized matrices**. Checks cover weighted nonpositivity, the correct normal and gain binding, boundary normal rates, byte-preserved inactive derivatives, flags and equivalence of every shipped scalar-gain path. The largest normalized weighted-normal residual was $3.67\times10^{-15}$.

Ten thousand synthetic coefficient-update cycles per mode combine the actual continuous blocks with the unchanged completed-step projectors at 0.01 s. The enabled run exercised **42,769 completed-step corrections** while checking both weighted operator properties and parameter containment. The disabled run preserves the candidate derivatives/updates and performs neither correction. Both modes compile with `-Wall -Wextra -Werror -pedantic` and undefined-behavior sanitization; Eigen allocation is disabled during runtime checks. The regressor harness was rebuilt and again passed **44,162 checks**, including 654 active projection cases and 259 CSV fields.

These are extracted-production operator/binding and synthetic parameter-update tests. They do not execute full force/torque dynamics, the production Boost integration driver, ROS or PX4. The prior FS-028 buffer/integration evidence remains applicable because its initialization, mapping and completed-step code are byte-identical. A token comparison confirms that six positive-Gamma arguments and comments are the only production differences. The complete gain JSON is byte-identical to `df64c1f`; all other source/configuration files are unchanged.

**Cost and remaining acceptance:** An active correction adds one fixed-size Gamma-times-estimate product and associated inner products; there is no new inverse, factorization, allocation, search or dependency in this continuous path. The same projection flag and 100 Hz period apply. Giri should review the six metric bindings, run `colcon build --packages-select acsl_flight`, measure target timing and perform the relevant SIL/HIL/flight acceptance. Those production checks remain unperformed; this environment has no colcon. The QRBP requirement introduces no attitude restriction, and this correction adds none. Other controllers retain their own WNG-003 status. No push or message to Giri was performed.

### Implemented WNG-003 source diff relative to df64c1f

This zero-context display omits trailing whitespace. Use the latest cumulative bundle/patch for application.

```diff
diff --git a/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp b/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp
index ceaa62b..d49e3f5 100644
--- a/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp
+++ b/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp
@@ -431 +431,3 @@ void mrac_omega::compute_translational_control_in_I()
-	// Projection operator - Ball
+	// Whole-matrix ball projection in the Gamma-inverse adaptive metric.
+	// Each derivative already includes Gamma; the positive gain below weights the
+	// projection normal without multiplying the adaptive derivative by Gamma again.
@@ -441 +443,2 @@ void mrac_omega::compute_translational_control_in_I()
-															 cip.projection_epsilon_x_translational);
+															 cip.projection_epsilon_x_translational,
+															 cip.Gamma_x_tran);
@@ -451 +454,2 @@ void mrac_omega::compute_translational_control_in_I()
-															 cip.projection_epsilon_r_translational);
+															 cip.projection_epsilon_r_translational,
+															 cip.Gamma_r_tran);
@@ -461 +465,2 @@ void mrac_omega::compute_translational_control_in_I()
-															 cip.projection_epsilon_Theta_translational);
+															 cip.projection_epsilon_Theta_translational,
+															 cip.Gamma_Theta_tran);
@@ -583 +588,2 @@ void mrac_omega::compute_rotational_control()
-	// Projection operator - Ball
+	// Match the continuous projection metric to each adaptive law's row gain.
+	// For scalar Gamma this is the Euclidean correction; the whole-matrix ball is retained.
@@ -593 +599,2 @@ void mrac_omega::compute_rotational_control()
-															 cip.projection_epsilon_x_rotational);
+															 cip.projection_epsilon_x_rotational,
+															 cip.Gamma_x_rot);
@@ -603 +610,2 @@ void mrac_omega::compute_rotational_control()
-															 cip.projection_epsilon_r_rotational);
+															 cip.projection_epsilon_r_rotational,
+															 cip.Gamma_r_rot);
@@ -613 +621,2 @@ void mrac_omega::compute_rotational_control()
-															 cip.projection_epsilon_Theta_rotational);
+															 cip.projection_epsilon_Theta_rotational,
+															 cip.Gamma_Theta_rot);
```

### Reproduce the QRBP WNG-003 checks

Save this block as `check_wng003_qrbp.py` outside the repository and run `python check_wng003_qrbp.py /absolute/path/to/patched/checkout`. The checkout needs its existing Eigen/JSON dependencies and a C++17 compiler. An optional second argument selects another existing `src/acsl_flight/include/utils` dependency directory. The script builds enabled/disabled host fixtures beside itself; no repository files are modified. Its synthetic parameter cycles are not a full vehicle simulation.

```python
from pathlib import Path
import re, subprocess, sys
root=Path(sys.argv[1]).resolve();out=Path(__file__).resolve().parent/'wng003_qrbp_validation';out.mkdir(exist_ok=True)
inc=root/'src/acsl_flight/include';rel=Path('control/platforms/qrbp/control_algorithms/MRAC_OMEGA')
source=(root/'src/acsl_flight/src'/rel/'MRAC_OMEGA.cpp').read_text()
def fn(s,token):
 i=s.index(token);b=s.index('{',i)+1;depth=1
 while depth:depth+=(s[b]=='{')-(s[b]=='}');b+=1
 return s[i:b]
helper=(inc/'utils/flightstack_helpers/helper_functions.hpp').read_text()
helper=fn(helper,'template<typename Scalar, int Rows, int Cols>\n    inline Eigen::Matrix<Scalar, Rows, Cols> jsonToScaledMatrix')
aero=(inc/'control/platforms/qrbp/aerodynamics/aero_qrbp.hpp').read_text()
types='namespace _qrbp_ {\n'+'\n'.join(fn(aero,'struct '+n)+';' for n in ['AeroStates','AeroCoeff','AeroDynamicMembers'])+'\n}\n'
members=re.sub(r'#include "(?:qrbp|aero_qrbp)\.hpp"[^\n]*','',(inc/rel/'MRAC_OMEGA_members.hpp').read_text())
methods=fn(source,'void mrac_omega::read_params(').replace('mrac_omega::','Harness::')
for name,entry in [('continuous_tran','compute_translational_control_in_I'),('continuous_rot','compute_rotational_control'),('initialize_projection','init')]:
 body=fn(fn(source,'void mrac_omega::'+entry+'('),'if constexpr (_config_param_::USE_PROJECTION_OPERATOR)')
 methods+='\nvoid Harness::'+name+'(){\n'+body+'\n}\n'
(out/'boost').mkdir(exist_ok=True)
(out/'boost/array.hpp').write_text('#pragma once\n#include <array>\nnamespace boost {template<class T,std::size_t N>using array=std::array<T,N>;}\n')
code=r'''
#define EIGEN_RUNTIME_NO_MALLOC
#define EIGEN_INITIALIZE_MATRICES_BY_ZERO
#include <Eigen/Dense>
#include <nlohmann/json.hpp>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <cstring>
#include <cstdlib>
#include <type_traits>
#include <stdexcept>
#include "projection_operator.hpp"
namespace _config_param_ {constexpr bool USE_PROJECTION_OPERATOR=PROJECTION_ENABLED;}
using namespace Eigen;
'''+helper+'\n'+types+members+r'''
using namespace _qrbp_::_mrac_omega_;
struct Harness {
 controller_internal_paramters cip{};controller_internal_members cim{};controller_integrated_state_members csm{};
 void read_params(const std::string&);void continuous_tran();void continuous_rot();void initialize_projection();
 void continuous(){continuous_tran();continuous_rot();}
};
'''+methods+r'''
int checks=0,active=0,step_active=0;double worst_normal=0;
void check(bool ok,const char* message){++checks;if(!ok)throw std::runtime_error(message);}
template<class A,class B>bool near(const A&a,const B&b){return (a-b).norm()<2e-11*(1+a.norm()+b.norm());}
template<class F>void each(Harness& h,F&& f){
#define BLOCK(M,G,S,FLAG,DOT,P,O) f(h.csm.M,h.cip.G,h.cip.projection_x_max_##S,h.cip.projection_epsilon_##S,h.cim.FLAG,h.cim.DOT,h.cip.P,O);
 BLOCK(K_hat_x_tran,Gamma_x_tran,x_translational,proj_op_activated_K_hat_x_translational,K_hat_x_tran_dot,discrete_projection_x_tran,0)
 BLOCK(K_hat_r_tran,Gamma_r_tran,r_translational,proj_op_activated_K_hat_r_translational,K_hat_r_tran_dot,discrete_projection_r_tran,18)
 BLOCK(Theta_hat_tran,Gamma_Theta_tran,Theta_translational,proj_op_activated_Theta_hat_translational,Theta_hat_tran_dot,discrete_projection_Theta_tran,27)
 BLOCK(K_hat_x_rot,Gamma_x_rot,x_rotational,proj_op_activated_K_hat_x_rotational,K_hat_x_rot_dot,discrete_projection_x_rot,63)
 BLOCK(K_hat_r_rot,Gamma_r_rot,r_rotational,proj_op_activated_K_hat_r_rotational,K_hat_r_rot_dot,discrete_projection_r_rot,72)
 BLOCK(Theta_hat_rot,Gamma_Theta_rot,Theta_rotational,proj_op_activated_Theta_hat_rotational,Theta_hat_rot_dot,discrete_projection_Theta_rot,81)
#undef BLOCK
}
using Packed=Matrix<double,117,1>;
Packed derivatives(Harness& h){Packed p;each(h,[&](auto&,auto&,double,double,bool&,auto& d,auto&,int offset){std::copy(d.data(),d.data()+d.size(),p.data()+offset);});return p;}
template<class X,class G,class V>void counterexample(Harness& h,X& x,const G& gamma,V& d,int i,int j,const char* label){
 x.setZero();x(i,0)=.12;x(j,0)=.12;d=x;
 const auto solver=gamma.llt();typename X::PlainObject ideal=solver.solve(x);ideal*=.149/ideal.norm();
 const auto old=_projection_operator_::_ball_::projectionMatrix(x,d,.0225,.04);
 const double before=(x-ideal).cwiseProduct(solver.solve(old.projected_matrix-d)).sum();
 check(before>0,"recorded unweighted counterexample");const typename X::PlainObject raw=d;h.continuous();
 const double after=(x-ideal).cwiseProduct(solver.solve(d-raw)).sum();
 if constexpr(PROJECTION_ENABLED)check(after<=0,"weighted counterexample corrected");
 else check(d==raw,"disabled counterexample unchanged");
 std::cout<<label<<": old contribution "<<before<<", corrected contribution "<<after<<"\n";
}
int main(int argc,char**argv){
 if(argc!=2)return 2;
 Harness h;h.read_params(argv[1]);h.initialize_projection();const auto shipped=h.cip;
 std::cout<<std::setprecision(13);std::srand(312101);
 Eigen::internal::set_is_malloc_allowed(false);
 counterexample(h,h.csm.K_hat_x_tran,h.cip.Gamma_x_tran,h.cim.K_hat_x_tran_dot,1,5,"Kx");
 counterexample(h,h.csm.K_hat_r_tran,h.cip.Gamma_r_tran,h.cim.K_hat_r_tran_dot,1,2,"Kr");
 Eigen::internal::set_is_malloc_allowed(true);
 // Exercise configured, scalar, diagonal unequal and full SPD row metrics on all six bindings.
 for(int trial=0;trial<4000;++trial){
  h.cip=shipped;
  each(h,[&](auto& x,auto& gamma,double& a,double& eps,bool& flag,auto& d,auto&,int offset){
   using G=std::decay_t<decltype(gamma)>;
   if(trial%4==1)gamma=(.03+.001*offset)*G::Identity();
   if(trial%4==2){gamma.setZero();for(int k=0;k<gamma.rows();++k)gamma(k,k)=.02+.04*(k+1);}
   if(trial%4==3){const G seed=G::Random();gamma=seed*seed.transpose()+.2*G::Identity();}
   const double inner=.12+.0002*offset,outer=inner+.1;a=inner*inner;eps=outer*outer-a;
   x.setRandom();const int mode=(trial/4)%7;
   const double radius=mode==0?0:(mode==1?.5*inner:(mode==2?inner:(mode==3?.5*(inner+outer):outer)));
   x*=radius/x.norm();d.setRandom();d=(gamma*d).eval();
   if(mode==4){if(x.cwiseProduct(d).sum()>0)d=-d;}
   else if(x.cwiseProduct(d).sum()<0)d=-d;
   if(mode==6){x.setZero();x(0,0)=outer;d.setZero();d(1,0)=1.;}
   flag=trial%2==0;
  });
  const Packed raw=derivatives(h);Eigen::internal::set_is_malloc_allowed(false);h.continuous();
  each(h,[&](auto& x,auto& gamma,double a,double eps,bool& flag,auto& d,auto&,int offset){
   using M=std::decay_t<decltype(x)>;const M v=Map<const M>(raw.data()+offset);
   const double q=x.cwiseProduct(v).sum(),shell=(x.squaredNorm()-a)/eps;
   const bool expected=shell>0&&q>0;
   if constexpr(PROJECTION_ENABLED){
    check(flag==expected,"activation follows the matching whole-matrix set");active+=flag;
    const auto solver=gamma.llt();const M correction=d-v;
    M ideal=M::Random();ideal*=.99*std::sqrt(a)/ideal.norm();
    const double contribution=(x-ideal).cwiseProduct(solver.solve(correction)).sum();
    check(contribution<=2e-11*(1+correction.norm()),"weighted nonpositivity for nonzero ideal matrix");
    if(!flag)check(std::memcmp(d.data(),v.data(),sizeof(double)*d.size())==0,"inactive derivative unchanged bitwise");
    else {
     const double alpha=shell*q/x.cwiseProduct(gamma*x).sum();
     const double residual=(solver.solve(correction)+alpha*x).norm()/(1+correction.norm());
     worst_normal=std::max(worst_normal,residual);check(residual<2e-11,"correction uses the correct positive row metric once");
     check(std::abs(x.cwiseProduct(d).sum()-(1-shell)*q)<2e-10*(1+std::abs(q)),"outward derivative reduced consistently");
    }
    if(trial%4==1){auto unweighted=_projection_operator_::_ball_::projectionMatrix(x,v,a,eps);
     check(near(d,unweighted.projected_matrix),"scalar metric agrees with Euclidean projection");}
   }else{
    check(std::memcmp(d.data(),v.data(),sizeof(double)*d.size())==0,"disabled derivative unchanged");
    check(flag==(trial%2==0),"disabled flags unchanged");
   }
  });
  Eigen::internal::set_is_malloc_allowed(true);
 }
 // Check scalar equivalence for every shipped scalar-gain path at an active boundary.
 h.cip=shipped;
 each(h,[&](auto& x,auto&,double,double,bool&,auto& d,auto&,int){x.setRandom();x*=.2/x.norm();d=x;});
 Packed raw=derivatives(h);h.continuous();
 each(h,[&](auto& x,auto& gamma,double a,double eps,bool&,auto& d,auto&,int){
  using G=std::decay_t<decltype(gamma)>;
  if(gamma.isApprox(gamma(0,0)*G::Identity())){
   const auto old=_projection_operator_::_ball_::projectionMatrix(x,x,a,eps);
   if constexpr(PROJECTION_ENABLED)check(near(d,old.projected_matrix),"shipped scalar path equivalent");
  }
 });
 // Compose the actual continuous blocks with the unchanged completed-step projectors.
 h.cip=shipped;h.initialize_projection();each(h,[&](auto& x,auto&,double,double,bool&,auto&,auto&,int){x.setZero();});
 Eigen::internal::set_is_malloc_allowed(false);
 for(int k=0;k<10000;++k){
  each(h,[&](auto&,auto& gamma,double,double,bool&,auto& d,auto&,int){d.setRandom();d=(500*gamma*d).eval();});
  raw=derivatives(h);h.continuous();
  each(h,[&](auto& x,auto& gamma,double a,double eps,bool& flag,auto& d,auto& projection,int offset){
   using M=std::decay_t<decltype(x)>;const M v=Map<const M>(raw.data()+offset);
   M ideal=M::Random();ideal*=.99*std::sqrt(a)/ideal.norm();const auto solver=gamma.llt();
   if constexpr(PROJECTION_ENABLED)check((x-ideal).cwiseProduct(solver.solve(d-v)).sum()<=2e-10*(1+d.norm()+v.norm()),"repeated continuous weighted property");
   const M candidate=x+.01*d;x=candidate;
   if constexpr(PROJECTION_ENABLED){const bool corrected=projection.project(x);step_active+=corrected;flag=corrected||flag;
    check(x.squaredNorm()<=a+eps,"combined update containment");
    const M before=candidate-ideal,after=x-ideal,difference=candidate-x;
    check(after.cwiseProduct(solver.solve(after)).sum()<=before.cwiseProduct(solver.solve(before)).sum()-difference.cwiseProduct(solver.solve(difference)).sum()+2e-10*(1+candidate.squaredNorm()),"completed-step weighted property retained");
   }else check(x==candidate,"disabled held update retained");
  });
 }
 Eigen::internal::set_is_malloc_allowed(true);
 check(!PROJECTION_ENABLED||(active>0&&step_active>0),"both projection paths exercised");
 std::cout<<"PASS enabled="<<PROJECTION_ENABLED<<": "<<checks<<" checks, "<<active<<" randomized active matrices, "<<step_active<<" completed-step corrections, max weighted-normal residual "<<worst_normal<<"\n";
}
'''
(out/'check.cpp').write_text(code)
deps=Path(sys.argv[2]).resolve() if len(sys.argv)>2 else inc/'utils'
for enabled in [1,0]:
 binary=out/('check_enabled' if enabled else 'check_disabled')
 subprocess.run(['g++','-std=c++17','-O1','-g0','-Wall','-Wextra','-Werror','-pedantic','-fsanitize=undefined','-fno-sanitize-recover=all','-DPROJECTION_ENABLED='+str(enabled),'-isystem',str(deps/'eigen'),'-isystem',str(deps/'json/single_include'),'-I'+str(out),'-I'+str(inc/'utils/flightstack_helpers'),'-I'+str(inc/'utils/adaptive_laws/operators'),str(out/'check.cpp'),'-o',str(binary)],check=True)
 subprocess.run([str(binary),str(root/'src/acsl_flight/params/control_algorithms/qrbp/MRAC_OMEGA/gains_MRAC_OMEGA.json')],check=True)
```

## FS-032 / YAW-07: QRBP Euler coupling repair

**Severity:** High for the validity of the inner-loop adaptive argument.

**Location:** QRBP `MRAC_OMEGA.cpp`, `MRAC_OMEGA_members.hpp`, `MRAC_OMEGA.hpp`, `gains_MRAC_OMEGA.json` and `MRAC_OMEGA_logger.cpp`.

**Implemented:** Yes, locally on dev, with Dr. L'Afflitto's explicit permission on December 10, 2026 (America/New_York): “Fix this issue with the Euler-angle setting. I will ask you to work on an unrestricted non-Eulerian attitude representation framework soon. I am trying to clean up existing code first and then propose an alternative to Giri.” Individual message times are unavailable. The standing request to comment changes for Giri and update the audit documentation applies. This increment starts at `5db05fe` and changes the five controller files above and the three existing audit documents. Giri's original statuses are preserved.

**Relation to existing items:** Item 2 / YAW-07's desired-yaw force-to-attitude correction remains Done and is untouched. The remaining finite-angle qualification identified earlier in this review belongs to Item 12 / FS-032's controller matching and energy argument. The user has now authorized that Euler-controller change. This does not implement the separate non-Euler proposal. It does not infer that the earlier instantaneous cross-axis acceleration example proves instability.

**Code before this increment:**

```cpp
cim.tau_rot_baseline = inertia_matrix_q *
    (-cip.Kp_rot * cim.e_rot_eta - cip.Kd_rot * cim.e_rot_omega
     -cip.Ki_rot * csm.e_rot_eta_I + cim.omega_rot_ref_dot)
    + cim.omega_rot.cross(inertia_matrix_q * cim.omega_rot)
    - cim.aero.dyn.inner_loop_dynamic_inv;
auto multiplier = cim.e_rot_omega.transpose() * cip.P_rot * cip.B_rot;
```

This excerpt normalizes whitespace and assignment syntax. It shows the terms in the old implementation, rather than a proposed isolated textual replacement.

**Problem and failure case:** Euler angle error is not a body-rate error. The kinematics are $\omega=E(\eta)\dot\eta$, so a body torque generated directly from Euler errors does not produce the assumed independent Euler accelerations at finite roll/pitch. At roll 60 degrees, pitch zero, zero rates and a 0.1 rad yaw error, the old nominal body-z restoring acceleration produces Euler pitch acceleration 2.5981 rad/s² and yaw acceleration -1.5 rad/s². Physical coupling is normal; the unsupported step was omitting it, and the independent attitude-integral state, from the adaptive argument. Multiplying by $E$ alone would not repair the unknown-full-inertia Lyapunov cancellation. Also, the three mixed rate products cannot represent general off-diagonal inertia uncertainty: with $\omega=(p,0,0)$ they vanish even though $\omega\times\Delta J\omega$ can be nonzero.

### Euler formulation and gain reconciliation

All rate and torque components below use the current quadcopter body axes. Let $\eta=(\phi,\theta,\psi)$, $e=\eta-\eta_d$ with the existing wrapped yaw-error convention, $\dot z=e$, and let $\omega_m$ denote the existing body-rate reference model. On a continuous nonsingular Euler chart,

$$
E(\eta)=\begin{bmatrix}1&0&-\sin\theta\\0&\cos\phi&\sin\phi\cos\theta\\0&-\sin\phi&\cos\phi\cos\theta\end{bmatrix},
\qquad T=E^{-1},\qquad \dot\eta=T\omega.
$$

The existing reference model, its integral feedback and all five command filters are retained. The desired rate supplied by the filters is denoted $\nu_f$; it is not assumed identical to the actual derivative $\dot\eta_d$. The angular-acceleration filters retain their existing 0.15 low-frequency derivative scaling. Their FS-026 qualification is unchanged.

Use the existing reference Lyapunov pair to derive a positive scalar rather than introduce another tuning value:

$$
A_m^\top P+PA_m=-Q,\quad A_m=-K_{p,\omega},\qquad
\lambda=\tfrac12\lambda_{\min}(Q,P).
$$

Here $\lambda_{\min}(Q,P)$ is the smallest generalized eigenvalue of $Qv=\mu Pv$. For the shipped gains $\lambda=0.99\ \mathrm{s}^{-1}$. The startup code verifies positive definiteness and derives the symmetric weights

$$
\begin{aligned}
D&=\operatorname{sym}\{J_0(K_d-\lambda I)\},\\
H_e&=\operatorname{sym}\{J_0(K_p-\lambda K_d+\lambda^2I)\},\\
H_z&=\operatorname{sym}(J_0K_i),\qquad S=\lambda H_e-H_z.
\end{aligned}
$$

It requires $D\succ0$, $H_z\succ0$, $S\succ0$ before control starts. No runtime gain validator, attitude clamp, abort or new control-loop allocation is added. For the active full nominal inertia, the minimum eigenvalues are 0.0651160, 0.00487152 and 0.196563 respectively. The coupled angle/integral energy matrix below has minimum eigenvalue 0.00470341. These are checks of the configured mathematical weights, not flight acceptance limits.

Define

$$
\omega_c=\omega_m-\lambda Ee,\qquad
s=\omega-\omega_c,\qquad
a_c=\dot\omega_m-\lambda\{\dot E e+E(T\omega-\nu_f)\},\qquad
g=H_e e+H_z z.
$$

The code computes $\dot E$ from measured Euler rates using the existing analytic derivative helper. It computes $T$ analytically without calling the shared inverse helper that throws near the pitch singularity. No denominator floor or pitch-domain enforcement is introduced. The actual chart singularity still exists; this repair does not fulfill QRBP's future unrestricted-attitude requirement.

The baseline becomes

$$
\tau_0=J_0a_c+\omega\times J_0\omega-\tau_{a0}-Ds-T^\top g.
$$

This maps the Euler energy gradient into body torque. It does not promise zero cross-axis Euler acceleration. For diagonal $J_0$, near zero roll/pitch and with exact reference derivatives, substitution recovers the original linear PID coefficients: $D/J_0+\lambda I=K_d$ and $H_e/J_0+\lambda D/J_0=K_p$. With the actual off-diagonal nominal inertia, symmetrization deliberately changes the associated cross-axis coefficients to make the coupled energy valid. Numerical gains are preserved; finite-angle behavior is changed by this repair.

### Direct matching with full constant inertia

The plant is

$$
J\dot\omega=\tau-\omega\times J\omega+\tau_a,
\qquad J=J_0+\Delta J\succ0,
$$

with constant symmetric $J$. Actuator realization and unmodeled moments must be included in the residual when applicable. No physical inertia matrix is estimated or inverted online.

Retain the six existing aerodynamic scalar functions $f_a$ and append two square differences to the existing inner basis:

$$
f=\begin{bmatrix}qr&pr&pq&f_a^\top&p^2-r^2&q^2-r^2\end{bmatrix}^{\!\top},\quad
f_a=V^2\begin{bmatrix}1&\cos\alpha&\sin\beta&\cos\beta&\sin\alpha\sin\beta&\sin\alpha\cos\beta\end{bmatrix}^{\!\top},
\quad\Phi=\begin{bmatrix}\tau_0\\f\end{bmatrix}.
$$

Here $(p,q,r)=\omega$. The airflow variables $\alpha,\beta$ are not Euler attitude angles. For

$$
\Delta J=\begin{bmatrix}a&d&e_J\\d&b&f_J\\e_J&f_J&c\end{bmatrix},\quad
G(\Delta J)=\begin{bmatrix}c-b&-d&e_J&0&f_J\\d&a-c&-f_J&-e_J&0\\-e_J&f_J&b-a&d&-d\end{bmatrix},
$$

one has exactly $\omega\times\Delta J\omega=G[qr,pr,pq,p^2-r^2,q^2-r^2]^\top$. This spans the full symmetric-inertia gyro uncertainty; the isotropic inertia component cancels from the gyro term and is handled by the acceleration gain.

Write $\tau_a-\tau_{a0}=C_af_a+d_a$. The adaptive torque is

$$
\tau_{\rm ad}=\widehat K_x^\top\omega+\widehat K_r^\top a_c-\widehat\Theta^\top\Phi.
$$

An exact set of constant matching coefficients for the modeled part is

$$
K_x^*=0,\qquad K_r^{*\top}=\Delta J,\qquad
\Theta_b^*=0,\qquad
\Theta_g^{*\top}=-G,\qquad\Theta_a^{*\top}=C_a.
$$

The gyro rows are inserted at the documented mixed-product and appended square-difference positions. Consequently $\tau_{\rm ad}^*=\Delta J a_c+\omega\times\Delta J\omega-C_af_a$. The baseline-torque block and $K_x$ block remain for compatibility; their ideal values are zero in this matching construction. Their removal would be a separate simplification, not part of this repair. **The regressor multiplying $\widehat K_r$ changes from `omega_cmd` to `alpha_rot_c`.** Logged or previously saved rotational estimates are not interchangeable across this change; initialization remains zero.

| Quantity | Before this increment | Euler repair |
|---|---:|---:|
| Inner scalar basis | 9 | 11 |
| Augmented inner basis | 12 | 14 |
| Rotational $\widehat\Theta$, derivative | $12\times3$ | $14\times3$ |
| Rotational $\Gamma_\Theta$ | $0.01I_{12}$ | $0.01I_{14}$ |
| Rotational $\Gamma_x,\Gamma_r$ | $0.1I_3,\ 0.001I_3$ | Same |
| Translational dimensions and gains | Reduced 12-row augmented basis | Same |
| Packed integration state count | 148 | 154 |
| Rotational Theta CSV columns | 36 | 42 |
| New scalar CSV fields | — | Three components each of $s$ and $a_c$ |

All existing JSON numerical values, projection bounds, robustification coefficients and the 100 Hz rate are unchanged. Only two identity rows/columns are appended to $\Gamma_\Theta$ at the existing scalar gain. Switching the multiplier from $e_\omega^\top P$ to $s^\top$ necessarily changes the effective learning dynamics even though the gain numbers are retained. Giri should review that behavior rather than infer identical tuning from identical numbers.

The two square-function rows are appended after the old twelve augmented entries. Eigen packs matrices by column, so this does **not** preserve every old scalar offset inside the last Theta matrix. The matrix starts at 112 and now ends at 153; its column starts are 112, 126 and 140. All preceding blocks retain their offsets. Model packing, unpacking and completed-step maps use the matrix sizes. No saved 148-entry state may be restored into this layout. Startup fills all 154 entries with zero.

### Coupled energy, robustification and projection

Let

$$
\delta\nu=\nu_f-\dot\eta_d,\qquad
r_m=T\omega_m-\dot\eta_d.
$$

Then $\dot e=-\lambda e+Ts+r_m$ and $a_c-\dot\omega_c=\lambda E\delta\nu$. Thus command/filter tracking errors remain explicit; they are not silently cancelled. Choose

$$
U=\tfrac12\begin{bmatrix}z\\e\end{bmatrix}^{\!\top}
\begin{bmatrix}\lambda H_z&H_z\\H_z&H_e\end{bmatrix}
\begin{bmatrix}z\\e\end{bmatrix},\quad
V=\tfrac12s^\top Js+U+\tfrac12\sum_{M\in\{K_x,K_r,\Theta\}}
\operatorname{tr}(\widetilde M^\top\Gamma_M^{-1}\widetilde M).
$$

The block matrix in $U$ is positive definite by the startup conditions and its Schur complement. Its derivative is $\dot U=-e^\top Se+g^\top Ts+g^\top r_m$. The baseline $-T^\top g$ cancels this cross term in $s^\top J\dot s$, even for unknown full $J$. There is no unknown inertia output-column metric in the parameter energies. This is why the existing Gamma-inverse row-metric projection now matches this rotational proof.

Let $d(s)\in[0,1]$ denote the existing dead-zone modulation. Before continuous projection, the implemented updates are

$$
\begin{aligned}
Y_x&=-d\Gamma_x(\omega s^\top+\sigma_x\|s\|\widehat K_x),\\
Y_r&=-d\Gamma_r(a_c s^\top+\sigma_r\|s\|\widehat K_r),\\
Y_\Theta&=d\Gamma_\Theta(\Phi s^\top-\sigma_\Theta\|s\|\widehat\Theta).
\end{aligned}
$$

The positive Theta gradient and negative leakage signs follow the minus sign in its torque contribution. Both the dead-zone and leakage norm now use $s$. Define

$$
\chi=s^\top(\widetilde K_x^\top\omega+\widetilde K_r^\top a_c-\widetilde\Theta^\top\Phi).
$$

The continuous projected law satisfies, when all ideal matrices lie inside their configured inner balls,

$$
\begin{aligned}
\dot V\le{}&-s^\top Ds-e^\top Se+(1-d)\chi
-d\|s\|\sum_M\sigma_M\langle\widetilde M,\widehat M\rangle_F\\
&+g^\top r_m+s^\top J\lambda E\delta\nu+s^\top d_a.
\end{aligned}
$$

The inequality retains all robustification and command residual terms. With projection disabled the projection contribution is zero and the displayed expression is an equality for the modeled plant. It is **not** a global convergence or sampled flight stability theorem. In particular, bounded $r_m$ does not alone establish a uniform ultimate bound for the integral state from this semidefinite dissipation estimate. A full reference/filter/cascade argument and physical residual bounds remain separate. In the ideal static-reference, zero-residual, classical-adaptation case, the nominal dissipation is $-s^\top Ds-e^\top Se$; the coupled integral term is accounted for, rather than discarded.

Ideal-set membership is a physical/model assumption, not established by projecting estimates. Here it requires $\|\Delta J\|_F^2\le x_{\max,r}$ and $\|G\|_F^2+\|C_a\|_F^2\le x_{\max,\Theta}$ in the implementation's fixed numerical coefficient units. The zero $K_x^*$ is feasible. The existing inner radius is 0.15 for each block; the 0.25 outer radius does not replace it in the projection inequality. The retained aerodynamic span need not represent real wing/vertical-surface/wind uncertainty exactly; that error belongs in $d_a$.

The FS-028 completed-step projector still acts on all six stored matrices immediately after integration. Its parameter-energy inequality remains valid for the larger 14-row rotational block. This does not establish step-to-step decay of the full plant/controller energy: the production model holds the calculated derivatives throughout each Runge–Kutta call, and the controller/plant coupling is sampled at 100 Hz.

**Impact:** QRBP `MRAC_OMEGA` only. The torque law, adaptive multiplier, dead-zone input and $K_r$ regressor change as derived. The two missing gyro functions are added. Source comments identify the frame mapping, filtered-rate residual, energy weights, direct matching, row order and packed count. The logger includes the new adaptive error/acceleration signals and dynamically emits all 42 rotational Theta entries. Runtime work is a few fixed 3-by-3 matrix/vector products, analytic trigonometric kinematics, two additional quadratic functions and two additional adaptive rows per output. All matrix factorizations for energy compatibility occur at startup; the enlarged cached projection object reuses the existing implementation. Target timing remains to be measured.

**How Giri should check:** Build with `colcon build --packages-select acsl_flight`, inspect the new CSV header, and test the revised inner loop at the fixed 100 Hz rate in the normal Chrono SIL/HIL workflow. Include finite roll/pitch, large absolute heading, large yaw error away from its branch cut, moving commands, full-inertia perturbations and aerodynamic moments. Check $s$, $a_c$, rates, integrals, moments and both projection activity flags. Command-filter residuals, near-singularity behavior, actuator realization and the outer-loop interaction need their own assessment. No production ROS/PX4 build or SIL/HIL/flight acceptance is claimed here.

**Confidence and disposition:** The coupled Euler identities and full-inertia matching are analytically established and checked against the extracted production functions. The implementation repairs the finite-angle angle/rate/integral mismatch within the existing Euler setting. FS-032 as a whole remains qualified by the physical aerodynamic span, ideal-set membership, yaw wrapping, Euler chart, command filters, cascade and sampled validation. QRBP is not assigned a new attitude or heading constraint. The unrestricted non-Euler formulation is deferred as requested. WNG-002's multi-turn yaw wrapping and other unrelated issues retain their existing separate disposition.


### Verification of the Euler repair

The host fixtures compile extracted production methods with C++17, warnings as errors and undefined-behavior sanitization. Runtime Eigen heap allocation is disabled during control/operator checks. Existing dependency files are used; no repository dependency or test file is added. The startup test supplies an independent fixed-size Lyapunov solver for the actual startup-weight code. The ROS/flight interfaces are not built.

| Check | Result |
|---|---|
| Gain-file comparison against `5db05fe` | Every existing numerical value matches; only the two identity rows/columns are appended to rotational Gamma Theta. |
| Coupled Euler/direct-MRAC harness | 70,015 checks with projection enabled; 70,011 disabled. Five thousand randomized full-inertia/finite-angle cases per mode, 3,627 active rotational projections in the enabled mode. |
| Energy derivative with reference/filter residuals and dead-zone/leakage | Maximum positive normalized discrepancy below $9.4\times10^{-16}$; exact equality checked when projection is disabled. The analytic E derivative also matches independent central differences (maximum normalized discrepancy $1.01\times10^{-10}$). |
| Startup compatibility | Shipped weights pass; negative integral, zero damping and zero stiffness examples reject before control starts. |
| Sampled rigid-body fixtures | Four static-command cases per mode, each 10,000 ticks at 100 Hz, with physical plant RK4 substeps and held controller derivatives. |
| Reduced force basis, packing and logger regression | 44,168 checks pass; all 154 derivative slots assigned; matching CSV header/data with 271 emitted comma-delimited fields under the existing logger convention. |
| Completed-step containment regression | 576,190 enabled and 540,172 disabled checks; 9,000 randomized active matrices; maximum weighted KKT residual $4.80\times10^{-15}$; 10,000 repeated updates per mode. |
| Weighted continuous projection regression | 265,871 enabled and 108,005 disabled checks; 7,862 randomized active matrices and 43,010 completed-step corrections; maximum weighted-normal residual $3.85\times10^{-15}$. |

The sampled scenarios use the actual rotational controller method and its adaptation, with settled zero derivative-filter outputs for a static command. They do not simulate the moving-command filter transient, translational controller, aerodynamics, allocator, sensors or PX4. The plant is integrated at 2 ms under held torque while the controller updates at 10 ms. Scenarios 1–3 perturb the full inertia; scenario 0 uses nominal inertia.

| Scenario | Initial condition / command | Final angle-error norm after 100 s, projection on | Peak absolute pitch |
|---|---|---:|---:|
| 0 | Roll 60 degrees, yaw error 0.1 rad; zero command | 0.001370 rad | 0.02624 rad |
| 1 | Roll error 0.4 rad, yaw error 0.1 rad; heading command 2.8 rad | 0.000414 rad | 0.02138 rad |
| 2 | Scenario 1 with pitch error 0.35 rad | 0.000509 rad | 0.34968 rad |
| 3 | Roll error 0.4 rad, yaw error 2.9 rad; heading command 2.8 rad, measured yaw wrapped | 0.007586 rad | 0.11832 rad |

All four fixtures remained in their initial nonsingular pitch chart. This is observed behavior in these cases, not an invariant attitude envelope. The disabled mode also passed; its largest final error was 0.007601 rad. Both the new controller and the earlier projection/regressor tests use host adapters; `colcon` and a configured ROS/PX4 environment are unavailable. No production build, target timing, SIL/HIL or flight test is reported.

### Source diff for this Euler follow-up

The following is the scoped zero-context source/configuration diff against `5db05fe`. The cumulative handoff also carries the earlier authorized QRBP corrections.

```diff
diff --git a/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.hpp b/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.hpp
index 9b2fd52..11ad382 100644
--- a/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.hpp
+++ b/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.hpp
@@ -67,2 +67,2 @@ using namespace _adaptive_laws_;
-//              + 27 rotational reference/integral/K states + 36 moment coefficients.
-#define NSI 148
+//              + 27 rotational reference/integral/K states + 42 moment coefficients.
+#define NSI 154
diff --git a/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA_members.hpp b/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA_members.hpp
index 14cb87d..60603de 100644
--- a/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA_members.hpp
+++ b/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA_members.hpp
@@ -113 +113,2 @@ struct controller_internal_paramters
-    Matrix<double, 12, 12> Gamma_Theta_rot;
+    // Row gain: baseline torque (3), gyro/aero functions (9), square differences (2).
+    Matrix<double, 14, 14> Gamma_Theta_rot;
@@ -118,0 +120,6 @@ struct controller_internal_paramters
+    // Euler composite-error energy weights, derived once from the configured gains.
+    double lambda_rot;                       // [1/s] rate-reference decay bound
+    Matrix<double, 3, 3> D_rot;               // Body-rate dissipation
+    Matrix<double, 3, 3> H_eta_rot;           // Euler-error energy weight
+    Matrix<double, 3, 3> H_integral_rot;      // Euler integral/error cross weight
+
@@ -168 +175 @@ struct controller_internal_paramters
-    _projection_operator_::_ball_::DiscreteProjection<12> discrete_projection_Theta_rot;
+    _projection_operator_::_ball_::DiscreteProjection<14> discrete_projection_Theta_rot;
@@ -213 +220 @@ struct controller_integrated_state_members
-    // Rotational Adaptive gains for r
+    // Direct body-torque gain multiplying composite target acceleration.
@@ -216,2 +223,3 @@ struct controller_integrated_state_members
-    // Rotational Adaptive gains for Theta
-    Matrix<double, 12, 3> Theta_hat_rot;
+    // Direct moment coefficients; columns are body-torque outputs. Rows 0-11
+    // retain baseline/gyro/aero order; rows 12-13 multiply square-rate differences.
+    Matrix<double, 14, 3> Theta_hat_rot;
@@ -240 +248,4 @@ struct controller_internal_members
-    Matrix<double, 3, 3> Jacobian;
+    Matrix<double, 3, 3> Jacobian;             // E(eta): Euler rates to body rates
+    Matrix<double, 3, 3> Jacobian_inv;         // E(eta)^-1 on the nonsingular Euler chart
+    Matrix<double, 3, 3> Jacobian_dot;
+    Matrix<double, 3, 1> eta_rot_rate;         // Measured Euler rates [rad/s]
@@ -330,0 +342,5 @@ struct controller_internal_members
+    // Composite body-rate error s = omega - omega_ref + lambda * E * e_eta.
+    Matrix<double, 3, 1> s_rot;               // [rad/s], drives rotational adaptation
+    Matrix<double, 3, 1> omega_rot_c;         // [rad/s], composite target in current body axes
+    Matrix<double, 3, 1> alpha_rot_c;         // [rad/s^2], target derivative using command-filter rates
+
@@ -341,2 +357,2 @@ struct controller_internal_members
-    Matrix<double, 9, 1> inner_loop_regressor;
-    Matrix<double, 12, 1> augmented_inner_loop_regressor;
+    Matrix<double, 11, 1> inner_loop_regressor;
+    Matrix<double, 14, 1> augmented_inner_loop_regressor;
@@ -347 +363 @@ struct controller_internal_members
-    // Rotational Adaptive gains for r for integration
+    // Derivative of the direct composite-acceleration gain.
@@ -351 +367 @@ struct controller_internal_members
-    Matrix<double, 12, 3> Theta_hat_rot_dot;
+    Matrix<double, 14, 3> Theta_hat_rot_dot;
diff --git a/src/acsl_flight/params/control_algorithms/qrbp/MRAC_OMEGA/gains_MRAC_OMEGA.json b/src/acsl_flight/params/control_algorithms/qrbp/MRAC_OMEGA/gains_MRAC_OMEGA.json
index b137625..cd40a1a 100644
--- a/src/acsl_flight/params/control_algorithms/qrbp/MRAC_OMEGA/gains_MRAC_OMEGA.json
+++ b/src/acsl_flight/params/control_algorithms/qrbp/MRAC_OMEGA/gains_MRAC_OMEGA.json
@@ -158 +158 @@
-        "_comment": "12x12 row gain matching the 3 baseline-torque entries and 9 gyro/aerodynamic functions. Every matrix entry is consumed by the rotational parameter reader.",
+        "_comment": "14x14 row gain: baseline torque (3), mixed gyro products (3), aerodynamic functions (6), then wx^2-wz^2 and wy^2-wz^2. Existing entries are retained; the two added rows use the same scalar gain.",
@@ -161,12 +161,14 @@
-          [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-          [0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-          [0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-          [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-          [0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-          [0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
-          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
-          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
-          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
-          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
-          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]
+          [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
+          [0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
+          [0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
+          [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
+          [0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
+          [0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
+          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
+          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
+          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
+          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
+          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
+          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
+          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
+          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]
diff --git a/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp b/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp
index d49e3f5..5736fd3 100644
--- a/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp
+++ b/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA.cpp
@@ -103,2 +103,2 @@ void mrac_omega::read_params(const std::string& jsonFile) {
-	// Three baseline-torque entries plus nine gyro/aerodynamic functions.
-	cip.Gamma_Theta_rot = jsonToScaledMatrix<double, 12, 12>(j["ROTATIONAL"]["Gamma_Theta_rotational"]);
+	// Three baseline-torque entries plus eleven full-inertia gyro/aerodynamic functions.
+	cip.Gamma_Theta_rot = jsonToScaledMatrix<double, 14, 14>(j["ROTATIONAL"]["Gamma_Theta_rotational"]);
@@ -213,0 +214,27 @@ void mrac_omega::init() {
+
+	// Use the rate-reference energy decay to choose the composite-error coefficient.
+	// All factorizations and gain compatibility checks occur before control starts.
+	const auto positive_definite = [](const Matrix3d& value) {
+		return value.allFinite() && value.isApprox(value.transpose(), 1e-12)
+			&& Eigen::LLT<Matrix3d>(value).info() == Eigen::Success;
+	};
+	if (!positive_definite(cip.P_rot) || !positive_definite(cip.Q_rot))
+		throw std::invalid_argument("Euler rotational reference requires symmetric positive definite P and Q.");
+	const Eigen::GeneralizedSelfAdjointEigenSolver<Matrix3d> reference_decay(cip.Q_rot, cip.P_rot);
+	if (reference_decay.info() != Eigen::Success)
+		throw std::invalid_argument("Euler rotational reference decay could not be computed.");
+	cip.lambda_rot = 0.5 * reference_decay.eigenvalues().minCoeff();
+
+	// Symmetric torque/energy weights account for the full nominal inertia.
+	// For diagonal inertia, these recover the configured PID coefficients at zero attitude.
+	const Matrix3d damping = inertia_matrix_q * (cip.Kd_rot - cip.lambda_rot * Matrix3d::Identity());
+	const Matrix3d stiffness = inertia_matrix_q * (cip.Kp_rot - cip.lambda_rot * cip.Kd_rot
+		+ cip.lambda_rot * cip.lambda_rot * Matrix3d::Identity());
+	const Matrix3d integral = inertia_matrix_q * cip.Ki_rot;
+	cip.D_rot = 0.5 * (damping + damping.transpose());
+	cip.H_eta_rot = 0.5 * (stiffness + stiffness.transpose());
+	cip.H_integral_rot = 0.5 * (integral + integral.transpose());
+	if (!(cip.lambda_rot > 0.0) || !positive_definite(cip.D_rot)
+		|| !positive_definite(cip.H_integral_rot)
+		|| !positive_definite(cip.lambda_rot * cip.H_eta_rot - cip.H_integral_rot))
+		throw std::invalid_argument("Euler rotational PID gains do not admit the coupled integral/error energy.");
@@ -356,0 +384,2 @@ void mrac_omega::compute_innner_loop_regressor()
+    // Five independent gyro functions represent omega x DeltaJ omega for any
+    // constant symmetric inertia error. Append the square differences to retain row order.
@@ -365 +394,3 @@ void mrac_omega::compute_innner_loop_regressor()
-                                cim.aero.states.v_norm_sq*sa*cb;
+                                cim.aero.states.v_norm_sq*sa*cb,
+                                wx*wx - wz*wz,
+                                wy*wy - wz*wz;
@@ -547,7 +578,27 @@ void mrac_omega::compute_rotational_control()
-	// Baseline PID controller
-	cim.tau_rot_baseline << inertia_matrix_q * ( -cip.Kp_rot * cim.e_rot_eta               // Proportional term
-													-cip.Kd_rot * cim.e_rot_omega          						   					 // Derivative term
-												 	-cip.Ki_rot * csm.e_rot_eta_I          						   					 // Integral term
-												 	+ cim.omega_rot_ref_dot)                  					   				 // Feedforward term
-													+ cim.omega_rot.cross(inertia_matrix_q * cim.omega_rot)        // Dynamic inversion term
-													- cim.aero.dyn.inner_loop_dynamic_inv;                		   	 // Aero inversion term
+	// Euler kinematics: omega = E(eta) * eta_dot. The inverse is analytic and
+	// valid only on the Euler chart; no attitude clip or in-flight exception is introduced.
+	const double sr = std::sin(cim.eta_rot(0));
+	const double cr = std::cos(cim.eta_rot(0));
+	const double sec_pitch = 1.0 / std::cos(cim.eta_rot(1));
+	const double tan_pitch = std::sin(cim.eta_rot(1)) * sec_pitch;
+	cim.Jacobian_inv << 1.0, sr * tan_pitch, cr * tan_pitch,
+		0.0, cr, -sr,
+		0.0, sr * sec_pitch, cr * sec_pitch;
+	cim.eta_rot_rate = cim.Jacobian_inv * cim.omega_rot;
+	cim.Jacobian_dot = jacobianMatrixDerivative(cim.eta_rot(0), cim.eta_rot(1),
+		cim.eta_rot_rate(0), cim.eta_rot_rate(1));
+
+	// Couple Euler angle/integral feedback to the body-rate error in one energy.
+	// Filtered desired Euler rates approximate eta_d_dot; their mismatch remains a residual.
+	cim.omega_rot_c = csm.omega_rot_ref - cip.lambda_rot * cim.Jacobian * cim.e_rot_eta;
+	cim.s_rot = cim.omega_rot - cim.omega_rot_c;
+	cim.alpha_rot_c = cim.omega_rot_ref_dot - cip.lambda_rot *
+		(cim.Jacobian_dot * cim.e_rot_eta + cim.Jacobian * (cim.eta_rot_rate - cim.eta_rot_rate_d));
+
+	// E^-T maps the Euler energy gradient into body torque. With s^T J s/2,
+	// it cancels the angle/rate cross term without knowing the actual constant inertia.
+	cim.tau_rot_baseline = inertia_matrix_q * cim.alpha_rot_c
+		+ cim.omega_rot.cross(inertia_matrix_q * cim.omega_rot)
+		- cim.aero.dyn.inner_loop_dynamic_inv - cip.D_rot * cim.s_rot
+		- cim.Jacobian_inv.transpose() *
+			(cip.H_eta_rot * cim.e_rot_eta + cip.H_integral_rot * csm.e_rot_eta_I);
@@ -558,2 +609,3 @@ void mrac_omega::compute_rotational_control()
-	// Cache the tranpose of the tracking error * P * B
-	Eigen::Matrix<double, 1, 3> e_transpose_p_b = cim.e_rot_omega.transpose() * cip.P_rot * cip.B_rot;
+	// The torque-form energy multiplier is s^T. P_rot sets lambda at startup;
+	// multiplying by P_rot here would break cancellation for unknown full inertia.
+	const Eigen::Matrix<double, 1, 3> s_transpose = cim.s_rot.transpose();
@@ -562 +614 @@ void mrac_omega::compute_rotational_control()
-	cim.dead_zone_value_rotational = deadZoneModulationFunction(cim.e_rot_omega.transpose(),
+	cim.dead_zone_value_rotational = deadZoneModulationFunction(s_transpose,
@@ -565,0 +618,2 @@ void mrac_omega::compute_rotational_control()
+	// Direct torque adaptation: K_r multiplies target acceleration, not the rate-reference input.
+	// No inertia estimate or inversion of an adaptive matrix is used.
@@ -570 +624 @@ void mrac_omega::compute_rotational_control()
-																								 e_transpose_p_b,
+																								 s_transpose,
@@ -576,2 +630,2 @@ void mrac_omega::compute_rotational_control()
-																								 cim.omega_cmd,
-																								 e_transpose_p_b,
+																								 cim.alpha_rot_c,
+																								 s_transpose,
@@ -584 +638 @@ void mrac_omega::compute_rotational_control()
-																									e_transpose_p_b,
+																									s_transpose,
@@ -630 +684 @@ void mrac_omega::compute_rotational_control()
-												+ csm.K_hat_r_rot.transpose() * cim.omega_cmd
+												+ csm.K_hat_r_rot.transpose() * cim.alpha_rot_c
diff --git a/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA_logger.cpp b/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA_logger.cpp
index 3da8993..a35297d 100644
--- a/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA_logger.cpp
+++ b/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_OMEGA/MRAC_OMEGA_logger.cpp
@@ -184,0 +185,6 @@ void mrac_omega_logger::logInitHeaders() {
+        << "Composite error s_x [rad/s], "
+        << "Composite error s_y [rad/s], "
+        << "Composite error s_z [rad/s], "
+        << "Composite target alpha_x [rad/s^2], "
+        << "Composite target alpha_y [rad/s^2], "
+        << "Composite target alpha_z [rad/s^2], "
@@ -442,0 +449,6 @@ void mrac_omega_logger::logLogData() {
+        << CIM->s_rot(0) << ", "
+        << CIM->s_rot(1) << ", "
+        << CIM->s_rot(2) << ", "
+        << CIM->alpha_rot_c(0) << ", "
+        << CIM->alpha_rot_c(1) << ", "
+        << CIM->alpha_rot_c(2) << ", "
```

### Reproduce the coupled Euler checks

Save the next block as `check_euler_qrbp.py` outside the repository and run `python check_euler_qrbp.py /absolute/path/to/checkout`. It requires the repository's existing Eigen/JSON files and a C++17 compiler. An optional second argument supplies another existing `src/acsl_flight/include/utils` dependency directory. The bundled history includes `5db05fe` for the gain-value comparison. It writes temporary host fixtures beside the script and does not alter the checkout.

```python
from pathlib import Path
import re, subprocess, sys, json
root=Path(sys.argv[1]).resolve();out=Path(__file__).resolve().parent/'euler_qrbp_validation';out.mkdir(exist_ok=True)
inc=root/'src/acsl_flight/include';rel=Path('control/platforms/qrbp/control_algorithms/MRAC_OMEGA')
source=(root/'src/acsl_flight/src'/rel/'MRAC_OMEGA.cpp').read_text()
def fn(s,token):
 i=s.index(token);b=s.index('{',i)+1;depth=1
 while depth:depth+=(s[b]=='{')-(s[b]=='}');b+=1
 return s[i:b]
h=(inc/'utils/flightstack_helpers/helper_functions.hpp').read_text()
helpers='\n'.join(fn(h,t) for t in [
 'template<typename Scalar, int Rows, int Cols>\n    inline Eigen::Matrix<Scalar, Rows, Cols> jsonToScaledMatrix',
 'template <typename Scalar>\n    inline Eigen::Matrix<Scalar, 3, 3> jacobianMatrix(',
 'template <typename Scalar>\n    inline Eigen::Matrix<Scalar, 3, 3> jacobianMatrixDerivative('])
# Preserve the production yaw-error definition and adaptive-law expression.
helpers+='\n'+fn(h,'template <typename T>\n    inline T wrapAngleToMinusPiAndPi(')
idx=h.index('makeYawAngularErrorContinuous(');a=h.rfind('template',0,idx);helpers+='\n'+fn(h,h[a:idx+len('makeYawAngularErrorContinuous(')])
laws=(inc/'utils/adaptive_laws/adaptive_laws.hpp').read_text();helpers+='\n'+fn(laws,'template <typename Der1, typename Der2, typename Der3, typename Der4>\ninline auto AdaptiveLawDeadZoneEMod')
aero=(inc/'control/platforms/qrbp/aerodynamics/aero_qrbp.hpp').read_text()
types='namespace _qrbp_ {\n'+'\n'.join(fn(aero,'struct '+n)+';' for n in ['AeroStates','AeroCoeff','AeroDynamicMembers'])+'\n}\n'
members=re.sub(r'#include "(?:qrbp|aero_qrbp)\.hpp"[^\n]*','',(inc/rel/'MRAC_OMEGA_members.hpp').read_text())
platform=re.sub(r'/\*.*?\*/','',(inc/'control/platforms/qrbp/qrbp.hpp').read_text(),flags=re.S)
J=re.search(r'const Eigen::Matrix3d inertia_matrix_q.*?finished\(\);',platform,re.S).group(0)
init=fn(source,'void mrac_omega::init()');weights=init[init.index('\tcip.P_rot ='):].rsplit('}',1)[0]
startup=fn(init,'if constexpr (_config_param_::USE_PROJECTION_OPERATOR)')
methods='\n'.join(fn(source,'void mrac_omega::'+n).replace('mrac_omega::','Harness::') for n in ['read_params','compute_innner_loop_regressor','compute_rotational_control'])
# No numerical gain retuning: compare parsed values, allowing only the appended identity rows.
p=root/'src/acsl_flight/params/control_algorithms/qrbp/MRAC_OMEGA/gains_MRAC_OMEGA.json'
old=json.loads(subprocess.check_output(['git','show','5db05fe:'+str(p.relative_to(root))],cwd=root,text=True));new=json.loads(p.read_text())
def clean(x):
 if isinstance(x,dict):return {k:clean(v) for k,v in x.items() if not k.startswith('_')}
 if isinstance(x,list):return [clean(v) for v in x]
 return x
old,new=clean(old),clean(new);g=new['ROTATIONAL']['Gamma_Theta_rotational'];m=g['matrix']
assert len(m)==14 and all(len(v)==14 for v in m)
assert all(m[i][j]==float(i==j) for i in range(14) for j in range(14))
g['matrix']=[row[:12] for row in m[:12]];assert old==new
(out/'boost').mkdir(exist_ok=True);(out/'boost/array.hpp').write_text('#pragma once\n#include <array>\nnamespace boost {template<class T,std::size_t N>using array=std::array<T,N>;}\n')
code=r'''
#define EIGEN_RUNTIME_NO_MALLOC
#define EIGEN_INITIALIZE_MATRICES_BY_ZERO
#include <Eigen/Dense>
#include <nlohmann/json.hpp>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <chrono>
#include <random>
#include "projection_operator.hpp"
#include "deadzone_opertator.hpp"
using namespace Eigen;using namespace _deadzone_operator_;
namespace _config_param_ {constexpr bool USE_PROJECTION_OPERATOR=PROJECTION_ENABLED;}
'''+J+'\n'+helpers+'\n'+types+members+r'''
using namespace _qrbp_::_mrac_omega_;
// Independent fixed-size Lyapunov solver for the production startup weights.
Matrix3d RealContinuousLyapunovEquation(const Matrix3d&A,const Matrix3d&Q){
 Matrix<double,9,9>L;for(int j=0;j<9;++j){Matrix3d X=Matrix3d::Zero();X.data()[j]=1.;Matrix3d Y=A.transpose()*X+X*A;L.col(j)=Map<Matrix<double,9,1>>(Y.data());}
 const Matrix<double,9,1> rhs=-Map<const Matrix<double,9,1>>(Q.data());const Matrix<double,9,1>x=L.fullPivLu().solve(rhs);
 return Map<const Matrix3d>(x.data());
}
struct Harness {
 controller_internal_paramters cip{};controller_internal_members cim{};controller_integrated_state_members csm{};
 void read_params(const std::string&);void compute_innner_loop_regressor();void compute_rotational_control();
 void initialize(){cip.A_ref_rot=-cip.Kp_omega_ref;cip.B_ref_rot.setIdentity();WEIGHTS STARTUP}
 void calculate(){cim.Jacobian=jacobianMatrix(cim.eta_rot(0),cim.eta_rot(1));cim.omega_rot_d=cim.Jacobian*cim.eta_rot_rate_d;compute_innner_loop_regressor();compute_rotational_control();}
};
'''+methods+r'''
int checks=0,active=0;double worst_identity=0,worst_energy=0;
void check(bool ok,const char* message){++checks;if(!ok)throw std::runtime_error(message);}
template<class A,class B>void close(const A&a,const B&b,const char*msg,double tol=1e-10){const double d=(a-b).norm()/(1+a.norm()+b.norm());worst_identity=std::max(worst_identity,d);check(d<tol,msg);}
Matrix<double,14,3> idealTheta(const Matrix3d&dJ,const Matrix<double,3,6>&aero){
 const double a=dJ(0,0),b=dJ(1,1),c=dJ(2,2),d=dJ(0,1),e=dJ(0,2),f=dJ(1,2);
 Matrix<double,3,5>g;g<<c-b,-d,e,0,f,d,a-c,-f,-e,0,-e,f,b-a,d,-d;
 Matrix<double,14,3>th=Matrix<double,14,3>::Zero();th.middleRows<3>(3)=-g.leftCols<3>().transpose();th.middleRows<6>(6)=aero.transpose();th.bottomRows<2>()=-g.rightCols<2>().transpose();return th;
}
template<class X,class G>double energyRate(const X&error,const G&gamma,const X&dot){return error.cwiseProduct(gamma.ldlt().solve(dot)).sum();}
Vector3d eulerRate(const Vector3d&e,const Vector3d&w){return jacobianMatrix(e(0),e(1)).fullPivLu().solve(w);}
Matrix<double,6,1> plant(const Matrix<double,6,1>&x,const Vector3d&tau,const Matrix3d&J){
 Matrix<double,6,1>dx;dx.head<3>()=eulerRate(x.head<3>(),x.tail<3>());dx.tail<3>()=J.ldlt().solve(tau-x.tail<3>().cross(J*x.tail<3>()));return dx;
}
int main(int argc,char**argv){
 if(argc!=2)return 2;
 Harness h;h.read_params(argv[1]);h.initialize();
 check(std::abs(h.cip.lambda_rot-.99)<1e-12,"configured decay");
 static_assert(decltype(h.csm.Theta_hat_rot)::RowsAtCompileTime==14);
 Matrix<double,6,6>H;H<<h.cip.lambda_rot*h.cip.H_integral_rot,h.cip.H_integral_rot,h.cip.H_integral_rot,h.cip.H_eta_rot;
 check(H.llt().info()==Success,"coupled integral/angle storage SPD");
 std::cout<<std::setprecision(12)<<"lambda="<<h.cip.lambda_rot<<" min(H)="<<SelfAdjointEigenSolver<Matrix<double,6,6>>(H).eigenvalues().minCoeff()<<"\n";
 // Startup failures must not require a flight-time branch or change a gain.
 for(int k=0;k<3;++k){Harness bad;bad.read_params(argv[1]);if(k==0)bad.cip.Ki_rot=-bad.cip.Ki_rot;if(k==1)bad.cip.Kd_rot.setZero();if(k==2)bad.cip.Kp_rot.setZero();bool rejected=false;try{bad.initialize();}catch(const std::invalid_argument&){rejected=true;}check(rejected,"incompatible energy weights rejected at startup");}
 std::srand(321210);std::mt19937 gen(321210);std::uniform_real_distribution<double>u(-1,1);
 Eigen::internal::set_is_malloc_allowed(false);
 for(int n=0;n<5000;++n){
  h.cim.eta_rot<<1.3*u(gen),1.1*u(gen),3.14*u(gen);h.cim.eta_rot_d=h.cim.eta_rot-Vector3d(.6*u(gen),.4*u(gen),.8*u(gen));
  h.cim.omega_rot=5*Vector3d::Random();if(n<3){h.cim.omega_rot.setZero();h.cim.omega_rot(n)=3.;}
  h.csm.omega_rot_ref=Vector3d::Random();h.csm.e_rot_eta_I=.3*Vector3d::Random();h.csm.e_rot_omega_ref_I=.2*Vector3d::Random();
  const Vector3d true_rate=.4*Vector3d::Random(),filter_error=.1*Vector3d::Random();h.cim.eta_rot_rate_d=true_rate+filter_error;
  h.cim.alpha_rot_d=.2*Vector3d::Random();h.cim.aero.states.alpha=3.14*u(gen);h.cim.aero.states.beta=1.57*u(gen);h.cim.aero.states.v_norm_sq=25*std::abs(u(gen));
  h.cim.aero.dyn.inner_loop_dynamic_inv=.01*Vector3d::Random();
  Matrix3d dJ=.001*Matrix3d::Random();dJ=(.5*(dJ+dJ.transpose())).eval();const Matrix3d J=inertia_matrix_q+dJ;
  Matrix<double,3,6>C=.001*Matrix<double,3,6>::Random();const auto thstar=idealTheta(dJ,C);
  check(thstar.norm()<.15&&dJ.norm()<.15&&J.llt().info()==Success,"full SPD inertia and feasible ideal coefficients");
  for(auto m:{&h.csm.K_hat_x_rot,&h.csm.K_hat_r_rot}){m->setRandom();*m*=(n%2?.20:.1)/m->norm();}
  h.csm.Theta_hat_rot.setRandom();h.csm.Theta_hat_rot*=(n%2?.20:.1)/h.csm.Theta_hat_rot.norm();
  h.calculate();const auto&v=h.cim;const auto&p=h.cip;
  close(v.Jacobian_inv*v.Jacobian,Matrix3d::Identity(),"Euler inverse including finite roll/pitch");
  const double dt=1e-6;close(v.Jacobian_dot,(jacobianMatrix(v.eta_rot(0)+dt*v.eta_rot_rate(0),v.eta_rot(1)+dt*v.eta_rot_rate(1))-jacobianMatrix(v.eta_rot(0)-dt*v.eta_rot_rate(0),v.eta_rot(1)-dt*v.eta_rot_rate(1)))/(2*dt),"analytic E derivative",2e-8);
  const Vector3d aero_res=C*v.inner_loop_regressor.segment<6>(3);
  close(-thstar.transpose()*v.augmented_inner_loop_regressor,v.omega_rot.cross(dJ*v.omega_rot)-aero_res,"complete gyro/aero torque matching");
  const Vector3d desired_comp=dJ*v.alpha_rot_c+v.omega_rot.cross(dJ*v.omega_rot)-aero_res;
  close(dJ.transpose()*v.alpha_rot_c-thstar.transpose()*v.augmented_inner_loop_regressor,desired_comp,"direct inertia acceleration matching");
  const Vector3d edot=v.eta_rot_rate-true_rate;
  const Vector3d ac_true=v.omega_rot_ref_dot-p.lambda_rot*(v.Jacobian_dot*v.e_rot_eta+v.Jacobian*edot);
  const Vector3d sdot=J.ldlt().solve(v.tau_rot-v.omega_rot.cross(J*v.omega_rot)+v.aero.dyn.inner_loop_dynamic_inv+aero_res)-ac_true;
  const Vector3d g=p.H_eta_rot*v.e_rot_eta+p.H_integral_rot*h.csm.e_rot_eta_I;
  const double Udot=(p.lambda_rot*p.H_integral_rot*h.csm.e_rot_eta_I+p.H_integral_rot*v.e_rot_eta).dot(v.e_rot_eta)+g.dot(edot);
  const Matrix3d ex=h.csm.K_hat_x_rot,er=h.csm.K_hat_r_rot-dJ;
  const Matrix<double,14,3>et=h.csm.Theta_hat_rot-thstar;
  const double actual=v.s_rot.dot(J*sdot)+Udot+energyRate(ex,p.Gamma_x_rot,v.K_hat_x_rot_dot)+energyRate(er,p.Gamma_r_rot,v.K_hat_r_rot_dot)+energyRate(et,p.Gamma_Theta_rot,v.Theta_hat_rot_dot);
  const double cross=v.s_rot.dot(ex.transpose()*v.omega_rot+er.transpose()*v.alpha_rot_c-et.transpose()*v.augmented_inner_loop_regressor);
  const double leakage=-v.dead_zone_value_rotational*v.s_rot.norm()*(p.sigma_x_rotational*ex.cwiseProduct(h.csm.K_hat_x_rot).sum()+p.sigma_r_rotational*er.cwiseProduct(h.csm.K_hat_r_rot).sum()+p.sigma_Theta_rotational*et.cwiseProduct(h.csm.Theta_hat_rot).sum());
  const double expected=-v.s_rot.dot(p.D_rot*v.s_rot)-v.e_rot_eta.dot((p.lambda_rot*p.H_eta_rot-p.H_integral_rot)*v.e_rot_eta)+(1-v.dead_zone_value_rotational)*cross+leakage+g.dot(v.Jacobian_inv*h.csm.omega_rot_ref-true_rate)+v.s_rot.dot(J*(p.lambda_rot*v.Jacobian*filter_error));
  const double error=(actual-expected)/(1+std::abs(actual)+std::abs(expected));worst_energy=std::max(worst_energy,error);
  if constexpr(PROJECTION_ENABLED)check(error<2e-10,"joint Lyapunov derivative including robustification, command residuals, weighted projection");else check(std::abs(error)<2e-10,"exact joint Lyapunov derivative without projection");
  active+=v.proj_op_activated_K_hat_x_rotational+v.proj_op_activated_K_hat_r_rotational+v.proj_op_activated_Theta_hat_rotational;
 }
 // At zero attitude with diagonal nominal inertia the compensated weights recover PID coefficients.
 const Matrix3d Jd=inertia_matrix_q.diagonal().asDiagonal(),I=Matrix3d::Identity();const double l=h.cip.lambda_rot;
 close(Jd*(h.cip.Kd_rot-l*I)+l*Jd,Jd*h.cip.Kd_rot,"diagonal small-error damping equivalence");
 close(l*Jd*(h.cip.Kd_rot-l*I)+Jd*(h.cip.Kp_rot-l*h.cip.Kd_rot+l*l*I),Jd*h.cip.Kp_rot,"diagonal small-error stiffness equivalence");
 Eigen::internal::set_is_malloc_allowed(true);
 // Sampled rigid-body fixtures: actual rotational law and retained 100 Hz held updates.
 // Static commands make all existing derivative-filter outputs zero after settling.
 for(int scenario=0;scenario<4;++scenario){
  Harness sim;sim.read_params(argv[1]);sim.initialize();sim.cim.eta_rot_d<<0,0,(scenario==0?0.:2.8);
  sim.cim.eta_rot=sim.cim.eta_rot_d+Vector3d(scenario==0?1.0471975512:.4,scenario==2?.35:0.,scenario==3?2.9:.1);
  sim.cim.eta_rot(2)=wrapAngleToMinusPiAndPi(sim.cim.eta_rot(2));
  Matrix3d J=inertia_matrix_q;if(scenario>0){J(0,2)+=.0002;J(2,0)+=.0002;J(1,1)*=1.02;}
  double max_pitch=0,max_theta=0;Eigen::internal::set_is_malloc_allowed(false);
  for(int tick=0;tick<10000;++tick){
   sim.calculate();const Vector3d tau=sim.cim.tau_rot;
   Matrix<double,6,1>x;x<<sim.cim.eta_rot,sim.cim.omega_rot;
   for(int k=0;k<5;++k){const auto k1=plant(x,tau,J);const auto k2=plant((x+.001*k1).eval(),tau,J);const auto k3=plant((x+.001*k2).eval(),tau,J);const auto k4=plant((x+.002*k3).eval(),tau,J);x+=.002/6*(k1+2*k2+2*k3+k4);}
   x(2)=wrapAngleToMinusPiAndPi(x(2));
   sim.cim.eta_rot=x.head<3>();sim.cim.omega_rot=x.tail<3>();
   sim.csm.e_rot_eta_I+=.01*sim.cim.e_rot_eta;sim.csm.e_rot_omega_ref_I+=.01*sim.cim.e_rot_omega_ref;sim.csm.omega_rot_ref+=.01*sim.cim.omega_rot_ref_dot;
   sim.csm.K_hat_x_rot+=.01*sim.cim.K_hat_x_rot_dot;sim.csm.K_hat_r_rot+=.01*sim.cim.K_hat_r_rot_dot;sim.csm.Theta_hat_rot+=.01*sim.cim.Theta_hat_rot_dot;
   if constexpr(PROJECTION_ENABLED){sim.cip.discrete_projection_x_rot.project(sim.csm.K_hat_x_rot);sim.cip.discrete_projection_r_rot.project(sim.csm.K_hat_r_rot);sim.cip.discrete_projection_Theta_rot.project(sim.csm.Theta_hat_rot);}
   max_pitch=std::max(max_pitch,std::abs(x(1)));max_theta=std::max(max_theta,sim.csm.Theta_hat_rot.norm());
   check(x.allFinite()&&std::abs(x(1))<1.5,"sampled fixture stays finite in its Euler chart");
  }
  sim.calculate();Eigen::internal::set_is_malloc_allowed(true);
  check(sim.cim.e_rot_eta.norm()<.03&&sim.cim.s_rot.norm()<.03,"sampled static-command error decay");
  if constexpr(PROJECTION_ENABLED)check(max_theta<=.25,"sampled parameter containment");
  std::cout<<"sampled scenario "<<scenario<<": angle error "<<sim.cim.e_rot_eta.norm()<<", s "<<sim.cim.s_rot.norm()<<", peak pitch "<<max_pitch<<", peak Theta "<<max_theta<<"\n";
 }
 std::cout<<"PASS projection="<<PROJECTION_ENABLED<<" checks="<<checks<<" active projections="<<active<<" identity residual="<<worst_identity<<" upper energy residual="<<worst_energy<<"\n";
}
'''
code=code.replace('WEIGHTS',weights).replace('STARTUP',startup);(out/'check.cpp').write_text(code)
deps=Path(sys.argv[2]).resolve() if len(sys.argv)>2 else inc/'utils'
for enabled in [1,0]:
 binary=out/('check_'+str(enabled))
 cmd=['g++','-std=c++17','-O1','-g0','-Wall','-Wextra','-Werror','-pedantic','-fsanitize=undefined','-fno-sanitize-recover=all','-DPROJECTION_ENABLED='+str(enabled),'-isystem',str(deps/'eigen'),'-isystem',str(deps/'json/single_include'),'-I'+str(out),'-I'+str(inc/'utils/flightstack_helpers'),'-I'+str(inc/'utils/adaptive_laws/operators'),str(out/'check.cpp'),'-o',str(binary)]
 subprocess.run(cmd,check=True);subprocess.run([str(binary),str(p)],check=True)
```

### Reproduce the dimension-adjusted regression checks

The historical regressor/FS-028/WNG-003 blocks earlier in this document retain their original dimensions and results. Save the following driver as `check_euler_regressions.py` outside the repository. Run `python check_euler_regressions.py /absolute/path/to/checkout`, optionally followed by an existing dependency directory. It extracts those historical blocks and adjusts only their expected dimensions/offsets for the current controller. It runs all three by default; after an explicit dependency path, optional names `regressor`, `containment` and `projection` select individual suites. It does not edit the checkout. The regressor block produces the same C++ fixture as the executed dimension-adjusted harness; the two projection blocks match their executed scripts with the stated dimension substitutions.

```python
from pathlib import Path
import re, subprocess, sys
root=Path(sys.argv[1]).resolve();out=Path(__file__).resolve().parent
text=(root/'docs/audit-review/2026-12-10/Findings.md').read_text()
blocks=re.findall(r'^```python\n(.*?)^```',text,re.M|re.S)
selected=set(sys.argv[3:]) if len(sys.argv)>3 else {'regressor','containment','projection'}
for name,needle in [('regressor','oldbasis=fn(old,'),('containment',"out = Path(__file__).resolve().parent / 'fs028_qrbp_validation'"),('projection',"root=Path(sys.argv[1]).resolve();out=Path(__file__).resolve().parent/'wng003_qrbp_validation'")]:
 if name not in selected:continue
 matches=[b for b in blocks if any(line.startswith(needle) for line in b.splitlines())];assert len(matches)==1,(name,len(matches));code=matches[0]
 if name=='regressor':
  code=code.replace('Gamma_Theta_rot.rows()==12','Gamma_Theta_rot.rows()==14').replace('h.cip.Gamma_Theta_rot,0.01*Matrix<double,12,12>','h.cip.Gamma_Theta_rot,0.01*Matrix<double,14,14>').replace('NSI==148','NSI==154').replace('Theta_hat_rot(11,2)==147.25','Theta_hat_rot(13,2)==153.25').replace('h.dy[147]','h.dy[153]')
 elif name=='containment':code=code.replace('148','154')
 else:code=code.replace('Matrix<double,117,1>','Matrix<double,123,1>')
 p=out/('check_euler_'+name+'.py');p.write_text(code)
 command=[sys.executable,str(p),str(root)]
 if len(sys.argv)>2:command.append(sys.argv[2])
 subprocess.run(command,check=True)
```

## CS-07 / FS-017 / FS-032: non-Euler QRBP proposal reusing YAW-06

**Severity:** High for the requested all-attitude capability; this is a design continuation of existing findings, not a newly discovered defect or a reopening of their register rows.

**Baseline:** `dev cf597e7`, which Dr. L'Afflitto reported successfully pushed. Prepared December 10, 2026 (America/New_York); individual message times were not supplied.

**Request:** After the Euler cleanup was pushed, Dr. L'Afflitto authorized proceeding with an alternative without restrictions on actual or planned attitude, and specified: “Try to use most of the work done in the chat ‘FS-017 YAW-06 Review’.”

**Implemented:** Documentation and scratch host checks only. No production source, gain file, controller selector, filter, actuator interface or integration rate is changed by this increment. The proposed diffs below are for Giri's review. The existing Euler repairs remain the comparison baseline. FS-026 remains a note to Giri without action.

**Recommendation for Giri:** Use the already integrated QRBP `MRAC_GEOMETRIC` entry and its common quaternion kernel as the implementation host. Reuse the reference model, direct adaptive law, complete-storage branch switch, optional attitude transient, generator and manifold update. Instantiate the existing kernel with eleven moment functions to carry forward the empirical moment space reviewed in CS-07. Keep the original raw adaptive law as the exact-matching baseline. A separately identified, centered constant-leakage extension below provides a conditional practical bound for persistent moment residuals; it is a proposal requiring its own settings, not an automatic import of the Euler robustification.

### 1. What carries over from FS-017 / YAW-06

The source of the reusable work is [derivation.md](derivation.md), especially Sections 2–6, 8 and 12, and `_hybrid_mrac_` in `src/acsl_flight/include/utils/flightstack_helpers/control_law_helpers.hpp`. Those equations and that source are left intact. This section specifies the QRBP adapter and distinguishes the additional robustness result from the earlier derivation.

| Component | Reused work | QRBP treatment |
|---|---|---|
| Actual attitude and rate | Unit quaternion / rotation matrix and body rate | Feed measured `cim.Rji` and `cim.omega` directly; no Euler Jacobian |
| Ordinary attitude model | `evaluate`, Section 3 | Same transported rate/acceleration model and reference branch |
| Direct adaptive tracking | `evaluate`, Section 4 | Same torque and three independent matrix updates; instantiate `N=11` |
| Half-turn handling | Complete-storage switch, Section 4 | Same rate-dependent switching function; no excluded attitude-error angle |
| Two-layer option | Autonomous attitude transient, Section 6 | Same state, initialization and composition; no redesign |
| Force/heading reference | `evaluateGenerator`, Section 12 | Same zero-force continuation, heading relaxation and antipodal transport |
| Discretization | `advance` and `advanceGenerator`, Section 12.13 | Same held derivatives and unit-quaternion increments at 100 Hz |
| Nominal moment | Existing QRBP aerodynamic dynamic inversion | Pass the same body-frame known moment to the kernel |
| Uncertain moment functions | Generic `N`-row kernel; CS-07 candidate | Five full-inertia gyro functions plus six empirical aerodynamic functions |
| Outer position architecture | Existing single-layer, two-layer or Theorem 10.2 choices | Preserve the selected choice and its stated assumptions; do not claim a new cascade theorem |

The present QRBP geometric adapter uses eight moment functions: the same five gyro functions and three coefficient-weighted wing functions. The proposed eleven-function adapter **changes the aerodynamic residual model**. Its six functions are the ones retained in the audited Euler controller; they are not asserted to contain the three existing coefficient-weighted functions as a subspace. The nominal aerodynamic moment still cancels explicitly. Mismatch outside the selected residual span is retained as $d_R$ below.

The geometry entry also retains its own position regressors. In particular, its two-function wind-frame position model is not automatically replaced by the nine-entry force basis repaired in `MRAC_OMEGA`. This proposal concerns the shared attitude/reference interface; transferring the corrected Euler outer controller into that host would be a separate, explicit adapter change and review. No outer-loop equivalence is assumed.

### 2. Attitude-domain requirement and command interface

Let $R\in SO(3)$ map body coordinates into inertial coordinates, and let $\omega$ be the body angular velocity. Use

$$
\dot R=R[\omega]_\times,\qquad
q\in S^3,\quad R(q)=R(-q).
$$

The controller never inverts an Euler rate map, divides by an attitude-dependent cosine, or restricts roll, pitch, heading or attitude error to a chart. Vertical attitudes, inverted attitudes, exact half-turn errors and repeated rotations are in its domain. The quaternion norm constraint describes the representation; it is not a vehicle-attitude constraint.

Use two clearly defined sources for the desired triple $(R_d,\omega_d,\alpha_d)$:

1. **Position/heading mission:** reuse the already integrated dynamic force/heading generator. Its scalar heading request is a direction objective, not an Euler parametrization of actual or generated attitude.
2. **Full-attitude mission:** accept a planned unit quaternion and angular derivatives expressed in its desired body frame, satisfying $\dot q_d=\tfrac12q_d\otimes(0,\omega_d)$ and $\dot\omega_d=\alpha_d$. Pass their rotation matrix and derivatives directly to the same attitude-model input. A quaternion trajectory interface in the flight node remains implementation work; the existing kernel already accepts this triple and the host checks exercise it. Do not obtain this triple by differentiating wrapped Euler angles.

Choose the command source before control starts. A full-attitude mission must also supply a compatible thrust/force plan; the attitude kernel cannot make independently arbitrary force and attitude commands realizable by an underactuated vehicle. This is a physical compatibility condition, not an attitude-domain exclusion. The theory requires bounded, kinematically consistent reference rates/accelerations and regular inputs. It does not require the reference orientations to avoid any part of $SO(3)$.

Quaternion sign is a retained lift, separate from the controller's discrete branch state. Under $q_e\mapsto-q_e$, also transform $h\mapsto-h$; torque and physical trajectories are invariant. Do not enforce a positive scalar part at every sample. The existing `continuousLift` and hysteretic branch states supply this bookkeeping.

### 3. QRBP reduced moment regressor and exact matching

Write the rotational plant as

$$
J\dot\omega=\tau+\tau_0+W_*^\top\phi_R+d_R,
\qquad J=J^\top\succ0,\qquad B=J^{-1}.
$$

$J$ and $W_*$ are unknown constants. The supplied $\tau_0$ is the nominal body-frame aerodynamic moment already evaluated by QRBP; the controller subtracts it once. The total gyroscopic term is included in $W_*^\top\phi_R$, not subtracted separately again. Put $\omega=(p,q,r)^\top$ and use

$$
\phi_g=\begin{bmatrix}p^2-r^2\\q^2-r^2\\pq\\pr\\qr\end{bmatrix},\quad
\phi_a=V_a^2\begin{bmatrix}1\\\cos\alpha\\\sin\beta\\\cos\beta\\\sin\alpha\sin\beta\\\sin\alpha\cos\beta\end{bmatrix},\quad
\phi_R=\begin{bmatrix}\phi_g\\\phi_a\end{bmatrix}\in\mathbb R^{11}.
$$

$\alpha,\beta$ describe airflow, not attitude coordinates. Ideally $V_a$ is air-relative speed. If the available calculation uses ground-relative velocity, the resulting wind/model mismatch belongs in $d_R$. At zero airspeed the entire aerodynamic basis vanishes; the implementation must use the existing well-defined airflow handling, not introduce division by speed to form this basis. The WNG-005 endpoint correction remains applicable.

For

$$
J=\begin{bmatrix}a&d&e\\d&b&f\\e&f&c\end{bmatrix},\qquad
W_g(J)=\begin{bmatrix}
0&e&-d\\-f&0&d\\-e&f&a-b\\d&c-a&-f\\b-c&-d&e
\end{bmatrix},
$$

the exact identity is $W_g(J)^\top\phi_g=-\omega\times J\omega$. Thus

$$
W_*=\begin{bmatrix}W_g(J)\\W_a^*\end{bmatrix},\qquad
\tau_a-\tau_0=W_a^{*\top}\phi_a+d_R.
$$

The gyro span is exact for any constant symmetric inertia, including off-diagonal entries. The six aerodynamic functions retain lateral dependence, relevant to the small vertical surfaces. Their physical adequacy, coefficient constancy and residual bound require QRBP data; this algebra does not establish them. The eleven scalar functions are independent over their full variable domain, but that does not imply persistent excitation along a particular flight.

No baseline torque is appended to this regressor. Its five gyro entries already include the full $J$ gyro term. Initialization with $W_g(J_0)$ supplies nominal gyro compensation through the same adaptive torque channel.

### 4. Reference model and optional second layer: unchanged

The ordinary model uses $Q_m=R_d^\top R_m$, a retained quaternion $(\eta_m,\epsilon_m)$, $\nu_m=Q_m^\top\omega_d$ and $e_m=\omega_m-\nu_m$:

$$
\dot R_m=R_m[\omega_m]_\times,\qquad
a_m=\dot\omega_m=Q_m^\top\alpha_d-\omega_m\times\nu_m-D_m e_m-k_m h_m\epsilon_m.
$$

$D_m$ is positive diagonal; its entries need not be equal. With $k_m>0$, $0<\delta_m<1$, switch $h_m^+=\operatorname{sign}(\eta_m)$ when $h_m\eta_m\le-\delta_m$. Physical states do not jump. The reused storage

$$
V_m=2k_m(1-h_m\eta_m)+\tfrac12\|e_m\|^2
$$

satisfies $\dot V_m=-e_m^\top D_m e_m$ and $\Delta V_m\le-4k_m\delta_m$ at a branch jump. Its autonomous error dynamics converge physically to the desired attitude/rate from every initial orientation.

For the single-layer option, use $(R_c,\omega_c,a_c)=(R_m,\omega_m,a_m)$ and initialize $(R_m,\omega_m)=(R,\omega)$ as in FS-017.

For the existing two-layer option, retain the autonomous relative attitude $Q_t$ with quaternion $(\eta_t,\epsilon_t)$, relative rate $e_t$, and $s_t=e_t+\lambda h_t\epsilon_t$:

$$
\dot Q_t=Q_t[e_t]_\times,\qquad
\dot e_t=-D_s s_t-kh_t\epsilon_t-
\frac{\lambda h_t}{2}(\eta_t I+[\epsilon_t]_\times)e_t.
$$

Use the same complete-storage branch rule as Section 5 below, with transient variables. Compose

$$
R_c=R_mQ_t,\qquad
\omega_c=Q_t^\top\omega_m+e_t,\qquad
a_c=Q_t^\top a_m-e_t\times(Q_t^\top\omega_m)+\dot e_t.
$$

Initialize $(R_m,\omega_m)=(R_d,\omega_d)$, $Q_t=R_m^\top R$ and $e_t=\omega-Q_t^\top\omega_m$. Thereafter the transient evolves autonomously; measured error must not overwrite it. Section 6 of the earlier derivation provides its flow, jump and exponential-storage proof. This option introduces no additional QRBP-specific equations.

### 5. Reused direct adaptive controller, dimensions and branch rule

For either target, let $Q=R_c^\top R$ have retained quaternion $(\eta,\epsilon)$, and define

$$
\nu=Q^\top\omega_c,\qquad e_\omega=\omega-\nu,\qquad
\dot\epsilon=\tfrac12(\eta I+[\epsilon]_\times)e_\omega,
$$

$$
s=e_\omega+\lambda h\epsilon,\qquad
r_c=Q^\top a_c-\omega\times\nu-\lambda h\dot\epsilon-kh\epsilon.
$$

The already implemented torque and raw direct adaptive laws become

$$
\tau=\widehat K_s^\top s+\widehat K_r^\top r_c-\widehat\Theta^\top\phi_R-\tau_0,
$$

$$
\dot{\widehat K}_s=-\Gamma_s ss^\top,\qquad
\dot{\widehat K}_r=-\Gamma_r r_cs^\top,\qquad
\dot{\widehat\Theta}=\Gamma_\Theta\phi_Rs^\top.
$$

The matching equations are

$$
BK_s^{*\top}=-D_s,\qquad BK_r^{*\top}=I,\qquad
B(\Theta^*-W_*)^\top=0,
$$

hence

$$
K_s^*=-D_sJ,\qquad K_r^*=J,\qquad\Theta^*=W_*.
$$

The order $-D_sJ$ matters: its transpose is $-JD_s$. No commutation of $J$ and $D_s$ is assumed. The estimates are independent controller matrices; $\widehat K_r$ is neither constrained to a physical inertia nor inverted online.

| Quantity | Dimension | Role |
|---|---:|---|
| $s,r_c,\tau$ | $3\times1$ | Composite error, acceleration regressor, moment |
| $\phi_R$ | $11\times1$ | Five gyro and six aerodynamic functions |
| $\widehat K_s,\widehat K_r$ | $3\times3$ each | Independent direct gains |
| $\widehat\Theta$ | $11\times3$ | Moment-function gains |
| $\Gamma_s,\Gamma_r$ | $3\times3$ SPD each | Row adaptation metrics |
| $\Gamma_\Theta$ | $11\times11$ SPD | Row adaptation metric |
| $D_s,D_m$ | $3\times3$ positive diagonal | Independent axis damping |
| $k,k_m,\lambda$ | Positive scalars | Attitude feedback and composite-error weights |

Initialize $K_{s0}=-D_sJ_0$, $K_{r0}=J_0$, $\Theta_0=[W_g(J_0)^\top\;0_{3\times6}]^\top$. This is the existing kernel initialization with a larger zero aerodynamic tail. The rotational adaptive state has $9+9+33=51$ real entries, nine more than the present eight-function instance. It has no relationship to the Euler controller's 14-row augmented Theta buffer.

For $\widetilde X=\widehat X-X^*$ define

$$
\mathcal W_X=\operatorname{tr}(B\widetilde X^\top\Gamma_X^{-1}\widetilde X),\qquad
V=2k(1-h\eta)+\tfrac12\|s\|^2+\tfrac12\sum_X\mathcal W_X.
$$

Each parameter term is a positive quadratic form. Substitution gives

$$
\dot s=-D_s s-kh\epsilon+
B(\widetilde K_s^\top s+\widetilde K_r^\top r_c-\widetilde\Theta^\top\phi_R+d_R),
$$

and the updates cancel all three parameter cross terms:

$$
\dot V=-s^\top D_s s-k\lambda\|\epsilon\|^2+s^\top B d_R.
$$

Retain the **complete-storage** switch

$$
g=\eta-\frac{\lambda}{2k}e_\omega^\top\epsilon,\qquad
C=\{hg\ge-\delta\},\quad D=\{hg\le-\delta\},\quad
h^+=\operatorname{sign}(g),\quad0<\delta<1.
$$

Use jump priority at the shared boundary, as in the implementation. No physical state or adaptive matrix jumps, but $s$ changes with $h$. Direct expansion gives

$$
\Delta V=4khg\le-4k\delta.
$$

Switching on $\eta$ alone would omit the kinetic/composite-error change and would not preserve this argument. The retained switch handles the exact half-turn case without excluding it; at $\eta=0$, $\|\epsilon\|=1$, the restoring error has not vanished. Reference/transient initialization also retains that physical error. The nominal half-turn fixtures explicitly check a nonzero initial restoring torque.

For $d_R=0$, bounded reference derivatives and the regularity assumptions in the earlier derivation, this gives bounded adaptive matrices and physical attitude/rate convergence from all initial orientations. It does not imply parameter identification or a user-prescribed adaptive convergence rate. The prior finite-energy residual qualifications also remain available. Bounded persistent $d_R$ alone does not give a parameter-drift guarantee for this raw update.

### 6. Optional robust extension: centered constant leakage

This subsection is additional to FS-017. It is separated so that Giri can compare the unchanged raw law with a robust alternative. It does not select flight values or modify the current gains.

**Why the Euler projection is not copied:** The parameter storage here has the unknown right-hand metric $B$, whereas the repaired Euler controller uses its inertia-weighted tracking energy and a different parameter metric. The weighted row projector established for that Euler proof does not generally satisfy

$$
\operatorname{tr}\{B(\widehat X-X^*)^\top\Gamma_X^{-1}
[\operatorname{Proj}_{\Gamma_X}(\widehat X,Y)-Y]\}\le0.
$$

The host counterexample uses $\Gamma=I_{11}$, $B=\operatorname{diag}(1000,100,100)$, an estimate with sixth row $(0.12,0.12,0)$ and other rows zero, and $Y=\widehat X$. The ideal first five rows are $W_g(B^{-1})$; its sixth row is the vector $\widehat X_{6,:}B$ normalized to length $0.149$. Its full Frobenius norm is $0.149543<0.15$, inside the declared inner ball. With squared inner radius $0.0225$ and shell width parameter $0.04$, the purported contraction contribution is **+0.335345**. Thus ideal-set membership and a correct row metric alone are insufficient here. This is a compatibility observation for a new controller, not a defect in the Euler fix.

A small extension that preserves the torque, reference models and jump rule is

$$
\dot{\widehat X}=Y_X-\sigma_X(\widehat X-X_0),
\qquad X\in\{K_s,K_r,\Theta\},\qquad\sigma_X>0,
$$

where $Y_X$ is the corresponding raw update and $X_0$ is the fixed nominal initialization above. Each $\sigma_X$ is a scalar with units of inverse time. The leakage is **outside** $\Gamma_X$; multiplying it by a full row gain would change the following proof. No norm-of-error multiplier, dead zone or projection is implicitly retained.

Let

$$
\mathcal W_{0X}=\operatorname{tr}\{B(X_0-X^*)^\top\Gamma_X^{-1}(X_0-X^*)\}.
$$

The same positive inner product and Young's inequality give

$$
-\sigma_X\operatorname{tr}\{B\widetilde X^\top\Gamma_X^{-1}(\widehat X-X_0)\}
\le-\frac{\sigma_X}{2}\mathcal W_X+\frac{\sigma_X}{2}\mathcal W_{0X}.
$$

Assume a justified uniform moment-residual bound $\|d_R\|\le\bar d$ and an inverse-inertia bound $\|B\|\le\bar b$. These bounds are needed to certify the conclusion, not to invert an estimated inertia in the controller. With $d_s=\lambda_{\min}(D_s)>0$,

$$
s^\top B d_R\le\frac{d_s}{2}\|s\|^2+
\frac{\bar b^2\bar d^2}{2d_s},
$$

so

$$
\dot V\le-\frac{d_s}{2}\|s\|^2-k\lambda\|\epsilon\|^2
-\frac12\sum_X\sigma_X\mathcal W_X+C_0,
\quad
C_0=\frac{\bar b^2\bar d^2}{2d_s}+\frac12\sum_X\sigma_X\mathcal W_{0X}.
$$

Reuse the full-flow-set bound proved for the identical transient storage in Section 6 of the earlier derivation:

$$
2k(1-h\eta)+\tfrac12\|s\|^2
\le C_\epsilon\|\epsilon\|^2+C_s\|s\|^2,\qquad
C_\epsilon=\frac{\max\{4k,6\lambda^2\}}{1-\delta},\quad
C_s=\frac12+\frac2{1-\delta}.
$$

This holds on the complete flow set, not just a small-attitude neighborhood. Therefore

$$
\dot V\le-cV+C_0,\qquad
c=\min\left\{\frac{d_s}{2C_s},\frac{k\lambda}{C_\epsilon},
\sigma_s,\sigma_r,\sigma_\Theta\right\}>0.
$$

The parameter estimates still do not jump and the original jump decrease is unchanged. For the corrective tracking storage, including an immediate nonincreasing jump if the initial logic state is outside the flow set,

$$
V(t,j)\le e^{-ct}V(0,0)+\frac{C_0}{c}(1-e^{-ct}).
$$

The tracking branch jump count on a finite interval obeys $N(t)\le[V(0,0)+C_0t]/(4k\delta)$. Bounded reference rates and regressors bounded on bounded states then give bounded rotational states/parameters and exclude finite-time accumulation of these tracking jumps. The reference and autonomous transient keep their earlier separate bounds. This is a conditional global practical result for the rotational subsystem, without an attitude-domain restriction.

For a numerical certificate, bound $\mathcal W_{0X}$ over the declared inertia/coefficient uncertainty set as well; nominal centers are not the unknown ideals. Nonzero leakage can bias exact-model tracking when those centers differ from the ideals. It is not appropriate to promise zero asymptotic error for this option or to copy the Euler e-modification numbers into its $\sigma_X$. The bound is not a prescribed hard parameter radius, and is not the completed-step containment guarantee from FS-028. A fixed-step realization still needs sampled analysis and testing.

### 7. Reuse the existing nonsingular attitude generator

Section 12 already supplies the necessary construction. Its output is a product of the force frame and a rotation about that frame's third axis, $R_g=HZ$. With $\omega_F,\alpha_F$ expressed in $H$ and scalar heading rate $\nu_h$,

$$
\omega_g=Z^\top\omega_F+\nu_h e_3,\qquad
\alpha_g=Z^\top\alpha_F-\nu_h e_3\times(Z^\top\omega_F)+\dot\nu_h e_3.
$$

These satisfy $\dot R_g=R_g[\omega_g]_\times$ and $\dot\omega_g=\alpha_g$ along continuous flows. The implementation supplies all three signals together. An independent attenuating acceleration filter would break that exact triple; the new path should use the existing generator outputs directly. This does not alter the old Euler FS-026 filters.

At zero requested force, set $T=\|\mu\|=0$ and continue the generator attitude/rate states with their existing damping. At heading/thrust alignment, relax the underdetermined heading correction using the retained state. At antipodal force-direction transport, use the already implemented retained bridge chart. These rules resolve undefined command geometry without excluding an actual or desired vehicle orientation. Their force/projection thresholds and branch hysteresis are not vehicle attitude bounds. The initial fallback mission quaternion can be any unit quaternion; it is not reset to measured attitude to remove an initial error.

The actual force delivered to the position loop is still coupled to attitude. In position/heading mode,

$$
\Delta_g=-TR_ge_3-\mu,\qquad
\Delta_{\rm att}=-T(R-R_g)e_3,\qquad
\Delta_F=\Delta_g+\Delta_{\rm att}=-TRe_3-\mu.
$$

For every actual and generated orientation, $\|\Delta_F\|\le2T$ because $T=\|\mu\|$. This global pointwise bound replaces any need to restrict attitude error for a geometric force bound; it is not a uniform disturbance certificate unless $T$ itself has a justified bound. Additional force-model and actuator errors must also be included. In full-attitude mode the analogous bound is $T+\|\mu\|$ unless its thrust plan also sets $T=\|\mu\|$.

Do not assume that the outer loop is stable, hence its force command bounded, in a proof intended to establish that same outer-loop stability. The prior cascade qualifications in Sections 8 and 12 remain. In particular, a persistent generator force residual need not have finite energy, and the old outer-loop Theorem 10.2 guarantee needs its declared residual bound to include attitude/generator and actuator effects. This proposal does not certify the complete underactuated vehicle or impose a new thrust clamp.

### 8. Minimal implementation proposal for Giri

The following diff shows the complete basis/dimension change in the existing QRBP geometric adapter. It is **documentation only** and is not a complete flight release: the selected rotational gain block needs an explicitly supplied $11\times11$ `Gamma_Theta`, and the full-attitude mission input and optional leakage each require their own integration step. The common raw kernel itself needs no modification.

```diff
--- a/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_members.hpp
+++ b/src/acsl_flight/include/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC_members.hpp
@@ -82,3 +82,3 @@
-    _hybrid_mrac_::Parameters<8> rotation; // Direct attitude MRAC gains and startup architecture choice.
+    _hybrid_mrac_::Parameters<11> rotation; // Direct attitude MRAC gains and startup architecture choice.
   _hybrid_mrac_::TranslationParameters<2> translation; // Two-layer position reference/transient and adaptation gains.
   _hybrid_mrac_::VSTranslationParameters<2> vs_translation; // Clamping gains, uncertainty bounds and weighted projection sets.
@@ -99,3 +99,3 @@
-  _hybrid_mrac_::State<8> rotation; // Attitude reference/transient states and direct adaptive gains.
+  _hybrid_mrac_::State<11> rotation; // Attitude reference/transient states and direct adaptive gains.
   _hybrid_mrac_::TranslationState<2> translation; // Two-layer position states and direct adaptive gains.
   _hybrid_mrac_::VSTranslationState<2> vs_translation; // Position reference and stacked direct gains for clamping MRAC.
@@ -153,6 +153,6 @@
   Quaterniond q;                                          // Quaternion
   Matrix<double, 3, 1> omega;                             // Angular velocity
-  _hybrid_mrac_::Output<8> rotation; // Current torque, attitude errors and held adaptive derivatives.
+  _hybrid_mrac_::Output<11> rotation; // Current torque, attitude errors and held adaptive derivatives.
   _hybrid_mrac_::TranslationOutput<2> translation; // Two-layer force, errors and held adaptive derivatives.
   _hybrid_mrac_::VSTranslationOutput<2> vs_translation; // Clamped force, error and projected adaptive derivatives.
   Matrix<double, 3, 1> tau_rot_baseline;
--- a/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC.cpp
+++ b/src/acsl_flight/src/control/platforms/qrbp/control_algorithms/MRAC_GEOMETRIC/MRAC_GEOMETRIC.cpp
@@ -98,7 +98,7 @@
   // Select the position and attitude reference architecture during construction.
   try {
     cip.generator = _hybrid_mrac_::readGeneratorParameters(j.at("ATTITUDE_GENERATOR"));
-    cip.rotation = _hybrid_mrac_::readControllerParameters<8>(j, inertia_matrix_q, false);
+    cip.rotation = _hybrid_mrac_::readControllerParameters<11>(j, inertia_matrix_q, false);
     if (cip.rotation.two_layer) {
       cip.translation = _hybrid_mrac_::readTranslationParameters<2>(j.at("TWO_LAYER_TRANSLATIONAL"), MASS);
     } else if (cip.rotation.variable_structure_outer) {
@@ -497,18 +497,15 @@
 // Compute the rotational control
 void mrac_geometric::compute_rotational_control()
 {
-  Matrix<double, 8, 1> phi;
+  Matrix<double, 11, 1> phi;
   // Independent body-rate products occupy the first five regressor entries.
   phi.head<5>() = _hybrid_mrac_::gyroscopicRegressor(cim.omega);
   const double v_norm_sq = cim.aero_states.v_norm_sq;
   const double sa = std::sin(cim.aero_states.alpha), ca = std::cos(cim.aero_states.alpha);
   const double sb = std::sin(cim.aero_states.beta), cb = std::cos(cim.aero_states.beta);
-  const double cl_w = cim.aero_coeff.Cl_up + cim.aero_coeff.Cl_lw;
-  const double cd_w = cim.aero_coeff.Cd_up + cim.aero_coeff.Cd_lw;
-  const double cm_w = cim.aero_coeff.Cm_up + cim.aero_coeff.Cm_lw;
-  // The final three entries capture the platform aerodynamic moment functions.
-  phi.tail<3>() << v_norm_sq*cm_w, v_norm_sq*sb*cd_w,
-                   v_norm_sq*(ca*cl_w+cb*sa*cd_w);
+  // Airflow functions retain longitudinal and lateral moment dependence.
+  phi.tail<6>() << v_norm_sq, v_norm_sq*ca, v_norm_sq*sb, v_norm_sq*cb,
+                   v_norm_sq*sa*sb, v_norm_sq*sa*cb;
   cim.rotation = _hybrid_mrac_::evaluate(cip.rotation, csm.rotation, cim.Rji, cim.omega,
                                         cim.R_d, cim.omega_d, cim.alpha_d, phi, cim.aero_dyn.inner_loop_dynamic_inv);
   cim.tau_rot_baseline = cim.rotation.nominal_torque;
```

`HYBRID_ROTATIONAL` and `HYBRID_ROTATIONAL_2L` currently contain null tuning placeholders. Continue the existing startup contract: the selected block must be filled and dimension-checked before the control timer starts. No numerical flight gains are selected here. Existing Euler gains are not numerically or dimensionally interchangeable with these blocks. The shape-driven logger already iterates over `rotation.phi` and `rotation.Theta`; the new instance adds three regressor fields and nine adaptive-matrix fields. Verify matching header/data lengths when compiling the actual adapter.

For a separately selected leakage version, a local derivative adjustment immediately after `evaluate` implements Section 6; its three positive scalars would be read and checked during construction. The following illustrative code is kept out of the shared default so it cannot silently change QUADM or X8:

```cpp
// Center each direct gain at its fixed nominal initialization.
cim.rotation.K_s_dot -= sigma_s * (csm.rotation.K_s + cip.rotation.D_s * cip.rotation.J_0);
cim.rotation.K_r_dot -= sigma_r * (csm.rotation.K_r - cip.rotation.J_0);
Matrix<double, 11, 3> theta_center = Matrix<double, 11, 3>::Zero();
theta_center.topRows<5>() = _hybrid_mrac_::gyroscopicCoefficients(cip.rotation.J_0);
cim.rotation.Theta_dot -= sigma_theta * (csm.rotation.Theta - theta_center);
```

Here `sigma_s`, `sigma_r` and `sigma_theta` denote proposed configuration values, not existing fields. Cache `theta_center` during initialization in an implementation. The raw mode omits these three adjustments. No runtime inertia estimate, inverse, allocation, filter, saturation or abort is required. Increasing the basis adds fixed-size arithmetic and nine adaptive states; optional leakage adds scalar-matrix updates. Target execution cost remains to be measured at the unchanged 100 Hz rate.

Implement the full-attitude command source in the existing trajectory/controller interface after its data source is selected: write `cim.R_d`, `cim.R_d_dot=R_d[omega_d]_x`, `cim.omega_d`, `cim.omega_d_in_K` and `cim.alpha_d` from the same planned triple, and set `cim.u(0)` from its compatible thrust plan. The attitude kernel requires no change. The existing position/heading `compute_u1_R_d` remains the other source. Do not blend sources or start differentiating wrapped angles as an interim solution.

### 9. Evidence, scope and next acceptance steps

The suite passed **458,427 checks**. The principal results are:

| Check | Evidence |
|---|---|
| Reused raw MRAC / reference / transient identities | 6,000 randomized eleven-function cases with full, noncommuting SPD inertia and row gains; branch-energy identities and quaternion sign covariance |
| New residual/leakage identities | 6,000 additional randomized cases; largest normalized equality residual $9.87\times10^{-16}$; no practical-bound violation |
| Projection compatibility | Positive right-metric contribution $0.335345$ despite ideal inner-ball membership; no claim that the Euler projection proof transfers |
| Actual/planned attitude coverage | 450 orientation pairs across all three axes at $0,\pm90^\circ,\pm180^\circ$, in single- and two-layer modes |
| Rigid-body tracking at 100 Hz | 24 runs of 40 s: exact half-turn starts about each axis, static or repeatedly rotating commands, raw or proposed leakage law, single or two layers |
| Tracking results | Largest final physical attitude error $0.000969760$ rad (approximately $0.0556^\circ$); peak $\|\widehat\Theta\|_F=0.0140568$ in those synthetic runs |
| Generator exceptional geometry | 18 zero-force, heading-alignment and antipodal cases through the unchanged generator |
| Reused branch checks | 2,750 tracking, 1,375 transient and 2,330 ordinary-reference jumps in the randomized raw-law suite |

The rotating commands use a constant desired-body pitch-axis rate of $0.3$ rad/s over 40 s, with a nontrivial initial orientation. They execute 12 radians of relative rotation without an Euler chart. The separate 450-pair checks include exact actual and planned vertical attitudes. The motion fixtures include a 10% inertia scaling, an off-diagonal perturbation, all six aerodynamic functions and, in the leakage cases, a small persistent moment disturbance. They do not exercise the full force/attitude vehicle cascade.

These checks use the unchanged production `_hybrid_mrac_` helpers instantiated with `N=11`, plus the proposed leakage adjustment inside the host harness. They do not compile or execute a changed ROS flight-node adapter. Synthetic gains, inertia perturbations, aerodynamic coefficients and disturbances belong only to the documented fixture; they are not tuning recommendations. The tests use GCC C++17 with warnings as errors, undefined-behavior sanitization and Eigen allocation guards around kernel evaluation/advance.

The next implementation increment should first integrate the QRBP basis/dimensions and coherent command triple, then run the actual adapter/logger checks and `colcon build --packages-select acsl_flight`. Evaluate the raw and, if chosen, leakage versions separately. Before a vehicle acceptance claim, establish aerodynamic residual bounds from the QRBP model/data, preserve frame consistency, assess the full outer/inner cascade and force/actuator residuals, measure timing, and test in SIL/HIL. No new attitude exclusion should be introduced to make those tests pass.

**Confidence:** The matching identities, metric compatibility counterexample and continuous-time leakage bound are derived and checked numerically. All-attitude representation and switching reuse are confirmed in the existing source. Physical model adequacy, flight tuning, sampled stability and full-vehicle performance are not established here. Giri's register statuses remain unchanged.

### 10. Primary references and provenance

The project-specific laws, switching storage, two-layer model and generator are reused from the repository's FS-017/YAW-06 [derivation.md](derivation.md), not reattributed to a new design. Hybrid quaternion control is consistent with the established distinction between global hybrid attitude control and the obstruction to smooth global stabilization on $SO(3)$:

- C. G. Mayhew, R. G. Sanfelice and A. R. Teel, “Quaternion-Based Hybrid Control for Robust Global Attitude Tracking,” *IEEE Transactions on Automatic Control*, 56, 2011, [doi:10.1109/TAC.2011.2108490](https://doi.org/10.1109/TAC.2011.2108490); [author manuscript](https://hybrid.soe.ucsc.edu/sites/default/files/preprints/50.pdf).
- S. P. Bhat and D. S. Bernstein, “A topological obstruction to continuous global stabilization of rotational motion and the unwinding phenomenon,” *Systems & Control Letters*, 39, 2000, [doi:10.1016/S0167-6911(99)00090-0](https://doi.org/10.1016/S0167-6911(99)00090-0); [author manuscript](https://public.websites.umich.edu/dsbaero/library/BhatTopObstrSCL2000.pdf).

Those papers support the representation/switching context; they are not cited as proofs of this project's direct-MRAC matching, QRBP aerodynamic model or additional leakage bound.

### 11. Reproduce this increment's host checks

Save the following block as `check_qrbp_non_euler.py` outside the checkout and run `python check_qrbp_non_euler.py /absolute/path/to/checkout`. An optional second argument supplies an existing dependency directory containing `eigen` and `json/single_include`. The driver extracts the original `host-check: kernel.cpp` fixture already recorded earlier in this Findings document, reuses its helpers, and compiles the additional eleven-function checks. It writes only beside the driver and does not edit source or gains. No repository test file, dependency or framework is added.

```python
from pathlib import Path
import re,sys,subprocess
root=Path(sys.argv[1]).resolve();work=Path(__file__).resolve().parent
text=(root/'docs/audit-review/2026-12-10/Findings.md').read_text()
match=re.search(r'<!-- host-check: kernel.cpp -->\n```cpp\n(.*?)\n```',text,re.S);assert match
kernel=match.group(1);kernel=kernel[:kernel.index('int main()')]
extra=r'''
using Vec11=Matrix<double,11,1>;using Mat11=Matrix<double,11,3>;
Vec11 qrbpBasis(const Vector3d&w,double v2,double a,double b){
 Vec11 phi;phi.head<5>()=gyroscopicRegressor(w);
 phi.tail<6>()<<v2,v2*std::cos(a),v2*std::sin(b),v2*std::cos(b),v2*std::sin(a)*std::sin(b),v2*std::sin(a)*std::cos(b);return phi;
}
template<class X,class G>double parameterMetric(const X&x,const G&gamma,const Matrix3d&B){return (B*x.transpose()*gamma.ldlt().solve(x)).trace();}
template<class X,class G>double parameterDerivative(const X&x,const G&gamma,const Matrix3d&B,const X&dot){return (B*x.transpose()*gamma.ldlt().solve(dot)).trace();}
void qrbpRobustIdentities(){
 double worst=0,worstBound=0;
 for(bool two:{false,true})for(int i=0;i<3000;++i){
  const Matrix3d J=spd(),B=J.inverse();auto p=fixture<11>(spd(),two);p.Gamma_s=spd();p.Gamma_r=spd();
  Matrix<double,11,11>A=Matrix<double,11,11>::Random();p.Gamma_Theta=A*A.transpose()+Matrix<double,11,11>::Identity();
  State<11>x;x.initialized=true;x.q_m=quat();x.omega_m=vec();x.q_t=quat();x.e_t=vec();x.K_s=Matrix3d::Random();x.K_r=Matrix3d::Random();x.Theta=Mat11::Random();
  x.previous_error=quat();x.previous_reference_error=quat();x.h=i%2?-1:1;x.h_m=i%3?-1:1;x.h_t=i%4?-1:1;
  const Matrix3d R=quat().toRotationMatrix(),Rd=quat().toRotationMatrix();const Vector3d w=vec(),wd=vec(),ad=vec(),m0=vec();
  const double alpha=3*normal(rng),beta=normal(rng),v2=std::abs(normal(rng));const Vec11 phi=qrbpBasis(w,v2,alpha,beta);
  Mat11 W=Mat11::Random();W.topRows<5>()=gyroscopicCoefficients(J);
  Matrix<double,3,6>C=W.bottomRows<6>().transpose();
  matrixNear(W.transpose()*phi,-w.cross(J*w)+C*phi.tail<6>(),2e-12,"complete QRBP eleven-function moment matching");
  Eigen::internal::set_is_malloc_allowed(false);auto o=evaluate(p,x,R,w,Rd,wd,ad,phi,m0);Eigen::internal::set_is_malloc_allowed(true);
  auto lifted=x;lifted.previous_error.coeffs()*=-1;lifted.h*=-1;auto equiv=evaluate(p,lifted,R,w,Rd,wd,ad,phi,m0);matrixNear(o.torque,equiv.torque,2e-12,"eleven-function lift covariance");
  const Matrix3d ksStar=-p.D_s*J,krStar=J,ks0=-p.D_s*p.J_0,kr0=p.J_0;
  Mat11 th0=Mat11::Zero();th0.topRows<5>()=gyroscopicCoefficients(p.J_0);
  const Matrix3d tx=x.K_s-ksStar,tr=x.K_r-krStar;const Mat11 tt=x.Theta-W;
  constexpr double sx=.07,sr=.11,st=.05;
  // Proposed extension only: fixed centers, scalar leakage outside Gamma.
  o.K_s_dot-=sx*(x.K_s-ks0);o.K_r_dot-=sr*(x.K_r-kr0);o.Theta_dot-=st*(x.Theta-th0);
  Vector3d residual=vec();residual*=.05/(1+residual.norm());const double dbar=.05;
  const Matrix3d Q=o.q_target.toRotationMatrix().transpose()*R;const Vector3d nu=Q.transpose()*o.target_omega;
  const Vector3d wdot=B*(o.torque+m0+W.transpose()*phi+residual);
  const Vector3d edot=wdot+w.cross(nu)-Q.transpose()*o.target_alpha;
  const Vector3d epsdot=.5*(o.q_error.w()*o.e_omega+o.q_error.vec().cross(o.e_omega));
  const Vector3d sdot=edot+p.lambda*x.h*epsdot;
  const double actual=p.k*x.h*o.q_error.vec().dot(o.e_omega)+o.s.dot(sdot)+parameterDerivative(tx,p.Gamma_s,B,o.K_s_dot)+parameterDerivative(tr,p.Gamma_r,B,o.K_r_dot)+parameterDerivative(tt,p.Gamma_Theta,B,o.Theta_dot);
  const double leak=-sx*parameterDerivative(tx,p.Gamma_s,B,Matrix3d(x.K_s-ks0))-sr*parameterDerivative(tr,p.Gamma_r,B,Matrix3d(x.K_r-kr0))-st*parameterDerivative(tt,p.Gamma_Theta,B,Mat11(x.Theta-th0));
  const double expected=-o.s.dot(p.D_s*o.s)-p.k*p.lambda*o.q_error.vec().squaredNorm()+o.s.dot(B*residual)+leak;
  const double err=std::abs(actual-expected)/(1+std::abs(actual)+std::abs(expected));worst=std::max(worst,err);require(err<3e-10,"centered leakage exact derivative in full two-sided metric");
  const double Ce=std::max(4*p.k,6*p.lambda*p.lambda)/(1-p.delta),Cs=.5+2/(1-p.delta);
  const double energy=.5*(parameterMetric(tx,p.Gamma_s,B)+parameterMetric(tr,p.Gamma_r,B)+parameterMetric(tt,p.Gamma_Theta,B));
  const double V=o.state_storage+energy;
  require(V<=Ce*o.q_error.vec().squaredNorm()+Cs*o.s.squaredNorm()+energy+1e-9,"reuse full-flow storage bound");
  const double dmin=p.D_s.diagonal().minCoeff(),bmax=SelfAdjointEigenSolver<Matrix3d>(B).eigenvalues().maxCoeff();
  const double C0=.5*(sx*parameterMetric(Matrix3d(ks0-ksStar),p.Gamma_s,B)+sr*parameterMetric(Matrix3d(kr0-krStar),p.Gamma_r,B)+st*parameterMetric(Mat11(th0-W),p.Gamma_Theta,B));
  const double Cbound=bmax*bmax*dbar*dbar/(2*dmin)+C0;
  const double decay=std::min({dmin/(2*Cs),p.k*p.lambda/Ce,sx,sr,st});
  const double gap=(actual+decay*V-Cbound)/(1+std::abs(actual)+decay*V+Cbound);worstBound=std::max(worstBound,gap);require(gap<2e-10,"global flow-set practical bound without attitude restrictions");
  if(o.jumped)require(o.jump_storage_change<=-4*p.k*p.delta+1e-12,"robust extension preserves complete-storage jump decrease");
 }
 std::cout<<"QRBP residual/leakage identities: 6000 cases; max normalized equality error "<<worst<<", max bound excess "<<worstBound<<'\n';
 // A row-metric Frobenius projection need not contract the unknown right-inertia metric.
 Matrix<double,11,3>M=Mat11::Zero(),ideal=Mat11::Zero();M.row(5)<<.12,.12,0;
 Matrix3d B=Vector3d(1000,100,100).asDiagonal();ideal.topRows<5>()=gyroscopicCoefficients(B.inverse());ideal.row(5)=M.row(5)*B;ideal.row(5)*=.149/ideal.row(5).norm();
 const Mat11 Y=M;const Matrix<double,11,11>gamma=Matrix<double,11,11>::Identity();const auto projected=_projection_operator_::_ball_::projectionMatrix(M,Y,.0225,.04,gamma);
 require(ideal.norm()<.15,"projection counterexample ideal belongs to inner ball");
 const double contribution=parameterDerivative(Mat11(M-ideal),gamma,B,Mat11(projected.projected_matrix-Y));require(contribution>0,"Euler row projector is not a general quaternion-metric contraction");
 std::cout<<"Projection reuse counterexample: ideal norm "<<ideal.norm()<<", positive storage contribution "<<contribution<<'\n';
}
void qrbpMotion(){
 const Matrix3d J0=inertia(1);int count=0;double worst=0,peak=0;int exactHalfTurns=0;
 for(bool two:{false,true})for(bool robust:{false,true})for(int axis=0;axis<3;++axis)for(bool moving:{false,true}){
  Matrix3d J=1.1*J0;J(0,1)+=.0001;J(1,0)+=.0001;const Matrix3d B=J.inverse();auto p=fixture<11>(J0,two);State<11>x;Output<11>o;
  Quaterniond q0=rotationIncrement(Vector3d(.4,-.2,2.8));Quaterniond q=(q0*Quaterniond(AngleAxisd(M_PI,Vector3d::Unit(axis)))).normalized();Vector3d w=Vector3d::Zero();
  Mat11 W=Mat11::Zero();W.topRows<5>()=gyroscopicCoefficients(J);
  W.bottomRows<6>()<<1e-5,-2e-5,3e-5,2e-5,1e-5,0,-1e-5,0,1e-5,0,1e-5,-1e-5,1e-5,0,2e-5,-2e-5,1e-5,0;
  for(int step=0;step<=4000;++step){
   const double t=.01*step;const Vector3d wd=moving?Vector3d(0,.3,0):Vector3d::Zero();const Quaterniond qd=(q0*rotationIncrement(t*wd)).normalized();
   const Vec11 phi=qrbpBasis(w,1+.2*std::sin(.3*t),.5*std::sin(.4*t),.3*std::cos(.2*t));const Vector3d m0(.001*std::sin(t),-.0005*std::cos(t),.0003);
   Eigen::internal::set_is_malloc_allowed(false);if(x.initialized)advance(x,o,.01);o=evaluate(p,x,q.toRotationMatrix(),w,qd.toRotationMatrix(),wd,Vector3d::Zero(),phi,m0);
   if(robust){Mat11 center=Mat11::Zero();center.topRows<5>()=gyroscopicCoefficients(J0);o.K_s_dot-=.01*(x.K_s+p.D_s*J0);o.K_r_dot-=.01*(x.K_r-J0);o.Theta_dot-=.01*(x.Theta-center);}
   Eigen::internal::set_is_malloc_allowed(true);
   require(o.torque.allFinite()&&x.Theta.allFinite(),"half-turn/repeated-rotation fixture remains finite");near(x.q_m.norm(),1,1e-12,"reference manifold");near(x.q_t.norm(),1,1e-12,"transient manifold");
   if(step==0){require(o.torque.norm()>.005,"all-axis half-turn restoring torque");++exactHalfTurns;}
   peak=std::max(peak,x.Theta.norm());
   if(step==4000){const double err=angle(Quaterniond(qd.toRotationMatrix().transpose()*q.toRotationMatrix()));worst=std::max(worst,err);require(err<.03,"100 Hz final tracking error");break;}
   for(int sub=0;sub<10;++sub){
    const double ts=t+.001*sub;const Vector3d d=robust?Vector3d(.0001*std::sin(.2*ts),.0001*std::cos(.3*ts),.00005):Vector3d::Zero();
    auto acceleration=[&](const Vector3d&ww){Vec11 ph=phi;ph.head<5>()=gyroscopicRegressor(ww);return Vector3d(B*(o.torque+m0+W.transpose()*ph+d));};
    const Vector3d mid=w+.0005*acceleration(w);q=(q*rotationIncrement(.001*mid)).normalized();w+=.001*acceleration(mid);
   }
  }++count;
 }
 std::cout<<"QRBP 100 Hz reuse fixtures: "<<count<<" runs, "<<exactHalfTurns<<" exact half-turn starts, max final angle error "<<worst<<" rad, peak Theta norm "<<peak<<'\n';
}
void generatorDomain(){
 GeneratorParameters p;p.D_F=Vector3d(6,7,8).asDiagonal();p.k_F=24;p.d_heading=6;p.k_heading=24;p.force_off=.1;p.force_on=.2;p.force_full=1;p.heading_off=.05;p.heading_on=.1;p.heading_full=.3;p.delta_F=.15;p.delta_heading=.15;p.bridge_on=-.95;p.bridge_off=-.9;
 int cases=0;
 for(int axis=0;axis<3;++axis)for(double theta:{-M_PI,-M_PI/2,0.,M_PI/2,M_PI}){
  GeneratorState x;x.initialized=true;x.q_H=Quaterniond(AngleAxisd(theta,Vector3d::Unit(axis)));x.q_M=x.q_H;x.omega_F<<.2,-.1,.3;x.nu=.1;
  const Quaterniond before=x.q_H;const auto o=evaluateGenerator(p,x,Vector3d::Zero(),0);
  matrixNear(x.q_H.coeffs(),before.coeffs(),0,"zero force does not reset orientation");require(o.thrust==0&&o.alpha.allFinite()&&o.force_residual.norm()==0,"zero force continuation at every chart boundary");++cases;
 }
 for(int direction:{-1,1}){GeneratorState x;x.initialized=true;x.q_H=Quaterniond::FromTwoVectors(Vector3d::UnitZ(),direction*Vector3d::UnitX());x.q_M=x.q_H;
  auto o=evaluateGenerator(p,x,-10*x.q_H.toRotationMatrix().col(2),0.);require(!x.heading_active&&o.alpha.allFinite(),"heading alignment disables undefined heading correction only");++cases;
 }
 bool bridge=false;const Quaterniond frame=Quaterniond::Identity();const auto transported=transportGeneratorFrame(p,frame,-Vector3d::UnitZ(),bridge);
 require(bridge,"antipodal transport uses retained bridge chart");matrixNear(transported*Vector3d::UnitZ(),-Vector3d::UnitZ(),1e-12,"exact antipodal force target remains defined");++cases;
 std::cout<<"Generator domain checks: "<<cases<<" zero-force/alignment/antipodal cases using unchanged helper\n";
}
void orientationPairs(){
 int cases=0;
 for(bool two:{false,true})for(int actualAxis=0;actualAxis<3;++actualAxis)for(int desiredAxis=0;desiredAxis<3;++desiredAxis)
 for(double actualAngle:{-M_PI,-M_PI/2,0.,M_PI/2,M_PI})for(double desiredAngle:{-M_PI,-M_PI/2,0.,M_PI/2,M_PI}){
  auto p=fixture<11>(inertia(1),two);State<11>x;
  const Matrix3d R=Quaterniond(AngleAxisd(actualAngle,Vector3d::Unit(actualAxis))).toRotationMatrix();
  const Matrix3d Rd=Quaterniond(AngleAxisd(desiredAngle,Vector3d::Unit(desiredAxis))).toRotationMatrix();
  const Vector3d w(.2,-.1,.3),wd(-.1,.2,.1),ad(.02,-.01,.03);const Vec11 phi=qrbpBasis(w,0.,0.,0.);
  Eigen::internal::set_is_malloc_allowed(false);
  const auto o=evaluate(p,x,R,w,Rd,wd,ad,phi,Vector3d::Zero());advance(x,o,.01);
  Eigen::internal::set_is_malloc_allowed(true);
  require(o.torque.allFinite()&&o.target_alpha.allFinite()&&o.K_s_dot.allFinite()&&o.Theta_dot.allFinite(),"actual and planned orientations include all Euler chart boundaries");
  near(x.q_m.norm(),1,1e-12,"orientation-pair reference manifold");near(x.q_t.norm(),1,1e-12,"orientation-pair transient manifold");++cases;
 }
 std::cout<<"Actual/planned attitude pairs: "<<cases<<" all-axis 0, +/-90 and +/-180 degree cases\n";
}
int main(){identities<11>();initTests<11>();configTests<11>();qrbpRobustIdentities();qrbpMotion();generatorDomain();orientationPairs();require(jumps_c&&jumps_t&&jumps_m,"all reused branches exercised");std::cout<<"PASS "<<checks<<" checks; reused tracking/transient/reference jumps "<<jumps_c<<'/'<<jumps_t<<'/'<<jumps_m<<'\n';}
'''
# This proof fixture never writes production source or gain files.
source=work/'check.cpp';source.write_text(kernel+extra)
deps=Path(sys.argv[2]).resolve() if len(sys.argv)>2 else root/'src/acsl_flight/include/utils'
exe=work/'check';subprocess.run(['g++','-std=c++17','-O1','-g0','-Wall','-Wextra','-Werror','-pedantic','-fsanitize=undefined','-fno-sanitize-recover=all','-isystem',str(deps/'eigen'),'-isystem',str(deps/'json/single_include'),'-I'+str(root/'src/acsl_flight/include/utils/flightstack_helpers'),str(source),'-o',str(exe)],check=True)
subprocess.run([str(exe)],check=True)
```


## FS-024 — shared numerical configuration validation

**December 10, 2026; base dev a3563f8. Implemented locally; production acceptance pending.**

The [FS-024 review](FS-024-Configuration-Validation.md) records exact shared matrix schemas,
active numerical contracts for all ten non-NMPC controller entry points, filter initialization,
flight scheduling and static local-trajectory compatibility. The remaining MRAC_OBSERVER
30×30-to-12×12 gain-file mismatch is corrected while preserving the block actually consumed.

Existing hybrid and CS-05 startup gates remain active; inactive sections do not become mandatory.
The 100 Hz period, consumed numerical gains, filter coefficients, control laws and actuator policy
are preserved. Exact runtime endpoint/query behavior remains under FS-022/FS-023, and sampled
stability, residual/cascade and physical uncertainty qualifications remain with their existing IDs.
The report separates the audit work list from the files to upload.
