# Authorized implementation findings — December 10, 2026

Base: `dev` at `d229b06c29bf49a2527c715cb2616d2b29cc4df2`. Repository: `andrealaffly/ACSL-flightstack-winged`. This round proposes three alternatives: single-layer direct quaternion MRAC, both-loop two-layer MRAC, and a Theorem 10.2 outer-loop version; it does not reopen Giri's historical status rows.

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
