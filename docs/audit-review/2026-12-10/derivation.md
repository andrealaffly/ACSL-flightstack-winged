# Three MRAC alternatives: full derivation

December 10, 2026. Proposed replacement for geometric MRAC on QUADM, QRBP and X8. The two-layer version covers **both position and attitude**. The third version applies the book's **Theorem 10.2 only to the outer loop**, with the single-layer quaternion MRAC inner loop; see Section 11. The dedicated QUADM `MRAC_GEOMETRIC_2L` entry uses the same shared two-layer laws.

**Reference-generator integration:** Section 12 derives the common attitude-command generator now implemented locally for all three alternatives and all three platforms. It addresses zero commanded force, alignment of thrust and heading, and the resulting position–attitude coupling. Section 12.13 gives its 100 Hz discretization and initialization contract. The MRAC torque, outer-loop and adaptation laws are unchanged by this integration. New generator gains and thresholds remain unset for Giri to select.

The controller adapts independent control-gain matrices. It does not identify, reconstruct, invert or enforce a physical interpretation on an online inertia or mass estimate. Nominal mass and inertia initialize those gains only. This is a proposed controller change for review and tuning, not a numerical patch to the published smooth geometric law.

## 1. Why the existing attitude error can stall

For a pure yaw error, the weighted error used in the existing geometric MRAC is

$$
\Xi_e=\sum_{i=1}^3 a_i e_i\times Qe_i
      =(a_1+a_2)\sin\psi\,e_3,
\qquad Q=R_d^\top R.
$$

Thus $\Xi_e=0$ at $\psi=\pi$, as well as at zero. At a stationary half-turn, with a stationary desired attitude, zero initial reference rate and zero aerodynamic moment, the baseline restoring torque, gyro regressor, reference command and adaptive torque are all zero. Positive distinct weights isolate the unwanted critical attitudes; they do not remove them. This is a structural equilibrium of the smooth attitude law, not a gain-selection or floating-point issue.

The replacement uses a unit-quaternion lift and a binary branch with hysteresis. The quaternion vector has unit norm at a half-turn. The jump rule is derived from the **complete attitude-and-rate storage**, rather than just the quaternion scalar, because switching the branch also changes the filtered rate error.

## 2. Frames, plant and assumptions

$R$ maps current body coordinates to inertial coordinates, $\dot R=R[\omega]_\times$, and $\omega$ is expressed in the current body. Desired, model and composite-target angular rates are expressed in their respective moving frames. For any kinematically consistent target $(R_c,\omega_c,a_c)$,

$$
\dot R_c=R_c[\omega_c]_\times,\qquad \dot\omega_c=a_c.
$$

The rotational plant is

$$
J\dot\omega=\tau+\tau_0+W_*^\top\phi+d_R,
\qquad J=J^\top>0,\quad B=J^{-1}.
$$

$J$ and $W_*$ are unknown constants. $\tau_0$ is a known moment removed explicitly from the command. The exact matching theorem takes $d_R=0$. The regressor and reference inputs must remain bounded on bounded states, and reference accelerations must be bounded on complete solutions. No diagonal-inertia assumption, scalar reference damping, or commutation between $J$ and a design gain is required.

The minimal complete quadratic gyro basis used here is

$$
\phi_g=\begin{bmatrix}
\omega_1^2-\omega_3^2&\omega_2^2-\omega_3^2&
\omega_1\omega_2&\omega_1\omega_3&\omega_2\omega_3
\end{bmatrix}^{\!\top}.
$$

For $J=\begin{bmatrix}a&d&e\\d&b&f\\e&f&c\end{bmatrix}$,

$$
W_g(J)=\begin{bmatrix}
0&e&-d\\-f&0&d\\-e&f&a-b\\d&c-a&-f\\b-c&-d&e
\end{bmatrix},\qquad W_g(J)^\top\phi_g=-\omega\times J\omega.
$$

QUADM and X8 use these five entries. QRBP appends the existing three wing functions

$$
\phi_a=\begin{bmatrix}
v^2C_{m,w}\\v^2\sin\beta C_{d,w}\\
v^2(\cos\alpha C_{l,w}+\cos\beta\sin\alpha C_{d,w})
\end{bmatrix}.
$$

The summed upper/lower-wing coefficients are used. QRBP's existing `inner_loop_dynamic_inv` is $\tau_0$; the other platforms use zero. Uncertainty outside this constant-coefficient span belongs in $d_R$; it is not made matched by adding an adaptive gain.

## 3. Ordinary attitude reference model

Let $Q_m=R_d^\top R_m$, with continuous quaternion lift $q_m^e=(\eta_m,\epsilon_m)$, branch $h_m\in\{-1,1\}$, and

$$
\nu_m=Q_m^\top\omega_d,\qquad e_m=\omega_m-\nu_m.
$$

Choose positive diagonal $D_m$, scalar $k_m>0$, and $0<\delta_m<1$. Define

$$
\begin{aligned}
\dot R_m&=R_m[\omega_m]_\times,\\
\dot\omega_m=a_m&=Q_m^\top\alpha_d-\omega_m\times\nu_m-D_me_m-k_mh_m\epsilon_m.
\end{aligned}
$$

Hold $h_m$ while $h_m\eta_m\ge-\delta_m$. At $h_m\eta_m\le-\delta_m$, set $h_m^+=\operatorname{sgn}(\eta_m)$ without resetting $R_m$ or $\omega_m$. With consistent desired kinematics,

$$
V_m=2k_m(1-h_m\eta_m)+\tfrac12\|e_m\|^2,
\qquad \dot V_m=-e_m^\top D_me_m,
\qquad V_m^+-V_m=4k_mh_m\eta_m\le-4k_m\delta_m.
$$

The largest invariant zero-dissipation set is the desired physical attitude and rate. The quaternion antipode of the desired attitude uses the opposite branch; it represents the same physical attitude.

## 4. Direct MRAC tracking of any valid attitude target

Define

$$
Q_c=R_c^\top R,\quad q_c=(\eta_c,\epsilon_c),\quad
\nu_c=Q_c^\top\omega_c,\quad e_c=\omega-\nu_c.
$$

Then $\dot Q_c=Q_c[e_c]_\times$ and

$$
\dot\epsilon_c=\tfrac12(\eta_cI+[\epsilon_c]_\times)e_c,
\qquad \dot\eta_c=-\tfrac12\epsilon_c^\top e_c.
$$

Choose positive diagonal $D_s$, scalars $k,\lambda>0$, and $0<\delta<1$. On flows with a fixed branch $h_c$, let

$$
\begin{aligned}
s_c&=e_c+\lambda h_c\epsilon_c,\\
r_c&=Q_c^\top a_c-\omega\times\nu_c
 -\frac{\lambda h_c}{2}(\eta_cI+[\epsilon_c]_\times)e_c-kh_c\epsilon_c,\\
\tau&=\widehat K_s^\top s_c+\widehat K_r^\top r_c-\widehat\Theta^\top\phi-\tau_0.
\end{aligned}
$$

The ideal constants and raw direct adaptive laws are

$$
\begin{gathered}
K_s^*=-D_sJ,\qquad K_r^*=J,\qquad \Theta^*=W_*,\\
\dot{\widehat K}_s=-\Gamma_s s_cs_c^\top,\qquad
\dot{\widehat K}_r=-\Gamma_r r_cs_c^\top,\qquad
\dot{\widehat\Theta}=\Gamma_\Theta\phi s_c^\top.
\end{gathered}
$$

All $\Gamma$ matrices are constant symmetric positive definite, with dimensions $3$, $3$, and $N_R$ respectively. The ideal $K_r^*$ happens to equal $J$; the implemented estimate is an unconstrained independent controller gain. It need not remain symmetric or positive definite and is never inverted.

With $\widetilde X=\widehat X-X^*$,

$$
\dot s_c=-D_ss_c-kh_c\epsilon_c+
B\left(\widetilde K_s^\top s_c+\widetilde K_r^\top r_c-\widetilde\Theta^\top\phi+d_R\right).
$$

Use

$$
V_c=2k(1-h_c\eta_c)+\tfrac12s_c^\top s_c+
\tfrac12\sum_{X\in\{K_s,K_r,\Theta\}}
\operatorname{tr}\left(B\widetilde X^\top\Gamma_X^{-1}\widetilde X\right).
$$

Each parameter term is positive definite because $B$ and $\Gamma_X$ are positive definite. Differentiating it gives $\operatorname{tr}(B\widetilde X^\top\Gamma_X^{-1}\dot{\widehat X})$. These terms cancel the three parameter-error cross terms exactly, including for full, noncommuting matrices. Consequently,

$$
\boxed{\dot V_c=-s_c^\top D_ss_c-k\lambda\|\epsilon_c\|^2+s_c^\top B d_R.}
$$

In particular, the exact matched plant has nonpositive storage derivative. Its tracking errors converge to zero under the boundedness and completeness assumptions above. Parameter convergence is not asserted without sufficient excitation.

### Tracking jump rule

A sign switch leaves $q_c,e_c$ and all parameter estimates unchanged, but changes $s_c$. For $h_c^+=-h_c$,

$$
\Delta V_c=4kh_c\eta_c-2\lambda h_ce_c^\top\epsilon_c=4kh_cg_c,
\qquad g_c=\eta_c-\frac{\lambda}{2k}e_c^\top\epsilon_c.
$$

Hold the branch on $h_cg_c\ge-\delta$ and set $h_c^+=\operatorname{sgn}(g_c)$ on $h_cg_c\le-\delta$. Then $\Delta V_c\le-4k\delta$. The overlap at the boundary permits either hybrid convention; the implementation gives jumps priority. It evaluates the derivative and torque **after** the switch and never resets adaptive gains.

A quaternion coordinate change $q\mapsto-q$ must be accompanied by $h\mapsto-h$. Matrix-to-quaternion conversions preserve the preceding lift; reference and transient quaternions are integrated continuously. Repeatedly forcing the scalar component positive without transforming the branch would violate this argument.

## 5. Single-layer attitude instance

Set $(R_c,\omega_c,a_c)=(R_m,\omega_m,a_m)$. Initialize $R_m(0)=R(0)$ and $\omega_m(0)=\omega(0)$, and initialize

$$
\widehat K_s(0)=-D_sJ_0,\quad \widehat K_r(0)=J_0,\quad
\widehat\Theta(0)=\begin{bmatrix}W_g(J_0)\\0\end{bmatrix}.
$$

At an exact stationary half-turn relative to a stationary desired attitude, the plant/model deviation initially vanishes, but $a_m=-k_mh_m\epsilon_m\ne0$. With zero known moment and gyro terms, the initial torque is $-J_0k_mh_m\epsilon_m\ne0$. Thus there is a restoring action even though the old smooth weighted error vanishes.

This mode retains each base controller's existing translational law. Its old outer-loop qualifications are not resolved by the attitude proof.

## 6. Two-layer attitude error-transient model

The second layer is an **autonomous rotation-error model**, independent of the plant after initialization. It is a geometric extension of error-transient MRAC; it is not quaternion-coordinate subtraction or an assertion that a linear theorem applies unchanged on $SO(3)$.

Initialize the ordinary reference independently of the measured attitude:

$$
R_m(0)=R_d(0),\qquad \omega_m(0)=\omega_d(0).
$$

Let $Q_t\in SO(3)$, with lift $q_t=(\eta_t,\epsilon_t)$, relative rate $e_t$, and branch $h_t$. Use the same $D_s,k,\lambda$ as the corrective model:

$$
\begin{aligned}
\dot Q_t&=Q_t[e_t]_\times,\qquad s_t=e_t+\lambda h_t\epsilon_t,\\
\dot e_t&=-D_ss_t-kh_t\epsilon_t
 -\frac{\lambda h_t}{2}(\eta_tI+[\epsilon_t]_\times)e_t,\\
Q_t(0)&=R_m(0)^\top R(0),\qquad
 e_t(0)=\omega(0)-Q_t(0)^\top\omega_m(0).
\end{aligned}
$$

Choose $h_t$ using the same complete-storage switching rule,

$$
g_t=\eta_t-\frac{\lambda}{2k}e_t^\top\epsilon_t,
\qquad h_tg_t\ge-\delta\text{ on flows},\qquad
h_t^+=\operatorname{sgn}(g_t)\text{ on jumps}.
$$

Neither $Q_t$ nor $e_t$ jumps. For

$$
V_t=2k(1-h_t\eta_t)+\tfrac12\|s_t\|^2,
$$

one obtains

$$
\dot V_t=-s_t^\top D_ss_t-k\lambda\|\epsilon_t\|^2,
\qquad \Delta V_t=4kh_tg_t\le-4k\delta.
$$

### Composition and the second-layer deviation

Construct the actual reference tracked by the direct MRAC as

$$
\boxed{R_c=R_mQ_t,\qquad
\omega_c=Q_t^\top\omega_m+e_t,\qquad
a_c=Q_t^\top a_m-e_t\times(Q_t^\top\omega_m)+\dot e_t.}
$$

Differentiating verifies $\dot R_c=R_c[\omega_c]_\times$ and $\dot\omega_c=a_c$. The cross product in $a_c$ is required; adding angular rates from two different frames without this transport is incorrect.

Let the ordinary plant/model errors be $Q_e=R_m^\top R$ and $e_\omega=\omega-Q_e^\top\omega_m$. The exact error decompositions are

$$
Q_c=Q_t^\top Q_e,\qquad e_c=e_\omega-Q_c^\top e_t,
\qquad Q_e=Q_tQ_c,\qquad e_\omega=e_c+Q_c^\top e_t.
$$

They are the geometric counterpart of $\varepsilon=e-e_t$. Initially $Q_c=I$ and $e_c=0$, while $Q_t,e_t$ capture a generally nonzero initial tracking error. Setting both reference models equal to the measured state and then initializing a zero transient would make this layer vacuous.

Apply Section 4 unchanged to the composite target. Under ideal matching and zero initial deviation, $Q_c=I,e_c=0$ is invariant, and the actual model-tracking error follows the prescribed transient exactly. With unknown coefficients, adaptation drives the deviation toward zero under the exact matching assumptions.

There is no additional attitude $\widehat K_g$ multiplying another copy of $s_c$: that would duplicate the existing feedback regressor. The attitude layer changes the reference target and the error driving adaptation. The translational linear formulation below has a distinct $e$ feedback regressor and therefore does have $\widehat K_g$.

### Combined flow and jump argument

For $V_{\rm att}=V_m+V_t+V_c$ and $d_R=0$,

$$
\dot V_{\rm att}=-e_m^\top D_me_m-s_t^\top D_ss_t-k\lambda\|\epsilon_t\|^2
-s_c^\top D_ss_c-k\lambda\|\epsilon_c\|^2.
$$

| Switch | States held fixed | Effect on other storage terms |
|---|---|---|
| $h_m$ | $R_m,\omega_m,Q_t,e_t$, plant, estimates | $R_c,\omega_c$ unchanged; $V_t,V_c$ unchanged |
| $h_t$ | $Q_t,e_t,R_m,\omega_m$, plant, estimates | $R_c,\omega_c$ unchanged; $V_m,V_c$ unchanged |
| $h_c$ | All physical and reference states, estimates | $V_m,V_t$ unchanged |

Accelerations and torque may have finite jumps. Each switch decreases its own storage by a strictly positive fixed margin. Therefore there are finitely many switches for a finite initial storage in the ideal continuous model, including if multiple branches switch at one event. Bounded reference inputs and the regressor assumptions yield bounded closed-loop states; the flow dissipation and invariance argument imply $Q_t,Q_c\to I$ and $e_t,e_c\to0$. Hence the plant tracks the ordinary reference, and tracks the desired attitude if the ordinary reference's input-consistency assumptions hold.

At an initially stationary half-turn, $\|\epsilon_t\|=1$ and

$$
\dot e_t(0)=-(\lambda D_s+kI)h_t\epsilon_t\ne0,
\qquad \tau(0)=-J_0(\lambda D_s+kI)h_t\epsilon_t
$$

for zero known moment and gyro terms. This explicitly excludes the unwanted stationary equilibrium.

### What transient rate is actually guaranteed

The autonomous attitude transient has a conservative exponential **storage** bound. On its flow set, put

$$
C_\epsilon=\frac{\max\{4k,6\lambda^2\}}{1-\delta},\quad
C_s=\frac12+\frac2{1-\delta},\quad
\alpha_t=\min\left\{\frac{k\lambda}{C_\epsilon},\frac{\lambda_{\min}(D_s)}{C_s}\right\}>0.
$$

Then $V_t\le C_\epsilon\|\epsilon_t\|^2+C_s\|s_t\|^2$, so $\dot V_t\le-\alpha_tV_t$, and jumps do not increase it. Thus $V_t(t,j)\le e^{-\alpha_t(t-t_0)}V_t(t_0,0)$.

To verify the upper bound, if $h_t\eta_t\ge-(1+\delta)/2$, use $1-\eta_t^2=\|\epsilon_t\|^2$. Otherwise the flow condition gives $k(1-\delta)<\tfrac12\|s_t\|^2+\tfrac32\lambda^2\|\epsilon_t\|^2$, while the quaternion potential is at most $4k$. These two cases give the displayed constants. Physical rotation distance obeys $d(Q_t,I)\le\pi\|\epsilon_t\|$ and $\|e_t\|\le\|s_t\|+\lambda\|\epsilon_t\|$.

For a small rotation vector $\vartheta_t$, the realizable linearization is

$$
\begin{bmatrix}\dot\vartheta_t\\\dot e_t\end{bmatrix}
=\begin{bmatrix}0&I\\-(\lambda D_s+kI)/2&-(D_s+\lambda I/2)\end{bmatrix}
\begin{bmatrix}\vartheta_t\\e_t\end{bmatrix}.
$$

An arbitrary six-state transient matrix cannot be assigned independently through these gains. Nor does the autonomous bound imply a prescribed exponential rate for the actual adaptive tracking error: the parameter-error forcing must also be bounded appropriately to make such a claim.

## 7. Two-layer position MRAC on all three platforms

Write $x=[p^\top,v^\top]^\top$, $B_0=[0,I]^\top$, and consider the virtual-force plant

$$
\dot p=v,\qquad
m\dot v=mg_I+\mu+f_0+S(t)\Theta_F^{*\top}\phi_F+d_F,
\qquad m>0,
$$

where $g_I=ge_3$ in NED coordinates. The mass and force coefficients are unknown constants. $S(t)$ is a measured coordinate transformation, not an adaptive parameter. $f_0$ is the known force removed explicitly by the controller. Initially take $d_F=0$ and assume the commanded inertial force $\mu$ is realized exactly; Section 8 gives the actual thrust-direction residual.

| Platform | $N_F$ | $\phi_F$ | $S(t)$ | $f_0$ |
|---|---:|---|---|---|
| QUADM | 3 | $-\tfrac12\|v_B\|v_B$, $v_B=R^\top v$ | $R$ | $0$ |
| X8 | 3 | $-\tfrac12\|v_B\|v_B$ | $R$ | $0$ |
| QRBP | 2 | $v^2[C_{d,w},C_{l,w}]^\top$ | Existing $R_{I\leftarrow W}$ | Existing `outer_loop_dynamic_inv` |

Thus a constant body-frame drag matrix is rotated into the inertial frame before cancellation on QUADM/X8. Treating its coefficients as a fixed inertial matrix at all attitudes would not give exact matching. For QRBP, the same wind-to-inertial matrix must appear in both the force compensation and its adaptive update. Changes of wind-relative velocity, coefficient dependence not captured by the selected functions, and unmodelled forces belong in $d_F$.

### Ordinary model, prescribed transient and matching

Choose positive diagonal matrices $K_{pm},K_{dm},K_{pt},K_{dt}$. Define

$$
A_m=\begin{bmatrix}0&I\\-K_{pm}&-K_{dm}\end{bmatrix},\qquad
A_t=\begin{bmatrix}0&I\\-K_{pt}&-K_{dt}\end{bmatrix},
$$

and the ordinary reference

$$
\dot x_m=A_mx_m+B_0c,\qquad
c=K_{pm}p_d+K_{dm}v_d+a_d,\qquad x_m(0)=[p_d(0);v_d(0)].
$$

For consistent desired position/velocity/acceleration, its command-tracking error follows $A_m$. Prescribe the second reference model as

$$
e=x-x_m,\qquad \dot e_t=A_te_t,\qquad e_t(0)=e(0),\qquad
\varepsilon=e-e_t.
$$

Both matrices are Hurwitz. Their gains are independent; choosing a faster $A_t$ than $A_m$ is a tuning choice, not a consequence of naming the controller two-layer. The production reader additionally requires their held-Euler maps to be Schur at 0.01 s. For each axis this is exactly

$$
k_d>0.01k_p,\qquad 4-0.02k_d+0.0001k_p>0.
$$

These checks qualify the two autonomous discrete models only; they do not prove stability of the sampled adaptive vehicle.

Let $r=c-g_I$ and use the direct control law

$$
\boxed{\mu=\widehat K_x^\top x+\widehat K_r^\top r+
\widehat K_g^\top e-S\widehat\Theta_F^\top\phi_F-f_0.}
$$

Its ideal constants are

$$
\begin{aligned}
K_x^{*\top}&=-m\begin{bmatrix}K_{pm}&K_{dm}\end{bmatrix},\\
K_r^{*\top}&=mI,\\
K_g^{*\top}&=m\begin{bmatrix}K_{pm}-K_{pt}&K_{dm}-K_{dt}\end{bmatrix},\\
\Theta_F^*&=\text{the constant force-coefficient matrix in the plant}.
\end{aligned}
$$

The known gravity is included inside the $r$ regressor, so its scaling matches the unknown mass through the same independent $K_r$ gain. No separate adaptive copy of the baseline force is added. In particular, $B_0K_g^{*\top}/m=A_t-A_m$ gives the classical extra matching condition.

Substitution gives the full second-layer error equation

$$
\boxed{\dot\varepsilon=A_t\varepsilon+\frac1mB_0
\left(\widetilde K_x^\top x+\widetilde K_r^\top r+
\widetilde K_g^\top e-S\widetilde\Theta_F^\top\phi_F+d_F\right).}
$$

The new position law has no hidden integral-error feedback. Such a term would require augmenting both the reference models and the matching/storage argument. The old single-layer outer law and its integral gains remain available only in `single_layer` mode of the three base controllers. The dedicated QUADM two-layer controller uses the new law throughout.

### Adaptive laws and full storage identity

Choose diagonal positive $Q_p,Q_v$ and let $Q=\operatorname{diag}(Q_p,Q_v)>0$. Solve

$$
A_t^\top P+PA_t=-Q,\qquad P=P^\top>0,\qquad y=B_0^\top P\varepsilon.
$$

The direct adaptive laws are

$$
\begin{aligned}
\dot{\widehat K}_x&=-\Gamma_xxy^\top,&
\dot{\widehat K}_r&=-\Gamma_rry^\top,\\
\dot{\widehat K}_g&=-\Gamma_gey^\top,&
\dot{\widehat\Theta}_F&=\Gamma_F\phi_Fy^\top S.
\end{aligned}
$$

The four adaptation matrices have dimensions $6,3,6,N_F$ and are symmetric positive definite. All adaptation is driven by the **second-layer error**, through $y$. The additional feedback gain multiplies $e$, not $\varepsilon$. Replacing that regressor by $\varepsilon$ would change the matching equation above.

With $b=1/m$, define

$$
V_p=\varepsilon^\top P\varepsilon+
 b\sum_{X\in\{K_x,K_r,K_g,\Theta_F\}}
 \operatorname{tr}(\widetilde X^\top\Gamma_X^{-1}\widetilde X).
$$

The force-uncertainty cross term is $-2b\,y^\top S\widetilde\Theta_F^\top\phi_F$. Differentiation of its parameter term gives $+2b\operatorname{tr}(\widetilde\Theta_F^\top\phi_Fy^\top S)$, so it cancels even when $S(t)$ changes. The other three cross terms cancel in the same way. Therefore

$$
\boxed{\dot V_p=-\varepsilon^\top Q\varepsilon+\frac2m y^\top d_F.}
$$

For $d_F=0$, bounded desired trajectories and the stated regressor assumptions give bounded states and parameters, and $\varepsilon\to0$. Independently,

$$
V_{pt}=e_t^\top Pe_t,\qquad
\dot V_{pt}=-e_t^\top Qe_t
\le-\frac{\lambda_{\min}(Q)}{\lambda_{\max}(P)}V_{pt}.
$$

Hence $e=\varepsilon+e_t\to0$. The actual error obeys $\|e\|\le\|\varepsilon\|+\|e_t\|$; the prescribed exponential bound on the autonomous transient alone is not a guaranteed exponential rate for $e$ with arbitrary initial gain errors. Under ideal coefficients, $\varepsilon(0)=0$ is invariant and $e(t)=e_t(t)$ exactly.

The code initializes the three control gains with these ideal formulas evaluated at nominal mass $m_0$, and initializes $\widehat\Theta_F=0$. If the mass or force coefficients are uncertain, the deviation develops and drives adaptation. There is no online mass estimate or division by an adaptive coefficient.

### Closed-form startup calculation of $P$

The axis-diagonal design permits solving three two-state equations without a general Lyapunov solver. For axis $i$, with $a=(K_{pt})_{ii}$, $b=(K_{dt})_{ii}$, $q_p=(Q_p)_{ii}$ and $q_v=(Q_v)_{ii}$,

$$
p_{12}=\frac{q_p}{2a},\qquad
p_{22}=\frac{p_{12}+q_v/2}{b},\qquad
p_{11}=bp_{12}+ap_{22}.
$$

Place this block at indices $(i,i+3)$. The reader checks finiteness and positive definiteness at startup. No inverse, Lyapunov solve or eigenvalue calculation is performed in the control loop.

## 8. Position–attitude interconnection and limits of the claim

The generator keeps $T=\|\mu\|$ and supplies $R_d=R_g$. Actual ideal propulsive force is $-TR e_3$. The complete force-realization residual is

$$
d_{\rm realization}=-TRe_3-\mu=\Delta_{\rm att}+\Delta_g,
\quad \Delta_{\rm att}=-T(R-R_g)e_3,\quad\Delta_g=-TR_ge_3-\mu.
$$

Set $d_F=\Delta_{\rm att}+\Delta_g+d_{\rm unmodelled}$, including any actuator allocation error. Section 12.10 derives the component bounds and the combined bound $\|\Delta_{\rm att}+\Delta_g\|\le2T$. The combined storage, on intervals with consistent desired kinematics, satisfies

$$
\begin{aligned}
\dot V_{\rm total}={}&-\varepsilon^\top Q\varepsilon-e_t^{p\top}Qe_t^p
-e_m^\top D_me_m-s_t^\top D_ss_t-k\lambda\|\epsilon_t\|^2\\
&-s_c^\top D_ss_c-k\lambda\|\epsilon_c\|^2
+\frac2m y^\top d_F+s_c^\top J^{-1}d_R.
\end{aligned}
$$

Here $e_t^p$ denotes the **position** transient, distinct from the attitude transient's three-component relative rate $e_t$. Attitude branch switches leave the position states, gains and force command continuous at that instant, so their storage does not jump.

This identity exposes the cascade residual; it does not prove global asymptotic stability of the complete underactuated vehicle for arbitrary trajectories. In particular, exact attitude matching needs bounded inputs from the outer loop, and the ideal outer proof assumes force realization. Closing these mutual bounds requires a separate feasible-trajectory/cascade argument. The host coupled tests exercise this interconnection but do not replace that argument.

The exact theorems also do not cover persistent unmatched disturbances, actuator saturation, filter inconsistencies, sampled switching or numerical integration. Raw MRAC with bounded persistent disturbances can exhibit parameter drift; the residual identities above alone do **not** establish uniform ultimate boundedness. The old dead-zone, e-modification and projection settings are not silently reused in the new two-layer laws. Any such extension must be derived in these parameter metrics and with the correct error multiplier. Existing actuator normalization and saturation handling are unchanged, and no new 50%-thrust enforcement is introduced.

The implemented generator avoids the zero-force and parallel-heading normalizations and supplies a proper attitude through both cases. Its finite response time contributes $\Delta_g$. This implementation does not close the separate backstepping command-construction scope or establish a sampled full-vehicle theorem. The quaternion MRAC replacement addresses the smooth-law half-turn equilibrium; the generator addresses the upstream command degeneracies.

## 9. Implementation contract

The shared implementation is `_hybrid_mrac_` in the existing `control_law_helpers.hpp`. All matrix dimensions are fixed at compile time. Its runtime operations are small matrix/vector products, quaternion increments, norms and branch comparisons. Two-layer mode adds one quaternion/rate transient for attitude and one six-state transient plus a $6\times3$ adaptive gain for position. Logger expansion and the per-platform loops require a vehicle timing check; no real-time budget has been certified here.

| Quantity | Code member |
|---|---|
| $R_m,\omega_m$ | `rotation.q_m`, `rotation.omega_m` |
| $Q_t,e_t,h_t$ | `rotation.q_t`, `rotation.e_t`, `rotation.h_t` |
| $h_c,h_m$ | `rotation.h`, `rotation.h_m` |
| $K_s,K_r,\Theta$ | `rotation.K_s`, `rotation.K_r`, `rotation.Theta` |
| $x_m,e_t^p$ | `translation.x_m`, `translation.e_t` |
| $K_x,K_r,K_g,\Theta_F$ | `translation.K_x`, `translation.K_r`, `translation.K_g`, `translation.Theta` |
| $\varepsilon,y$ | `translation.epsilon`, `translation.multiplier` in the output |

`MRAC_VARIANT: "two_layer"` in each base controller selects **both** new position and attitude laws. `single_layer` selects the new single-layer attitude law and retains the legacy outer law. The dedicated QUADM `MRAC_GEOMETRIC_2L` entry forces the shared two-layer architecture. There is no attitude-only meaning for `two_layer` in this handoff.

Each active architecture has separate startup-validated gain blocks. New entries are deliberately null pending Giri's tuning. Existing numeric parameters are preserved for comparison and for the remaining legacy mode; retaining a JSON key does not imply it is used by the new law. The exact gain contract and dimensions are in [README.md](README.md).

At the first control sample the generator, models and gains are initialized from the current command and measured state as specified above and in Section 12.13. Subsequent samples first advance the preceding derivatives once at 0.01 s, then evaluate current models, branches, adaptive derivatives and commands. Reference quaternions use a normalized exponential increment with the midpoint of the held rate acceleration; angular rates, position models and adaptive matrices use the held derivative. The superseded force/rate differentiators are removed from these four entries. This is not a claim of fourth-order integration of the new adaptive dynamics.

The base-controller RK arrays now contain 57 legacy outer states. In two-layer and Theorem 10.2 modes those slots have zero derivatives; the active generator, position and attitude states are held in fixed-size structures. The dedicated QUADM two-layer entry has no remaining RK array or RK step after removal of its twelve differentiator states. Current and previous-sample timing is checked using the extracted production `run()` bodies in the host adapters.

## 10. Separate backstepping logarithm correction

The backstepping change is restricted to evaluating the principal rotation vector. Convert $R$ to a quaternion with nonnegative scalar component and compute

$$
\operatorname{Log}(R)^\vee=
\frac{2\operatorname{atan2}(\|q_v\|,q_0)}{\|q_v\|}q_v.
$$

Use its small-vector limit $2q_v/q_0$. This avoids dividing an antisymmetric matrix by $\sin\theta$ near $\pi$. At an exact half-turn the axis is inherently ambiguous up to sign; the returned principal vector has norm $\pi$ and reconstructs the rotation. This numerical correction neither removes the principal-log cut locus nor supplies a new backstepping control law or global stability result.

## 11. Third alternative: Theorem 10.2 outer loop and single-layer quaternion MRAC inner loop

This section implements the **continuous-clamping** construction of Theorem 10.2 and Algorithm 10.2 in A. L'Afflitto's *Robust Adaptive Systems*, Section 10.2.3. The source used is the supplied `Solution_Manual_Main.pdf`, December 3, 2026 copy, printed pages 549–555 (PDF pages 595–601), especially equations (10.35)–(10.55). The weighted projection definition is Definition 4.4, printed page 145. The source filename contains “Solution Manual,” but these pages contain the book chapter and theorem itself.

The architecture is selected by `MRAC_VARIANT: "theorem_10_2"` in the base `MRAC_GEOMETRIC` entry on QUADM, QRBP and X8. The outer loop below replaces its legacy position law. The inner loop is exactly the **single-layer direct quaternion MRAC** of Sections 2–5, with `HYBRID_ROTATIONAL` gains. Neither an attitude error-transient layer nor an attitude clamping/projection extension is enabled by this option. The dedicated QUADM two-layer entry continues to force the second alternative.

### 11.1 Plant, matching and reference model

Use the same position plant and aerodynamic frames as Section 7:

$$
\dot p=v,\qquad
m\dot v=mg+\mu+f_0+S(t)\Theta_*^\top\phi(t,x)+d_F,
\qquad x=\begin{bmatrix}p\\v\end{bmatrix}.
$$

The unknown mass is a **constant scalar**, $0<m_{\min}\le m\le m_{\max}$. Thus $B_0=[0_{3\times3};I_3]$, $\Lambda=m^{-1}I_3$, and the book's lower bound is $\underline\lambda=1/m_{\max}$. The controller adapts direct gain matrices; it does not estimate mass. Known $f_0$ is subtracted from the physical force command. QUADM/X8 use the three body-drag functions and $S=R$; QRBP uses the two wing functions and $S=R_{I\leftarrow W}$. The constant matrix $\Theta_*$ contains the unknown force coefficients in that frame.

Let $K_p,K_d$ be positive diagonal matrices and define

$$
A_m=\begin{bmatrix}0&I\\-K_p&-K_d\end{bmatrix},\qquad
c=K_pp_d+K_dv_d+a_d,\qquad r=c-g,
$$

$$
\dot x_m=A_mx_m+B_0c,\quad x_m(0)=[p_d(0);v_d(0)],\quad
e=x-x_m,\quad A_m^\top P+PA_m=-Q.
$$

There is no position error-transient state and no integral feedback in this alternative. The same per-axis Lyapunov formula as Section 7 is used, with $K_p,K_d$ replacing $K_{pt},K_{dt}$. The known gravity offset enters $r$; it cancels in the error dynamics below and is not absorbed into an unknown state matrix.

Stack the direct gains and their ideal values as

$$
\widehat K=\begin{bmatrix}\widehat K_x\\\widehat K_r\\\widehat\Theta\end{bmatrix}
\in\mathbb R^{(9+N_F)\times3},\qquad
K_* =\begin{bmatrix}-mK_p\\-mK_d\\mI_3\\\Theta_*\end{bmatrix}.
$$

For a matrix $Z=[Z_x;Z_r;Z_\Theta]$, define the linear parameter-to-force map

$$
\mathcal L_t(Z)=Z_x^\top x+Z_r^\top r-SZ_\Theta^\top\phi.
$$

Then the force command and exact error equation are

$$
\boxed{\mu=\mathcal L_t(\widehat K)+\psi_{\rm clamp}(e)-f_0,}
$$

$$
\boxed{\dot e=A_me+B_0\Lambda\bigl[\mathcal L_t(\widetilde K)+\psi_{\rm clamp}(e)\bigr]+\xi,}
\qquad \widetilde K=\widehat K-K_*,\quad \xi=B_0d_F/m.
$$

Additional unmodeled kinematic terms may be included in $\xi\in\mathbb R^6$ if required. The bound supplied to the controller is $\|\xi(t)\|\le\bar\xi$, in acceleration units for the physical plant above. A force bound must first be divided by the **minimum** admissible mass. A bound on the aerodynamic model alone does not bound thrust-direction error.

For $S=I$, this is the book's canonical stacked regressor $\pi=[x;r;-\phi]$ and $\mathcal L_t(Z)=Z^\top\pi$. For changing body/wind coordinates, a single scalar regressor of that size cannot absorb $S(t)$ into constant coefficients. The implementation therefore uses the structured map $\mathcal L_t$ and its adjoint, derived below. This is an explicitly derived specialization of the theorem's proof to scalar-mass force dynamics, not an unproved identification of a rotating coefficient matrix with a constant one. It retains only $N_F=3$ or $2$ aerodynamic functions, without a redundant expansion of all rotation/regressor products.

### 11.2 Continuous clamping, with both widths retained

Let $s=B_0^\top Pe$ and choose $0<\delta_{\rm in}<\delta$. Implement equations (10.36)–(10.37) exactly:

$$
\mu_0(a,\delta_{\rm in},\delta)=
\begin{cases}
0,&a\le\delta_{\rm in},\\
(a-\delta_{\rm in})/(\delta-\delta_{\rm in}),&\delta_{\rm in}<a<\delta,\\
1,&a\ge\delta,
\end{cases}
$$

$$
\boxed{\psi_{\rm clamp}(e)=
-\mu_0(\|s\|,\delta_{\rm in},\delta)
\frac{\bar\xi}{\underline\lambda}\frac{s}{\|s\|^2}\|Pe\|_1.}
$$

Set $\psi_{\rm clamp}=0$ throughout $\|s\|\le\delta_{\rm in}$, including $s=0$. The implementation evaluates the division only outside this region. The denominator is $\|s\|^2$ and the numerator uses the **one-norm of the full six-vector $Pe$**. This is not a sign controller, a normalized-error replacement, a force saturation or an extra two-layer model. The force is continuous at both clamp boundaries and locally Lipschitz. In particular,

$$
s^\top\Lambda\psi_{\rm clamp}
\le-\mu_0(\|s\|,\delta_{\rm in},\delta)\bar\xi\|Pe\|_1.
$$

This term acts only in the outer-loop force. It does not appear in the torque command or attitude adaptation.

### 11.3 Weighted column projection and the frame-correct adaptive update

Choose $\Gamma=\operatorname{diag}(\Gamma_x,\Gamma_r,\Gamma_\Theta)>0$. Each block may be a full symmetric positive-definite matrix; there is no common scalar-gain restriction. Let $C$ be the nominal ideal-gain stack obtained from $m_0$ with zero aerodynamic coefficients, and initialize $\widehat K(0)=C$.

For each column $j$, set $z_j=\widehat K_j-C_j$, choose radii $0<\rho_{0j}<\rho_{1j}$, and use

$$
h_j(z)=\frac{\|z\|^2-\rho_{0j}^2}{\rho_{1j}^2-\rho_{0j}^2},\qquad
\Omega_{0j}=\{z:\|z\|\le\rho_{0j}\},\quad
\Omega_{1j}=\{z:\|z\|\le\rho_{1j}\}.
$$

These are **three column sets**, as in Definition 4.4, centered at $C_j$. They are not one Frobenius ball for the entire matrix. The startup check requires $K_{*j}-C_j\in\Omega_{0j}$ for every mass and coefficient admitted by the declared bounds. Specifically, if $\|(\Theta_*)_j\|\le b_j$ and $\Delta m=\max(m_0-m_{\min},m_{\max}-m_0)$, it checks

$$
(\Delta m)^2\bigl(k_{pj}^2+k_{dj}^2+1\bigr)+b_j^2\le\rho_{0j}^2.
$$

The supplied mass/coefficient bounds still require physical justification before flight; checking this inequality does not measure the true vehicle parameters.

The adjoint identity that determines the update is

$$
Y=\begin{bmatrix}xs^\top\\rs^\top\\-\phi s^\top S\end{bmatrix},\qquad
\operatorname{tr}(\widetilde K^\top Y)=s^\top\mathcal L_t(\widetilde K).
$$

Therefore the raw derivative is $U=-\Gamma Y$, and the projected law is

$$
\boxed{\dot{\widehat K}_j=\operatorname{proj}_{\Gamma}(z_j,U_j).}
$$

In particular the raw force-coefficient update is **positive** $\Gamma_\Theta\phi s^\top S$, while both direct feedback/feedforward gain updates are negative. The existing weighted operator implements

$$
\operatorname{proj}_{\Gamma}(z,u)=
\begin{cases}
u-h_j(z)\,\Gamma z\,\dfrac{z^\top u}{z^\top\Gamma z},
&h_j(z)>0,\ z^\top u>0,\\
u,&\text{otherwise}.
\end{cases}
$$

For any admissible ideal offset $z_*\in\Omega_{0j}$,

$$
(z-z_*)^\top\Gamma^{-1}\bigl[\operatorname{proj}_{\Gamma}(z,u)-u\bigr]\le0.
$$

The input-effectiveness matrix is $\Lambda=m^{-1}I_3$. Its scalar factor permits the adjoint cancellation across the changing force frame. This derivation does **not** establish the same structured update for an arbitrary unknown anisotropic input-effectiveness matrix. No old leakage, dead-zone or normalized-adaptation term is carried into this law.

### 11.4 Theorem 10.2 storage inequality and ultimate set

Use

$$
V=e^\top Pe+\frac1m\operatorname{tr}(\widetilde K^\top\Gamma^{-1}\widetilde K).
$$

The error equation, adjoint identity and weighted projection give

$$
\begin{aligned}
\dot V
&\le-e^\top Qe+2e^\top P\xi+\frac2m s^\top\psi_{\rm clamp}\\
&\le-\lambda_{\min}(Q)\|e\|^2
 +2\bar\xi\lambda_{\max}(P)
   [1-\mu_0(\|B_0^\top Pe\|,\delta_{\rm in},\delta)]\|e\|.
\end{aligned}
$$

This is the dissipation inequality used in Theorem 10.2. Under its regularity and bounded-command assumptions, constant admissible ideal parameters, valid $\bar\xi$, and an initial estimate in the outer column sets, the same proof gives unique complete continuous-time solutions, bounded gains/inputs/error and convergence in distance to the certified ultimate set. Define

$$
\epsilon_0=\frac{2\lambda_{\max}(P)\bar\xi}{\lambda_{\min}(Q)},\qquad
F_{\epsilon_0,\delta}=\{e:\|B_0^\top Pe\|\le\delta,\ \|e\|\le\epsilon_0\},
$$

$$
a_\delta=\max_{e\in F_{\epsilon_0,\delta}}e^\top Pe,\qquad
\Delta K_{\max}=\max_{\widehat K\in\mathcal O_1}\|\widehat K-K_*\|_F,\qquad
C_K=\frac{1}{m\lambda_{\min}(\Gamma)}(\Delta K_{\max})^2,
$$

where $\mathcal O_1$ is the product of the three centered outer balls. Then

$$
\mathcal E_{\rm clamp}=\{e:e^\top Pe\le a_\delta+C_K\},\qquad
\lim_{t\to\infty}\operatorname{dist}(e(t),\mathcal E_{\rm clamp})=0,
$$

$$
\limsup_{t\to\infty}\|e(t)\|\le
\sqrt{\frac{a_\delta+C_K}{\lambda_{\min}(P)}},\qquad
\|e(t)\|\le\sqrt{\frac{\max\{e(0)^\top Pe(0),a_\delta\}+C_K}{\lambda_{\min}(P)}}.
$$

A conservative parameter-only bound available before flight is

$$
C_K\le\overline C_K=
\frac{\sum_{j=1}^3(\rho_{1j}+\rho_{0j})^2}
{m_{\min}\lambda_{\min}(\Gamma)}.
$$

The exact $a_\delta$ is an offline constrained maximization; it is not solved online or mislabeled as a simple radius formula. The looser $a_\delta\le\lambda_{\max}(P)\epsilon_0^2$ is also valid, but removes the useful dependence on $\delta$. As in the theorem, clamping sharpens the certified set relative to projection alone with the **same** plant, gains, sets and bounds. These statements do not assert a zero-measure target, finite-time arrival at $s=0$, an arbitrarily small Euclidean ultimate bound, or prescribed exponential decay of the actual adaptive error. Those would not follow from Theorem 10.2.

### 11.5 Sampled implementation and coupling limits

At 100 Hz, advance $x_m$ using the preceding held derivative. For each gain column, form the tentative Euler offset $z_j^-=z_j+0.01\dot{\widehat K}_j$ and project it onto the outer ball in the **$\Gamma^{-1}$ metric**:

$$
z_j^+=\arg\min_{\|z\|\le\rho_{1j}}
(z-z_j^-)^\top\Gamma^{-1}(z-z_j^-),\qquad
\widehat K_j^+=C_j+z_j^+.
$$

The existing discrete projector factors $\Gamma$ before control starts. It uses a bounded scalar multiplier search when a step leaves its ball; no online matrix inverse or dynamic allocation is required. The three columns are projected separately. This enforces sampled parameter containment, to roundoff, and does not increase parameter storage relative to any ideal gain in the inner set. It is a numerical containment addition; Theorem 10.2 itself is a continuous-time theorem. Continuous clamping does not establish sampled tracking stability at arbitrary gains. The reference model is checked to be Schur under the 0.01 s held-derivative update, as in Section 7.

The inner attitude MRAC remains unchanged. In the actual vehicle, the residual used to justify $\bar\xi$ must include

$$
d_{\rm realization}=-T(R-R_g)e_3+(-TR_ge_3-\mu)
$$

and any allocation, filter, sampling, aerodynamic and external-force residual not represented by $S\Theta_*^\top\phi$. In particular, a large initial attitude error can invalidate a bound based only on wind. Theorem 10.2 is therefore an outer-loop guarantee conditional on a valid residual bound and feasible commands. It does not, by itself, certify the whole underactuated cascade. The unmodified single-layer inner loop has the residual and parameter-drift qualifications stated in Section 8; outer-loop projection does not bound its adaptive gains.

Startup rejects missing/nonfinite gains, nonpositive or inconsistent mass ranges, invalid clamping widths, non-SPD adaptation matrices, an unstable sampled reference model, or projection sets too small for the declared uncertainty. All new production entries remain null for Giri to select. There is no in-flight bound validator, saturation enforcement, new abort policy or controller-rate change.

Logs identify this architecture as version **4** and include its reference, error, $s$, clamping force/factor, direct gains, column-set values and both continuous and sampled projection flags. They distinguish its active state from inactive two-layer/legacy log columns. The new outer loop has six reference states and $(9+N_F)\times3$ gains; it adds no position transient or $K_g$.


## 12. FS-017: proposed attitude-reference generator and its MRAC coupling

This section records the derivation reviewed before implementation. Dr. L'Afflitto subsequently authorized coding the generator and integrating it with the three MRAC alternatives. The common generator is now implemented on local `dev` for QUADM, QRBP and X8. Platform force and moment regressors remain those in Sections 2 and 7. It is a dynamic reference supplied to MRAC, with no online inertia or mass identification. Sections 12.1–12.12 concern the ideal continuous dynamics; Section 12.13 specifies the sampled implementation and its narrower numerical claims.

### 12.1 The requirement and the unavoidable relaxation

Let the outer controller request an inertial propulsive force $\mu\in\mathbb R^3$ and a heading angle $\psi_d$. Keep

$$
T=\|\mu\|,\qquad c=\begin{bmatrix}\cos\psi_d&\sin\psi_d&0\end{bmatrix}^{\!\top}.
$$

Where $T>0$, the ideal thrust axis is $n_d=-\mu/T$. The usual heading construction is

$$
b_{1d}=\frac{(I-n_dn_d^\top)c}{\|(I-n_dn_d^\top)c\|},\qquad
b_{2d}=n_d\times b_{1d},\qquad R_d=[b_{1d},b_{2d},n_d].
$$

It is undefined when $T=0$ or $c=\pm n_d$. At zero force, the commanded force does not select any thrust direction. At heading alignment it selects a thrust direction but no orientation about that direction. A memoryless formula cannot infer the missing information. Moreover, a force reversal through zero can request opposite thrust directions on the two sides; exact instantaneous force alignment and a continuous attitude reference cannot both be required for every such input.

The proposed stateful selection therefore has the following contract:

1. Preserve $T=\|\mu\|$, including $T=0$; introduce no thrust floor or actuator saturation rule.
2. Generate $R_g\in SO(3)$, its body angular velocity $\omega_g$ and its body angular acceleration $\alpha_g$, with exact kinematic consistency.
3. Give force direction its own dynamics, independent of the requested heading for a fixed force input and fixed generator initial state.
4. Reduce heading correction smoothly near heading alignment, and damp reference motion near zero force. The reference generally continues moving while its rate decays; it does not stop instantaneously.
5. Account explicitly for the force difference caused by the generator's finite response time. Exact realization of an arbitrary moving $\mu$ is not assumed.

The geometric construction uses a force frame $H\in SO(3)$ and a rotation $Z$ about its third axis:

$$
\boxed{R_g=HZ,\qquad Ze_3=e_3,\qquad n_g=R_ge_3=He_3.}
$$

Heading acts through $Z$ and hence cannot directly change the generated thrust axis. This is a property of the reference generator; the unchanged full-attitude MRAC and the physical vehicle are not thereby proved to have decoupled heading and position responses.

### 12.2 Force and heading activity, with smooth weights

Choose force thresholds and dimensionless heading thresholds

$$
0<F_{\rm off}<F_{\rm on}<F_{\rm full},\qquad
0<\sigma_{\rm off}<\sigma_{\rm on}<\sigma_{\rm full}<1.
$$

Let $\ell_F,\ell_\psi\in\{0,1\}$ retain their values between the following transitions. At a boundary, perform the indicated transition before evaluating derivatives.

| Mode | Activate | Deactivate |
|---|---|---|
| Force, $\ell_F$ | $T\ge F_{\rm on}$ | $T\le F_{\rm off}$ |
| Heading, $\ell_\psi$ | $\ell_F=1$ and $\sigma\ge\sigma_{\rm on}$ | $\ell_F=0$ or $\sigma\le\sigma_{\rm off}$ |

Here

$$
\sigma=\|(I-n_gn_g^\top)c\|.
$$

Initially activate a mode only if its activation condition holds. Define the $C^2$ transition function

$$
S(u)=\begin{cases}
0,&u\le0,\\
10u^3-15u^4+6u^5,&0<u<1,\\
1,&u\ge1,
\end{cases}
$$

and the correction weights

$$
\rho_F=\ell_FS\!\left(\frac{T-F_{\rm on}}{F_{\rm full}-F_{\rm on}}\right),\qquad
\rho_\psi=\rho_F\ell_\psi S\!\left(\frac{\sigma-\sigma_{\rm on}}{\sigma_{\rm full}-\sigma_{\rm on}}\right).
$$

Both lie in $[0,1]$. Each mode changes while its correction weight is zero, so reinitializing an auxiliary target at activation does not create an acceleration impulse. These thresholds determine when an input direction is informative; they do not replace the commanded thrust or constrain any motor command. Numerical values remain a tuning decision.

Only form $n_d=-\mu/T$ when force mode is active. Then $T\ge F_{\rm off}>0$. Only normalize the heading projection when heading mode is active. Then $\sigma\ge\sigma_{\rm off}>0$. Inactive expressions are not evaluated and then multiplied by zero.

### 12.3 A transported force target, including an antipodal restart

Introduce an auxiliary target frame $M\in SO(3)$ satisfying $Me_3=n_d$ while force mode is active. On each active interval, parallel transport its two tangent axes:

$$
\boxed{
\dot M=[n_d\times\dot n_d]_\times M,\qquad
\dot n_d=-\frac1T(I-n_dn_d^\top)\dot\mu.
}
$$

The skew-symmetric generator preserves $M^\top M=I$ and $\det M=1$. Also

$$
(n_d\times\dot n_d)\times n_d=\dot n_d,
$$

so the third-axis constraint is preserved. For either tangent column $m_i$, $i=1,2$,

$$
\dot m_i=-n_d\dot n_d^\top m_i.
$$

Its derivative has no component in the tangent plane: this is parallel transport, with no added spin about $n_d$. When force mode is inactive, hold $M$ fixed and do not evaluate $\dot n_d$.

At initial activation or reactivation, construct $M^+$ from a known frame $C$; use the current $H$ at reactivation. Put $a=Ce_3$, $b=n_d$ and $r=Ce_1$. For unit vectors with $a^\top b>-1$, the proper rotation

$$
\mathcal R(a,b)=I+[a\times b]_\times+
\frac{[a\times b]_\times^2}{1+a^\top b}
$$

satisfies $\mathcal R(a,b)a=b$. Avoid its antipodal singularity with a retained direct/bridge chart. Choose $-1<\chi_{\rm on}<\chi_{\rm off}<0$. Enter the bridge chart when $a^\top b\le\chi_{\rm on}$, enter the direct chart when $a^\top b\ge\chi_{\rm off}$, and retain the previous chart between them. A direct initial chart is acceptable after applying these guards. Then set

$$
M^+=\begin{cases}
\mathcal R(a,b)C,&\text{direct chart},\\
\mathcal R(r,b)\mathcal R(a,r)C,&\text{bridge chart}.
\end{cases}
$$

In the direct chart, $1+a^\top b\ge1+\chi_{\rm on}>0$. In the bridge chart, $a^\top r=0$ and

$$
1+r^\top b\ge1-\sqrt{1-\chi_{\rm off}^2}>0.
$$

Thus neither leg is singular. At $b=-a$, the bridge makes a half-turn about $Ce_2$, determined by the retained frame. Both choices give a proper frame with $M^+e_3=b$. An auxiliary frame may change at restart, but $H$, its rate, $Z$ and its rate are never reset there.

The continuous transport equation requires the first derivative of the force input, but neither the force filter below nor the MRAC feedforward requires its second derivative. The sampled implementation transports successive valid axes by the displayed proper rotations. This discretizes path transport without an independently filtered $\dot\mu$. It uses the same bridge construction if successive sampled directions are antipodal; the fixed-rate numerical qualification appears in Section 12.13.

### 12.4 Bounded dynamics for the force frame

Let $Q_F=M^\top H$ have a continuous quaternion lift $q_F^e=(\eta_F,\epsilon_F)$. Choose diagonal $D_F>0$, $k_F>0$, a branch $h_F\in\{-1,1\}$ and $0<\delta_F<1$. Define

$$
\boxed{
\dot H=H[\omega_F]_\times,\qquad
\alpha_F:=\dot\omega_F=-D_F\omega_F-k_F\rho_Fh_F\epsilon_F.
}
$$

When the correction is inactive, use $\dot\omega_F=-D_F\omega_F$ directly. On an active interval, hold $h_F$ while $h_F\eta_F>-\delta_F$ and set $h_F^+=\operatorname{sgn}(\eta_F)$ when $h_F\eta_F\le-\delta_F$. Give the jump priority at equality. At activation choose $h_F\eta_F\ge0$, retaining the preceding branch at an exact tie, or $+1$ if no branch exists. A change of quaternion lift $q_F^e\mapsto-q_F^e$ must also change $h_F\mapsto-h_F$.

For a fixed target $M$ and fixed $\rho_F>0$, use

$$
V_F=2k_F\rho_F(1-h_F\eta_F)+\tfrac12\|\omega_F\|^2.
$$

Since $\dot\eta_F=-\epsilon_F^\top\omega_F/2$ in this fixed-target case,

$$
\dot V_F=-\omega_F^\top D_F\omega_F,\qquad
V_F^+-V_F=4k_F\rho_Fh_F\eta_F\le-4k_F\rho_F\delta_F.
$$

The largest invariant zero-dissipation set has $\omega_F=0$, $\epsilon_F=0$ and $h_F\eta_F=1$, hence $H=M$. Every initial physical attitude converges to this set in the ideal hybrid system. There are finitely many branch jumps for a fixed positive weight and finite initial storage. After the trajectory enters a neighborhood of the target, its linearization is

$$
\begin{bmatrix}\dot\vartheta_F\\\dot\omega_F\end{bmatrix}
=\begin{bmatrix}0&I\\-k_F\rho_F I/2&-D_F\end{bmatrix}
\begin{bmatrix}\vartheta_F\\\omega_F\end{bmatrix},
$$

which is Hurwitz. Convergence is eventually exponential. At a stationary half-turn, $\eta_F=0$ and $\|\epsilon_F\|=1$, so $\alpha_F=-k_F\rho_Fh_F\epsilon_F\ne0$. The unwanted stationary half-turn equilibrium is absent.

More generally, independently of target motion and switching,

$$
\frac{d}{dt}\|\omega_F\|\le-\lambda_{\min}(D_F)\|\omega_F\|+k_F
$$

where the upper derivative is used at zero. Therefore

$$
\|\omega_F\|\le W_F:=\max\left\{\|\omega_F(0)\|,\frac{k_F}{\lambda_{\min}(D_F)}\right\},\qquad
\|\alpha_F\|\le A_F:=\|D_F\|W_F+k_F.
$$

These are dynamical bounds, not rate clipping. If $\rho_F=0$ on an interval, $\omega_F$ decays according to $e^{-D_Ft}$; on a persistent inactive interval it is integrable and $H$ tends to a fixed rotation.

For a moving target, write $\omega_M=M^\top(n_d\times\dot n_d)$ and $\nu_M=Q_F^\top\omega_M$. The actual energy identity on active flows is

$$
\boxed{
\dot V_F=-\omega_F^\top D_F\omega_F
-k_F\rho_Fh_F\epsilon_F^\top\nu_M
+2k_F\dot\rho_F(1-h_F\eta_F).
}
$$

The last two terms are input supplies. The fixed-target Lyapunov argument must not be quoted as an exact tracking theorem for arbitrary moving force commands.

### 12.5 Heading correction about the generated thrust axis

Represent $Z$ by a unit half-angle pair $z=(z_0,z_1)\in S^1$:

$$
Z(z)=\begin{bmatrix}
z_0^2-z_1^2&-2z_0z_1&0\\
2z_0z_1&z_0^2-z_1^2&0\\
0&0&1
\end{bmatrix},\qquad
\dot z=\frac\nu2\begin{bmatrix}0&-1\\1&0\end{bmatrix}z.
$$

Thus $\dot Z=Z[\nu e_3]_\times$ and $\|z\|=1$ is invariant. In active heading mode, define

$$
u=\begin{bmatrix}(He_1)^\top c\\(He_2)^\top c\end{bmatrix},\qquad
\|u\|=\sigma\ge\sigma_{\rm off},\qquad d=\frac{u}{\sigma}\in S^1.
$$

Let $z_d$ be a continuous half-angle lift of the physical planar direction $d$. With complex multiplication as the $S^1$ product, write

$$
z_d^{-1}\otimes z=(\eta_\psi,\epsilon_\psi).
$$

Here $\epsilon_\psi$ is scalar, unlike the three-component $\epsilon_F$. Choose $d_\psi,k_\psi>0$, a branch $h_\psi\in\{-1,1\}$ and $0<\delta_\psi<1$, and set

$$
\boxed{\dot\nu=-d_\psi\nu-k_\psi\rho_\psi h_\psi\epsilon_\psi.}
$$

Use the same scalar hysteresis: hold the branch for $h_\psi\eta_\psi>-\delta_\psi$, jump to $\operatorname{sgn}(\eta_\psi)$ at or below $-\delta_\psi$, and give jumps priority. At reentry select a lift and branch with $h_\psi\eta_\psi\ge0$; preserve $z$ and $\nu$. Transform the branch if the lift changes sign. When correction is inactive, use $\dot\nu=-d_\psi\nu$ without constructing an undefined $z_d$.

For fixed $H,c$ and a constant positive $\rho_\psi$,

$$
V_\psi=2k_\psi\rho_\psi(1-h_\psi\eta_\psi)+\tfrac12\nu^2,\qquad
\dot V_\psi=-d_\psi\nu^2,\qquad
\Delta V_\psi\le-4k_\psi\rho_\psi\delta_\psi.
$$

The heading converges to the projected direction. A stationary 180° heading difference gives $|\epsilon_\psi|=1$ and nonzero spin acceleration when the weight is positive. At alignment, the weight is zero and the spin decays; the existing orientation about $n_g$ is retained in the limit. No division by the vanishing heading projection is made.

For arbitrary target motion,

$$
|\nu|\le N:=\max\left\{|\nu(0)|,\frac{k_\psi}{d_\psi}\right\},\qquad
|\dot\nu|\le A_\psi:=d_\psi N+k_\psi.
$$

If $\nu_d=d_1\dot d_2-d_2\dot d_1$ denotes the angular rate of the physical planar target, then on active flows

$$
\dot V_\psi=-d_\psi\nu^2-k_\psi\rho_\psi h_\psi\epsilon_\psi\nu_d
+2k_\psi\dot\rho_\psi(1-h_\psi\eta_\psi).
$$

Thus moving heading commands also supply energy. This generator has finite bandwidth; it does not claim zero heading error for every time-varying input.

### 12.6 Exact output attitude, rate and acceleration

Differentiate $R_g=HZ$:

$$
\dot R_g=H[\omega_F]_\times Z+HZ[\nu e_3]_\times
=R_g[Z^\top\omega_F+\nu e_3]_\times.
$$

Hence the outputs must be

$$
\boxed{
\begin{aligned}
R_g&=HZ,\\
\omega_g&=Z^\top\omega_F+\nu e_3,\\
\alpha_g&=Z^\top\alpha_F-\nu e_3\times(Z^\top\omega_F)+\dot\nu e_3.
\end{aligned}}
$$

The cross product comes from differentiating $Z^\top$ and is necessary. These definitions give, identically on flows,

$$
\dot R_g=R_g[\omega_g]_\times,\qquad \dot\omega_g=\alpha_g.
$$

They also give uniform bounds

$$
\boxed{\|\omega_g\|\le W_F+N,\qquad
\|\alpha_g\|\le A_F+NW_F+A_\psi.}
$$

All branch, chart and activity transitions preserve $H,\omega_F,z,\nu$. Consequently $R_g$ and $\omega_g$ remain continuous. Acceleration can have finite jumps at quaternion branch changes but contains no impulses. An independent post-filter on $\alpha_g$ would generally destroy the second kinematic identity and the MRAC cancellation below; its error would need a separate derivation.

### 12.7 What is proved for the generator

Assume $\mu$ and $\psi_d$ are locally $C^1$, with derivatives bounded on every finite interval; valid initial rotations and unit lifts are supplied. The following statements concern the generator driven by those inputs, not completeness of the entire feedback-controlled vehicle.

**Well-posed continuation through the singular inputs.** Force normalizations have denominator at least $F_{\rm off}$; heading normalizations have denominator at least $\sigma_{\rm off}$; restart rotations have the positive denominator bounds in Section 12.3. The vector fields are locally Lipschitz on their active charts, the orientation states remain on compact manifolds, and both rate states satisfy the preceding uniform bounds. The generator therefore has complete forward solutions under the specified deterministic boundary and tie conventions. $R_g$ is continuously differentiable, $\omega_g$ is locally absolutely continuous and $\alpha_g$ is bounded and piecewise continuous.

There is no accumulation of switching events in finite time under these input assumptions. In fact, the force and heading modes have strictly positive hysteresis gaps, and on compact time intervals

$$
|\dot T|\le\|\dot\mu\|,\qquad
|\dot\sigma|\le2W_F+|\dot\psi_d|,
$$

where these derivatives exist. During force activity,

$$
|\dot\eta_F|\le\tfrac12\left(W_F+\frac{\|\dot\mu\|}{F_{\rm off}}\right).
$$

During heading activity,

$$
|\nu_d|\le\frac{W_F+|\dot\psi_d|}{\sigma_{\rm off}},\qquad
|\dot\eta_\psi|\le\tfrac12(N+|\nu_d|).
$$

A branch jump changes its signed scalar from at most $-\delta$ to at least $+\delta$, establishing a positive time between repeated jumps on an active interval. Auxiliary target resets occur only at the finitely many mode events. The restart chart is selected only at those events in the continuous construction.

**Zero-force behavior.** If $T\le F_{\rm on}$ persists, both correction weights are zero. The two rate states decay exponentially, their integrals are finite and $R_g$ tends to a fixed rotation. At $T=0$, the requested and generated propulsive forces are both zero. A hovering UAV generally has $T\simeq mg$, not zero.

**Static-command convergence.** Suppose the force becomes a fixed nonzero vector with $T>F_{\rm on}$ and heading becomes constant. The active force target $M$ is then constant, $\rho_F>0$ is constant and $H\to M$ by Section 12.4. If the limiting projection satisfies $\sigma_\infty>\sigma_{\rm on}$, heading is eventually active with a positive limiting weight. The eventual exponential convergence of $H$ makes the target rate $\nu_d$ and weight derivative $\dot\rho_\psi$ exponentially decaying and integrable. The heading energy identity has integrable supplies, so its storage is bounded, $\nu\in L_2$, and there are finitely many subsequent branch switches. Bounded derivatives and the limiting zero-dissipation invariance argument then give $\nu\to0$ and $\epsilon_\psi\to0$. Thus

$$
R_ge_3\longrightarrow-\frac\mu T,\qquad
R_ge_1\longrightarrow
\frac{(I-n_dn_d^\top)c}{\|(I-n_dn_d^\top)c\|}.
$$

If the limiting heading is parallel to the thrust axis, only the thrust-axis conclusion applies; the final spin orientation depends on history. If the limiting projection lies in the inactive band, precise heading tracking is deliberately not asserted. At threshold equality the activity convention applies; this is not a positive-stiffness convergence claim.

For moving commands, well-posedness, bounded rates and exact output kinematics are proved. Exact asymptotic force/heading tracking, an arbitrary prescribed response speed and a complete vehicle stability theorem are not consequences of those properties alone.

### 12.8 Initialization without removing the two-layer transient

Choose a valid mission reference $R_\star$ and its body rate $\omega_\star$. Initialize

$$
H(0)=R_\star,\quad z(0)=(1,0),\quad
\omega_F(0)=\omega_\star,\quad\nu(0)=0.
$$

Then $R_g(0)=R_\star$ and $\omega_g(0)=\omega_\star$. A nonsingular initial force/heading pair can define $R_\star$ by the usual construction. At a degeneracy, a prior reference or a specified mission attitude supplies the missing orientation; the restart construction handles the force frame. A measured-attitude fallback is mathematically valid, but its effect on the two-layer interpretation must be explicit.

For alternatives 1 and 3, keep the existing ordinary-model initialization

$$
R_m(0)=R(0),\qquad\omega_m(0)=\omega(0).
$$

For alternative 2, preserve

$$
R_m(0)=R_g(0),\quad\omega_m(0)=\omega_g(0),\quad
Q_t(0)=R_m(0)^\top R(0),\quad
e_t(0)=\omega(0)-Q_t(0)^\top\omega_m(0).
$$

Setting both $R_g(0)=R(0)$ and $\omega_g(0)=\omega(0)$ would make the attitude error transient start at zero and remain zero. The two-layer controller would then lose its intended initial-error transient. Use a plant-independent initial mission reference when that transient is intended. The position transient initialization is unchanged.

### 12.9 Coupling to the inner direct MRAC

Supply exactly one consistent desired triple to every proposed attitude controller:

$$
\boxed{(R_d,\omega_d,\alpha_d)=(R_g,\omega_g,\alpha_g).}
$$

Neither the auxiliary force frame $M$ nor the projected heading target is sent directly to MRAC. In the ordinary attitude reference, let

$$
Q_m=R_g^\top R_m,\qquad\nu_m=Q_m^\top\omega_g,\qquad
e_m=\omega_m-\nu_m.
$$

Retain the model acceleration

$$
a_m=Q_m^\top\alpha_g-\omega_m\times\nu_m-D_me_m-k_mh_m\epsilon_m.
$$

Differentiation gives

$$
\dot Q_m=Q_m[e_m]_\times,\qquad
\dot\nu_m=-\omega_m\times\nu_m+Q_m^\top\alpha_g,
$$

and hence the autonomous relative-error equation

$$
\boxed{\dot e_m=-D_me_m-k_mh_m\epsilon_m.}
$$

The generator acceleration and moving-frame terms cancel exactly. Therefore Section 3's flow and jump identities hold for the generated reference even while force and heading commands change.

Use $(R_c,\omega_c,a_c)=(R_m,\omega_m,a_m)$ for alternatives 1 and 3. For alternative 2 retain the composite target

$$
R_c=R_mQ_t,\quad\omega_c=Q_t^\top\omega_m+e_t,\quad
a_c=Q_t^\top a_m-e_t\times(Q_t^\top\omega_m)+\dot e_t.
$$

The direct control gains, adaptive laws and branch rules in Sections 4 and 6 are unchanged. In particular,

$$
\boxed{\dot V_c=-s_c^\top D_ss_c-k\lambda\|\epsilon_c\|^2
+s_c^\top J^{-1}d_R.}
$$

No extra regressor for a fictitious physical inertia estimate is introduced. The acceleration generated above simply enters the existing feedforward regressor $r_c$.

At a generator activity, target-chart or branch event, $R_g,\omega_g$ remain continuous. Thus $Q_m,e_m,Q_t,e_t,Q_c,e_c$ and all MRAC parameter estimates have no generator-induced reset, and $V_m,V_t,V_c$ do not jump because of that event. Feedforward acceleration and torque may have finite jumps. The controller's own branch jumps retain their separately derived storage decreases.

### 12.10 Exact force residual introduced by the generator

The virtual force in the outer MRAC is $\mu$, the force corresponding to perfect tracking of the generated attitude is $-TR_ge_3$, and the actual ideal propulsive force is $-TRe_3$. Define

$$
\boxed{
\begin{aligned}
\Delta_g&=-TR_ge_3-\mu,\\
\Delta_{\rm att}&=-T(R-R_g)e_3,\\
d_F&=d_{\rm other}+\Delta_g+\Delta_{\rm att}.
\end{aligned}}
$$

Here $d_{\rm other}$ contains unrepresented force dynamics and actual allocation/force error. Substitution recovers $d_F=d_{\rm other}-TRe_3-\mu$ exactly. The generator residual must not be omitted, and the old complete force-realization residual must not also be added a second time.

For every $\mu$, including zero,

$$
\boxed{\|\Delta_g\|\le2\|\mu\|,\qquad
\Delta_g=0\text{ when }\mu=0.}
$$

Therefore loss of a force direction at zero does not create an unbounded force perturbation. During active force transport, $Me_3=n_d$ and $R_ge_3=He_3$, so

$$
\Delta_g=-T(H-M)e_3,\qquad
\|\Delta_g\|\le2T\sin\frac{d(H,M)}2=2T\|\epsilon_F\|.
$$

The inequality can be strict because a rotation about the third axis does not change thrust. Heading correction $Z$ drops out of this force residual. Separately,

$$
\|\Delta_{\rm att}\|\le2T\sin\frac{d(R,R_g)}2.
$$

The useful angle decomposition is

$$
R_g^\top R=\begin{cases}
Q_mQ_c,&\text{alternatives 1 and 3},\\
Q_mQ_tQ_c,&\text{alternative 2}.
\end{cases}
$$

Rotation distance satisfies the corresponding triangle inequality. During the low-force band $T\le F_{\rm on}$, $\|\Delta_g\|\le2F_{\rm on}$. Over the complete operating domain, the **combined** geometric residual has the tighter universal bound

$$
\boxed{\|\Delta_g+\Delta_{\rm att}\|=\|-TRe_3-\mu\|\le2T,}
$$

not the looser $4T$ obtained by separately summing two worst cases. When valid angle bounds are known, their sum can provide a smaller bound, capped by $2T$.

### 12.11 Position MRAC coupling and the limits of each alternative

**Alternative 1.** Retain its existing platform position law. Its real plant must contain the complete $d_F$ above. The valid inner-loop proof does not supply a missing proof or robustness property for that legacy outer law.

**Alternative 2.** Let $\varepsilon_p=e^p-e_t^p$ denote the position second-layer error, and $y=B_0^\top P\varepsilon_p$. Substituting the actual force into Section 7 gives

$$
\dot\varepsilon_p=A_t\varepsilon_p+\frac1mB_0
\left(\widetilde K_x^\top x+\widetilde K_r^\top r+
\widetilde K_g^\top e^p-S\widetilde\Theta_F^\top\phi_F
+d_{\rm other}+\Delta_g+\Delta_{\rm att}\right).
$$

The same direct adaptive laws cancel the parameter-error terms, leaving

$$
\boxed{\dot V_p=-\varepsilon_p^\top Q\varepsilon_p
+\frac2m y^\top(d_{\rm other}+\Delta_g+\Delta_{\rm att}).}
$$

Together with the ordinary attitude model, both transients and the corrective attitude MRAC,

$$
V_\Sigma=V_p+V_{pt}+V_m+V_t+V_c
$$

satisfies

$$
\begin{aligned}
\dot V_\Sigma={}&-\varepsilon_p^\top Q\varepsilon_p-e_t^{p\top}Qe_t^p
-e_m^\top D_me_m-s_t^\top D_ss_t-k\lambda\|\epsilon_t\|^2\\
&-s_c^\top D_ss_c-k\lambda\|\epsilon_c\|^2
+\frac2m y^\top d_F+s_c^\top J^{-1}d_R.
\end{aligned}
$$

Generator events do not increase this storage. Its own force and heading energies are not added to $V_\Sigma$ and declared decreasing: their moving-target supply terms in Sections 12.4–12.5 would have to be included and controlled.

One precise conditional conclusion follows from Young's inequality. Let $q=\lambda_{\min}(Q)$, $d_s=\lambda_{\min}(D_s)$ and $m\ge m_{\min}>0$. Then

$$
\frac2m y^\top d_F\le\frac q2\|\varepsilon_p\|^2+C_F\|d_F\|^2,
\qquad C_F=\frac{2\|PB_0\|^2}{m_{\min}^2q},
$$

$$
s_c^\top J^{-1}d_R\le\frac{d_s}2\|s_c\|^2+C_R\|d_R\|^2,
\qquad C_R=\frac{\|J^{-1}\|^2}{2d_s}.
$$

If $d_F,d_R\in L_2\cap L_\infty$, desired trajectories and their required derivatives are bounded, and the stated regressor regularity conditions hold, the integrated inequality bounds $V_\Sigma$. It also bounds the total number of controller branch jumps, because every such jump removes a fixed positive amount of storage while the integrated disturbance supply is finite. After the last such jump, bounded error derivatives supply the uniform continuity needed for the invariant-set/Barbalat argument, giving convergence of the corresponding tracking errors. The autonomous position transient decays, and the ordinary attitude-model error converges by its own autonomous dynamics. Parameter estimates are bounded under these conditions; convergence to true parameter values is not asserted. Generator branch events may continue over an unbounded time interval, but do not reset these tracking errors and have bounded effects on their derivatives.

This is an explicitly conditional result. A bounded persistent $\Delta_g$ need not belong to $L_2$. Bounded rates from the generator alone therefore do not establish asymptotic position tracking or prevent drift of the raw adaptive parameters. Even for a constant requested force, the actual feedback-generated $\mu$ cannot simply be assumed to become constant as a premise of a proof intended to establish tracking.

**Alternative 3, Theorem 10.2 outer loop.** The theorem's disturbance is now

$$
\xi=\frac1mB_0(d_{\rm other}+\Delta_g+\Delta_{\rm att}).
$$

For independently justified bounds

$$
\|d_{\rm other}\|\le\bar d_{\rm other},\quad
T\le\bar T,\quad m\ge m_{\min}>0,
$$

a conservative valid choice is

$$
\boxed{\bar\xi\ge\frac{\bar d_{\rm other}+2\bar T}{m_{\min}}.}
$$

The units are acceleration, since $\|B_0\|=1$. With this valid bound and the other hypotheses in Section 11, the existing weighted-projection and continuous-clamping derivation remains

$$
\dot V\le-e^\top Qe+2e^\top P\xi+\frac2m s^\top\psi_{\rm clamp}
$$

and gives the same form of ultimate set with the updated $\bar\xi$. A bound based only on external disturbances is insufficient. The displayed worst-case bound may be conservative; independently established bounds on the generator and attitude errors can reduce it.

The force envelope $\bar T$ is an assumption to justify on the intended operating domain, not a proposed runtime clamp. It cannot be inferred from the outer theorem's boundedness conclusion and then reused as a premise of that same theorem. A noncircular operating-domain or coupled-system argument is required. Outer projection also supplies no bound on the unprojected inner-loop adaptive gains.

For continuous inputs and continuous physical attitudes, the combined geometric residual $-TRe_3-\mu$ is continuous across generator branch/target events. Thus those events do not by themselves violate the continuous-disturbance assumption used in Section 11. Sampling, unrepresented actuator dynamics or discontinuous commands require their own qualification.

### 12.12 Review conclusion and remaining work

| Claim | Result of this derivation |
|---|---|
| A proper attitude reference at zero force and heading alignment | Established by state retention, inactive normalization and manifold dynamics |
| Recovery from a stationary half-turn of a valid static target | Nonzero corrective acceleration; hybrid storage excludes the unwanted equilibrium |
| Consistent, bounded desired rate and acceleration | Established by the composition formulas and explicit bounds |
| Existing inner MRAC matching and storage cancellations | Preserved for the generated desired triple, under the existing moment-model assumptions |
| Position coupling | Exact generator and attitude residuals derived; no omitted force term |
| Two-layer full-vehicle asymptotic tracking | Conditional on the residual and boundedness hypotheses; not established for arbitrary moving commands |
| Theorem 10.2 outer-loop guarantee | Retained if the revised disturbance bound and all other theorem assumptions are justified |
| 100 Hz implementation | Implemented and checked in the host generator and production-adapter tests; no general sampled-vehicle stability theorem |
| Physical vehicle acceptance | Production ROS build, full simulator, HIL and flight checks remain unperformed |

Zero commanded propulsive force is a mathematical command-selection case, not a claim of available physical torque. With nonnegative fixed-pitch rotor thrusts, zero total thrust implies zero rotor-generated moment authority. If the commanded moment cannot be delivered, its error belongs in $d_R$ and the ideal inner-loop matching premise is unavailable. The generator cannot restore absent control authority. QRBP aerodynamic forces and moments retain their existing model/residual qualification.

The authorized implementation replaces the force/heading-to-attitude construction and its rate/acceleration outputs for the three proposed MRAC alternatives. It retains their direct adaptive laws, the fixed 100 Hz rate, the selected platform force/moment models and the actuator policy. Generator-specific checks cover zero-force passages, exact/near heading alignment, exact/near force reversals, both quaternion representations, nonzero initial rates, switching, output kinematics and force-residual accounting. Current results and the observed bandwidth sensitivity are recorded in Findings.md and the README.

### 12.13 Implemented discretization and startup contract

The existing shared helper contains `GeneratorParameters`, `GeneratorState`, `GeneratorOutput`, `readGeneratorParameters`, `evaluateGenerator` and `advanceGenerator`. All state and output matrices have fixed dimensions. Each controller advances its generator once at the start of `run()`, using the preceding sample's acceleration. It then computes the current outer force, evaluates the generator, and supplies its current attitude, rate and acceleration directly to the existing inner MRAC. The thrust magnitude is still the norm of the current requested force.

For $h=0.01$ s, the update is

$$
\begin{aligned}
H_{k+1}&=H_k\operatorname{Exp}\!\left(h[\omega_{F,k}+\tfrac h2\alpha_{F,k}]_\times\right),\\
\omega_{F,k+1}&=\omega_{F,k}+h\alpha_{F,k},\\
Z_{k+1}&=Z_k\operatorname{Exp}\!\left(h[\nu_k+\tfrac h2\dot\nu_k] [e_3]_\times\right),\\
\nu_{k+1}&=\nu_k+h\dot\nu_k.
\end{aligned}
$$

The code implements the rotations with unit quaternion and unit half-angle increments, followed by normalization for roundoff. The rate update is a held-acceleration Euler step. The overall scheme is generally first order for moving commands; the midpoint rotation does not turn the complete adaptive interconnection into a second- or fourth-order integrator. The output formulas satisfy the continuous vector-field identities at every evaluation. Finite differences across 0.01 s steps contain discretization error; they are not asserted to equal instantaneous derivatives exactly.

At each active force sample, transport the previous $M$ to the new sampled $n_d$. On reactivation, transport the current $H$ instead. Chart selection uses the retained direct/bridge flag. No force derivative is needed by the sampled generator. Heading uses a half-angle lift of `atan2` on the two tangent components, evaluated only in the active heading mode, and retains its preceding lift. A sampled activation can cross past a threshold before being detected, so the correction weight need not be exactly zero at that discrete event. Rates and orientations are not reset; acceleration remains finite. The continuous zero-weight event argument is not substituted for a sampled proof.

The fixed-rate gain checks require

$$
h\max_i(D_F)_{ii}\le1,\qquad hd_\psi\le1,\qquad
hk_F<4\min_i(D_F)_{ii},\qquad hk_\psi<4d_\psi.
$$

The first two conditions make the rate maps nonexpansive. For example,

$$
\|\omega_{F,k+1}\|\le(1-h\lambda_{\min}(D_F))\|\omega_{F,k}\|+hk_F,
$$

which preserves the bound in Section 12.4 at sample times. For one local force-angle coordinate with damping $d$, stiffness $k_F\rho_F/2$ and a fixed target, the linearized step matrix is

$$
\begin{bmatrix}
1-h^2k_F\rho_F/4 & h-h^2d/2\\
-hk_F\rho_F/2 & 1-hd
\end{bmatrix}.
$$

The strict Jury inequalities are $hd<2$ and $hk_F\rho_F<4d$ for $\rho_F>0$. The startup checks cover every positive weight up to one; the zero-weight angle is intentionally retained rather than asymptotically regulated. The heading linearization gives the analogous conditions. These checks establish rate containment and local autonomous-model stability, not stability of the nonlinear sampled vehicle.

The `ATTITUDE_GENERATOR` block is required for every selected MRAC alternative. It contains positive diagonal `force_damping`; positive `force_stiffness`, `heading_damping`, `heading_stiffness`; the ordered force and heading thresholds; two branch hysteresis widths; two negative ordered antipodal chart thresholds; a unit `initial_reference_quaternion` in **w,x,y,z** order; and a finite three-component `initial_reference_rate`. The reader verifies dimensions, finiteness, ordering, unit norm, the gain conditions above and resolvable transport denominators before the controller timer starts. Each chart denominator lower bound must be at least $64\epsilon_{\rm machine}$. There are no in-flight aborts, new input sanitizers, dynamic allocations or matrix inverses in this generator.

On the first sample, a reliable force and nondegenerate heading determine the initial command frame. If force is reliable but heading is degenerate, transport the configured fallback mission frame to that force axis. With unreliable force, use the fallback frame directly. Initialize its body rate from `initial_reference_rate`, with zero heading spin. The measured vehicle attitude is never used to select this initial command, so the two-layer error transient remains available. Existing single-layer and two-layer MRAC initialization then proceeds exactly as in Sections 5–6 and 12.8.

The old force/rate differentiator fields, six filter objects, twelve packed filter states and derivative call are removed from the four integrated controller entries. Their legacy `FILTERS` JSON values are retained as archived settings and are no longer read by these entries. They are not applied after the generator. Other controllers retain their own filters and scope.

Logs retain MRAC architecture versions 2/3/4 and add **attitude generator version 1**, activity flags, branches, transport chart, correction weights, restarts and jumps, force/transport quaternions, heading half-angle state, rate/acceleration states, generator force residual and complete geometric force-realization residual. Quaternion coefficient arrays in logs follow Eigen's **x,y,z,w** ordering, distinct from the startup JSON. Use column labels rather than prior column positions.

All production generator settings are deliberately null pending Giri's tuning, as are the previously introduced MRAC gain blocks. Test fixtures use separate synthetic settings. In particular, passing the local 100 Hz gain inequalities does not make any generator bandwidth suitable for every outer loop. The initially slower test configuration failed a coupled two-layer recovery criterion; a faster test configuration passed. This is evidence for joint reference/controller tuning and the residual qualification, not grounds for silently assigning flight gains.

## References and provenance

- R. B. Anderson, J. A. Marshall and A. L'Afflitto, “Novel model reference adaptive control laws for improved transient dynamics and guaranteed saturation constraints,” *Journal of the Franklin Institute*, 358 (2021), 6281–6308. [DOI](https://doi.org/10.1016/j.jfranklin.2021.06.020), [author manuscript](https://lafflitto.com/Documents/LAfflitto_MRAC_Prescribed_Performance.pdf). The linear error-transient construction motivates Section 7. The saturation-constrained portion of that paper is not implemented here.
- C. G. Mayhew, R. G. Sanfelice and A. R. Teel, “Quaternion-Based Hybrid Control for Robust Global Attitude Tracking,” *IEEE Transactions on Automatic Control*, 56 (2011). [DOI](https://doi.org/10.1109/TAC.2011.2108490), [author manuscript](https://hybrid.soe.ucsc.edu/files/preprints/50.pdf). Quaternion branch hysteresis is the relevant background. The direct adaptive metric, rate-dependent jump function and composite two-layer reference in this document are derived explicitly above; they are not attributed as an unchanged theorem from that paper.
- D. Kooijman, A. P. Schoellig and D. J. Antunes, “Trajectory Tracking for Quadrotors with Attitude Control on $S^2\times S^1$,” 2019. [Author manuscript](https://arxiv.org/abs/1906.06926). Separation of thrust direction and rotation about that direction motivates the generator structure. That paper's almost-global controller and coordinate domain are not invoked as a theorem covering this generator's zero-force, alignment or restart cases. Section 12 derives those cases and its MRAC interconnection separately.
