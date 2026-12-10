# FS-024 — Configuration validation review and implementation

Repository: ACSL-flightstack-winged. Base: dev commit
`a3563f83d6f9e06e443665eda163bbe349f6b0ef` (verified on GitHub).
Review date: December 10, 2026.
Implementation branch: `review/fs-024`.

## Outcome

The shared readers now reject malformed numerical inputs before they can initialize a controller.
The ten non-NMPC controller entry points check the types and numerical conditions of the fields
they actually consume. Existing hybrid-controller and CS-05 uncertainty-domain gates remain active.

The remaining QRBP MRAC_OBSERVER rotational gain-file mismatch is corrected:
`ROTATIONAL/Gamma_Theta_rotational` is now 12×12 rather than 30×30.
Its scale and the leading 12×12 values are preserved exactly. No adaptive law, regressor,
controller gain used at runtime, filter coefficient, trajectory coefficient or control period is retuned.

This is startup validation, not a stability theorem or flight clearance.
No runtime actuator saturation or thrust-percentage restriction is added.

## Confirmed defects and corrections

| Input | Previous behavior | Implemented contract |
|---|---|---|
| Fixed and dynamic JSON matrices | Extra rows/columns could be silently ignored; short/ragged arrays reached unchecked indexing | Exact requested shape, numeric entries, finite target values and finite result after scaling |
| Parameter files and required keys | Inconsistent file/error reporting; implicit JSON conversions | Exceptions identify the file and, for the non-NMPC fields, the JSON pointer |
| Controller gains | Most legacy readers accepted invalid metrics | Positive-definite proportional, derivative, adaptive and Lyapunov weights; positive-semidefinite integral gains. The observer/differentiator adaptive gains allow zero, preserving the deliberately disabled adaptation |
| Reference and estimator state matrices | Stable-state assumptions were mostly unchecked | Numerical Hurwitz checks for the actual legacy reference matrices passed to the Lyapunov solver and the loaded observer/differentiator state matrices; positive-definite Lyapunov solutions |
| Robustification | Invalid denominators, negative leakage and unresolved shells could be loaded | Finite values; nonnegative leakage/bounds; positive denominator parameters; 0 < dead-zone delta < 1; representable positive dead-zone width and projection shell |
| Command filters | Matrix inversion occurred without validation | Finite matrices, Hurwitz A and finite steady-state gain, checked once when matrices are installed |
| Flight schedule | Fractional/invalid integer periods and unordered/nonfinite times could be loaded | Strict integer positive period in milliseconds; arm/start ordering; nonnegative hover duration; strict boolean switches; finite, ordered derived phase times |
| Motor-failure configuration | Partial ranges, implicit integer conversions | Strict types and existing ranges: integer motor 1–8, time ≥ 0 and efficiency in [0,1]; optional section remains optional |
| Polynomial input | Empty/nonmonotone times and incompatible row counts could reach the evaluator | At least two strictly increasing finite times starting at zero; exactly three coefficient rows per interval; rectangular finite rows with at least four coefficients; representable derivatives through jerk |
| Polynomial joins | Discontinuous position, velocity or acceleration accepted | C2 joins checked at each internal boundary |
| Local mission boundaries | A file could disagree with the initial hold or hard-coded landing height | Initial origin/rest, terminal rest, and terminal z = −1 m required for the current ordinary-flight mission implementation |

The arming command's existing normalized field is checked against [0,1]. This validates an
input field; it does not constrain the control law's requested thrust or impose a 50% policy.

Numerical matrix tests use normalized matrices, avoiding avoidable overflow in the tests.
Trajectory continuity uses a coefficient-scaled floating-point allowance:
`128 * epsilon_double * number_of_coefficients^2 * max(1, left_magnitude, right_magnitude)`.
Here magnitude is the absolute-coefficient polynomial evaluation, including derivative factors.
This is a numerical acceptance test, not a certified symbolic equality or a physical tracking tolerance.

## Controller coverage

| Controller | New validation and retained gate |
|---|---|
| QUADM PID | Strict unscaled matrix reads and gain conditions |
| QUADM MRAC_GEOMETRIC | Strict active single-layer outer-loop fields; existing hybrid/generator and alternative outer-loop validators retained |
| QUADM MRAC_GEOMETRIC_2L | File diagnostics; existing generator, hybrid and two-layer validation retained |
| QUADM MRAC_GEOMETRIC_NA_EBCI | Strict legacy controller, robustification, filter and EBCI fields |
| QUADM BACKSTEPPING_GEOMETRIC | Existing mandatory FS-032 clearance retained; strict subsequent reads and shared filter/reference checks |
| QRBP PID_OMEGA | Strict baseline matrices and gain conditions |
| QRBP MRAC_OMEGA | Current 12-row force and 14-row torque schemas; existing projection and coupled Euler-energy checks retained |
| QRBP MRAC_GEOMETRIC | Strict active single-layer outer-loop fields; existing hybrid/generator validation retained |
| QRBP MRAC_OBSERVER | Controller and estimator fields; 12×12 rotational-gain correction; zero estimator adaptation preserved |
| X8 MRAC_GEOMETRIC | Strict active single-layer outer-loop fields; existing hybrid/generator validation retained |

Validation follows the selected architecture. Inactive legacy or alternative blocks are not
required to satisfy an active-controller schema. Extra documentation fields and historical
unused sections remain permitted.

The shared matrix reader and filter checks also affect callers in NMPC/NMPC_HYBRID.
Their controller-specific numerical schemas and optimizer assumptions are outside this review;
no NMPC control-law source is changed.

## Local flight versus SIL/HIL

Ordinary flight still uses the existing trajectory evaluator and landing polynomial.
This patch rejects incompatible inputs; it does not retarget the landing polynomial or repair
the evaluator's dependence on prior queries.

The SIL/HIL lockstep build receives its reference from Chrono. It retains structural validation
of the locally read file, but does not apply the local origin/rest/one-metre-landing mission
contract to that unused local reference. The simulator's reference validation remains separate.

All 36 supplied polynomial files meet the structural/internal-continuity checks.
Thirty-five meet the ordinary-flight mission contract. `landing_1meter.json` is a landing
segment, not a complete mission starting from the local ground origin, and is rejected as such
in ordinary flight. The shipped selection remains `takeoff_1meter.json`.
The shipped period remains 10 ms, or 100 Hz.

## Validation

The companion tests exercise the production validation code and, in a host harness, the actual
parameter-reader method bodies with their real parameter-member types. The harness replaces
ROS logging and the surrounding controller class only. It also compiles the actual
`flight_params.cpp` in ordinary-flight and lockstep modes with logging replaced.

Final results: **86 core assertions**, **773 production-reader cases** (759 controller
reader cases and 14 flight-reader cases across the two modes), and all **36 supplied
trajectory files** passed their stated contracts. The landing-only file was rejected
as a full ordinary-flight mission, as intended. The core regression also passed with
undefined-behavior sanitization enabled.

The host build used GCC 14.2, the exact Eigen and JSON submodule revisions pinned by
the base repository, and Boost 1.83 headers. Both harnesses used C++17 with
`-Wall -Wextra -Werror -pedantic`. The production-reader harness uses no substituted
matrix, JSON, filter, hybrid-validation or CS-05-validation implementation.

An independent preservation check confirmed that 91 controller update/compute/integration
methods remain byte-for-byte unchanged and all supplied parameter values are unchanged
apart from removing the unused MRAC_OBSERVER matrix tail. The 29 shipped dynamic matrix
loads in NMPC/NMPC_HYBRID were checked for compatibility with the stricter shared shape
reader; this is not an NMPC control-system review.

Tests include:

- Extra/short/ragged matrices, wrong types, null/missing fields, nonfinite values and scaling overflow.
- Invalid gains, dead-zone parameters, projection shells, filter poles, timing and integer fields.
- Empty/reversed/repeated waypoint times, wrong coefficient rows, low degree, overflow, discontinuous joins and incompatible phase boundaries.
- All ten production parameter readers, all supplied trajectories and both flight-reader modes.
- Exact preservation of valid values consumed by the readers.
- Continued blocking of the five shipped configurations with previously unresolved hybrid or CS-05 inputs, plus passing synthetic test fixtures for those gates.
- Inactive legacy sections remaining inactive.

Synthetic fixtures are created in the test build directory only. They are not gain recommendations,
flight defaults, uncertainty evidence or a way to clear the production configuration.

Reproduce from the repository root with existing Eigen, JSON and Boost headers:

```bash
g++ -std=c++17 -O1 -Wall -Wextra -Werror -pedantic \
  -isystem src/acsl_flight/include/utils/eigen \
  -isystem src/acsl_flight/include/utils/json/include \
  -I src/acsl_flight/include/utils/flightstack_helpers \
  utils/test_configuration_validation.cpp -o /tmp/test_configuration_validation
/tmp/test_configuration_validation .
python3 utils/test_configuration_readers.py
```

The Python harness accepts `--eigen`, `--json`, `--boost` and `--build-dir` for external
header installations and build locations. The C++ regression is also registered with CTest
when the ROS package is built with `BUILD_TESTING`.

No full ROS/PX4 build, SIL, HIL or flight test was performed in this environment.
Giri should run the production build and the normal 100 Hz SIL/HIL acceptance workflow.
A valid configuration must still meet the applicable controller's existing clearance requirements.

## Audit work list

This table is separate from the upload list below.

| Issue | Disposition |
|---|---|
| FS-024 — shared matrix readers | Implemented locally; exact shape/type/finiteness checks |
| FS-024 — non-NMPC active controller fields | Implemented locally, retaining existing specialized gates; production acceptance pending |
| FS-024 — QRBP MRAC_OBSERVER shape | Corrected without changing the consumed 12×12 gain |
| FS-024 — schedule and local trajectory schema | Implemented locally, including static boundary compatibility |
| FS-024 — broader closure | Not claimed: NMPC-specific schemas remain outside scope; physical flight/actuator feasibility remains an operating-domain responsibility |
| FS-022 / FS-023 | Open: reference-query history effects, exact endpoint behavior and generalized landing require their own evaluator work |
| FS-006 / FS-026 | Existing sampled-integration/filter qualifications and Giri's retuning remain open |
| FS-032 / FS-028 / WNG-003 | Existing controller-specific mathematical, uncertainty, residual/cascade and sampled guarantees retain their separate dispositions |
| CS-09 / WNG-001 / WNG-004 | Observer-model and adaptive-sign findings remain separate; no observer-law redesign is included |

## Files to upload

Use the commit/bundle to install the complete change together. It includes:

1. Shared validation: `configuration_validation.hpp`, `trajectory_validation.hpp`,
   `helper_functions.hpp` and `command_filter.hpp`.
2. The ten non-NMPC controller implementation files listed in the delivery manifest.
3. `src/acsl_flight/src/flight_params/flight_params.cpp`.
4. QRBP `MRAC_OBSERVER/gains_MRAC_OBSERVER.json`.
5. `utils/test_configuration_validation.cpp`, `utils/test_configuration_readers.py`
   and the package `CMakeLists.txt`.
6. This report and the cumulative `Findings.md`, `README.md` and `AUDIT-PATCH-NOTES.md` updates.

The delivery's separate file manifest contains the exact repository-relative paths.
