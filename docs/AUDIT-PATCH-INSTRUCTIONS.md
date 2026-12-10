# Audit patch instructions: ACSL-flightstack-winged

## 1. Purpose

You are auditing the ACSL flight stack winged. Your job is to find real problems in the code, document each one
clearly, and propose a minimal fix. Giri reviews every finding and decides what is needed, what is not, and
how it is done. Your output is input to that decision, not a finished change.

## 2. Scope and branch

- Audit only this repository: `andrealaffly/ACSL-flightstack-winged`.
- Work only on the `dev` branch. Never touch `main` in any way.
- Do not edit the source code, unless Dr. L'Afflitto has explicitly given permission for that specific
  change. With his permission, implement it on `dev` only, following sections 6 and 7, and record the
  permission in the finding.
- Without that permission, every proposed fix is written as a diff inside the docs.
- Everything you produce goes in the `docs/` folder on `dev`.  If `dev` has no `docs/` folder, create it.
- NMPC (quadm `NMPC` and `NMPC_HYBRID`) is out of scope for now. It will be recoded and audited in the near future.

## 3. The docs folder

    docs/
      AUDIT-PATCH-NOTES.md            Running register of every item, the ground truth
      AUDIT-PATCH-INSTRUCTIONS.md     This file
      audit-review/<YYYY-MM-DD>/
        README.md                     This round: what was reviewed and the list of findings
        Findings.md                   One section per finding (format in section 5)

Do not create any other files.

## 4. AUDIT-PATCH-NOTES.md is the ground truth

- Read all of it before you start, including the notes below the table.
- Every item in it has been addressed, whatever its status: Done; Not needed; Not applicable; Not ported;
  Left for tuning. Do not re-report, re-open or re-check them, and do not argue with the reasons given for
  "Not needed" unless there is a mathematical reason (e.g., sign errors, wrong underlying Lyapunov arguments, etc.). Those reasons are design decisions.
- Items with a Pending status are still open. For those you may suggest changes: write a section in
  `Findings.md` titled with the item number and audit ID (for example `Item 25 (FS-017): proposal`), in the
  format of section 5. Do not add a new row for it and do not change its existing row.
- Report  new, distinct problems. If a finding is close to an existing item, name the item and say exactly what is different.
- Do not edit existing rows or notes.
- Add each new finding as a row at the end of the table, numbered on from the last row, with status `-`:

      | 38 | Short title of the problem | WNG-001 | - | One line: the problem and the proposed fix |

- The status is always `-`. Giri sets it.

## 5. Format of each finding (Findings.md)
Here is an example of how to fomat findings.

    ## WNG-001: Short title

    **Severity:** <High>, <Medium>, or <Low> [depending on its impact on the ability to fly and the soundness of underlying reasoning].

    **Location:** `src/acsl_flight/src/control/control.cpp:417`

    **Code:**
    (the relevant lines, quoted as they are)

    **Problem:** What is wrong, in plain words.

    **When it fails:** A concrete case: the inputs or state, and the wrong result.

    **Proposed fix:** The smallest change that fixes it, as a diff. Alternatives only if they are real options.

    **Impact:** Which controllers or vehicles are affected, and whether the fix changes behaviour, tuning or
    timing.

    **How to check:** It builds with `colcon build --packages-select acsl_flight`, and what Giri should
    look for when testing.

    **Confidence:** Confirmed in the code, or plausible only.

    **Implemented:** No. Or, if Dr. L'Afflitto gave explicit permission: Yes, with permission from
    Dr. L'Afflitto on <date>, <time>, and the files changed.

## 6. What not to propose

The control loop:
- No mutexes, locks, blocking calls, heap allocation, file I/O or extra checks in the control loop.
- No aborts, `FLIGHTSTACK_FATAL`, `std::exit` or failsafe logic during flight.
- No stale-state detection, no handing control back to PX4 mid-flight, no retries or timeouts on offboard
  commands. The pilot's takeover is the safety net.

Behaviour:
- Do not change what the code does unless the problem requires it and discuss the matter with Dr. L'Afflitto and report to Giri.
- Never change gains to fix a problem. Flag the gains for tuning instead. Giri will tune gains.
- Do not add input sanitizing or NaN filtering in the control loop unless absolutely necessary; discuss the matter with Dr. L'Afflitto and report to Giri.. Outside the control loop, sanitizing or NaN checks may be suggested as findings.

Design decisions that are fixed:
- Controllers run at a fixed 0.01 s. Do not propose measuring the time step.
- MOCAP and VIO data are validated upstream. Do not add parsing or NaN checks to them unless absolutely necessary.
- Trajectories end at 1 m altitude and the landing always starts from there.
- `PUBLISH_ACTUATOR = false` is a dry run on purpose: everything runs, the motors get zero thrust.

Theory:
- A change to a control law must come with its derivation in a finding MarkDown file..
- If the theoretically correct handling is an open question, say so and leave it for discussion with
  Dr. L'Afflitto. Do not invent one on your own.
- With Dr. L'Afflitto's explicit permission you may propose a new handling. Document it fully in the
  finding: the derivation, the assumptions, and the permission (who gave it and when).

## 7. How proposed fixes must be written

Keep it minimal:
- Change only what the fix needs.
- No refactors, renames, reformatting, or whitespace and tab changes.
- No new dependencies, build-system changes, generated files or test frameworks.
- If a fix truly needs one of these, ask Dr. L'Afflitto first and record his answer in the finding (who
  approved it, when, and why it was needed).

Do not over-modularize:
- Do not split working code into small helper functions, wrapper classes or new layers unless there is a great code readability benefit.
- Add a shared helper only when the same logic is repeated in several places, and put it in an existing
  file where possible (for example `control_law_helpers.hpp`).

No unnecessary files:
- Do not propose new source files, headers, configs or scripts unless the fix cannot live in an existing
  file.
- If a new file is unavoidable, it gets the same BSD-3 license header and
  `File / Author / Date / For info / Description` block as the rest of the code (copy them from an
  existing file such as `include/flight_bridge/flight_bridge.hpp`).

Match the existing code:
- Same section banners, namespaces, naming and indentation as the surrounding code.
- Messages use the `FLIGHTSTACK_*` macros with a `MsgSource`. Anything that can repeat uses the
  `_THROTTLE` variant.

Comments:
- Short, and say what the code does.
- No audit IDs, no history ("previously", "changed from", "fixed") and no notes about the audit in the code.
  IDs belong in `docs/` only.

Dead code:
- Test-only or always-off code should be proposed for removal, not wrapped in another flag or removed silently.

## 8. Working style

Check the intent first:
- Before reporting something as a bug, consider whether it might be deliberate. If you are not sure, raise
  it as a question for Giri or Dr.L'Afflitto rather than a defect.
- If the code works as intended but a comment or name describes it wrongly, a comment fix is usually enough.

Be clear about confidence:
- Say how sure you are of each finding and what it is based on.
- If a later look shows an earlier finding was wrong or overstated, correct it in the docs instead of
  quietly rewording it.

Group repeated problems:
- When the same problem appears in several places, one finding listing every location is usually clearer
  than a finding per file. Split it only if the fix differs from place to place.

Note the cost in the control loop:
- If a proposed fix adds work to the control loop, give a rough idea of how much (a few operations per
  step, or something heavier like a matrix inverse) and why it is worth it.

Keep cosmetic issues in proportion:
- Purely cosmetic things (whitespace, formatting, typos in comments) do not need their own findings. If one
  could actually mislead someone reading or using the code, report it. Otherwise a short list at the end of
  the round's README is enough.

No AI attribution:
- Do not mention ChatGPT or any other AI in code, comments or the docs.

Order by importance:
- List findings roughly from most to least serious for flight. A simple High, Medium or Low tag on each is
  enough.

## 9. Writing style for the docs

- Plain sentences and simple tables that are easy to scan.
- No machine-style output: no hash manifests, JSON evidence, long logs or generated listings.
- One finding per section. Keep each one as short as it can be while still complete.

## 10. Before you finish

- Every new finding is new: none of them repeats an item in `AUDIT-PATCH-NOTES.md`.
- Every new finding has a row with status `-` and a section in `Findings.md`. Proposals for Pending items
  have a section only.
- Every proposed fix follows sections 6 and 7.
- Findings are ordered from most to least serious, each with a severity tag.
- Source code was changed only where Dr. L'Afflitto gave explicit permission, and only on `dev`.
- Nothing outside `docs/` was touched apart from those permitted changes.
