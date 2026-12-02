# ParaGuardian: Project Context

Read this file before inspecting, changing or generating project files. Update it when you finish a piece of work: record what was generated, what was verified, and what remains incomplete. Never record functionality or testing that was not actually verified.

_Last updated: 30 November 2026 (repository `main` at `f404964`, Milestone 9)._

## 1. What ParaGuardian is

ParaGuardian is a Garmin-sponsored ENGG 501 engineering capstone (Group 15, University of Calgary): an embedded safety module for paragliding. It has three software parts:

1. **Firmware** for an STM32H743 (FreeRTOS 10.6.2 through CMSIS-RTOS v2, with the team's SoarOS / Cube++ framework as an unmodified submodule).
2. **An Android companion app** (Kotlin, Jetpack Compose) that receives SOS requests over BLE and delivers them.
3. **An emergency backend** (Python standard library) that delivers SOS messages through a provider (fake by default; live Twilio delivery disabled).

Hardware: 3× LSM6DSRX IMU, 2× BMP585 barometer, MMC5983MA magnetometer, NEO-M9N GNSS, TF02-Pro LiDAR, CYW20822 BLE, W25Q128JV flash, MAX98357A audio amplifier.

## 2. Current status (verify before relying on it)

- All hardware-independent software is implemented and tested on a laptop (host tests), on the Android emulator and in native STM32CubeIDE builds.
- **Nothing has been validated on the real PCB.** The schematic and PCB do not exist yet; hardware backends (flash, battery, audio, LEDs, BLE module) are "unconfigured".
- **No real emergency message has ever been sent.** Live delivery is disabled by default.
- **No flight data exists.** Every estimator or safety result is from synthetic host simulation.

## 3. Key technical facts (code is authoritative over documents and slides)

| Topic | Current state | Source |
|---|---|---|
| Tasks and priorities | Acquisition 40 (10 ms), Emergency 36 (20 ms or on notify), Processing 32 (on data), Storage 20 (≥ every 50 ms), Health 16 (1 s); bounded queues drop and count, never block | `Components/Tasks/TaskConfig.hpp` |
| Attitude | Own implementation of the original Madgwick filter; magnetometer policy `CalibratedOnly`, so it is effectively 6-axis until an iron calibration exists | `Docs/MADGWICK_ATTITUDE_DESIGN.md` |
| Vertical estimator in firmware | Milestone 4 UKF, state `[h, v_z, a_z]`, constant-acceleration **placeholder** model; inputs: barometric altitude, vertical acceleration, optional GNSS vertical velocity | `Docs/VERTICAL_UKF_DESIGN.md` |
| Milestone 9 kinematic estimator | `[h, v, b]` and `[h, v, b, w]` variants; host-tested and benchmarked only, **not wired into firmware**; aerodynamic pseudo-measurement off by default | `Docs/VERTICAL_KINEMATIC_ESTIMATOR.md` |
| Aerodynamic model | **Not** part of the UKF | as above |
| Flight state | Unknown, Ground, TakeoffCandidate, Flying, Approach, LandingCandidate, Landed | `Docs/FLIGHT_LANDING_DESIGN.md` |
| Landing warnings | Advisory < Caution < Warning < Critical; thresholds provisional; **flare guidance not implemented** | as above, §8.6 |
| Crash detection | Second-largest of 3 IMU peaks (2 of 3 must agree) plus pre/post-impact evidence and flight context; a "suspected crash" is a question for the pilot | `Docs/CRASH_EMERGENCY_DESIGN.md` |
| SOS countdown | 60 s automatic, 5 s manual (placeholders), cancellable | `Components/Algorithms/Emergency/EmergencyConfig.hpp` |

## 4. Latest verified test results

| Check | Result | Date / evidence |
|---|---|---|
| Firmware host tests (ASan + UBSan) | 528/528 | CI run #3 success 23 Nov 2026; re-run 30 Nov 2026 (528 passed, 0 failed) |
| Backend / log decoder | 18/18, 2/2 | CI run #3, 23 Nov 2026; re-run 30 Nov 2026 (both OK) |
| Android JVM tests, lint, debug APK | pass | CI run #3, 23 Nov 2026 |
| Android emulator tests | 7/7 | Milestone 8 report, 19 Nov 2026 (not re-run since) |
| CubeIDE Debug + Release | 0 errors | Milestone 8 report, 19 Nov 2026 (not re-run since) |
| PCB, real phone, live SMS, flight | not started | — |

The Milestone 8 "512/512" figure was later found to have skipped 3 tests (erratum in `Docs/MILESTONE8_VALIDATION_REPORT.md`).

## 5. Where course deliverables live

Course deliverables are kept in the Claude project's shared folder, **not in this repository** (by the team's request, report assets are not committed):

| Deliverable | Location (project shared folder) |
|---|---|
| Interim Design Report software figures 1–7, Table 1, captions, traceability | `Report_Assets/Software_Diagrams/` |
| Sensor-fusion concept study (synthetic) | `Report_Assets/Software_Diagrams/Sensor_Fusion_Concept_Study/` |
| Aerodynamic model audit scripts | `aero-audit/` |
| Software Interim Design Presentation (team deck: software slides 15–22, verification plan slide 38) | `Software_Presentation/` |

The Interim Design Report text and an approved Garmin/ParaGuardian logo are **not** in the repository or the shared folder.

## 6. Work log

### 30 Nov 2026: Software Interim Design Presentation

**Generated** (in `Software_Presentation/` in the project shared folder):
- `ParaGuardian_Software_Interim_Presentation.pptx`: 5 main slides (system overview, sensor fusion, embedded architecture, flight safety and emergency response, progress and next steps) and 3 backup slides (KF/EKF/UKF, FreeRTOS priorities, validation and UKF simulation results). Native, editable shapes, tables and charts; speaker notes on every slide.
- `Software_Presentation_Speaker_Notes.md` (about 4 minutes), `Software_Presentation_Design_Summary.md` (sources, assumptions, discrepancies), `ParaGuardian_Software_Interim_Presentation.pdf`, and `Slide_Previews/` (one PNG per slide).
- The build script (`build.js`, pptxgenjs) is in `Software_Presentation/Editable_Sources/`.
- Same day, merged into the team template: `ParaGuardian_Interim_Presentation.pptx` (+ PDF), 28 slides. The software section is slides 8–16: a Software banner, then 8 software slides in the template's style; the former backup slides no longer say "Backup". It replaces the template's two software placeholder slides, fills the software card on "Semester Results Summary" (slide 22), and renumbers the later slides. Rebuild with `Editable_Sources/runfull.sh`.

**Verified:**
- Every technical statement and number on the slides was checked against the files listed in §3 and §4.
- The deck passes the OOXML validator, and every slide was visually inspected for overflow, overlap and clipping.
- Speaker notes match the slide content (639 words, about 4 minutes).

**Not verified / incomplete:**
- The slides could not be checked against the Interim Design Report itself (not available). Check terminology and section numbers against the final report before presenting.
- This file did not exist before this date; it was created from the README and `Docs/`.
- No hardware, real-time, BLE, messaging or flight claims are made; none of these have been tested.

### 30 Nov 2026 (later): presentation visual redesign and physics-model slides

**Generated** (project shared folder, `Software_Presentation/`): `ParaGuardian_Interim_Presentation.pptx` (+ PDF) regenerated as 30 slides. Software section is slides 8–18. Diagrams and charts were redrawn in a schematic style within the team template. Two new slides follow Sensor Fusion: "Software — Physics Model" (constant-acceleration model in firmware; kinematic `[h, v, b]` model built but not in firmware; air-mass/polar correction experimental and off) and "Software — Testing the Aerodynamic Model" (aero-audit forecast errors on 15 public IGC flights; M9 30 s outage benchmark). Speaker notes and design summary updated; build script `build_v2.js`.

**Verified:** every number on the new slides matches `Docs/VERTICAL_KINEMATIC_ESTIMATOR.md` or the audit output `aero-audit/out_pa.txt`; OOXML validator passes; every software slide was inspected visually.

**Not verified / incomplete:** the public IGC flights are not ParaGuardian sensor data, and the outage benchmark is synthetic. No ParaGuardian flight data exists. Still not checked against the Interim Design Report text.

### 30 Nov 2026 (afternoon): results-focused trim of the presentation

**Generated:** team deck regenerated as 28 slides; software section is slides 8–16. Removed the KF/EKF/UKF comparison (already presented at the Progress Review) and the separate FreeRTOS slide (key facts merged into Embedded Architecture). Rationale text on Sensor Fusion, Physics Model and Embedded Architecture replaced with final-design facts and verified results. Speaker notes now 837 words, about 5 min 20 s.

**Verified:** OOXML validator passes; changed slides inspected visually; no remaining text about filter alternatives. No new technical claims were added.

### 1 Dec 2026: conceptual/detailed structure and software verification plan

**Generated:** rebuilt the software section of the team's current deck (47 slides) to match Electrical: one "Software — Conceptual Design" slide (what we chose per function and why), then "Detailed Design A–F" (overview, embedded architecture, sensor fusion, physics model, testing the physics model, flight safety and emergency). Removed the KF/EKF/UKF, FreeRTOS, progress and validation slides. Filled "Prototype & Verification Plan - Software" (slide 38) with a three-phase prototyping plan and a verification plan based on `Docs/MILESTONE8_HARDWARE_BRINGUP.md`. Speaker notes are 613 words (about 4 to 4½ minutes).

**Verified:** OOXML validator passes; non-software slides are unchanged apart from page numbers; every changed slide was inspected. The verification plan lists planned tests only; none of them have been run.

### 2 Dec 2026: software-revised presentation (deeper detailed design)

**Generated** (project shared folder, `Software_Presentation/`): `ParaGuardian_Interim_Presentation_Software_Revised.pptx` (+ PDF), 48 slides, saved separately. Slides 17–19, 22 and 38 were rebuilt from a source-level audit:
- 17: module and task architecture.
- 18: task priorities, queue capacities and memory.
- 19: preprocessing → Madgwick → gravity compensation → UKF pipeline with parameters and simulation results.
- 22: flight-phase, crash and emergency state machines with thresholds.
- 38: 528 host tests broken down by subsystem, plus hardware acceptance criteria.

Slides 16, 20 and 21 were kept. Appendix slide 48 holds the full UKF scenario results. Speaker notes are 569 words (about 4:35).

**Verified:** every parameter and count was checked against the files named in the design summary §13. The 528 total was re-derived by counting `TEST(` in `Tests/unit`. The OOXML validator passes, non-software slides are unchanged apart from page numbers, and the changed slides were inspected visually.

**Not verified / incomplete:** the SoarOS DataBroker is not used (SensorDataHub replaces it). There are no Android screenshots in the repo. The hardware acceptance criteria are plans, and the timing figures are estimates.

