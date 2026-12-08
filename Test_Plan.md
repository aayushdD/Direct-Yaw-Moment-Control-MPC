# Test Plan — Vehicle Lateral Stability Control

**Project:** VD_project  
**Author:** Aayush Dulal  
**Revision:** 0.2 — 8 December 2026  
**Status:** Draft for execution; scenario details listed below require confirmation.  
**Implementation baseline:** v1.0.0, preserved unchanged in the baseline package.

## 1. Purpose

Evaluate additional direct yaw control (DYC) through differential braking using the ASM high-fidelity vehicle plant. Compare MPC, flatness-based DYC and custom DYC disabled under the same scenario conditions. Then evaluate MPC with longitudinal and lateral velocity estimates from Kalman filtering.

The tests address four questions:

1. Does MPC reduce sideslip magnitude and threshold exceedance relative to the baselines?
2. What yaw-rate tracking, braking intervention and vehicle-speed tradeoffs accompany that behavior?
3. How does performance change as the maneuver becomes more demanding?
4. How accurately are velocities estimated, and how does estimated feedback affect control?

No controller is assumed to be the winner. Report unfavorable results, incomplete maneuvers and constraint violations as well as improvements. This plan evaluates simulation performance; it does not establish production readiness or a general stability guarantee.

## 2. Evidence and known gaps

This plan uses `VD_Project.pptx`, the four supplied SLX files and their static baseline audit. Presentation statements describe existing demonstrations; they are not substitutes for numerical measurement data.

| Evidence | What it establishes |
|---|---|
| Presentation slides 3–5 | Acceleration attempt from 0 to 60 mph, lane changes, road μ = 0.3; qualitative sideslip discussion |
| Presentation slide 6 and preceding context | Acceleration from 60 to 93 mph; soft sideslip violation discussed; carryover road μ = 0.3 requires scenario confirmation |
| Presentation slide 7 | Maintaining 125 mph with lane changes; slide labels μ = 0.5 |
| Presentation slides 9–10 | Estimation study: 0–60 mph and lane changes at μ = 0.4; actual/estimated state comparison |
| Model audit | Embedded controller settings, feedback paths, allocation, nominal controller μ and noise injections |

The author confirmed road μ = **0.5** for the 125 mph experiment, consistent with slide 7. This supersedes the earlier description of μ = 0.4 for that test. The estimation study remains at μ = 0.4.

### Information needed before finalizing execution

| Item | Current status / required action |
|---|---|
| Test C road μ | Confirmed: 0.5 |
| Scenario names and exported versions | Provisional: A_0to60, B_60to93, C_125mph, E_estimation; author will rename when uploading exports |
| Lane-change geometry | Confirmed: two-lane road; first initiation at 10 s, then every 3 s while the vehicle can continue. Total count, directions, lane width and transition duration remain to be read from final exports |
| Driver settings | Confirmed: longitudinal and lateral acceleration maxima both 5 m/s². Steering/path-following mode and speed-control settings not yet documented |
| Built-in controls | ABS/ESC status unknown; investigation deferred at the author’s request. Do not assume enabled or disabled; this is not a current execution gate |
| Initial state | Pending: starting speed, pose, steering, lateral velocity and initialization procedure |
| Vehicle/tire dataset | Pending: exact ASM dataset/version and tire configuration |
| Runtime parameters | Pending: m, Iz, Caf, Car, lf, lr, track, radii and wheel-torque limits |
| Software and timing | Pending: exact MATLAB/dSPACE versions, base step and effective KF/delay execution periods |
| Measurement windows | Pending: maneuver start/end markers and common analysis windows |
| Historical noise settings | Saved estimator file establishes current settings, but settings used for existing videos/logs must be confirmed |

Pending values are not assumptions or measured results. Export the actual ModelDesk configurations to close these gaps.

## 3. Models under test

| ID | Model | Feedback and role |
|---|---|---|
| MPC | `asm_tr_1_hw5_MPC_external_ref7_front_brake.slx` | Plant vx, vy and yaw rate; primary constrained-controller test |
| FLAT | `asm_tr_1_hw5_flatness_external_ref7_front_brake.slx` | Plant state feedback; model-based baseline tracking the external yaw reference |
| OFF | `asm_tr_1_hw5_no_dyc_ref7_front_brake.slx` | Custom moment disabled by zero gain before brake allocation |
| EST | `why_not_compile_estimators_4.slx` | MPC receives estimated vx/vy and noisy measured yaw rate |

OFF disables the custom DYC contribution. Built-in ABS/ESC status is unverified and is outside the current documentation scope; do not call the case “all stability control off.” The models use the same front/rear allocation concept. Verify that external dataset and initialization selections are identical across the three comparison models.

### Frozen controller settings

| Parameter | Value |
|---|---:|
| MPC/chart period | 0.1 s |
| MPC horizon | 15 steps; 1.5 s |
| Yaw-rate tracking weight Q | 50 |
| Normalized lateral-velocity weight Qb | 1000 |
| Normalized input-increment weight R | 0.5 |
| Squared slack weight | 10,000,000 |
| Soft sideslip threshold | 3° |
| Normalized moment bound | ±1 |
| Normalized increment bound | ±0.25 per controller update |
| Solver | `quadprog`, active-set |
| Preview | Current steering/reference held over horizon |
| Flatness gains | K0 = 16; K1 = 8 |
| Reference filter time constant | 0.15 s; update period 0.1 s |
| Reference friction cap | 0.9 μ g / vx |
| Low-speed DYC disable condition | vx < 5 m/s |
| Moment scale | Mmax = 0.3 μ [m g lf / (2(lf+lr))] (1.6/2) |

The MPC penalizes normalized lateral velocity relative to zero; it does not only penalize threshold violations. The 3° constraint is soft and is applied to model predictions. A true-plant exceedance must be reported, but is not automatically an implementation error.

Do not retune weights or baseline gains during this comparison. If tuning changes, assign a new configuration revision and rerun affected comparisons. The stored baseline uses nominal controller/reference μ = 0.5 in all four files.

## 4. Experiment matrix

### 4.1 Reproduction of existing demonstrations

First reproduce the supplied models as received, with the scenario settings actually used for the presentation. Preserve controller μ = 0.5 and all existing noise injections. Label these runs `REPRO` and report controller–road mismatch explicitly. Existing videos without matching logs/configuration remain qualitative demonstrations.

### 4.2 Primary matched-friction controller comparison

Use perfect state feedback and no added sensor noise. Make separately versioned experiment copies/configurations; do not overwrite baseline v1.0.0. Set the controller/reference μ equal to road μ in each variant. Confirm the reference and moment bounds use the intended value.

| Test | Driving task | Road μ | Target speed | Variants | Run IDs |
|---|---|---:|---|---|---|
| A | Acceleration with lane changes | 0.3 | 0 → 60 mph (0 → 26.8224 m/s) | OFF, FLAT, MPC | A_OFF_01, A_FLAT_01, A_MPC_01 |
| B | Further acceleration with lane changes | 0.3, to confirm | 60 → 93 mph (26.8224 → 41.5747 m/s) | OFF, FLAT, MPC | B_OFF_01, B_FLAT_01, B_MPC_01 |
| C | High-speed lane changes | 0.5 | Maintain 125 mph (55.88 m/s) | OFF, FLAT, MPC | C_OFF_01, C_FLAT_01, C_MPC_01 |

Each target is a requested operating condition. Log actual speed; a controller may slow the vehicle or fail to reach the target. If Test B starts from the end of Test A, controllers may begin B in different states. For an isolated B comparison, reset to a common 60 mph initial condition; retain continuous A→B runs as a separately labeled test.

For C, use the same acceleration/settling procedure before the first lane change. Do not score a controller only during a favorable segment after another controller has already failed.

### Shared road, driver and maneuver settings

- **Road:** two lanes. Lane width and lane-change displacement will be captured from the final scenario export; no numerical width is assumed here.
- **Driver acceleration maxima:** 5 m/s² longitudinal and 5 m/s² lateral. These are driver settings, not guaranteed bounds on measured vehicle acceleration; a deceleration limit has not been specified.
- **Lane-change initiation schedule:** t_k = 10 + 3(k−1) s for k = 1,...,n: 10, 13, 16, 19 s, and so on. These are initiation times, not a confirmed three-second transition duration.
- **Number of lane changes:** n is not yet supplied. Record the final planned count and scenario end time from the uploaded scenario; do not invent a count.
- **Continuation:** the existing procedure attempts successive lane changes while the vehicle remains able to continue. For comparison, preserve the same planned schedule and count across controllers. If loss of control prevents further maneuvers, record the first failure and completed count; do not reduce the planned count to declare success.
- **Provisional scenario names:** `A_0to60`, `B_60to93`, `C_125mph`, and `E_estimation`. Final names may change; retain a mapping from these test IDs to uploaded exports.

### 4.3 Estimation study

Use the 0–60 mph lane-change scenario at road μ = 0.4 from slides 9–10. Keep MPC settings unchanged. Set controller μ = 0.4 for matched-friction runs. Evaluate these three configurations:

| Configuration | Purpose |
|---|---|
| E_TRUE | MPC with true vx/vy and no added sensor noise; control reference case |
| E_KF_CLEAN | KF feedback, with additional random injections disabled; exposes initialization/model/measurement-path error |
| E_KF_NOISY | KF feedback with controlled sensor noise; estimates and resulting control evaluated against ground truth |

This is a prescribed experiment configuration, not a claim that the supplied file already implements all three selectable modes. Record every modification in the configuration revision.

Use ten predetermined independent seed sets for E_KF_NOISY and retain all runs. Report seed mapping and mean, standard deviation and worst observed value for each metric. Ten runs are a practical repeatability check, not statistical certification. Repeat one identical seed/configuration once to verify reproducibility.

## 5. Fair-comparison rules

- Hold vehicle dataset, payload, road, friction, driver gains/limits, initial conditions, simulation step and actuator settings fixed within each comparison.
- Give FLAT and MPC the same reference-generation law and brake allocation. Verify authority/rate limits and document the hard-coded 1.6 m controller track versus runtime allocator track.
- A shared reference law does not imply an identical reference history: its value depends on speed and steering, which may differ between runs.
- If the ASM driver follows the road in closed loop, identify the study as a **driver–vehicle closed-loop comparison** and log steering/path error. Do not claim identical steering excitation.
- If isolation under identical excitation is later needed, create a separate prescribed-steering test. Do not combine its metrics with driver-following results.
- Reset persistent controller, reference and filter states using the same full initialization procedure before every run. Do not rely on an undocumented warm restart.
- Keep noise out of A/B/C controller-comparison feedback. Separate estimation tests from controller-only tests.
- Record all run failures. Correct invalid configuration/logging errors and retain a note explaining exclusions. Physical loss of control is a result, not grounds for deleting a run.

## 6. Noise and estimator configuration

### 6.1 As-received estimator model

| Setting/path | Saved implementation |
|---|---|
| KF assumed step | 0.01 s in code; effective chart period to verify |
| Longitudinal Qx, Rx | 4e-6 and 0.04 |
| Lateral Q | diag(1.6e-5, 2.25e-6) |
| Lateral R for [r, ay] | diag(4e-6, 0.0025) |
| Initial longitudinal variance | 1 |
| Initial [vy,r] estimate/covariance | [0,0] and diag(1,0.01) |
| Added ax/ay noise | Same random source shared by both; variance 0.05, step 0.01 s |
| Added yaw-rate noise | Variance 4e-6, step 0.01 s |
| Post-KF noise inside MPC | vx std 0.10 m/s; vy std 0.05 m/s |
| Extra noise inside reference | vx std 0.10 m/s |
| KF moment input | Reconstructed allocated moment through an inherited-period Unit Delay |

The injected ay variance is twenty times the KF's assumed ay variance. Post-KF noise and shared accelerometer noise confound a clean sensor-filtering comparison. Preserve them for REPRO; do not silently treat them as independent pre-filter sensor noise.

### 6.2 Proposed controlled-noise experiment

For E_KF_NOISY, use independent zero-mean Gaussian samples, generated at 0.01 s and held between updates:

| Measurement | Proposed standard deviation | Variance |
|---|---:|---:|
| ax | 0.05 m/s² | 0.0025 |
| ay | 0.05 m/s² | 0.0025 |
| yaw rate | 0.002 rad/s | 4e-6 |
| Wheel-derived vx | 0.20 m/s | 0.04 |

These are controlled experimental noise assumptions chosen to align ay, yaw-rate and speed variances with the current R entries; they are not verified sensor specifications. Wheel slip introduces additional non-Gaussian error beyond the imposed speed noise. Ax is a predictor input, so its noise is not represented by a separate R entry in the split filter.

Disable random additions inside MPC and inside the reference generator for E_KF_CLEAN/E_KF_NOISY. Inject at the measurement interface before estimation; route one yaw measurement consistently. Record seeds explicitly. Retain identical Q/R for the clean/noisy pair to isolate noise effects. Evaluate covariance tuning later as a separate study.

The two filters omit full longitudinal–lateral cross-covariances. Linear-model mismatch and bias are not removed by using nominally matched random-noise covariances.

## 7. Required measurements

Use a common simulation clock; retain original timestamps and raw SI-unit data. Prefer at least 100 Hz logging for vehicle states/estimator signals if supported by the execution configuration. Log MPC command, slack and solver diagnostics at every 10 Hz update. Record actual acquisition rates, holds and decimation; do not invent higher-rate measurements by interpolation.

| Signal | Units | Purpose |
|---|---|---|
| Time and scenario/maneuver marker | s / identifier | Synchronization and fixed analysis windows |
| True vx, vy | m/s | Speed history, sideslip, estimation truth |
| True yaw rate and controller-used yaw rate | rad/s | Separate plant tracking from noisy feedback |
| Desired yaw rate | rad/s | Tracking reference |
| True sideslip | rad, converted to degrees for plots | Ground-truth threshold assessment |
| Equivalent front steering angle | rad | Maneuver demand and driver response |
| Requested Mz and post-enable Mz | N m | Controller intervention and OFF verification |
| Reconstructed allocated Mz | N m | Allocation discrepancy |
| dT_FL, dT_FR, dT_RL, dT_RR | N m | Intervention and saturation |
| Wheel torque limits | N m | Saturation interpretation |
| Controller μ and scenario road μ | dimensionless | Matched/mismatched friction evidence |
| vx_hat, vy_hat, internal r_hat if available | m/s, rad/s | Estimation error |
| Raw/perturbed ax, ay, r and wheel-derived vx | m/s², rad/s, m/s | Noise and measurement-path diagnosis |
| MPC slack and solver exit status | dimensionless / code | Predicted violations and optimization reliability |
| Lateral path error and lane position, if available | m | Maneuver completion and loss-of-path evidence |

The existing MPC returns only Mz. Exposing slack/exit status requires a separately documented instrumentation change; do not claim those diagnostics are already logged. Controller solve time is optional unless reliable execution timing is available; distinguish VEOS timing from physical ECU execution time.

Compute ground-truth sideslip as beta=atan2(vy_true,vx_true). Use true values for stability metrics and estimates for estimation metrics. Front/rear torque reconstruction is an actuator-geometry approximation, not a direct tire-force measurement of achieved moment.

## 8. Analysis windows and quantitative metrics

Define maneuver start/end using scenario events or fixed road stations before scoring. Use the same full planned window for each controller and additionally report per-lane-change metrics. Use vx_true >= 5 m/s as a common analysis eligibility condition for yaw/sideslip statistics; report eligible duration for each run. Report the full startup/speed history separately. Reject no low-speed samples silently.

If speed eligibility or path following differs substantially between controllers, report common-time results and the differing durations rather than presenting mismatched averages as directly equivalent. For a failure, score the available pre-failure interval, label it truncated and report the failure time; do not pad missing samples with zeros.

Let e_r(t)=r_true(t)-r_ref(t), and let W be the stated eligible interval(s), with total duration T. Use time-weighted integration to handle nonuniform timestamps.

| Metric | Definition / reporting |
|---|---|
| Yaw-rate RMSE | sqrt(integral_W e_r² dt / T), rad/s |
| Peak yaw-rate error | max_W abs(e_r), rad/s |
| Peak sideslip | max_W abs(beta_true), degrees |
| Time above threshold | integral_W 1(abs(beta_true)>3°) dt; also report percentage of T |
| Maximum threshold excess | max(0, max_W abs(beta_true)-3°), degrees |
| Brake intervention | integral_W sum_i dT_i dt, N m s; custom increments only |
| Moment allocation discrepancy | RMSE of Mz_requested-Mz_allocated, N m |
| Speed performance | vx(t), achieved maximum and speed error versus prescribed profile |
| Maneuver completion | Completed/planned lane changes; operational pass/fail; first skid-off-road event time, if observed |
| Path performance | Peak/RMS lateral path error and maneuver completion, when logged |
| Estimation RMSE | sqrt(integral_W (v_hat-v_true)² dt/T), separately for vx and vy |
| Estimation bias/peak error | Time mean of signed error and maximum absolute error |
| Optimizer reliability | Number of non-success results / number of MPC calls, if instrumented |

For noisy straight-driving portions, report lateral-estimate standard deviation over a predeclared steady segment separately from dynamic estimation RMSE. Report startup estimation error separately: the saved filter initializes vx from wheel-derived speed and vy/r to zero.

Brake-torque integral is a measure of intervention, not energy. Braking energy requires wheel speed and the appropriate torque/power calculation. Sideslip alone is not a complete measure of stability: inspect yaw rate, path departure, maneuver completion and speed together.

For an improvement percentage use 100*(baseline_metric-MPC_metric)/baseline_metric for lower-is-better quantities. If the baseline is zero or a run is truncated, report absolute values and explain why a percentage is inappropriate.

## 9. Execution procedure

1. Select the immutable baseline model and record its SHA-256. Identify any experiment copy and its modification revision.
2. Load the correct vehicle dataset and scenario; export their settings/versions. Record tool versions and initialization files.
3. Set road and controller μ according to REPRO or matched-friction study. Confirm the reference and moment scale receive the intended value.
4. Confirm driver mode and acceleration/speed limits, including the specified 5 m/s² longitudinal and lateral maxima. Check front torque tag routing and rear output connections. Leave built-in ABS/ESC settings unchanged between variants; their status remains unverified and is not a gate for this plan.
5. Verify controller/reference periods at 0.1 s and estimator/noise/delay periods at their intended values; inspect rate transitions. Successful code generation alone does not confirm intended timing.
6. For OFF, verify all additional custom wheel commands remain zero. For FLAT/MPC, verify equivalent moment authority and reference law. For estimation tests, verify the requested noise placement and seeds.
7. Generate and run the VEOS application from a reset initial state. Use the same ControlDesk acquisition layout for the comparison.
8. Save raw measurements, run metadata and available AURELION video. Note warnings, incomplete maneuvers and unexpected interventions immediately.
9. Check timestamps, units, clipping, missing data and achieved speed before calculating metrics. Retain raw data unchanged.
10. Run one shared analysis procedure for all variants. Save the metric table, plots and any exclusions with reasons.

If one deterministic run can be reproduced exactly from the same reset/configuration, repeated identical runs do not provide independent evidence. Use the prescribed seed repetitions for stochastic studies.

## 10. Acceptance and interpretation

### Data-validity requirements

- Intended model/configuration, scenario, initial conditions and timing are documented.
- Required signals are finite, timestamped and in verified units; missing intervals are disclosed.
- Friction assumptions and custom DYC settings are known. Built-in ABS/ESC status is explicitly recorded as unverified; no conclusion about disabling those functions is made.
- OFF has zero custom DYC commands; active controllers share intended reference/allocation conventions.
- Noise settings and seeds match the selected estimation test.

A configuration or logging defect invalidates the affected comparison and requires a documented rerun. Physical instability with valid configuration remains a valid test outcome.

### Operational stability and maneuver completion

For this project, **operational success means completing every scheduled aggressive lane change without skidding off the two-lane road**, as specified by the author. This is an experiment-specific completion criterion, not a proof of mathematical stability.

For every run, report:

- Completed versus planned lane changes, including the final planned count n.
- Whether the vehicle skidded off the road; if so, the first observed event time and maneuver number.
- Any incomplete maneuver or premature termination, with its reason. Completion without road departure is not established if the run ends before all maneuvers finish.
- The time/road-location evidence from AURELION and available position/lane signals. Crossing the divider during a commanded lane change is not road departure; use the two outer road boundaries. Until road geometry/vehicle footprint data are available, label visually assessed departure as visual assessment rather than an automated geometric test.

Skidding while remaining on the road should be annotated and quantified using sideslip/yaw signals, but it is not by itself a failure of the author's stated road-departure criterion. A 3° sideslip exceedance is reported separately and does not automatically imply road-departure failure. Do not infer successful completion from sideslip alone.

### Engineering evaluation

Do not define success solely as “beta always below 3°,” because this controller uses a soft constraint. Assess reduced peak/exceedance duration together with yaw tracking, path completion, braking effort and speed retention. A controller that limits sideslip mainly by slowing down must have that tradeoff reported.

There are no approved numerical yaw-RMSE, speed-loss or path-error requirements in the supplied material. Report their measured values rather than inventing pass/fail thresholds. Establish any later acceptance limits before the associated validation runs.

For the estimator, assess dynamic error, bias, startup behavior and straight-line jitter. Show both velocity states. Do not infer good estimation only from a visually smooth trace.

## 11. Required result figures

1. **Yaw-rate tracking:** true/reference yaw rate and tracking error for all three controllers, with scenario and actual speed identified.
2. **Lateral response:** true sideslip with ±3° lines; annotate exceedance and maneuver intervals.
3. **Actuation and speed:** requested/reconstructed moment, individual custom brake torques and actual speed; use subplots for readability.
4. **State estimation:** actual/estimated vx and vy, their errors and the measurement-noise configuration; aggregate noisy-run metrics separately.

Use consistent axes/windows within each comparison. Include a compact metric table and clearly mark incomplete runs. Videos illustrate behavior and support the plots; they do not replace logged quantitative evidence.

## 12. Reproducibility and repository records

Place this document at `docs/TEST_PLAN.md` and link it from the root README. Keep implementation assumptions in `docs/BASELINE_AUDIT.md` and measured results in `docs/RESULTS.md`.

Each run must record:

- Run ID, date, test-plan revision and repository commit/configuration identifier.
- Model filename and SHA-256; controller/KF tuning and instrumentation revision.
- MATLAB/dSPACE versions, simulation base step, controller/KF/delay periods.
- Vehicle/tire dataset and scenario export/version.
- Road μ, controller μ, driver limits and initial conditions; built-in ABS/ESC status may be recorded as unverified for this revision.
- Noise generation method, seeds, units and sample periods.
- Raw log filename, analysis window, outcome and deviations.

Suggested result organization: `results/<test_id>/<run_id>/` containing metadata, raw-log reference, metric CSV, plots and optional video reference. Preserve raw logs. Publish project-owned controller/analysis code and documentation; reference proprietary software/datasets by version rather than assuming they can be redistributed.

## 13. Changes and unresolved items

| Revision | Change |
|---|---|
| 0.1 | Initial plan derived from supplied presentation, models and baseline audit. Controlled-noise settings and matched-friction tests are proposed configurations, not descriptions of completed runs. |
| 0.2 | Author confirmed Test C road μ = 0.5, a two-lane road, 5 m/s² driver acceleration maxima, lane-change initiations at 10 s and every 3 s thereafter while feasible, and maneuver completion without skidding off the road as the operational success criterion. ABS/ESC investigation deferred; provisional scenario names assigned. |

Finalize the pending table in Section 2 before declaring the execution configuration frozen. Update this plan if the experiment design changes and retain the reason alongside the corresponding results.
