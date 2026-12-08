# Vehicle Lateral Stability Control Using MPC

Direct yaw control through differential braking, implemented in MATLAB/Simulink and evaluated using the dSPACE ASM vehicle model.

This project compares model predictive control (MPC), flatness-based control and operation without the custom DYC controller. It also investigates longitudinal and lateral velocity estimation using Kalman filtering.

## Objective

During demanding maneuvers, tracking a desired yaw rate alone may not adequately limit vehicle sideslip. This project investigates whether an MPC controller can balance yaw-rate tracking, lateral-motion suppression and braking limits to improve lateral stability.

The controller generates an additional yaw moment. A brake allocator converts this command into individual front and rear wheel braking torques.

## Simulation Environment

| Tool | Purpose |
|---|---|
| MATLAB/Simulink | Controller, estimator and brake-allocation implementation |
| ASM Vehicle Dynamics | High-fidelity vehicle plant |
| ModelDesk | Vehicle and driving-scenario configuration |
| VEOS | Software-in-the-loop execution |
| ControlDesk | Signal monitoring and measurement logging |
| AURELION | Simulation visualization |

The controller uses a simplified bicycle model, while ASM provides the higher-fidelity plant used for evaluation.

## Controllers

### Model Predictive Control

The MPC uses the states

$$
x=\begin{bmatrix}v_y & r\end{bmatrix}^{T},
$$

where \(v_y\) is lateral velocity and \(r\) is yaw rate. Its control input is the additional yaw moment \(M_z\).

The bicycle model is discretized using a matrix exponential. At each update, the controller solves a quadratic program and applies the first optimized command.

The objective penalizes:

- Yaw-rate tracking error.
- Normalized lateral velocity.
- Changes in normalized yaw moment.
- Violation of the soft sideslip constraint.

| Parameter | Value |
|---|---:|
| Controller sample time | 0.1 s |
| Prediction horizon | 15 steps / 1.5 s |
| Yaw-rate error weight | 50 |
| Normalized lateral-velocity weight | 1000 |
| Input-increment weight | 0.5 |
| Slack weight | 10,000,000 |
| Soft sideslip threshold | 3° |
| Normalized input bounds | −1 to 1 |
| Normalized input-increment bounds | ±0.25 per update |
| Optimization solver | `quadprog`, active-set |

The model coefficients are updated using the supplied longitudinal speed and held fixed during each optimization. This is a speed-scheduled linear MPC.

The sideslip constraint is soft: it penalizes predicted violations but does not guarantee that the actual vehicle remains within the threshold.

### Flatness-Based DYC

The flatness-based controller uses the bicycle-model dynamics to track the same external yaw-rate reference.

It generates a compatible lateral-velocity reference and reconstructs the yaw moment required to obtain the desired tracking-error dynamics. Moment saturation and rate limiting are applied before brake allocation.

### No-DYC Baseline

The no-DYC variant sets the additional custom yaw-moment command to zero before allocation. It provides a baseline for assessing the effect of the custom stability controller.

This does not automatically imply that all built-in ASM braking or stability functions are disabled; those settings must be documented for each experiment.

## Desired Yaw Rate

A separate reference generator computes the desired yaw rate using the steady-state bicycle model. The reference is limited using the assumed friction coefficient and passed through a first-order filter.

Keeping the reference outside the controller allows direct comparison of desired and actual yaw rate.

The supplied model snapshots use a nominal controller friction coefficient of **0.5**. The ModelDesk road friction coefficient is a separate experiment setting and must be recorded independently.

## Differential-Braking Allocation

The requested yaw moment is distributed between the front and rear axles according to the yaw-rate tracking error.

The allocator:

1. Determines a front/rear braking share.
2. Selects the left or right wheels according to the requested moment direction.
3. Converts yaw moment into wheel braking torques.
4. Limits each command using its wheel brake-torque limit.

The implementation approximates front-wheel radii using the corresponding rear-wheel radii and uses a common track width for both axles.

## State Estimation

The estimation variant replaces direct longitudinal and lateral velocity feedback with estimates from:

- A scalar Kalman filter for longitudinal velocity.
- A speed-scheduled linear Kalman filter for lateral velocity and yaw rate.

Estimator inputs include longitudinal and lateral acceleration, measured yaw rate, wheel-speed-derived longitudinal velocity, steering angle and a delayed reconstruction of the allocated yaw moment.

The estimator code assumes a sample time of **0.01 s**. Its effective execution period must be checked in the configured Simulink/dSPACE environment.

Ground-truth ASM velocities remain available for evaluating estimation error.

## Evaluation Scenarios

The project evaluation covers the following operating conditions:

| Study | Road friction coefficient | Speed condition |
|---|---:|---|
| Controller comparison | 0.3 | Acceleration from 0 to 60 mph |
| Controller comparison | 0.3 | Acceleration from 60 to 93 mph |
| Controller comparison | 0.4 | Maintaining 125 mph |
| State-estimation study | 0.4 | Acceleration from 0 to 60 mph with measurement noise |

For controller comparisons, the vehicle dataset, road, driver settings and initial conditions should be held consistent. Any controller–road friction mismatch should be identified explicitly.

Quantitative comparisons should report yaw-rate tracking error, peak sideslip, time above the selected sideslip threshold, braking effort and vehicle speed. Estimator evaluation should additionally report velocity-estimation errors.

## Model Files

| File | Description |
|---|---|
| `asm_tr_1_hw5_MPC_external_ref7_front_brake.slx` | MPC with direct state feedback |
| `asm_tr_1_hw5_flatness_external_ref7_front_brake.slx` | Flatness-based DYC |
| `asm_tr_1_hw5_no_dyc_ref7_front_brake.slx` | Custom DYC disabled |
| `why_not_compile_estimators_4.slx` | MPC with velocity estimation and noise injection |

## Running the Project

1. Configure MATLAB/Simulink with the required dSPACE ASM and VEOS installation.
2. Load the corresponding ASM vehicle dataset and model initialization files.
3. Load the ModelDesk scenario and confirm road friction, speed profile and driver limits.
4. Open the desired Simulink model.
5. Verify sample times, signal units, controller friction assumptions and noise settings.
6. Generate and execute the VEOS application.
7. Record signals using ControlDesk and inspect the maneuver in AURELION.
8. Export measurement data for quantitative comparison.

The SLX files alone do not provide a complete reproducible simulation. Execution also requires the corresponding vehicle dataset, scenario, initialization dependencies and compatible software installation.

## Current Status and Limitations

The four supplied models have been preserved as an as-received baseline, with extracted controller code, configuration records and file hashes.

The static audit identified several items requiring attention:

- Additional noise is injected inside MPC and the reference generator in the estimator variant, after velocity estimation.
- The same added accelerometer-noise signal is shared between longitudinal and lateral acceleration.
- Injected lateral-acceleration noise variance differs from the KF measurement covariance.
- Effective estimator and delay execution periods require verification.
- Allocated-torque-based yaw moment is an approximation of the moment actually achieved at the tires.
- The linear prediction model does not explicitly represent nonlinear tire saturation or combined-slip dynamics.

These limitations should be considered when interpreting results. The baseline audit did not execute MATLAB compilation, VEOS generation or simulation.

Quantitative results and demonstration media will be added alongside the corresponding measurement data and experiment configurations.

## Documentation

See [the implementation baseline audit](docs/BASELINE_AUDIT.md) for controller equations, configuration details, estimator covariances, signal connections and identified limitations.

## Author

**Aayush Dulal**  
Vehicle Dynamics and Control Project
