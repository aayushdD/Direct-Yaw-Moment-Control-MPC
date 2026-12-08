# VD_project — implementation baseline v1.0.0

Snapshot: 8 December 2026. Scope: four supplied SLX files, inspected as ZIP/XML archives. This is an **as-received implementation freeze**, with source hashes, extracted code, configuration and connection evidence. The models have not been changed. MATLAB compilation, VEOS generation and simulation were not executed here. This snapshot is not an execution-validated release.

## 1. Model identification

| Model | Actual implementation | Controller state feedback |
|---|---|---|
| `asm_tr_1_hw5_flatness_external_ref7_front_brake.slx` | Flatness-based DYC with external yaw-rate reference | Plant lateral velocity and yaw rate |
| `asm_tr_1_hw5_MPC_external_ref7_front_brake.slx` | Constrained linear, speed-scheduled MPC | Plant lateral velocity and yaw rate |
| `asm_tr_1_hw5_no_dyc_ref7_front_brake.slx` | MPC remains in the file; `DYC Controller1/Gain1` is zero before allocation | Controller computes, but additional DYC moment is disabled |
| `why_not_compile_estimators_4.slx` | MPC with scalar longitudinal KF and lateral KF | Estimated longitudinal/lateral speed; noisy measured yaw rate |

“No DYC” means the additional custom DYC moment is disabled. It does not establish whether every built-in ASM braking/driver stability intervention is disabled. Record those scenario settings before comparison.

Source hashes are in `SHA256SUMS.txt`. `models/` preserves the four original filenames and byte contents. `chart_manifest.json` maps extracted MATLAB code to its block path. Extracted code is for review; the SLX files remain authoritative.

## 2. Common vehicle model and interfaces

Controller states are x = [v_y, r]^T, with r = yaw rate, input external yaw moment M_z and measured steering delta_f. The continuous model is

    xdot = A(v_x) x + [0; 1/Iz] M_z + [Caf/m; Caf*lf/Iz] delta_f

    A11 = -(Caf+Car)/(m*vx)
    A12 = (Car*lr-Caf*lf)/(m*vx) - vx
    A21 = (Car*lr-Caf*lf)/(Iz*vx)
    A22 = -(Caf*lf^2+Car*lr^2)/(Iz*vx)

Caf and Car are axle cornering stiffnesses [N/rad], m [kg], Iz [kg m²], lengths [m], velocities [m/s], angles [rad], yaw rate [rad/s] and moments/torques [N m]. The linear tire model is a controller approximation; ASM supplies the higher-fidelity plant.

Steering uses selected left/right wheel angle components averaged with gain 0.5. Lateral velocity and yaw rate come from selected components of the vehicle-body velocity and angular-rate vectors. Sideslip logging computes atan2(v_y,v_x)*180/pi from plant signals, including in the estimator model; that scope is ground truth, not estimated sideslip.

Mass, Iz and lf are global tags originating in ASM's vehicle mass/additional-load subsystem. Wheelbase and half-track originate in rear-suspension geometry; Caf/Car and rear wheel radii come through `VehicleDynamics/Interface_Out`. Controller lr is constructed from absolute wheelbase minus absolute lf; allocator track is twice `half_tr`. Wheel torque limits come from ASM brake signals. Their numerical runtime values are not established by this static snapshot: capture the loaded vehicle dataset and evaluated parameters with each run.

## 3. MPC settings and meaning

| Setting | Frozen value | Meaning |
|---|---:|---|
| Controller period | 0.1 s | Explicit discrete chart setting agrees with code |
| Prediction steps | 15 | 1.5 s nominal horizon |
| Q | 50 | Squared yaw-rate tracking error, in (rad/s)² |
| Qb | 1000 | Squared normalized lateral velocity; zero is its target |
| R | 0.5 | Squared normalized input increments |
| lambda | 10,000,000 | Squared nonnegative sideslip slack |
| betaMax | 3 degrees | Soft predicted sideslip threshold |
| Input bounds | -1 to +1 | Normalized yaw moment |
| Increment bound | +/-0.25 per update | Normalized moment slew |
| Preview decay | 0 | Steering/reference held constant over horizon |
| Solver | quadprog, active-set | 30 decision variables: 15 inputs + 15 slacks |

The code uses u = M_z/MzMax, b = v_y/[v_x tan(betaMax)]. With positive frozen speed, |b| <= 1 corresponds to |atan2(v_y,v_x)| <= betaMax. b is a normalized lateral-velocity quantity, not exactly beta/betaMax.

For j=1,...,15, the cost is

    J = sum[50*(r_j-r_ref)^2 + 1000*b_j^2
            + 0.5*(u_j-u_(j-1))^2 + 10^7*s_j^2]

subject to the exact zero-order-hold discretized bicycle dynamics, -1 <= u_j <= 1, |u_j-u_(j-1)| <= 0.25, |b_j| <= 1+s_j, and s_j >= 0. The previously applied normalized command is u_0. There is no terminal cost/set and no explicit absolute-input penalty. Soft constraints do not guarantee true plant sideslip remains under 3 degrees.

At each update, coefficients are frozen at the supplied speed and discretized using the augmented matrix exponential. This is a linear QP at each update, with speed scheduling; it is not nonlinear MPC or robust MPC. Only the first optimized input is applied.

The moment scale is

    Fz_rw = m*9.81*lf/[2*(lf+lr)]
    MzMax = 0.3*mu*Fz_rw*1.6/2

The 0.3 factor is a heuristic braking-grip allowance, not a combined-slip constraint or proof of available tire authority. Controller track is hard-coded to 1.6 m while allocation uses ASM track. Check their agreement. Normalization changes with mu/load parameters; normalized input increments are not a fixed physical moment-rate bound when MzMax changes.

The weights encode strong suppression of lateral motion and slack, smoother commands and yaw tracking. Their numbers are tuning choices, not theoretical optima. Because yaw error and normalized lateral velocity have different scaling, numerical weight ratios alone do not measure the relative physical priorities. A tuning study is needed to justify this choice quantitatively.

The solver result is used without checking exit status. The input validity guard excludes mu in the MPC. These are documented limitations; no new fallback behavior has been inserted.

## 4. Flatness-based baseline

Ts=0.1 s, K0=16, K1=8. An internal lateral-velocity reference is generated from the prescribed yaw reference and steering through the bicycle model. The error e=v_y-v_y_ref obeys the intended second-order dynamics e_ddot+8*e_dot+16*e=0 under exact modeling and unsaturated actuation. The controller reconstructs required yaw acceleration/moment, using the model and a finite difference of the desired yaw rate. It does not merely set v_y_ref=0.

It shares the MPC's static moment limit and applies +/-0.25*MzMax physical moment change per update. It disables control below 5 m/s and near |A12|<0.5. MPC also disables below 5 m/s. Flatness and MPC guards differ; physical versus normalized stored previous moments also differ when MzMax varies.

## 5. Reference and brake allocation

All four files contain `Yaw Rate Reference/Nominal mu = 0.5`. This is the controller/reference friction value, not proof of the ModelDesk road coefficient. A run on road mu=0.3 with controller mu=0.5 is a mismatch experiment, not a matched-friction test.

Reference construction:

    L=lf+lr
    Kus=m/L²*(lr/Caf-lf/Car)
    r_raw=vx*delta_f/[L*(1+Kus*vx²)]
    r_target=clip(r_raw, +/-0.9*mu*9.81/vx)
    r_ref[k]=exp(-0.1/0.15)*r_ref[k-1]
             +(1-exp(-0.1/0.15))*r_target[k]

The reference chart has an explicit 0.1 s period. Its validity guard resets the filter below 5 m/s and on invalid parameters.

The allocator shares braking across front and rear according to

    e=r-r_ref; w=r/max(|r|,0.05)
    alpha=clip(0.5+0.5*w*e/0.05,0,1)

alpha is the front share. Positive requested moment brakes left wheels; negative brakes right wheels. Each active wheel receives 2*R*|M_z|/track times its front/rear share, then is individually limited by its brake-torque limit. The same rear-side radius is used for front and rear wheels; one track value is used for both axles. Front commands are routed by global `dT_FL`/`dT_FR` tags into ASM's `BRAKE_DISC`; rear commands use subsystem output ports. Front outputs are therefore connected through tags, even though they are not exposed as subsystem output ports.

## 6. Estimation snapshot

This model implements a scalar KF for vx plus a speed-scheduled linear KF for [vy,r], not an EKF. The code assumes Ts=0.01 s. The KF chart contains no explicit `updateMethod`/`sampleTime` override in its saved XML, and its external moment Unit Delay has SampleTime=-1. The two upstream noise sources specify 0.01 s. Verify the effective compiled periods/rate transitions in MATLAB before declaring timing validated.

Longitudinal prediction: vx_p=vx_hat+Ts*(ax_meas+vy_hat*r_meas). Initial variance=1; Qx=(0.2*Ts)²=4e-6; Rx=0.2²=0.04. Scalar gain Kx=Px_p/(Px_p+Rx). This is a split estimator using the lateral estimate in longitudinal prediction; cross-covariances between the two filters are omitted.

Lateral prediction uses the exact discretization of the bicycle model at max(vx_hat,1 m/s), previous steering and the externally delayed allocated moment. Measurement y=[r_meas;ay_meas], C=[0,1;A11,A12+vx], D=[0;Caf/m]. Prediction/correction are

    x_p=Ad*x_hat+Bd*[Mz_delayed;delta_previous]
    P_p=Ad*P*Ad'+Q
    innovation=y-(C*x_p+D*delta_current)
    K=P_p*C'/(C*P_p*C'+R)
    x_hat=x_p+K*innovation
    P=(I-K*C)*P_p

Initial x_hat=[0;0], P=diag(1,0.01).

| Covariance | Value | Interpretation |
|---|---|---|
| Q lateral | diag(1.6e-5,2.25e-6) | Per-step state prediction uncertainty |
| R lateral | diag(4e-6,0.0025) | Assumed gyro and lateral-acceleration measurement variance |
| R speed | 0.04 | Assumed wheel-speed-derived velocity variance |

These are assumed statistical covariances, not MPC performance weights. Larger R reduces reliance on that measurement; larger Q increases correction relative to prediction. Their physical accuracy and independence assumptions need validation. The Q values scale as Ts² in this implementation; do not interpret them as continuous-time white-noise spectral densities without a separate derivation.

The estimator moment path is verified: allocated and limited wheel torques -> `MATLAB Function3` -> Unit Delay -> KF input 6. The reconstruction is

    Mz_alloc=track/2*((dT_FL+dT_RL)/R_RL-(dT_FR+dT_RR)/R_RR)

The KF has no second internal moment-history variable. This reconstructed moment is a torque-based approximation; tire saturation, ABS modulation, wheel dynamics, front steering geometry and load changes can make actual vehicle yaw moment differ.

## 7. Noise differences that must be disclosed

| Injection in estimator model | Saved value | Consequence |
|---|---|---|
| Same Random Number block added to ax and ay | variance 0.05; period 0.01 s | Std 0.2236 m/s²; perfectly shared added component, not independent accelerometer noise |
| Noise added to yaw measurement | variance 0.000004; period 0.01 s | Std 0.002 rad/s, consistent with gyro R entry |
| Inside MPC, after receiving estimated vx | std 0.10 m/s | Additional noise after KF output |
| Inside MPC, after receiving estimated vy | std 0.05 m/s | Additional noise after KF output |
| Inside reference function | vx std 0.10 m/s | Reference receives its own additional noise |

The KF assumes ay variance 0.0025, but the injected ay noise alone has variance 0.05: a factor of 20 larger. The filter therefore assumes a more accurate accelerometer than this experiment supplies. This can contribute to jitter, but does not alone prove the cause of a measured result. Speed measurement is mean wheel angular speed multiplied by mean dynamic radius, with no explicit additive noise in that path; wheel slip remains a measurement error source. The average-product approximation is not generally the same as averaging individual wheel linear speeds.

The three direct-state models contain none of those DYC-script `randn` calls. Keep these variants separate in reported comparisons. If the intended study is sensor noise followed by filtering, move/remove post-estimation injections in a subsequent, separately versioned change after choosing the experiment definition. They are preserved here because the files do not establish which injections were intentional.

## 8. Decisions and release gates

| Decision/status | Reason/evidence |
|---|---|
| Freeze originals unchanged | Preserve the implementation associated with existing plots/videos |
| Label state-feedback and estimator experiments separately | Different feedback and noise paths |
| Keep embedded tuning as authority | A documentary config must not silently change chart constants |
| Record controller mu and road mu separately | Saved nominal value is 0.5 in all models |
| Leave runtime vehicle numbers unresolved | They depend on the loaded ASM dataset and execution environment |
| Do not claim compilation or stability proof | Only static file inspection performed |

Before new comparative runs: (1) record MATLAB/dSPACE/vehicle/scenario versions and actual parameter values; (2) compile and verify KF, delay and controller periods; (3) decide matched versus mismatched mu; (4) define independent sensor-noise sources, seeds and whether post-filter noise is intentional; (5) confirm ASM built-in stability/ABS settings; (6) log requested/reconstructed moment, all wheel commands, true/estimated velocities, yaw reference/actual yaw, sideslip and solver status where available. Use the run metadata template. Export ModelDesk scenario/dataset, required initialization files, ControlDesk layout and logs alongside the baseline; SLX files alone do not make the execution reproducible.

Step 1 is complete as a traceable source/configuration freeze. Runtime acceptance and quantitative performance comparisons remain separate work.
