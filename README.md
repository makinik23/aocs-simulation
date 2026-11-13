# AOCS Simulator
Attitude and Orbit Control System simulation environment in MATLAB/Simulink. It ties
together flight dynamics simulation and GNC algorithms for a 3U CubeSat.

## Flight dynamics

- High precision orbit propagator:
    - EGM2008 gravity model.
    - IGRF14 magnetic field model.
    - Sun and Moon third-body gravity.
    - Aerodynamic drag based on DTM2020 and Sentman free-molecular flow.
    - Lumped constant-area SRP with Earth-Moon dual-cone eclipse shadowing.
- Attitude dynamics:
    - Euler's equation of motion with external torques and quaternion kinematic equation.
    External torques include gravity gradient, residual magnetic moment, SRP
    and aerodynamics.
- Configuration scenarios for repeatable mission cases and disturbance studies.

## Sensors and GNC

- Gyroscope, magnetometer, coarse Sun sensors and GNSS produce typed measurements.
  Drivers retain the latest received report and acquisition status for each sensor.
- An onboard SGP4 propagator, independent of GNSS, supplies orbit information for
  Sun and magnetic reference vectors.
- TRIAD initializes attitude from those references and sensor observations.
  A six-state MEKF then estimates attitude and gyroscope bias using gyro prediction
  and gated magnetic/Sun-vector updates. GNSS navigation filtering is future work.

The atomic `Sensors` subsystem schedules due sensor acquisitions and their
synchronous driver-buffer writes before emitting `GncTick` to GNC. Its GNC
initiator runs after the sensor units in the same atomic scheduling context;
each sensor and GNC retain their configured sample periods. The existing GNC
sequence then reads reports and runs navigation, reference generation, TRIAD,
MEKF, guidance and control. Receipt timestamps and MEKF time tolerances are
preserved.


## Run

Requires MATLAB R2025a, Simulink, Aerospace Blockset, Aerospace Toolbox and DSP
System Toolbox. Open the MATLAB Project or run from the repository root:

```matlab
bootstrapAocs("core")
run_aocs_tests("core")
```

For the complete plant, configure a supported C MEX compiler and GNU Fortran:

```matlab
bootstrapAocs("full")
[out, config, runDirectory] = run_aocs_simulation;
plot_attitude_results
plot_attitude_estimation_results
plot_orbit_environment_results
```

Scenario example:

```matlab
run_aocs_simulation("config/scenarios/no_disturbance_torques.json")
```

Closed-loop nadir acquisition from a 90-degree LVLH attitude error:

```matlab
setupAocsPaths;
[out, config, runDirectory, report] = run_nadir_pointing_demo;
```

This plots true/estimated reference tracking, rate error, applied torque and
control availability. See [nadir pointing](docs/nadir_pointing.md) for the
controller blocks, gains, assumptions and replay commands.

Profile the same demo without editing the model or changing solver tolerances:

```matlab
[profile, folder] = profile_nadir_pointing_demo(StopTime_s=120);
solverprofiler.exploreResult(profile.SolverSessionFile);
```

The script records uninstrumented first/warm timings, a Simulink Profiler
HTML/MAT report and block-cost CSV files, plus a native Solver Profiler session.
Artifacts are saved under `results/profiling/`. The solver profiler uses an
identical model snapshot in a separate MATLAB process. The series stops if
the original is saved externally during measurement. See `summary.md` and
`report.json` in the returned folder; profiler runtimes include monitoring
overhead and should not be used as baseline execution times.

Generated files and reports remain local in `build/`, `results/` and
`test-results/`. See [getting started](docs/getting_started.md) for native
dependencies, platform support and troubleshooting.

## Configuration

The main config is `config/AocsSimulationConfig.json`, composed from:

```text
config/simulation.json
config/spacecraft_geometry.json
config/orbit_environment.json
config/dynamics.json
config/reaction_wheels.json
config/sensors.json
config/gnc.json
```

Scenarios in `config/scenarios/` override only what changes between experiments.

`loadAocsSimulationConfig()` loads validated reaction-wheel parameters into
`AOCS.Actuators.ReactionWheels`. `Wheels` retains the JSON order (RW1: +Z,
RW2: +X, RW3: +Y); mounting vectors are returned as body-frame columns.
Each wheel contains `Mounting`, `Rotor`, `Drive`, `Limits`, and `Friction`.
Scenario overrides replace the whole `wheels` array, preserving its new order.
The loader rejects invalid axes, duplicate IDs, nonphysical parameters, and
initial speeds outside the limits. The ideal rotor model below consumes the
spin inertias, initial speeds, enable flags, and command sample periods.

Each rotor-stator friction model combines a smooth Coulomb-Stribeck term with
viscous drag. `regularization_speed_rad_s` sets the strictly positive numerical
speed scale that smooths the friction sign near zero rotor speed; it is not a
physical static holding-torque model. The current friction coefficients and
speed scales are illustrative engineering assumptions, not measured CubeWheel
characteristics. Friction acts on the rotor independently of drive enable:
disabling the drive removes motor torque but does not remove passive drag.

The numeric payload is `AOCS.ReactionWheelsConfig`. `setupAocsSimulation()`
publishes it as `AOCS_ReactionWheelsConfig`, a `Simulink.Parameter` of type
`ReactionWheelsConfigBus`, with three `ReactionWheelConfigBus` entries in
`Wheels`. Flags use `boolean`, the friction model identifier uses `uint8`
(`1` = Coulomb-Stribeck), and physical quantities use `double` in SI units.
This fixed-size Simulink interface requires exactly three wheel entries;
the MATLAB loader continues to accept other wheel counts.

`createAocsBuses()` also registers `ReactionWheelCommandBus`,
`ReactionWheelsCommandBus` and `ReactionWheelsStateBus`. The command group
contains `Wheel_Z`, `Wheel_X` and `Wheel_Y`, each a scalar
`ReactionWheelCommandBus` with `motor_torque_cmd_Nm` (`double`, N·m) and
`drive_enabled` (`boolean`). The state has the same three top-level wheel
slots, each a scalar `ReactionWheelStateBus` with
`speed_rad_s`, `motor_torque_Nm`, `friction_torque_Nm`, `net_rotor_torque_Nm`
(`double`) and `drive_enabled`, `torque_limited` (`boolean`). The state also
has `speed_limited` and `speed_limit_infeasible` (3-by-1 boolean vectors).
Names refer to the default mounting; their slots and flag vectors retain configured order
(default RW1/RW2/RW3 = Z/X/Y). For example, wheel speed is available at
`State.Wheel_Z.speed_rad_s`. The internal `Wheels` physical-state group is an
inferred virtual bus; the external state exposes each wheel directly alongside
the two coupled-governor flags. The coupling
reads only the required fields locally and forms numerical vectors without
mixing continuous physical states with discrete drive flags. Existing vector
log names remain.
State values represent physical simulation truth, not measured telemetry.
The coupled physical implementation of these interfaces is described below.

### ReactionWheels model

`models/aocs_plant.slx` routes the body-torque request from
`GNC/Attitude Control` to the adjacent `GNC/ControlAllocation` subsystem.
Allocation executes immediately after attitude control on the same GNC tick,
using nominal mounting axes known to the flight software. It produces
`ActuatorCommandBus`, whose `ReactionWheels` field is a
`ReactionWheelsCommandBus`. `Actuators` selects that field and passes it to
`Actuators/ReactionWheels`. Additional actuator families can later receive
their own typed fields and allocation branches, for example magnetic dipole
commands for magnetorquers; actuator selection and mode arbitration are not
implemented yet. Physical mounting errors and drive limits remain in the plant.
The wheel
subsystem supplies one actual body-frame torque to the original Aerospace
Blockset 6DOF attitude plant through `Flight Dynamics.ControlTorque_B_Nm`.
The existing `PlantStateBus` feeds `AttitudeState.omega_b` and
`Environment.M_dist_B_Nm` back to the wheels; the configured constant
external torque also enters their coupling calculation. The wheel-state output is for logging
and diagnostics, not an input to Flight Dynamics.

`I_B` is the **total locked inertia** about the system COM, including wheel
axial/transverse inertias and their offsets. It must not be increased by
wheel inertia again. For balanced axisymmetric rotors with body-frame axis
matrix `A`, axial inertia matrix `D`, body rate `omega_B` and relative rotor
speeds `Omega`, the wheel subsystem solves the coupled equations at each
continuous step:

```text
u = actual_motor_torque - friction_torque
H_B = I_B * omega_B + A * D * Omega
J_eff = I_B - A * D * A'
g = M_external_B - cross(omega_B, H_B)
alpha_B = J_eff \ (g - A*u)
dOmega = D \ u - A' * alpha_B
M_RW_eq = -A * D * dOmega - cross(omega_B, A * D * Omega)
```

`M_external_B` includes the configured constant torque and environmental
disturbance. The native 6DOF plant integrates body rate and quaternion using
its original locked `I_B` and the sum `M_external_B + M_RW_eq` exactly once.
The rotor and motor states remain in `ReactionWheels`; no wheel state or
replacement attitude integrator is introduced into Flight Dynamics. Positive
motor torque accelerates a rotor and produces the opposite body reaction.

Each wheel samples its command and enable at its configured period, applies
calibration and amplitude limits, and integrates a continuous first-order
motor torque. A disabled drive has zero torque reference; its rotor and
inertia remain physical states. The local momentum governor uses the
coupled rotor derivative and motor time constants to limit commanded torque
near configured speed bounds. Its prediction freezes changing gyroscopic
and external terms, so `speed_limit_infeasible` reports a failed local
certificate rather than a claim that recovery is impossible. No rotor speed
or actual motor torque is clipped or reset. Transport delay is not active at
this stage.

Continuous logs include wheel speed, rotor torque, torque reference,
`speed_limit_infeasible`, total body-plus-wheel angular momentum and total
rotational energy. In the absence of external torque, internal wheel actuation
preserves total inertial angular momentum while motor work may change energy.
Current tests cover JSON loading and configuration bus compatibility; a
persistent Simulink Test harness is planned.

## DTM2020 Setup

`bootstrapAocs("full")` obtains the pinned DTM2020 source when needed and builds
the native library locally. It does not overwrite an existing modified checkout.
See [getting started](docs/getting_started.md) for compiler setup and the explicit
Apple-silicon Command Line Tools fallback.

## Tests

The core suite covers sensor and driver contracts, onboard references, TRIAD,
MEKF propagation and correction, seeded Monte Carlo trials, and infrastructure.
The full suite also includes plant and environment checks:

```matlab
run_aocs_tests("core")
run_aocs_tests("full")
```

External validation uses Sentinel-1A precise orbit products for ECI/ECEF
transformations, Swarm A magnetic-field data and optional Planet Dove 3U
**predicted** OEM states for orbit propagation. Longer Planet Dove arcs require
explicit opt-in. Missing optional cases are skipped, not passed.

Validation data and harnesses live in `validation/` and `tests/harnesses/`.
More detail:
[frame transformations](docs/transformations.md),
[Sun, eclipse and SRP modeling](docs/sun_environment_modeling.md),
[atmosphere modeling](docs/atmosphere_modeling.md) and
[sensor modeling](docs/sensors.md).
