# Reaction wheels

`tests/harnesses/ReactionWheelsHarness.slx` is a persistent external Simulink
Test harness registered on `aocs_plant/Actuators/ReactionWheels`. It is saved in
the repository, like `AerodynamicsSinglePlateHarness.slx`. Opening it synchronizes
the component from its owner (`SyncOnOpen`); closing it does not push edits back
to the plant. The tests do not create or delete harnesses.

From the repository root in MATLAB:

```matlab
setupAocsPaths([], true);
AOCS = setupAocsSimulation();
open_system(AOCS.Model.File);
sltest.harness.open('aocs_plant/Actuators/ReactionWheels', 'ReactionWheelsHarness');
```

Run the physical tests with:

```matlab
results = runtests('tests/actuators/ReactionWheelsHarnessTest.m');
assertSuccess(results);
```

They are also included in `run_aocs_tests("core")` and `run_aocs_tests("full")`.
MATLAB, Simulink and Simulink Test are required. Simulation of the saved harness
does not require the Agentic Toolkit or a model-builder script.

## Interfaces and body fixture

The three numeric input ports accept:

1. `TorqueCommand_ZXY_Nm`: three scalar rotor motor commands [N m], in
   configuration order **Z, X, Y**, positive along each actual wheel axis.
2. `DriveEnabled_ZXY`: three logical drive permissions, in the same order.
3. `ExternalTorque_B_Nm`: external disturbance torque in body **X, Y, Z** [N m].

The body fixture integrates the independent Euler equation

```text
omegaDot = I_B \ (ExternalTorque_B_Nm + AOCS_Config.M_ext_B
                  + BodyTorque_B_Nm - cross(omega, I_B*omega)).
```

`I_B = AOCS_Config.I_B` includes the locked rotors. `RW_HarnessOmega0`, stored in
the harness model workspace, is the initial body rate [rad/s]. The fixture sends
body rate, elapsed time and the external disturbance back to the RW `PlantState`
input. The remaining plant fields are zero placeholders, unused by RW; this
fixture does not propagate orbit or attitude quaternion.

Root outputs expose effective body torque, encoder measurements and body rate.
The full mixed-rate physical state is logged as `logsout.get('rw_state').Values`,
retaining each leaf's own timestamps. The function-call telemetry tick is
terminated because this harness does not include an actuator driver.

The default GUI run has zero input commands. Tests supply input Datasets and
configuration overrides through `Simulink.SimulationInput`. They do not change
production configuration, controller gains, main-model solver settings or GNC
layout. The harness has its own finite stop time and numerical solver settings.

## Verification scope

The tests cover each axis against an analytic first-order motor response;
distinct simultaneous commands; actual mounting errors; total angular momentum,
rotor impulse and mechanical work/energy balances; passive friction; both torque
limits and their flags; a feasible speed-governor/braking/reversal case; an
initially infeasible envelope; disabled-drive torque decay; and encoder sampling.

The independent offline checks reconstruct mounting rotations with `expm` and use

```text
H_B = I_B*omega + A*D*Omega
E = 0.5*omega'*I_B*omega + omega'*A*D*Omega + 0.5*Omega'*D*Omega
Hdot_B + cross(omega,H_B) = M_ext
D*(OmegaDot + A'*omegaDot) = motorTorque - frictionTorque
Edot = omega'*M_ext + Omega'*(motorTorque - frictionTorque).
```

`Omega` is rotor/stator relative speed, `A` maps configuration slots to body
coordinates, and `D` contains rotor spin inertias. The energy cross term is
required because `I_B` already includes the locked rotors. Numerical tolerances
are verification budgets, not pointing requirements.

Tests use `ode45`, relative tolerance `1e-8`, absolute tolerance `1e-10` and
maximum step 0.25 ms. Refinement of the driven coupled case from 1 ms through
0.5 ms to 0.25 ms reduced the trapezoidal energy-balance residual from
`1.07e-7 J` through `2.65e-8 J` to `6.63e-9 J`. The speed-boundary scenario
showed approximately `1e-10 rad/s` roundoff beyond the nominal boundary at all
three steps, which triggers the governor's strict infeasibility diagnostic.
The test allows `1e-7 rad/s` numerical boundary error and requires a clear
diagnostic away from that boundary layer. It also tests an initial violation
of `1 rad/s`, which must assert infeasibility.

**Known implementation gap:** `command_delay_s` is present in the configuration
but is not consumed by the current RW signal path. The plant has sampled
commands and first-order motor dynamics, with no implemented transport delay.
The analytic tests verify that current behavior; they do not claim to validate
the configured delay. Adding delay to the physical plant is a separate change.

This verifies the current deterministic, fixed-axis, balanced-rotor plant. It
does not validate hardware friction parameters, vibration/imbalance, flexible
mounts, PI performance, driver communication or closed-loop nadir pointing. The
speed governor supplies a local nominal envelope; its infeasibility flag is
checked separately, rather than claiming an unconditional hard speed bound.
