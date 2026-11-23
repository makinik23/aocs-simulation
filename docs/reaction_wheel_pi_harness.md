# Reaction-wheel torque PI harness

`tests/harnesses/ReactionWheelTorquePiHarness.slx` is a persistent Simulink
Test harness owned by `GNC/ControlAllocation/PI Torque Compensation`.
It synchronizes the component from the plant on opening, without pushing
test changes back on closing.

The loop contains the production three-wheel PI subsystem, a reference to the
shared `models/reaction_wheels.slx` subsystem, and an independent Euler rigid-body equation.
`I_B` includes the locked rotors. No attitude controller or MEKF is present.
The ideal attitude estimate uses the simulated body rate, sampled at the
GNC period. This isolates compensation; it does not validate pointing accuracy
or robustness to attitude-estimation errors.

~~~matlab
AOCS = setupAocsSimulation();
load_system(AOCS.Model.File);
owner = Simulink.ID.getFullName('aocs_plant:6550');
sltest.harness.open(owner, 'ReactionWheelTorquePiHarness');
~~~

Run the automated comparisons with:

~~~matlab
results = runtests('tests/actuators/ReactionWheelTorquePiHarnessTest.m');
assertSuccess(results);
~~~

## Signals and scenarios

Positive requested torque acts on the rotor and denotes desired **net**
rotor torque. PI adds a motor-torque correction. Wheel slots are **Z,X,Y**;
body-frame vectors use **X,Y,Z**.

The saved scenario is directly runnable after setup. Model-workspace arrays
can be overridden using `Simulink.SimulationInput.setVariable`, with
`Workspace='ReactionWheelTorquePiHarness'`.

| Variable | Columns |
|---|---|
| `PIHarness_Request` | time [s], requested net torque Z,X,Y [N m] |
| `PIHarness_Drive` | time [s], drive enable Z,X,Y |
| `PIHarness_Enable` | time [s], compensation enable |
| `PIHarness_Receive` | time [s], accepted-telemetry mask Z,X,Y |
| `PIHarness_External` | time [s], external body torque X,Y,Z [N m] |
| `PIHarness_Omega0` | initial body-rate column vector [rad/s] |

`Scenario` samples commands, enables and receipt masks at the GNC period.
External torque is held between its supplied timestamps as continuous-plant
forcing. Compensation enable
sets the ideal estimate's `initialized` and `valid` flags; disabling it
bypasses PI while keeping the physical drives enabled.

`SampledTelemetry` is an **ideal test transport**, not the production
actuator driver. It uses the physical encoder acquisition timestamp, adds a
receipt timestamp and sequence ID, and holds the previous packet when a
receipt is suppressed. It exposes no friction or motor-torque truth to PI.
Production driver buffering and function-call scheduling require their own
integration checks.

Outputs `pi_harness_state`, `pi_harness_command`, `pi_harness_requested`,
`pi_harness_omega`, `pi_harness_report` and `pi_harness_read_status` are saved
in the simulation output. Production diagnostics `rw_pi_Z`, `rw_pi_X` and
`rw_pi_Y` retain the order defined by `reactionWheelTorquePiStep`.

## Verification boundary

The tests compare PI on/off at identical initial conditions and forcing,
check both spin directions, zero-speed crossings, body-rate projection, short receipt gaps,
timeout/reinitialization, torque limiting and braking near speed limits.
The tracking quantity is actual net torque, not the motor command.

For nominal aligned axes, the complementary impulse check is
`J * Delta(Omega_relative + a_nominal_B' * omega_B) = integral(tau_net dt)`.
Friction and mounting truth remain confined to the physical model and
verification side.

The relative RMS improvement target and numerical tolerances are regression
criteria, not mission pointing requirements. Closed-loop runs use a finite
stop time and harness-specific solver settings. Production gains and solver
settings are not modified.

The physical RW harness is owned by `reaction_wheels`; the PI harness remains
owned by the GNC compensation subsystem. Both use the same physical definition,
as does `aocs_plant/Actuators/ReactionWheels`. See
[the shared implementation](reaction_wheels_shared_model.md).
