# Shared reaction-wheel implementation

`models/reaction_wheels.slx` is a **Subsystem Reference** file, not a
Model Reference model. It contains the physical wheel implementation used by:

- `aocs_plant/Actuators/ReactionWheels`;
- `tests/harnesses/ReactionWheelsHarness.slx`;
- the physical plant in `tests/harnesses/ReactionWheelTorquePiHarness.slx`.

Each instance references `reaction_wheels` and has its own physical states.
The equations, parameter expressions and the internal diagram have one source.
Changes to the definition propagate to its instances.

## Why Subsystem Reference

The existing `DataReady` output is a function-call event. Model Reference
conversion would require changing that interface to a data trigger.
Subsystem Reference preserves the current port semantics and adapts to the
parent context. It also preserves parent solver execution and parameter
resolution, without adding a model-workspace or solver boundary.

The existing `AOCS_ReactionWheelsConfig` and `AOCS_Config` parameters remain
the configuration source; `I_B` includes the locked wheels. Commands remain
rotor-axis motor-torque commands. Configuration slots are Z,X,Y and body
vectors are X,Y,Z. Allocation and PI remain in GNC.

The models folder is included by `setupAocsPaths`. Archived simulations
reject unsaved referenced-subsystem edits, and provenance includes the shared
SLX through the existing recursive models-source hashing.

## Open the shared definition and harness

~~~matlab
AOCS = setupAocsSimulation();
open_system(fullfile(fileparts(AOCS.Model.File), 'reaction_wheels.slx'));
sltest.harness.open('reaction_wheels', 'ReactionWheelsHarness');
~~~

Alternatively, after project setup, use:

~~~matlab
open_system('reaction_wheels');
sltest.harness.open('reaction_wheels', 'ReactionWheelsHarness');
~~~

The physical harness is registered with the shared subsystem file in
`models/reaction_wheels_harnessInfo.xml`. The PI harness remains registered
with `aocs_plant`. Keep these registry files with the models when cloning
or packaging the repository.

Run both harness suites with:

~~~matlab
results = runtests('tests/actuators');
assertSuccess(results);
~~~

The test fixtures assert that the plant and both harnesses point to
`reaction_wheels`, in addition to checking their dynamic behavior.

## References

- [Subsystem Reference conversion](https://www.mathworks.com/help/simulink/slref/simulink.subsystemreference.convertsubsystemtosubsystemreference.html)
- [Model Reference conversion restrictions](https://www.mathworks.com/help/simulink/ug/convert-a-subsystem-to-a-referenced-model-1.html)
