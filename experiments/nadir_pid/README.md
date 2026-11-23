# Archived attitude-controller experiments

This folder contains historical attitude PID studies and their standalone
`models/nadir_pid_testbench.slx` fixture. They are outside the current production
GNC and normal test suite. The saved standalone model and recorded results are
preserved for reproducing the original analysis.

The current `aocs_plant` and nadir demo use attitude PD. Wheel friction
compensation PI is a separate controller and remains active in its own GNC path.

`NadirPidTestbenchTest.m` tests the historical standalone fixture and can be run
explicitly from this folder. Full-plant comparisons and tuning scripts in this
archive require the corresponding older model revision; their controller paths
and gains are not an interface of the current plant. Tuning utilities are kept
under `private/` rather than on the production MATLAB path.
