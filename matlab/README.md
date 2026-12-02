# MATLAB stage 1 (original proof of concept)

* `Raw_Data_Generator.m`: one 9-DoF `imuSensor` with injected noise and bias, fused with
  `ahrsfilter`; plots for the grant application; exports `data/Kinesis_Simulated_Motion.csv`.
* `Kinematic_Chain_Simulation.m`: two nodes (spine and left arm), exports
  `data/Multi_Node_Data.csv`, the format the v1 virtual hub streamed.

Requires the Sensor Fusion and Tracking Toolbox. The Python package in `host/` replaces these
with no toolbox dependency and extends them to six nodes. `kinesis hub --source data/Multi_Node_Data.csv`
still replays the MATLAB output.
