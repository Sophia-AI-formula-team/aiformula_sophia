# AI Formula high-fidelity vehicle model

This standalone MATLAB plant takes a forward-speed command and a yaw-rate command and returns the vehicle pose after each control interval. It is the high-fidelity plant used in the B and D controller-tuning experiments. Its calibration combines the January, May and June recordings with the October vehicle data.

## Run a lap

From the repository root in MATLAB R2024b:

```matlab
addpath(fullfile(pwd, 'matlab', 'vehicle_model'))
[pose, plantLog] = demo_vehicle_model();       % simulate, check, and plot
% [pose, plantLog] = demo_vehicle_model(false); % same check without a figure
```

All model data are included. The example replays the 1,235 forward-speed and yaw-rate commands from a completed simulated lap. It initializes the plant at the recorded starting pose, then integrates for 123.5 s. The remaining recorded poses and motor/body outputs are used only for the final comparison. The example can run offline in MATLAB without ROS, Unity, Simulink, or the original recordings.

## Connect a controller

```matlab
cal = load_vehicle_model();
pose = [0 0 0];                              % x [m], y [m], yaw [rad]
[state, motor, drive] = rico_plant_start(cal, pose);
dt = 0.1;                                    % 40 physics steps
for k = 1:50
    v = 1.0;                                 % forward speed command [m/s]
    w = 0.15;                                % positive for a left turn [rad/s]
    [pose, state, drive, sample] = rico_plant_tick(cal, state, motor, drive, v, w, dt);
    % A feedback controller can use pose to choose v and w for the next interval.
end
```

Use a fresh `rico_plant_start` call for each independent vehicle or trial. Keep the returned state, drive state and motor handle between commands. The physics step is 1/400 s. Each command must be held for a positive integer multiple of that step. The sampler returns ground-truth pose. Experiments that perturb position feedback add the noise in the controller loop.

| Output | Order and units |
| --- | --- |
| `pose` | Planar x and y (m), then heading (rad, counterclockwise positive). At zero heading, forward is +x. |
| `sample(1:2)` | Right and left integer CAN motor requests, returned as doubles in the log. |
| `sample(3:4)` | Right and left wheel speeds after the transmission and RPM ramp (rpm). |
| `sample(5:6)` | Body forward speed (m/s) and left-positive yaw rate (rad/s). |

## Model and reference data

- `motorController1027.m` reconstructs velocity-to-CAN conversion from vehicle recordings. `+canmodel/MotorPlant.m` and `driveStep.m` update the motor shaft response, neutral release, transmission and wheel-speed ramp.
- `+canmodel/physicalState.m`, `contactKernel.m` and `vehicleStep.m` implement the chassis, the two driven front-wheel contacts, and the passive rear wheel's swivel and roll. The model assumes flat ground with all three wheels in contact.
- `data/calibration.mat` contains the full-precision `model`, `motor` and `initial` structures. Their values and MATLAB types match the selected calibration (source SHA-256 `b098a956d77bdf5247e3366c272d950ac9d668039c6a80a1df50e394d24c2543`).
- `data/reference_lap.mat` contains only the commands, pose history and plant log from simulation `formal_B_eval_IS_KG_000_020_05` (source SHA-256 `4c37840f540dcf603857f05ad49ac6312e1873f31af890b6c5d75fe15210e7eb`). The demo checks every sample. Requests must match exactly. Absolute tolerances are 10 µm in each position coordinate, 1 µrad in heading, 0.0001 rpm at each wheel, 0.00001 m/s in forward speed and 0.000001 rad/s in yaw rate.
