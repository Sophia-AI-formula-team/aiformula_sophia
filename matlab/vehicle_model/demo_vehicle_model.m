function [pose, plantLog] = demo_vehicle_model(showPlot)
%DEMO_VEHICLE_MODEL Replay a recorded command sequence through the HF plant.
%   demo_vehicle_model opens an XY plot. Use demo_vehicle_model(false) in batch.
%   pose contains [x_m, y_m, yaw_rad] including the initial sample.
%   See rico_plant_tick for the six columns in plantLog.
if nargin == 0
    showPlot = true;
end
root = fileparts(mfilename('fullpath'));
reference = load(fullfile(root, 'data', 'reference_lap.mat'));
calibration = load_vehicle_model();
dt = 0.1;
n = size(reference.commands, 1);
pose = zeros(n + 1, 3);
plantLog = zeros(n, 6);
pose(1,:) = reference.pose(1,:);
[state, motor, drive] = rico_plant_start(calibration, pose(1,:));

for k = 1:n
    v = reference.commands(k,1);
    w = reference.commands(k,2);
    [pose(k+1,:), state, drive, plantLog(k,:)] = ...
        rico_plant_tick(calibration, state, motor, drive, v, w, dt);
end

assert(isequal(plantLog(:,1:2), reference.plant_log(:,1:2)), ...
    'The generated motor requests differ from the recorded requests.');
poseError = max(abs(pose - reference.pose), [], 1);
logError = max(abs(plantLog(:,3:6) - reference.plant_log(:,3:6)), [], 1);
assert(all(poseError <= [1e-5, 1e-5, 1e-6]) && ...
    all(logError <= [1e-4, 1e-4, 1e-5, 1e-6]), ...
    'The replay differs from the archived simulation. See README for tolerances.');
fprintf('Verified %d commands (%.1f s). Max position differences: x %.3g m, y %.3g m.\n', ...
    n, n*dt, poseError(1), poseError(2));

if showPlot
    figure('Name', 'AI Formula vehicle model');
    plot(reference.pose(:,1), reference.pose(:,2), 'k-', ...
         pose(:,1), pose(:,2), 'r--');
    axis equal; grid on;
    xlabel('x (m)'); ylabel('y (m)');
    legend('Archived simulation', 'Replayed simulation', 'Location', 'best');
end
end
