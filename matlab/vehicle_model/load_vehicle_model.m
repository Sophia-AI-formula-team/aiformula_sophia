function calibration = load_vehicle_model()
%LOAD_VEHICLE_MODEL Load the calibrated motor, vehicle, and initial state.
root = fileparts(mfilename('fullpath'));
calibration = load(fullfile(root, 'data', 'calibration.mat'), ...
    'model', 'motor', 'initial');
end
