function [state,output]=driveStep(plant,state,right,left,dt,p)
% Direct recorded CAN branch of DifferentialDrive + TireContact surface input.
% No cmd_vel conversion, body-speed target, or artificial speed-following PI.
shaft=plant.step(right,left,dt);
target=shaft/single(p.motorToWheelRatio);
maxDelta=single(p.rpmReferenceRamp)*single(dt);
state.rpm=state.rpm+min(max(target-state.rpm,-maxDelta),maxDelta);
surface=double(state.rpm).*[p.rightRollingRadius,p.leftRollingRadius]*(2*pi/60);
peak=max(abs(surface));
if peak>p.maximumWheelSurfaceSpeed
    surface=surface*(p.maximumWheelSurfaceSpeed/peak);
end
output=struct('shaftRpm',double(shaft),'wheelRpm',double(state.rpm),...
    'surfaceSpeed',surface);
end
