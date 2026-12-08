function [s,motor,drive]=rico_plant_start(seed,pose)
%RICO_PLANT_START Initialize a vehicle at rest at [x_m, y_m, yaw_rad].
validateattributes(pose,{'numeric'},{'real','finite','vector','numel',3});
s=seed.initial;s.rootQuaternion=[0;-sin(pose(3)/2);0;cos(pose(3)/2)];
R=canmodel.rotation(s.rootQuaternion);
s.rootCom=[-pose(2);0;pose(1)]+R*seed.model.bodies(1).localCom;
s.velocity=zeros(size(s.velocity));motor=canmodel.MotorPlant(seed.motor);
drive=struct('rpm',single([0 0]));
end
