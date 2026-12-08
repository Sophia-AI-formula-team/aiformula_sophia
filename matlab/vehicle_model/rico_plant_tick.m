function [pose,s,drive,logrow]=rico_plant_tick(seed,s,motor,drive,v,w,period)
%RICO_PLANT_TICK Apply v [m/s] and left-positive w [rad/s] for period [s].
% logrow = [right/left CAN, right/left wheel rpm, body speed, yaw rate].
validateattributes(period,{'numeric'},{'scalar','real','finite','positive'});
req=motorController1027(v,w);hz=400;steps=round(period*hz);
assert(steps>=1 && abs(period-steps/hz)<1e-12, ...
    'Period must be a positive integer multiple of 1/400 s.');
for k=1:steps
    motor.observeBody(s);
    [drive,act]=canmodel.driveStep(motor,drive,req(1),req(2),1/hz,seed.model.drive);
    s=canmodel.vehicleStep(seed.model,s,act.wheelRpm,1/hz);
end
R=canmodel.rotation(s.rootQuaternion);position=s.rootCom-R*seed.model.bodies(1).localCom;
pose=[position(3),-position(1),atan2(-R(1,3),R(3,3))];
logrow=[double(req),act.wheelRpm,dot(s.velocity(1:3),R(:,3)),-s.velocity(5)];
end
