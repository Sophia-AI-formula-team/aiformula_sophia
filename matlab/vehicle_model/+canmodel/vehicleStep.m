function [state,diagnostic]=vehicleStep(model,state,rpm,dt)
% Flat supported-ground integration of the late Unity 8-velocity equations.
% Exact joint constraints replace PhysX's finite-iteration joint correction.
% The three wheel normals constrain vertical/roll/pitch while all are grounded.
% This integrator must be checked against Unity; it is not labelled PhysX-equivalent.
s=canmodel.physicalState(model,state,rpm);diagnostic=canmodel.contactKernel(s,dt);
assert(all(diagnostic.grounded),'Supported-ground model requires all three wheels on ground.');
velocity=state.velocity+dt*diagnostic.acceleration;
predicted=state.swivelAngle+dt*velocity(7);
limited=min(max(predicted,model.swivelLimits(1)),model.swivelLimits(2));
if limited~=predicted
    % One unilateral swivel-stop impulse, including reaction on the chassis.
    row=zeros(1,8);row(7)=1;mobility=diagnostic.inverse*row';
    target=(limited-state.swivelAngle)/dt;
    velocity=velocity+mobility*((target-row*velocity)/(row*mobility));
end
state.rootCom=state.rootCom+dt*velocity(1:3);
omega=velocity(4:6);angle=norm(omega)*dt;
if angle>0
    dq=[omega/norm(omega)*sin(angle/2);cos(angle/2)];
    state.rootQuaternion=canmodel.multiplyQuaternion(dq,state.rootQuaternion);
end
state.swivelAngle=state.swivelAngle+dt*velocity(7);
state.rollAngle=state.rollAngle+dt*velocity(8);state.velocity=velocity;
assert(all(isfinite([state.rootCom;state.rootQuaternion;state.velocity])),'Nonfinite vehicle state.');
end
