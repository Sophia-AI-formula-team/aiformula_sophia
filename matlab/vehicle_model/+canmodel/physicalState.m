function s=physicalState(model,state,rpm)
% Joint poses and body velocities derived from generalized state, never bag state.
b=model.bodies;R=canmodel.rotation(state.rootQuaternion);
qs=[0;sin(state.swivelAngle/2);0;cos(state.swivelAngle/2)];
qc=canmodel.multiplyQuaternion(state.rootQuaternion,qs);
qw=canmodel.multiplyQuaternion(qc,[sin(state.rollAngle/2);0;0;cos(state.rollAngle/2)]);
Rc=canmodel.rotation(qc);Rw=canmodel.rotation(qw);
b(1).rotation=state.rootQuaternion;b(1).com=state.rootCom;
b(1).position=state.rootCom-R*b(1).localCom;
b(1).velocity=state.velocity(1:3);b(1).omega=state.velocity(4:6);
pivot=b(1).position+R*model.pivotLocal;swivel=Rc(:,2);axle=pivot+Rc*model.axleLocal;roll=Rw(:,1);
b(2).rotation=qc;b(2).position=pivot;b(2).com=pivot+Rc*b(2).localCom;
b(3).rotation=qw;b(3).position=axle;b(3).com=axle+Rw*b(3).localCom;
b(2).omega=b(1).omega+swivel*state.velocity(7);b(3).omega=b(2).omega+roll*state.velocity(8);
pivotVelocity=b(1).velocity+cross(b(1).omega,pivot-b(1).com);
b(2).velocity=pivotVelocity+cross(b(2).omega,b(2).com-pivot);
b(3).velocity=pivotVelocity+cross(b(2).omega,axle-pivot)+cross(b(3).omega,b(3).com-axle);
s=model;s.bodies=b;s.pivot=pivot;s.axle=axle;s.swivelAxis=swivel;s.rollAxis=roll;
s.rightRpm=rpm(1);s.leftRpm=rpm(2);
end
