function out=contactKernel(s,dt)
% Port of late AIFormulaArticulatedContact's eight-velocity tangent solve.
% Coordinates: root COM world v[3], world omega[3], relative swivel, axle spin.
% Flat-ground contact query is supplied by geometry, not by measured bag state.
% Physics integration is a separate stage; this function solves forces only.
b=s.bodies;up=[0;1;0];origin=b(1).com(:);pivot=s.pivot(:);axle=s.axle(:);
swivel=s.swivelAxis(:);swivel=swivel/norm(swivel);
roll=s.rollAxis(:);roll=roll/norm(roll);
M=zeros(8);J=zeros(8);N=zeros(3,8);rhs=zeros(8,1);creep=zeros(8,1);
T=zeros(3,8,3);W=T;I=zeros(3,3,3);R=I;
for k=1:3
    R(:,:,k)=canmodel.rotation(b(k).rotation);
    Ri=R(:,:,k)*canmodel.rotation(b(k).inertiaRotation);
    I(:,:,k)=Ri*diag(b(k).inertia)*Ri';
    T(:,1:3,k)=eye(3);W(:,4:6,k)=eye(3);
    for j=1:3
        a=zeros(3,1);a(j)=1;T(:,j+3,k)=cross(a,b(k).com(:)-origin);
    end
    if k>1,W(:,7,k)=swivel;T(:,7,k)=cross(swivel,b(k).com(:)-pivot);end
    if k>2,W(:,8,k)=roll;T(:,8,k)=cross(roll,b(k).com(:)-axle);end
    M=M+b(k).mass*(T(:,:,k)'*T(:,:,k))+W(:,:,k)'*I(:,:,k)*W(:,:,k);
end
inverse=M\eye(8);forward=R(:,3,1);forward(2)=0;forward=forward/norm(forward);
rearForward=cross(roll,up);rearForward=rearForward/norm(rearForward);
if dot(rearForward,R(:,3,2))<0,rearForward=-rearForward;end
point=zeros(3,3);longitudinal=point;lateral=point;grounded=false(3,1);normalCount=0;
surface=[s.leftRpm*s.contact.leftRollingRadius,s.rightRpm*s.contact.rightRollingRadius]*(2*pi/60);
if isfield(s,'maxSurfaceSpeed') && max(abs(surface))>s.maxSurfaceSpeed
    surface=surface*(s.maxSurfaceSpeed/max(abs(surface)));
end
for k=1:3
    if k<3
        center=b(1).position(:)+R(:,:,1)*s.frontCenters(k,:)';
        radius=s.frontRadius;direction=forward;bodyIndex=1;
    else
        center=b(3).position(:);radius=s.rearRadius;direction=rearForward;bodyIndex=3;
    end
    % Unity raycast from wheel center down to y=0, within radius+.025 m.
    grounded(k)=center(2)>=0 && center(2)<=radius+.025;
    if ~grounded(k),continue;end
    point(:,k)=[center(1);0;center(3)];longitudinal(:,k)=direction;lateral(:,k)=cross(up,direction);
    J(2*k-1,:)=pointRow(point(:,k),direction,k==3,origin,pivot,axle,swivel,roll);
    J(2*k,:)=pointRow(point(:,k),lateral(:,k),k==3,origin,pivot,axle,swivel,roll);
    normalCount=normalCount+1;
    N(normalCount,:)=pointRow(point(:,k),up,k==3,origin,pivot,axle,swivel,roll);
    velocity=b(bodyIndex).velocity(:)+cross(b(bodyIndex).omega(:),point(:,k)-b(bodyIndex).com(:));
    input=0;if k<3,input=surface(k);end
    rhs(2*k-1)=input-dot(velocity,direction);rhs(2*k)=-dot(velocity,lateral(:,k));
    frameIndex=1;if k==3,frameIndex=2;end
    transport=cross(up*dot(b(frameIndex).omega(:),up),b(bodyIndex).velocity(:));
    rhs(2*k-1)=rhs(2*k-1)+.5*dt*dot(transport,direction);
    rhs(2*k)=rhs(2*k)+.5*dt*dot(transport,lateral(:,k));
    if k<3
        creep(2*k-1)=s.contact.longitudinalCreep;creep(2*k)=s.contact.lateralCreep;
    else
        creep(5)=2*s.contact.rearLongitudinalCreep;creep(6)=s.contact.rearLateralCreep;
        rhs(5)=.5*rhs(5)+.25*dt*dot(transport,direction);
    end
    rc=s.contact.slipScaleLow;ref=s.contact.slipScaleReference;
    hubVelocity=b(bodyIndex).velocity(:)+cross(b(bodyIndex).omega(:),center-b(bodyIndex).com(:));
    speed=dot(hubVelocity,direction);
    scale=hypot(ref,rc)/hypot(speed,rc);
    if k<3,creep(2*k-1)=creep(2*k-1)*scale;end
end
if normalCount>0
    normal=N(1:normalCount,:);nr=inverse*normal';
    inverse=inverse-nr*((normal*nr)\nr');
end
wb=b(1).omega(:);wc=b(2).omega(:);ww=b(3).omega(:);
swivelRate=dot(wc-wb,swivel);rollRate=dot(ww-wc,roll);
pivotBias=cross(wb,cross(wb,pivot-origin));
casterAngular=cross(wb,swivel*swivelRate);
casterBias=pivotBias+cross(casterAngular,b(2).com(:)-pivot)+cross(wc,cross(wc,b(2).com(:)-pivot));
wheelAngular=casterAngular+cross(wc,roll*rollRate);
wheelBias=pivotBias+cross(casterAngular,axle-pivot)+cross(wc,cross(wc,axle-pivot));
wheelComBias=wheelBias+cross(wheelAngular,b(3).com(:)-axle)+cross(ww,cross(ww,b(3).com(:)-axle));
linearBias=[zeros(3,1),casterBias,wheelComBias];angularBias=[zeros(3,1),casterAngular,wheelAngular];
biasForce=zeros(8,1);
for k=1:3
    f=b(k).mass*(s.gravity(:)-b(k).drag*b(k).velocity(:)-linearBias(:,k));
    torque=I(:,:,k)*(-b(k).angularDrag*b(k).omega(:)-angularBias(:,k));
    biasForce=biasForce+T(:,:,k)'*f+W(:,:,k)'*torque;
end
freeAcceleration=inverse*biasForce;
for k=1:6
    v=J(k,:)*freeAcceleration;
    if k>=5 && grounded(3)
        if k==5,dir=longitudinal(:,3);else,dir=lateral(:,3);end
        v=v+dot(wheelBias,dir);
    end
    rhs(k)=rhs(k)-.5*dt*v;
end
angle=atan2(dot(swivel,cross(R(:,3,1),R(:,3,2))),dot(R(:,3,1),R(:,3,2)));
[springTorque,springTangent]=canmodel.spring(angle,s.spring);
J(7,7)=1;creep(7)=2*(s.springDamping+springTangent*dt);
rhs(7)=-.5*swivelRate-.5*dt*freeAcceleration(7);
if creep(7)>0,rhs(7)=rhs(7)-springTorque/creep(7);end
J(8,5)=1;yawSurface=sum(grounded(1:2))*.5;
viscosity=s.contact.yawViscosity*yawSurface*s.contact.friction/.85;
rootPlanarSpeed=hypot(b(1).velocity(1),b(1).velocity(3));
viscosity=viscosity*hypot(s.contact.slipScaleReference,s.contact.slipScaleLow)/hypot(rootPlanarSpeed,s.contact.slipScaleLow);

% Effective scrub damping during a forward right turn with left rim faster.
% The gate uses only simulated wheel and body states, never a bag or phase.
if isfield(s.contact,'rightTurnDrag') && all(surface>0)
    p=s.contact.rightTurnDrag;
    u=min(1,max(0,(surface(1)-surface(2)-p.onsetMps)/(p.fullMps-p.onsetMps)));
    w=min(1,max(0,wb(2)/s.contact.yawRegularization));
    viscosity=viscosity*(1-(1-p.fraction)*u^2*(3-2*u)*w^2*(3-2*w));
end
% Left-turn viscous scrub reduction, based on simulated wheel and body states.
if isfield(s.contact,'leftTurnDrag') && all(surface>0) && wb(2)<0
    left=s.contact.leftTurnDrag;
    rimDifference=surface(2)-surface(1);
    u=min(1,max(0,(rimDifference-left.onsetMps)/(left.fullMps-left.onsetMps)));
    w=min(1,max(0,-wb(2)/s.contact.yawRegularization));
    switch left.stateMode
        case 1
            strength=-wb(2);  % yaw rate before applying the current step's forces
        case 2
            strength=rootPlanarSpeed*rimDifference/left.trackM;
        otherwise
            strength=left.stateFull;
    end
    g=min(1,max(0,(strength-left.stateOnset)/(left.stateFull-left.stateOnset)));
    viscosity=viscosity*(1-left.reduction*u^2*(3-2*u)*w^2*(3-2*w)*g^2*(3-2*g));
end
dry=s.contact.yawDryFriction*yawSurface*s.contact.friction/.85;
mobility=.5*dt*(J*inverse*J');diagonal=ones(8,1)*1e12;
diagonal(creep>0)=1./creep(creep>0);system=mobility+diag(diagonal);
A=system(1:7,1:7);free=A\rhs(1:7);coupling=mobility(1:7,8);response=A\coupling;
freeYaw=b(1).omega(2)+.5*dt*freeAcceleration(5)+coupling'*free;
inverseYaw=mobility(8,8)-coupling'*response;
lo=min(0,freeYaw);hi=max(0,freeYaw);
for k=1:40
    yaw=(lo+hi)/2;
    if yaw+inverseYaw*(viscosity*yaw+dry*tanh(yaw/s.contact.yawRegularization))>freeYaw
        hi=yaw;
    else,lo=yaw;
    end
end
yaw=(lo+hi)/2;force=zeros(8,1);force(8)=-viscosity*yaw-dry*tanh(yaw/s.contact.yawRegularization);
force(1:7)=free-response*force(8);applied=zeros(3,1);actualForce=force;
totalMass=sum([b.mass]);
for k=1:3
    if ~grounded(k),actualForce(2*k-1:2*k)=0;continue;end
    fx=force(2*k-1);
    if k<3
        if k==1,radius=s.contact.leftRollingRadius;else,radius=s.contact.rightRollingRadius;end
        limit=s.maxMotorTorque/radius;fx=min(max(fx,-limit),limit);
        bias=0;if isfield(s.contact,'frontLoadBias'),bias=s.contact.frontLoadBias;end
        side=2*k-3;
        load=totalMass*norm(s.gravity)*(s.contact.frontLoadFraction*.5+side*bias);mu=s.contact.friction;
    else
        load=totalMass*norm(s.gravity)*(1-s.contact.frontLoadFraction);mu=s.rearFriction;
    end
    f=longitudinal(:,k)*fx+lateral(:,k)*force(2*k);
    scale=min(1,mu*load/max(norm(f),realmin));f=f*scale;
    actualForce(2*k-1)=dot(f,longitudinal(:,k));actualForce(2*k)=dot(f,lateral(:,k));
    applied=applied+f;
end
out=struct('mass',M,'inverse',inverse,'jacobian',J,'normal',N,'rhs',rhs,'creep',creep,...
    'force',force,'actualForce',actualForce,'freeAcceleration',freeAcceleration,'mobility',mobility,...
    'applied',applied,'SpringTorque',force(7),'YawResistance',force(8),'grounded',grounded,...
    'acceleration',freeAcceleration+inverse*J'*actualForce);
end
function row=pointRow(p,d,rear,origin,pivot,axle,swivel,roll)
row=[d',cross(p-origin,d)',0,0];
if rear,row(7)=dot(swivel,cross(p-pivot,d));row(8)=dot(roll,cross(p-axle,d));end
end
