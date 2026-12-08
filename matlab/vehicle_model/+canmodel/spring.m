function [torque,tangent]=spring(angle,p)
% Odd static holding-torque curve; friction is not separately identified.
a=abs(angle);knots=double(p.angles(:));values=double(p.torques(:));
i=1;
while i+2<=numel(knots) && a>knots(i+1),i=i+1;end
tangent=(values(i+1)-values(i))/(knots(i+1)-knots(i));
torque=sign(angle)*(values(i)+tangent*(a-knots(i)));
end
