function R=rotation(q)
% Unity quaternion layout [x y z w], active local-to-world rotation.
q=double(q(:));q=q/norm(q);x=q(1);y=q(2);z=q(3);w=q(4);
R=[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w);...
   2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w);...
   2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)];
end
