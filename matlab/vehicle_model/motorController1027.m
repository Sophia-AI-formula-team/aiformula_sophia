function [request,unrounded]=motorController1027(v,w)
% Reconstructed arithmetic matching recorded 1027 gate command/payload pairs.
% NOT recovered deployment source. No ROS gate/timeout/manual arbitration.
% Input v[m/s], w[rad/s]; output int32 [physical-right, physical-left] CAN words.
% Exactly zero w bypasses inverse sigmoid. Smaller unobserved deadbands remain
% unidentified; preserve this declared convention rather than assume 1e-4.
assert(isscalar(v) && isscalar(w) && all(isfinite([v,w])));
if w~=0
    if w>0,L=1.53908994;k=3.15496243;x=3.36664054;C=-.0621119;
    else,L=1.68283261;k=2.91627673;x=-3.22124235;C=1.6954783;end
    y=min(max(w,-C+1e-6),L-C-1e-6);
    w=x-log(L/(y+C)-1)/k;
end
shaft=[v/(.254*.5)+.6/.254*w,v/(.254*.5)-.6/.254*w];
shaft=sign(shaft).*(abs(shaft)./[.834,.844]+[2.76,2.81]);
unrounded=shaft*(60/(2*pi))*1.1;
request=canmodel.roundEven(unrounded);
assert(all(request>=-2147483648 & request<=2147483647));
request=int32(request);
end
