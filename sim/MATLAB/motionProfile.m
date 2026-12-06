function prof = motionProfile(type, D, vmax, amax, jmax)
%MOTIONPROFILE  Rest-to-rest 1-D point-to-point profile.
%
%   prof = motionProfile('trap',   D, vmax, amax)
%   prof = motionProfile('scurve', D, vmax, amax, jmax)
%
%   'trap'   : trapezoidal velocity (3 segments, acceleration steps ->
%              infinite jerk at 4 instants)
%   'scurve' : 7-segment jerk-limited profile (trapezoidal acceleration)
%
%   If the distance is too short to reach vmax (or amax) the peak values
%   are reduced automatically (triangular velocity / acceleration).
%
%   prof.T            total duration
%   prof.eval(t)      -> [p v a j]  (column vectors) at times t
%   prof.seg          segment table [duration a0 jerk]

if nargin < 5, jmax = inf; end
D = abs(D);
switch lower(type)
    case 'trap'
        V  = min(vmax, sqrt(D*amax));              % triangular if short
        Ta = V/amax;
        Tv = D/V - Ta;
        seg = [Ta  amax 0
               Tv  0    0
               Ta -amax 0];
    case 'scurve'
        % reduce V until the accel+decel phases fit in D
        V = vmax;
        for it = 1:100
            [Tj,Ta,A] = accelPhase(V, amax, jmax);
            if V*Ta <= D + 1e-12, break; end         % accel+decel distance = V*Ta
            V = V*0.98;
        end
        % refine by bisection between V and V/0.98
        lo = V; hi = min(vmax, V/0.98);
        for it = 1:60
            m = 0.5*(lo+hi); [~,Tam] = accelPhase(m, amax, jmax);
            if m*Tam <= D, lo = m; else, hi = m; end
        end
        V = lo; [Tj,Ta,A] = accelPhase(V, amax, jmax);
        Tc = Ta - 2*Tj;                     % constant-acceleration time
        Tv = max(0, D/V - Ta);
        J  = A/Tj;
        seg = [Tj  0  J
               Tc  A  0
               Tj  A -J
               Tv  0  0
               Tj  0 -J
               Tc -A  0
               Tj -A  J];
    otherwise
        error('unknown profile type %s', type);
end
seg(seg(:,1) < 1e-12,:) = [];
prof.type = lower(type);
prof.seg  = seg;
prof.T    = sum(seg(:,1));
prof.Vpk  = V;
prof.eval = @(t) evalSeg(seg, t, D);
end

function [Tj,Ta,A] = accelPhase(V, amax, jmax)
% duration of the accel phase reaching velocity V
if V*jmax >= amax^2            % amax reached -> trapezoidal acceleration
    Tj = amax/jmax; A = amax; Ta = V/amax + Tj;
else                            % triangular acceleration
    Tj = sqrt(V/jmax); A = jmax*Tj; Ta = 2*Tj;
end
end

function out = evalSeg(seg, t, D)
t = t(:); out = zeros(numel(t),4);
% state at segment starts
n = size(seg,1); p0 = zeros(n+1,1); v0 = p0; t0 = [0; cumsum(seg(:,1))];
for k = 1:n
    d = seg(k,1); a = seg(k,2); j = seg(k,3);
    v0(k+1) = v0(k) + a*d + j*d^2/2;
    p0(k+1) = p0(k) + v0(k)*d + a*d^2/2 + j*d^3/6;
end
scale = D / p0(end);           % remove round-off so p(T) == D exactly
for k = 1:n
    in = t >= t0(k) & t < t0(k+1);
    if k == n, in = in | t >= t0(k+1); end
    tau = min(t(in) - t0(k), seg(k,1));
    a = seg(k,2); j = seg(k,3);
    out(in,4) = j;
    out(in,3) = a + j*tau;
    out(in,2) = v0(k) + a*tau + j*tau.^2/2;
    out(in,1) = p0(k) + v0(k)*tau + a*tau.^2/2 + j*tau.^3/6;
end
out(t < 0,:) = 0;
out(t >= t0(end),:) = repmat([p0(end) 0 0 0], nnz(t >= t0(end)), 1);
out(:,1:3) = out(:,1:3)*scale; out(:,4) = out(:,4)*scale;
end
