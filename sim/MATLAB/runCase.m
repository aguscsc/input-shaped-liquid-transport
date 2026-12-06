function C = runCase(V, cfg, S)
%RUNCASE  Plan one move variant, compute the cup motion from the arm
%         kinematics and integrate the slosh model.
%
%   V (variant) fields
%     .label     legend text
%     .profile   'trap' | 'scurve'
%     .jerkTime  [] -> from cfg.jmax, or S-curve jerk (ramp) time [s]
%     .tilt      false | true : gimbal tilt compensation. The 2-axis gimbal
%                (q4,q5) tilts the cup towards the acceleration like a
%                waiter's tray so the liquid feels (almost) no side force.
%     .tiltGain  fraction of the ideal tilt actually applied (default 1)
%     .shaper    'none' | 'zv' | 'zvd' : input shaper tuned to slosh mode 1
%                (convolves the path s(t) with 2 or 3 impulses spaced half
%                a slosh period apart; adds T1/2 resp. T1 to the move)
%     .designModel sloshParams struct the shaper is tuned to (default: the
%                simulated one) - use to test robustness to fill level
%     .color     RGB for plots

V = fillDefaults(V);

% ---- synchronised joint-space trajectory ----------------------------
qA = cfg.qA(:).'; qB = cfg.qB(:).';
drv = [1 2 3 6];                        % turret, shoulder, elbow, rail
Dq  = qB - qA;
mov = drv(abs(Dq(drv)) > 1e-9);
% normalised path s in [0,1]; all joints share s(t) (slowest sets limits)
Vs = min(cfg.vmax(mov) ./ abs(Dq(mov)));
As = min(cfg.amax(mov) ./ abs(Dq(mov)));
Js = min(cfg.jmax(mov) ./ abs(Dq(mov)));
if ~isempty(V.jerkTime), Js = As / V.jerkTime; end
switch V.profile
    case 'trap',   P = motionProfile('trap',   1, Vs, As);
    case 'scurve', P = motionProfile('scurve', 1, Vs, As, Js);
end

Sd = S; if ~isempty(V.designModel), Sd = V.designModel; end  % shaper/jerk design model
P  = applyShaper(P, V.shaper, Sd);
% pre-roll: the zero-phase tilt filter starts acting slightly before the
% arm moves, so the simulation starts at t = -tPre (arm at rest)
tPre = 0.25; if isfield(cfg,'tPre'), tPre = cfg.tPre; end
t  = (-tPre:cfg.dt:P.T + cfg.tSettle).';  t(abs(t) < cfg.dt/2) = 0;
sp = P.eval(t);                         % [s sd sdd sddd]
N  = numel(t);
q  = qA + sp(:,1)*Dq;

% gimbal: level by default (cancel shoulder + elbow pitch)
switch cfg.gimbal
    case 'level',  q(:,4) = -(q(:,2)+q(:,3));  q(:,5) = 0;
    case 'locked', q(:,4) = qA(4);             q(:,5) = qA(5);
end

% points on the cup axis where each mode is excited (cup frame z):
% depth d_n = (2/k_n) tanh(k_n h/2) below the free surface. At these
% points a pitching cup acts on mode n exactly like a pure translation.
zMode = cfg.zSurface - (2./S.k).*tanh(S.k*S.h/2);

% ---- tilt compensation ("waiter" mode) --------------------------------
% The cup axis is aligned with f = H{a} + g, a = acceleration of the
% gimbal centre (independent of q4/q5 -> no iteration), H = zero-phase
% smoothing (allowed: the trajectory is planned offline) that makes the
% tilt C2-smooth for the gimbal motors.
% This cancels the quasi-static lateral force on the liquid. The mode-1
% slosh point sits L = 17 mm below the pivot, so the cup's own angular
% acceleration still forces it with -L*theta''; that term is simulated
% (it is what is left over). Cancelling it too would need ~5x tilt gain
% near 3.5 Hz because the cup-on-gimbal pendulum frequency sqrt(g/L) is
% close to the slosh frequency -> not robust, so the path is shaped
% instead (jerkTime / shaper).
if V.tilt
    win = 2*floor(cfg.tiltSmooth/cfg.dt/2) + 1;          % odd window
    [Pg, ~, Rf] = cupKinematics(q, 0);
    a  = movmean(movmean(d2(Pg(:,:,1), cfg.dt), win, 1), win, 1);
    fw = a + [0 0 S.g];                                   % world
    u  = zeros(N,3);
    for i = 1:N, u(i,:) = (Rf(:,:,i).' * fw(i,:).').'; end
    u  = u ./ vecnorm(u,2,2);
    q4lvl  = -(q(:,2)+q(:,3));
    q(:,4) = q4lvl + V.tiltGain*(atan2(u(:,1),u(:,3)) - q4lvl);
    q(:,5) = V.tiltGain*(-asin(u(:,2)));
end

% ---- cup kinematics at the mode points ------------------------------
[Pm, Rc] = cupKinematics(q, zMode);     % N x 3 x nModes
am = zeros(size(Pm));
for n = 1:S.n, am(:,:,n) = d2(Pm(:,:,n), cfg.dt); end

% spin about the cup axis: an inviscid liquid does not co-rotate, so the
% modal frame is the cup frame with the accumulated axial spin removed
wAx = zeros(N,1);
for i = 2:N-1
    dR = Rc(:,:,i).' * (Rc(:,:,i+1) - Rc(:,:,i-1)) / (2*cfg.dt);
    wAx(i) = 0.5*(dR(2,1) - dR(1,2));
end
phi = cumtrapz(t, wAx);
Rm  = zeros(3,3,N);
f   = zeros(N,3,S.n);                    % specific force, modal frame
for i = 1:N
    Rm(:,:,i) = Rc(:,:,i) * rotz_(-phi(i));
    for n = 1:S.n
        f(i,:,n) = (Rm(:,:,i).' * (am(i,:,n).' + [0;0;S.g])).';
    end
end
% cup-frame origin (gimbal centre) for drawing
pO = Pm(:,:,1) - squeeze(pagemtimes(Rc, [0;0;zMode(1)])).';

% ---- slosh ODE ---------------------------------------------------------
Fi  = griddedInterpolant(t, reshape(f, N, []), 'linear', 'nearest');
rhs = @(tt,x) sloshRHS(tt, x, Fi, S);
opt = odeset('RelTol',1e-7,'AbsTol',1e-9,'MaxStep',cfg.dt*2);
[~, X] = ode45(rhs, t, zeros(4*S.n,1), opt);
n  = S.n;
A  = X(:,1:n);  B = X(:,2*n+1:3*n);      % wall amplitudes per mode
etaWall = hypot(sum(A,2), sum(B,2));     % max over theta of eta(R,theta)

% ---- outputs / metrics -----------------------------------------------
after = t > P.T;
C = V;
C.P = P; C.t = t; C.s = sp; C.q = q;
C.p = Pm(:,:,1); C.pO = pO; C.f = f(:,:,1); C.Rm = Rm; C.Rc = Rc;
C.A = A; C.B = B; C.etaWall = etaWall;
C.Tmove     = P.T;
C.peakEta   = max(etaWall);
C.residual  = max(etaWall(after & t <= P.T + 2));   % 0-2 s after stop
C.peakAccH  = max(hypot(C.f(:,1), C.f(:,2)));
C.tiltMax   = max(hypot(q(:,4) + q(:,2) + q(:,3), q(:,5)));
C.tiltRate  = max(hypot(d1(q(:,4)+q(:,2)+q(:,3),cfg.dt), d1(q(:,5),cfg.dt)));
% decay time from the residual to settleTol at the mode-1 damping rate
C.settle    = max(0, log(C.residual/cfg.settleTol) / (S.zeta(1)*S.w(1)));
C.spill     = C.peakEta > cfg.freeboard;
end

% -------------------------------------------------------------------------
function [P, Rc, Rf] = cupKinematics(q, zPts)
% world positions of cup-axis points (cup-frame z = zPts), cup and
% forearm orientations
N = size(q,1); m = numel(zPts);
P = zeros(N,3,m); Rc = zeros(3,3,N); Rf = zeros(3,3,N);
H = [zeros(2,m); zPts(:).'; ones(1,m)];
for i = 1:N
    T = armFK(q(i,:));
    Rc(:,:,i) = T.cupFrame(1:3,1:3);
    Rf(:,:,i) = T.ax3_forearm(1:3,1:3);
    W = T.cupFrame * H;
    P(i,:,:) = reshape(W(1:3,:), 1, 3, m);
end
end

function dx = sloshRHS(tt, x, Fi, S)
n  = S.n;
f  = reshape(Fi(tt), 3, n);              % column n = force at mode-n point
a  = x(1:n);       ad = x(n+1:2*n);
b  = x(2*n+1:3*n); bd = x(3*n+1:4*n);
w = S.w(:); z = S.zeta(:); k = S.kap(:); c = S.c(:);
fx = f(1,:).'; fy = f(2,:).'; fz = f(3,:).';
add = -2*z.*w.*ad - k.*fz.*a - k.*c.*fx;
bdd = -2*z.*w.*bd - k.*fz.*b - k.*c.*fy;
dx = [ad; add; bd; bdd];
end

function V = fillDefaults(V)
def = struct('label','','profile','scurve','jerkTime',[],'tilt',false, ...
             'tiltGain',1,'shaper','none','designModel',[],'color',[0.3 0.3 0.3]);
fn = fieldnames(def);
for k = 1:numel(fn), if ~isfield(V,fn{k}), V.(fn{k}) = def.(fn{k}); end, end
end

function P = applyShaper(P, type, S)
% Zero-vibration input shapers (Singer & Seering) for mode 1, damped.
if strcmp(type,'none'), return; end
z = S.zeta(1); wd = S.w(1)*sqrt(1-z^2); Td = 2*pi/wd;
K = exp(-z*pi/sqrt(1-z^2));
switch type
    case 'zv',  Ai = [1 K]/(1+K);             ti = [0 Td/2];
    case 'zvd', Ai = [1 2*K K^2]/(1+K)^2;     ti = [0 Td/2 Td];
end
ev = P.eval;
P.eval = @(t) shapedEval(ev, t, Ai, ti);
P.T = P.T + ti(end);
P.shaper = struct('A',Ai,'t',ti);
end

function out = shapedEval(ev, t, Ai, ti)
out = zeros(numel(t),4);
for k = 1:numel(Ai), out = out + Ai(k)*ev(t(:) - ti(k)); end
end

function d = d1(x, dt)
d = zeros(size(x));
d(2:end-1,:) = (x(3:end,:) - x(1:end-2,:)) / (2*dt);
d(1,:) = (x(2,:)-x(1,:))/dt;  d(end,:) = (x(end,:)-x(end-1,:))/dt;
end

function d = d2(x, dt), d = d1(d1(x,dt),dt); end

function R = rotz_(a), R = [cos(a) -sin(a) 0; sin(a) cos(a) 0; 0 0 1]; end
