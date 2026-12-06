%% SLOSH_COMPARISON  Trapezoidal vs S-curve (and slosh-optimised S-curve)
%
%  Loads arm6_assembly.step, moves the cup from pose A to pose B and
%  simulates the liquid in the cup with a multi-mode linear slosh model.
%
%  Variants (all with the SAME velocity / acceleration limits)
%    1  Trapezoidal velocity profile
%    2  S-curve (jerk-limited, 7 segments)
%    3  S-curve + ZVD input shaper tuned to the slosh frequency
%    4  S-curve + ZVD + gimbal tilt compensation   <- "optimised"
%       (the 2-axis gimbal tilts the cup into the acceleration like a
%        waiter's tray, so the liquid feels almost no side force)
%
%  Outputs
%    Fig 1  motion profiles (rail axis: position, velocity, accel, jerk)
%    Fig 2  side force felt by the liquid (cup frame)
%    Fig 3  wall slosh height vs time + spectrum of the excitation
%    Fig 4  residual slosh vs S-curve jerk time (design sweep)
%    Fig 5  gimbal tilt of the optimised move + robustness to fill level
%    Fig 6  side-by-side 3-D animation (CAD arm + sloshing liquid)
%
%  Requires base MATLAB only (no toolboxes).
%
%  Files in ./sim :
%    stepReadMesh  STEP B-rep -> triangle mesh (pure MATLAB)
%    armFK         kinematics (joint axes taken from the STEP pins/bores)
%    motionProfile trapezoidal / S-curve generator
%    sloshParams   modal slosh model of a cylindrical cup
%    runCase       trajectory -> shaping/tilt -> cup motion -> slosh ODE
%    plotComparison, animateComparison

clear; close all; clc
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(fullfile(here,'sim'));

%% ---------------- configuration ------------------------------------------
cfg.stepFile = fullfile(here,'arm6_assembly.step');


% Joint order: [q1 turret, q2 shoulder, q3 elbow, q4 gimbal pitch,
%               q5 gimbal roll, q6 rail]   (rad ... , m)
d2r = pi/180;
cfg.qA = [-80*d2r  10*d2r  25*d2r 0 0 0.05];    % pick pose
cfg.qB = [ 70*d2r  30*d2r -10*d2r 0 0 0.75];    % place pose

% Joint limits (same for every variant; jerk only used by the S-curves)
cfg.vmax = [120*d2r  90*d2r  90*d2r inf inf 0.60];   % rad/s , m/s
cfg.amax = [400*d2r 300*d2r 300*d2r inf inf 2.00];   % rad/s^2 , m/s^2
cfg.jmax = [2000*d2r 1500*d2r 1500*d2r inf inf 10.0];% rad/s^3 , m/s^3

cfg.gimbal     = 'level';  % 'level' = gimbal keeps cup upright, 'locked'
cfg.tiltSmooth = 0.06;     % smoothing window of the gimbal tilt command [s]
cfg.dt         = 1e-3;     % s
cfg.tSettle    = 3.0;      % simulated time after the move [s]

% Cup / liquid (cup geometry from the STEP: inner R 38 mm, inner bottom
% at z = 602 mm, rim at 700 mm, gimbal centre at 650 mm)
cupR      = 0.038;
cupBottom = 0.602 - 0.650;     % in cup frame (origin = gimbal centre)
cupRim    = 0.700 - 0.650;
cfg.fill  = 0.070;             % liquid depth [m]
liquid    = struct('rho',1000,'nu',1.0e-6,'zeta',[]);   % water
nModes    = 3;

cfg.zSurface      = cupBottom + cfg.fill;
cfg.freeboard     = cupRim - cfg.zSurface;
cfg.settleTol     = 1e-3;      % "settled" when wall slosh < 1 mm
cfg.cupR = cupR; cfg.cupBottom = cupBottom; cfg.cupRim = cupRim; cfg.liquid = liquid;

% Plots / animation
cfg.sweep          = true;     % Fig 4 jerk sweep + Fig 5 fill sweep (~50 runs)
cfg.anim.cases     = [1 2 4];  % which variants to animate side by side
cfg.anim.play      = usejava('desktop') || feature('ShowFigureWindows');
cfg.anim.speed     = 1;      % 1 = real time, 0.5 = half speed
cfg.anim.etaScale  = 1;        % exaggeration of the liquid surface (1 = true)
cfg.anim.saveFile  = 'slosh.gif';   % written next to the script (or give a full path)
cfg.anim.fps       = 30;

%% ---------------- model -------------------------------------------------
fprintf('Reading %s ...\n', cfg.stepFile);
parts = stepReadMesh(cfg.stepFile);
fprintf('  %d bodies: %s\n', numel(parts), strjoin({parts.name},', '));

S = sloshParams(cupR, cfg.fill, liquid, nModes);
fprintf('\nSlosh model: R = %.0f mm, fill = %.0f mm, liquid mass = %.0f g\n', ...
    1e3*S.R, 1e3*S.h, 1e3*S.mLiquid);
for n = 1:S.n
    fprintf('  mode %d : f = %5.2f Hz  (T = %5.3f s)  zeta = %.4f  slosh mass = %4.0f g\n', ...
        n, S.f(n), 1/S.f(n), S.zeta(n), 1e3*S.mSlosh(n));
end

%% ---------------- variants ----------------------------------------------
pal = [42 120 214; 235 104 52; 27 175 122; 237 161 0]/255;   % fixed order
V = { struct('label','Trapezoidal',            'profile','trap',  'color',pal(1,:)), ...
      struct('label','S-curve',                'profile','scurve','color',pal(2,:)), ...
      struct('label','S-curve + ZVD shaper',   'profile','scurve','shaper','zvd', 'color',pal(3,:)), ...
      struct('label','S-curve + ZVD + gimbal tilt','profile','scurve','shaper','zvd', ...
             'tilt',true,'color',pal(4,:)) };
C = cellfun(@(v) runCase(v, cfg, S), V, 'uni', 0);

% extra variants for the table only (show what each measure contributes)
T1 = 1/S.f(1);
Vx = { struct('label','S-curve, jerk time = T1',     'profile','scurve','jerkTime',T1), ...
       struct('label','S-curve + gimbal tilt',        'profile','scurve','tilt',true), ...
       struct('label','S-curve, Tj = T1 + gimbal tilt','profile','scurve','jerkTime',T1,'tilt',true), ...
       struct('label','S-c. + ZVD + tilt, 80% tilt',  'profile','scurve','shaper','zvd','tilt',true,'tiltGain',0.8) };
Cx = cellfun(@(v) runCase(v, cfg, S), Vx, 'uni', 0);

fprintf('\n%-32s %7s %9s %9s %9s %8s %8s\n', 'variant', 'move', 'peak', 'residual', 'side f.', 'tilt', 'tilt');
fprintf('%-32s %7s %9s %9s %9s %8s %8s\n', '', '[s]', '[mm]', '[mm]', '[m/s^2]', '[deg]', '[deg/s]');
allC = [C Cx];
for k = 1:numel(allC)
    c = allC{k};
    if k == numel(C)+1, fprintf('  -- intermediate / robustness --\n'); end
    fprintf('%-32s %7.3f %9.2f %9.2f %9.2f %8.1f %8.0f %s\n', c.label, c.Tmove, ...
        1e3*c.peakEta, 1e3*c.residual, c.peakAccH, rad2deg(c.tiltMax), rad2deg(c.tiltRate), ...
        spillTxt(c));
end
fprintf('(freeboard %.0f mm; residual = max wall slosh 0-2 s after the stop)\n', 1e3*cfg.freeboard);

%% ---------------- plots -------------------------------------------------
plotComparison(C, S, cfg);

%% ---------------- animation ---------------------------------------------
animateComparison(parts, C(cfg.anim.cases), S, cfg);

function s = spillTxt(c), if c.spill, s = 'SPILL'; else, s = ''; end, end
