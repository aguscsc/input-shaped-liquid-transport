%% BUILD_ARM3D  Generate arm3d.slx: 3D Simscape Multibody model of the 5-DOF arm.
%
%  Run this script once (or again after changing params.m / the CAD).
%  It writes the per-link meshes to meshes/ and (re)creates arm3d.slx.
%
%  Model layout (top level):
%
%    sliders --> Setpoints --> Trajectory --> Plant --> cup pose / acceleration
%                 (q_target)   (q, qd, qdd)   (3D arm)
%
%   Setpoints   q1, q2, q3, q5 from dashboard sliders [deg]; q4 = -(q2+q3)
%               keeps the cup level (same rule as robot_compare.m).
%   Trajectory  PLACEHOLDER: critically damped 2nd-order filter. Step 2
%               replaces it with the ZVD-shaped profile. Its interface
%               (q, qd, qdd, 5x1 each, rad) is what the plant and, later,
%               the servos receive.
%   Plant       Simscape Multibody. Every joint follows q (motion input),
%               torque is computed. Outputs the cup frame (= DH frame 5,
%               gimbal centre) seen from the world: position, rotation
%               matrix, acceleration. The acceleration feeds the slosh
%               model in step 3.
%
%  How the joints are placed (no DH offsets to fiddle with):
%   All meshes are in the HOME pose (q = 0) in world coordinates. Link i's
%   geometry is attached to a frame F_i that coincides with the world frame
%   when q = 0. Joint i sits between F_{i-1} and F_i as
%       F_{i-1} -> [T_i] -> Revolute -> [T_i^-1] -> F_i
%   where T_i = 0T(i-1) at home (from arm_fk): its z axis is joint i's axis
%   z_{i-1}, so the Revolute angle is exactly the DH joint variable q_i.
%
%  Geometry and lengths come from ../simulation_1st (params.m, arm_fk.m,
%  load_arm_mesh.m, arm6_matlab.stl), so there is one source of truth.

clear; clc
here = fileparts(mfilename('fullpath')); if isempty(here), here = pwd; end
src  = fullfile(here, '..', 'simulation_1st');
addpath(src);

p   = params();
mdl = 'arm3d';
rho = 2700;              % link density for the inertia [kg/m^3] (aluminium)

%% 1) Meshes: split the STL into links and write one STL per piece
parts = load_arm_mesh(fullfile(src, 'arm6_matlab.stl'), p);
mdir  = fullfile(here, 'meshes');
if ~exist(mdir, 'dir'), mkdir(mdir); end
for b = 1:numel(parts)
    parts(b).file = fullfile(mdir, sprintf('%d_%s.stl', b, strrep(parts(b).name, ' ', '_')));
    stlwrite(triangulation(parts(b).F, parts(b).V), parts(b).file);
end

%% 2) Joint frames at home: T0home{i} = 0T(i-1), i = 1..5;  T0home{6} = cup
T0home = arm_fk(zeros(1,5), p.arm);

%% 3) New model
if bdIsLoaded(mdl), close_system(mdl, 0); end
slx = fullfile(here, [mdl '.slx']);
if exist(slx, 'file'), delete(slx); end
new_system(mdl);
load_system('sm_lib'); load_system('nesl_utility'); load_system('simulink_hmi_blocks');

set_param(mdl, 'StopTime', 'inf', 'Solver', 'ode23t', 'MaxStep', '0.01', ...
          'EnablePacing', 'on', 'PacingRate', '1', ...       % run at wall-clock speed
          'PreLoadFcn', ...                                  % meshes found on any PC
          'addpath(fullfile(fileparts(which(''arm3d'')), ''meshes''));');
% Mechanics Explorer (the 3D view) opens by default when the sim starts.

%% 4) Setpoints: sliders -> Constants (deg) -> q_target (rad), cup kept level
sp = [mdl '/Setpoints'];
add_block('simulink/Ports & Subsystems/Subsystem', sp, 'Position', [200 100 320 260]);
delete_line(sp, 'In1/1', 'Out1/1'); delete_block([sp '/In1']);
set_param([sp '/Out1'], 'Name', 'q_target', 'Position', [620 163 650 177]);

names = {'q1_base', 'q2_shoulder', 'q3_elbow', 'q5_tilt'};
for j = 1:4
    y = 40 + 70*(j-1);
    add_block('simulink/Sources/Constant', [sp '/' names{j}], 'Value', '0', ...
              'Position', [30 y 90 y+30]);
end
% q4 = -(q2 + q3): gimbal pitch cancels shoulder + elbow -> cup stays upright
add_block('simulink/Math Operations/Sum', [sp '/level'], 'Inputs', '--', ...
          'Position', [160 125 190 175]);
add_block('simulink/Signal Routing/Mux', [sp '/mux'], 'Inputs', '5', ...
          'Position', [300 40 310 300]);
add_block('simulink/Math Operations/Gain', [sp '/deg2rad'], 'Gain', 'pi/180', ...
          'Position', [450 155 500 185]);
add_line(sp, 'q1_base/1',     'mux/1');
add_line(sp, 'q2_shoulder/1', 'mux/2');
add_line(sp, 'q3_elbow/1',    'mux/3');
add_line(sp, 'q2_shoulder/1', 'level/1', 'autorouting', 'on');
add_line(sp, 'q3_elbow/1',    'level/2', 'autorouting', 'on');
add_line(sp, 'level/1',       'mux/4');
add_line(sp, 'q5_tilt/1',     'mux/5');
add_line(sp, 'mux/1',     'deg2rad/1');
add_line(sp, 'deg2rad/1', 'q_target/1');

% Dashboard sliders on the top level, bound to the Constants
lims = [-180 180; -90 90; -120 120; -45 45];
for j = 1:4
    x  = 30 + 180*(j-1);
    sl = [mdl '/' names{j} ' [deg]'];
    add_block('simulink_hmi_blocks/Slider', sl, 'Position', [x 320 x+160 380]);
    try
        bnd = Simulink.HMI.ParamSourceInfo;
        bnd.BlockPath = Simulink.BlockPath([sp '/' names{j}]);
        bnd.ParamName = 'Value';
        set_param(sl, 'Binding', bnd);
        set_param(sl, 'Limits', lims(j,:));
    catch e
        warning('Slider %s not bound (%s). Bind it by hand: select it, then the Constant.', ...
                names{j}, e.message);
    end
end

%% 5) Trajectory (placeholder): qdd = wn^2 (r - q) - 2 wn qd
tr = [mdl '/Trajectory'];
add_block('simulink/Ports & Subsystems/Subsystem', tr, 'Position', [400 100 520 260]);
delete_line(tr, 'In1/1', 'Out1/1');
set_param([tr '/In1'], 'Name', 'q_target', 'Position', [20 93 50 107]);
set_param([tr '/Out1'], 'Name', 'q', 'Position', [620 93 650 107]);
add_block('simulink/Sinks/Out1', [tr '/qd'],  'Position', [620 193 650 207]);
add_block('simulink/Sinks/Out1', [tr '/qdd'], 'Position', [620 293 650 307]);
add_block('simulink/Math Operations/Sum', [tr '/err'], 'Inputs', '+-', ...
          'Position', [100 85 130 115]);
add_block('simulink/Math Operations/Gain', [tr '/wn2'], 'Gain', '(2*pi*0.4)^2', ...
          'Position', [170 85 230 115]);
add_block('simulink/Math Operations/Gain', [tr '/2zwn'], 'Gain', '2*(2*pi*0.4)', ...
          'Orientation', 'left', 'Position', [300 245 360 275]);
add_block('simulink/Math Operations/Sum', [tr '/acc'], 'Inputs', '+-', ...
          'Position', [270 185 300 215]);
add_block('simulink/Continuous/Integrator', [tr '/int_qd'], 'InitialCondition', 'zeros(5,1)', ...
          'Position', [400 185 430 215]);
add_block('simulink/Continuous/Integrator', [tr '/int_q'],  'InitialCondition', 'zeros(5,1)', ...
          'Position', [500 85 530 115]);
add_line(tr, 'q_target/1', 'err/1');
add_line(tr, 'err/1',      'wn2/1');
add_line(tr, 'wn2/1',      'acc/1', 'autorouting', 'on');
add_line(tr, 'acc/1',      'int_qd/1');
add_line(tr, 'int_qd/1',   'int_q/1', 'autorouting', 'on');
add_line(tr, 'int_q/1',    'q/1');
add_line(tr, 'int_qd/1',   'qd/1');
add_line(tr, 'acc/1',      'qdd/1', 'autorouting', 'on');
add_line(tr, 'int_qd/1',   '2zwn/1', 'autorouting', 'on');
add_line(tr, '2zwn/1',     'acc/2', 'autorouting', 'on');
add_line(tr, 'int_q/1',    'err/2', 'autorouting', 'on');
set_param(tr, 'Description', ...
    'PLACEHOLDER profile. Step 2: replace with the ZVD-shaped trajectory (same outputs).');

%% 6) Plant: Simscape Multibody arm
pl = [mdl '/Plant'];
add_block('simulink/Ports & Subsystems/Subsystem', pl, 'Position', [620 100 760 260]);
delete_line(pl, 'In1/1', 'Out1/1');
set_param([pl '/In1'], 'Name', 'q', 'Position', [20 33 50 47]);
add_block('simulink/Sources/In1', [pl '/qd'],  'Position', [20 83 50 97]);
add_block('simulink/Sources/In1', [pl '/qdd'], 'Position', [20 133 50 147]);
delete_block([pl '/Out1']);

blk = @(lib, name, pos) add_block(lib, [pl '/' name], 'Position', pos);
ph  = @(name) get_param([pl '/' name], 'PortHandles');
con = @(a, b) add_line(pl, a, b, 'autorouting', 'on');

blk('sm_lib/Frames and Transforms/World Frame',  'World',  [100 420 140 460]);
blk('sm_lib/Utilities/Mechanism Configuration', 'Config', [100 500 140 540]);
blk('nesl_utility/Solver Configuration',        'Solver', [100 580 140 620]);
con(ph('World').RConn(1), ph('Config').RConn(1));
con(ph('World').RConn(1), ph('Solver').RConn(1));

for j = 1:3                                % split q, qd, qdd into joints
    nm = {'q', 'qd', 'qdd'};
    blk('simulink/Signal Routing/Demux', ['dmx_' nm{j}], [110 20+50*j-50 115 60+50*j-50]);
    set_param([pl '/dmx_' nm{j}], 'Outputs', '5');
    add_line(pl, [nm{j} '/1'], ['dmx_' nm{j} '/1']);
end

prev = ph('World').RConn(1);               % frame F_{i-1}
x0 = 220;
for i = 1:5
    x  = x0 + 260*(i-1);
    R  = T0home{i}(1:3,1:3);  R(abs(R) < 1e-12) = 0;
    t  = T0home{i}(1:3,4);    t(abs(t) < 1e-12) = 0;

    % F_{i-1} -> joint frame
    blk('sm_lib/Frames and Transforms/Rigid Transform', sprintf('T%d', i), [x 420 x+40 460]);
    set_param([pl sprintf('/T%d', i)], 'RotationMethod', 'RotationMatrix', ...
              'RotationMatrix', mat2str(R), 'TranslationMethod', 'Cartesian', ...
              'TranslationCartesianOffset', mat2str(t.'));
    % joint i, driven by q_i
    blk('sm_lib/Joints/Revolute Joint', sprintf('J%d', i), [x+70 420 x+110 460]);
    set_param([pl sprintf('/J%d', i)], 'MotionActuationMode', 'InputMotion', ...
              'TorqueActuationMode', 'ComputedTorque');
    % back to a frame aligned with the world at home
    blk('sm_lib/Frames and Transforms/Rigid Transform', sprintf('Tinv%d', i), [x+140 420 x+180 460]);
    set_param([pl sprintf('/Tinv%d', i)], 'RotationMethod', 'RotationMatrix', ...
              'RotationMatrix', mat2str(R.'), 'TranslationMethod', 'Cartesian', ...
              'TranslationCartesianOffset', mat2str((-R.'*t).'));
    con(prev, ph(sprintf('T%d', i)).LConn(1));
    con(ph(sprintf('T%d', i)).RConn(1), ph(sprintf('J%d', i)).LConn(1));
    con(ph(sprintf('J%d', i)).RConn(1), ph(sprintf('Tinv%d', i)).LConn(1));

    % q_i, qd_i, qdd_i -> physical signal
    cv = sprintf('S2PS%d', i);
    blk('nesl_utility/Simulink-PS Converter', cv, [x+60 300 x+90 340]);
    set_param([pl '/' cv], 'Unit', 'rad', 'FilteringAndDerivatives', 'provide', ...
              'UdotUserProvided', '2');
    add_line(pl, sprintf('dmx_q/%d', i),   [cv '/1'], 'autorouting', 'on');
    add_line(pl, sprintf('dmx_qd/%d', i),  [cv '/2'], 'autorouting', 'on');
    add_line(pl, sprintf('dmx_qdd/%d', i), [cv '/3'], 'autorouting', 'on');
    con(ph(cv).RConn(1), ph(sprintf('J%d', i)).LConn(2));

    % link geometry (home pose, world coords) on F_i
    Fi = ph(sprintf('Tinv%d', i)).RConn(1);
    k  = 0;
    for b = find([parts.frame] == i)
        k  = k + 1;
        nm = sprintf('L%d_%s', i, strrep(parts(b).name, ' ', '_'));
        blk('sm_lib/Body Elements/File Solid', nm, [x+140 480+70*k x+180 520+70*k]);
        [~, fn, ext] = fileparts(parts(b).file);     % name only: found via the path
        set_param([pl '/' nm], 'ExtGeomFileName', [fn ext], ...
                  'UnitType', 'Custom', 'ExtGeomFileUnits', 'm', ...
                  'InertiaType', 'CalculateFromGeometry', 'BasedOnType', 'Density', ...
                  'Density', num2str(rho), ...
                  'GraphicDiffuseColor', mat2str(parts(b).color));
        con(Fi, ph(nm).RConn(1));
    end
    prev = Fi;
end

% Cup frame (= DH frame 5 at the gimbal centre) and its sensor
R = T0home{6}(1:3,1:3);  R(abs(R) < 1e-12) = 0;
t = T0home{6}(1:3,4);    t(abs(t) < 1e-12) = 0;
xc = x0 + 260*5;
blk('sm_lib/Frames and Transforms/Rigid Transform', 'Tcup', [xc 420 xc+40 460]);
set_param([pl '/Tcup'], 'RotationMethod', 'RotationMatrix', 'RotationMatrix', mat2str(R), ...
          'TranslationMethod', 'Cartesian', 'TranslationCartesianOffset', mat2str(t.'));
con(prev, ph('Tcup').LConn(1));

blk('sm_lib/Frames and Transforms/Transform Sensor', 'CupSensor', [xc+80 420 xc+120 480]);
set_param([pl '/CupSensor'], 'MeasurementFrame', 'World', ...
          'SenseR', 'on', 'SenseXYZ', 'on', 'SenseXYZDDot', 'on');
con(ph('World').RConn(1), ph('CupSensor').LConn(1));
con(ph('Tcup').RConn(1),  ph('CupSensor').RConn(1));

outs = {'cup_R', 'cup_pos', 'cup_acc'};   % sensor port order: R, xyz, xyz''
units = {'1', 'm', 'm/s^2'};
for j = 1:3
    y = 420 + 60*(j-1);
    blk('nesl_utility/PS-Simulink Converter', ['PS2S_' outs{j}], [xc+180 y xc+210 y+30]);
    set_param([pl '/PS2S_' outs{j}], 'Unit', units{j});
    con(ph('CupSensor').RConn(1+j), ph(['PS2S_' outs{j}]).LConn(1));
    add_block('simulink/Sinks/Out1', [pl '/' outs{j}], 'Position', [xc+260 y+8 xc+290 y+22]);
    add_line(pl, ['PS2S_' outs{j} '/1'], [outs{j} '/1']);
end

%% 7) Top-level wiring and logging
add_line(mdl, 'Setpoints/1',  'Trajectory/1');
for j = 1:3, add_line(mdl, sprintf('Trajectory/%d', j), sprintf('Plant/%d', j)); end

logs = {'q', 'Trajectory/1', [400 20 460 50]
        'cup_R', 'Plant/1', [850 60 910 90]
        'cup_pos', 'Plant/2', [850 140 910 170]
        'cup_acc', 'Plant/3', [850 220 910 250]};
for j = 1:size(logs, 1)
    add_block('simulink/Sinks/To Workspace', [mdl '/log_' logs{j,1}], ...
              'VariableName', logs{j,1}, 'SaveFormat', 'Timeseries', 'Position', logs{j,3});
    add_line(mdl, logs{j,2}, ['log_' logs{j,1} '/1'], 'autorouting', 'on');
end
add_block('simulink/Sinks/Scope', [mdl '/Cup acceleration'], 'Position', [980 215 1010 255]);
add_line(mdl, 'Plant/3', 'Cup acceleration/1', 'autorouting', 'on');

add_block('simulink/Commonly Used Blocks/Terminator', [mdl '/Slosh (step 3)'], ...
          'Position', [980 290 1000 310]);
add_line(mdl, 'Plant/3', 'Slosh (step 3)/1', 'autorouting', 'on');

Simulink.BlockDiagram.arrangeSystem(pl);
save_system(mdl, slx);
fprintf('Saved %s\n', slx);
