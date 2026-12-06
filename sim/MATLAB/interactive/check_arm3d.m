%% CHECK_ARM3D  Does the Simscape arm agree with arm_fk (the DH model)?
%
%  Sets a target pose, simulates (no pacing, no 3D window), and compares the
%  cup frame measured in Simscape with arm_fk(q) at every logged sample.
%  Both errors should be ~1e-6 or smaller.

clear; clc
here = fileparts(mfilename('fullpath')); if isempty(here), here = pwd; end
addpath(fullfile(here, '..', 'simulation_1st'));
p   = params();
mdl = 'arm3d';
load_system(fullfile(here, [mdl '.slx']));

% target pose [deg]: q1 base, q2 shoulder, q3 elbow, q5 tilt (q4 levels the cup)
tgt = struct('q1_base', 60, 'q2_shoulder', -20, 'q3_elbow', 35, 'q5_tilt', 10);
for f = fieldnames(tgt).'
    set_param([mdl '/Setpoints/' f{1}], 'Value', num2str(tgt.(f{1})));
end

out = sim(mdl, 'StopTime', '8', 'EnablePacing', 'off', ...
          'SimMechanicsOpenEditorOnUpdate', 'off');

q   = squeeze(out.q.Data);        if size(q,1) ~= 5, q = q.'; end   % 5 x N
pos = squeeze(out.cup_pos.Data);  if size(pos,1) ~= 3, pos = pos.'; end
Rs  = out.cup_R.Data;                                                 % 3x3xN
N   = size(q, 2);

ePos = zeros(1,N);  eRot = zeros(1,N);
for k = 1:N
    T = arm_fk(q(:,k).', p.arm);  T = T{6};
    ePos(k) = norm(T(1:3,4) - pos(:,k));
    eRot(k) = norm(T(1:3,1:3) - Rs(:,:,k), 'fro');
end
fprintf('Samples: %d, final q = [%s] deg\n', N, num2str(round(q(:,end).'*180/pi, 2)));
fprintf('Final cup position: [%s] m\n', num2str(pos(:,end).', '%.4f '));
fprintf('Max position error: %.2e m\n', max(ePos));
fprintf('Max rotation error: %.2e\n', max(eRot));
fprintf('Cup z axis at the end (should be ~[0 0 1] for a level cup with q5 = 0): [%s]\n', ...
        num2str(Rs(:,3,end).', '%.3f '));
close_system(mdl, 0);
