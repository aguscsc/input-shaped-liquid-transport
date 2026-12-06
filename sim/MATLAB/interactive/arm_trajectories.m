function T = arm_trajectories(lim)
%ARM_TRAJECTORIES  Routines the arm can run on its own (list of waypoints).
%
%   T = arm_trajectories()        with the GUI's joint limits
%   T = arm_trajectories(lim)     lim = [base; shoulder; elbow] limits [deg], 3x2
%
%   Each routine is a list of WAYPOINTS, not a continuous path: the servos
%   only accept setpoints and make their own trapezoid / S-curve between
%   them, so a routine is "send point 1, wait until the arm has arrived,
%   wait the dwell time, send point 2, ...". The same list works in the sim
%   and in the lab.
%
%   T(i) fields:
%     name, description
%     xyz     N x 3  cup position of each waypoint [mm] (forward kinematics)
%     q       N x 3  joint angles [base shoulder elbow] [deg]  (what Go sends)
%     pour    N x 1  pour angle [deg] (cup tilt from vertical, used when unlocked)
%     locked  N x 1  true = cup kept level, false = pour applied
%     dwell   N x 1  time to wait AFTER arriving at the waypoint [s]
%
%   Waypoints are written as cup positions and converted with arm_ik.m;
%   every one is checked for reach and joint limits here, so a routine that
%   loads is a routine the GUI can send.

    if nargin < 1
        lim = [-180 180; -90 90; -45 45];
    end
    P = params();

    % Transport: pick up at A, carry over the top to B, set down, home.
    % A and B are 60 deg each side of the front, 400 mm out. Lift 120 mm
    % before swinging so the cup never moves sideways near the "table".
    r = 400;  zLow = 500;  zHigh = 620;
    A = r*[cosd(-60) sind(-60)];   B = r*[cosd(60) sind(60)];
    %             x      y      z      pour locked dwell
    W = {   A(1)   A(2)   zHigh    0   true   0.5      % above A
            A(1)   A(2)   zLow     0   true   1.5      % at A: "fill"
            A(1)   A(2)   zHigh    0   true   0.5      % lift
            B(1)   B(2)   zHigh    0   true   0.5      % carry to above B (base swings 120 deg)
            B(1)   B(2)   zLow     0   true   1.5      % at B: "set down"
            B(1)   B(2)   zHigh    0   true   0.5      % lift
            350    0      650      0   true   1.0 };   % home
    T(1) = make('Transport A -> B', ...
        'Lift at A, swing the base 120 deg with the cup level, set down at B, return home.', W, P, lim);

    % Pour: go to the pour spot, tip the cup, hold, level it, go home.
    %             x      y      z      pour locked dwell
    W = {   450    0      550      0   true   1.0      % pour spot, cup level
            450    0      550      0   false  0.5      % unlock (pour 0 = still level)
            450    0      550     30   false  2.0      % tip 30 deg and hold: pouring
            450    0      550      0   false  1.0      % back to level
            450    0      550      0   true   0.5      % lock again
            350    0      650      0   true   1.0 };   % home
    T(2) = make('Pour', ...
        'Move to the pour spot, tip the cup 30 deg for 2 s, level it, return home.', W, P, lim);
end

function t = make(name, desc, W, P, lim)
    W = cellfun(@double, W);                            % numbers (true -> 1)
    N = size(W,1);
    t.name = name;  t.description = desc;
    t.xyz = W(:,1:3);  t.pour = W(:,4);  t.locked = W(:,5) ~= 0;  t.dwell = W(:,6);
    t.q = zeros(N,3);
    for i = 1:N
        [q, ok, msg] = arm_ik(t.xyz(i,:)/1e3, 0, P.arm);
        qd = q(1:3).' * 180/pi;
        if ~ok
            error('arm_trajectories:reach', '%s, waypoint %d: %s', name, i, msg);
        end
        out = qd < lim(:,1).' - 1e-6 | qd > lim(:,2).' + 1e-6;
        if any(out)
            j = find(out, 1);  names = {'base', 'shoulder', 'elbow'};
            error('arm_trajectories:limits', '%s, waypoint %d: %s %.1f deg outside [%g %g]', ...
                  name, i, names{j}, qd(j), lim(j,1), lim(j,2));
        end
        t.q(i,:) = qd;
    end
end
