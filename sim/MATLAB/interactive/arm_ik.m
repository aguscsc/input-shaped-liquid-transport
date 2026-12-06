function [q, ok, msg] = arm_ik(xyz, pour, arm)

    if nargin < 2 || isempty(pour), pour = 0; end
    if nargin < 3, P = params(); arm = P.arm; end
    ok = true;  msg = '';

    x = xyz(1);  y = xyz(2);  z = xyz(3);
    l1 = arm.l1;  l2 = arm.l2;

    %  turn towards the target
    r = hypot(x, y);
    if r < 1e-9
        q1 = 0;                      % on the base axis: any q1 works, keep 0
    else
        q1 = atan2(y, x);
    end

    % shoulder + elbow: 
    dz = z - arm.h;
    D  = (r^2 + dz^2 - l1^2 - l2^2) / (2*l1*l2);
    if abs(D) > 1
        ok  = false;
        msg = sprintf('Out of reach: distance from shoulder %.3f m, reach %.3f to %.3f m', ...
                      hypot(r, dz), abs(l1 - l2), l1 + l2);
        D = max(min(D, 1), -1);      % closest pose: arm stretched / folded towards it
    end
    q3 = -asin(D);

    % q1, q2 and q3
    g  = -q3 - pi/2;
    a  = atan2(dz, r) - atan2(l2*sin(g), l1 + l2*cos(g));
    q2 = pi/2 - a;
    q2 = atan2(sin(q2), cos(q2));    % keep in (-pi, pi]

    % level the cup, then add the pour angle
    q4 = -(q2 + q3) + pour;
    q5 = 0;

    q = [q1; q2; q3; q4; q5];
end
