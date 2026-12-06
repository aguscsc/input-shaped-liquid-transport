function [a, R] = cup_kinematics(q, qd, qdd, arm)
%CUP_KINEMATICS  Cup acceleration and orientation from joint angles, speeds, accelerations.
%
%   [a, R] = cup_kinematics(q, qd, qdd)        geometry from params()
%   [a, R] = cup_kinematics(q, qd, qdd, arm)   geometry given (p.arm). Use this
%       form inside MATLAB Function blocks: params.m cannot be code-generated.
%     q, qd, qdd  joint angles, speeds, accelerations [rad, rad/s, rad/s^2]
%                 (5x1, outputs 1..3 of the servo block "trapezoid planner")
%     a           acceleration of the cup frame origin (gimbal centre) in
%                 world axes [m/s^2], 3x1   -> replaces Plant/cup_acc
%     R           cup frame orientation (columns = cup axes in world), 3x3
%                                           -> replaces Plant/cup_R
%
%   Use it in a MATLAB Function block (it is code-generation friendly) and
%   feed a, R into the Slosh and Tilt blocks instead of the Simscape plant.
%   No measured data is differentiated: qd and qdd come straight from the
%   servo model, so a is clean.
%
%   Why it works (p = cup position = forward kinematics of q):
%       dp/dt   = J(q) qd
%       d2p/dt2 = J(q) qdd + sum_ij d2p/(dqi dqj) qdi qdj
%   Both terms are directional derivatives of p, computed here with small
%   steps along qdd and qd (5 forward-kinematics evaluations, no Jacobian
%   matrices needed):
%       J qdd        ~ [p(q + h qdd) - p(q - h qdd)] / (2h)
%       qd' H qd     ~ [p(q + h qd) - 2 p(q) + p(q - h qd)] / h^2

    if nargin < 4, P = params(); arm = P.arm; end
    h = 1e-4;
    q = q(:);  qd = qd(:);  qdd = qdd(:);

    T  = fk_cup(q, arm);
    p0 = T(1:3,4);
    R  = T(1:3,1:3);

    Tp = fk_cup(q + h*qdd, arm);   Tm = fk_cup(q - h*qdd, arm);
    Jqdd = (Tp(1:3,4) - Tm(1:3,4)) / (2*h);

    Tp = fk_cup(q + h*qd, arm);    Tm = fk_cup(q - h*qd, arm);
    quad = (Tp(1:3,4) - 2*p0 + Tm(1:3,4)) / h^2;

    a = Jqdd + quad;
end

function T = fk_cup(q, arm)
% Same DH table as arm_fk.m / dh_arm5.m, returning only 0T5 (the cup frame).
    %       theta          d       a       alpha
    DH = [ q(1)         , arm.h , 0      , -pi/2
           q(2) - pi/2  , 0     , arm.l1 ,  0
           q(3) + pi/2  , 0     , arm.l2 ,  0
           q(4) - pi/2  , 0     , 0      , -pi/2
           q(5) - pi/2  , arm.Lg, 0      , -pi/2 ];
    T = eye(4);
    for i = 1:5
        th = DH(i,1);  d = DH(i,2);  aa = DH(i,3);  al = DH(i,4);
        T = T * [cos(th) -cos(al)*sin(th)  sin(al)*sin(th) aa*cos(th)
                 sin(th)  cos(al)*cos(th) -sin(al)*cos(th) aa*sin(th)
                 0        sin(al)          cos(al)         d
                 0        0                0               1];
    end
end
