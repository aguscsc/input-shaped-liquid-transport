function p = params()
%PARAMS  All numbers of the simulation, in one place (SI units: m, s, rad).
%
%   p = params() returns a struct. Every other function receives p and
%   reads what it needs from it; no function hard-codes a number.
%   To switch from the water cup to the aluminium ladle, edit only this file.

    %% Physics
    p.g = 9.81;          % gravity [m/s^2]

    %% cylinder
    p.R = 0.038;         % inner radius [m]
    p.h = 0.085;         % fill depth (bottom -> still surface) [m]
    p.hmax = 0.098;         % cup height [m]
    p.freeboard = p.hmax - p.h; % rim height above the still surface [m] 
    %% Liquid
    p.zeta = 0.005;      % damping ratio of slosh mode 1 (water, small cup)

    %% Slosh mode 1 of a cylinder
    % In the 2D tank the walls gave k = n*pi/L. In a cylinder the wall
    % condition is J1'(xi) = 0 (Bessel), whose first root is xi1 = 1.841.
    % Then k1 = xi1 / R plays the same role as k in w^2 = g k tanh(k h).
    p.xi1 = 1.841;       % first root of J1'(xi) = 0 [-]

    %% Move (1D, straight line) - same for every profile we compare
    p.D     = 0.40;      % distance [m]
    p.Tmove = 1.5;       % move time of the plain trapezoid [s]
    p.ta    = 0.5;       % acceleration time = deceleration time [s]
    p.t0    = 0.5;       % start of the move (a bit of rest first) [s]
    p.dt    = 1e-3;      % simulation time step [s]

    %% Arm geometry 
    p.arm.h  = 0.300;    % table -> shoulder axis [m]
    p.arm.l1 = 0.350;    % shoulder -> elbow [m]
    p.arm.l2 = 0.350;    % elbow -> gimbal centre [m]
    p.arm.Lg = 0.000;    % gimbal centre -> cup along the roll shaft [m]
    % Still surface height above the gimbal centre, along the cup axis z5.
    % The cup's inner bottom is 48 mm below the gimbal centre (CAD).
    p.surfOffset = p.h - 0.048;
end
