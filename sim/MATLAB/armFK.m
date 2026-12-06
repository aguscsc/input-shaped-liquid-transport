function T = armFK(q)
%ARMFK  Forward kinematics of the ARM6 assembly (arm6_assembly.step).
%
%   T = armFK(q)   q = [q1 q2 q3 q4 q5 q6]  (rad, rad, rad, rad, rad, m)
%
%   Joint axes were taken from the pin/bore cylinders in the STEP file:
%     q1  ax1_turret        yaw   about Z  through (0,0,*)
%     q2  ax2_upper_arm     pitch about Y  through (0,0,0.300)
%     q3  ax3_forearm       pitch about Y  through (0,0,0.650)
%     q4  ax4_gimbal_outer  pitch about Y  through (0.300,0,0.650)
%     q5  ax5_gimbal_inner  roll  about X  through (0.300,0,0.650)
%     q6  ax6_carriage      linear along X (rail_beam)
%
%   T is a struct of 4x4 homogeneous transforms that map CAD home-pose
%   coordinates (world, metres) to the current pose, one per body, so that
%   hgtransform('Matrix',T.<body>) moves the imported mesh directly.
%   T.cup also includes .cupFrame : pose of the cup frame (origin at the
%   gimbal centre, z along the cup axis).

T.rail_beam        = eye(4);
T.ax6_carriage     = trans([q(6) 0 0]);
T.ax1_turret       = T.ax6_carriage  * rotAbout([0 0 0],      'z', q(1));
T.ax2_upper_arm    = T.ax1_turret    * rotAbout([0 0 0.300],  'y', q(2));
T.ax3_forearm      = T.ax2_upper_arm * rotAbout([0 0 0.650],  'y', q(3));
T.ax4_gimbal_outer = T.ax3_forearm   * rotAbout([0.3 0 0.650],'y', q(4));
T.ax5_gimbal_inner = T.ax4_gimbal_outer * rotAbout([0.3 0 0.650],'x', q(5));
T.cup              = T.ax5_gimbal_inner;
T.cupFrame         = T.cup * trans([0.300 0 0.650]);   % cup frame in world
end

function M = trans(p), M = eye(4); M(1:3,4) = p(:); end

function M = rotAbout(c, ax, a)
ca = cos(a); sa = sin(a);
switch ax
    case 'x', R = [1 0 0; 0 ca -sa; 0 sa ca];
    case 'y', R = [ca 0 sa; 0 1 0; -sa 0 ca];
    case 'z', R = [ca -sa 0; sa ca 0; 0 0 1];
end
M = trans(c) * [R zeros(3,1); 0 0 0 1] * trans(-c);
end
