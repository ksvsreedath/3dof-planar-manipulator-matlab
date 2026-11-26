function [x, y, phi, joints] = fk_3dof(q, L)
% FK_3DOF  Forward kinematics of a planar 3-link revolute arm.
%   q = [q1 q2 q3] joint angles (rad),  L = [L1 L2 L3] link lengths
%   Returns end-effector position (x,y), orientation phi,
%   and joints = 4x2 matrix of [x y] for base, joint2, joint3, tip.

a1 = q(1);
a2 = q(1) + q(2);
a3 = q(1) + q(2) + q(3);

x1 = L(1)*cos(a1);           y1 = L(1)*sin(a1);
x2 = x1 + L(2)*cos(a2);      y2 = y1 + L(2)*sin(a2);
x  = x2 + L(3)*cos(a3);      y  = y2 + L(3)*sin(a3);
phi = a3;

joints = [0 0; x1 y1; x2 y2; x y];
end
