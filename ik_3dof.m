function [q, ok] = ik_3dof(x, y, phi, L, elbow)
% IK_3DOF  Analytical inverse kinematics of a planar 3-link arm.
%   Inputs : target (x,y), desired tool angle phi, link lengths L,
%            elbow = +1 (elbow-down) or -1 (elbow-up)
%   Outputs: q = [q1 q2 q3] (rad), ok = false if target unreachable

if nargin < 5, elbow = 1; end

% Step 1: find the wrist point (back off along the last link)
xw = x - L(3)*cos(phi);
yw = y - L(3)*sin(phi);

% Step 2: solve the 2-link problem for q2
c2 = (xw^2 + yw^2 - L(1)^2 - L(2)^2) / (2*L(1)*L(2));
if abs(c2) > 1
    q = [NaN NaN NaN];  ok = false;  return
end
s2 = elbow * sqrt(1 - c2^2);
q2 = atan2(s2, c2);

% Step 3: solve for q1
q1 = atan2(yw, xw) - atan2(L(2)*s2, L(1) + L(2)*c2);

% Step 4: q3 from the orientation
q3 = phi - q1 - q2;

q = [q1 q2 q3];  ok = true;
end
