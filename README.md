# 2D 3-DOF Revolute Manipulator (MATLAB)

Run `main.m`. No toolboxes needed.

| File | Purpose |
|------|---------|
| `main.m` | Runs everything: FK poses, IK check, circle tracking, workspace |
| `fk_3dof.m` | Forward kinematics: joint angles -> end-effector (x, y, phi) |
| `ik_3dof.m` | Analytical inverse kinematics (elbow-up / elbow-down) |
| `plot_arm.m` | Helper to draw the arm |

## Maths in short
FK: x = L1 cos(q1) + L2 cos(q1+q2) + L3 cos(q1+q2+q3), same with sin for y, phi = q1+q2+q3.

IK: wrist = tip - L3 [cos phi, sin phi]; then
cos(q2) = (xw^2 + yw^2 - L1^2 - L2^2) / (2 L1 L2);
q1 = atan2(yw, xw) - atan2(L2 sin q2, L1 + L2 cos q2);
q3 = phi - q1 - q2.
If |cos q2| > 1 the target is unreachable.
