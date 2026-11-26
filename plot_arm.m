function plot_arm(joints, style)
% PLOT_ARM  Draw the arm given the 4x2 joints matrix from fk_3dof.
if nargin < 2, style = 'b-o'; end
plot(joints(:,1), joints(:,2), style, 'LineWidth', 2, 'MarkerFaceColor', 'w');
end
