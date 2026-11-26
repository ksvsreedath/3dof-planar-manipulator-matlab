%% 2D 3-DOF Revolute Manipulator : FK, IK, Simulation, Workspace
clear; clc; close all;

L = [1.0 0.8 0.5];                 % link lengths (m)
reach = sum(L);

%% 1) FORWARD KINEMATICS - several joint configurations
configs_deg = [  0    0    0;
                30   30   30;
                45  -60   30;
                90  -45  -45;
               -30   90  -30];
configs = deg2rad(configs_deg);

figure('Name','FK - multiple configurations'); hold on; axis equal; grid on;
colors = lines(size(configs,1));
for i = 1:size(configs,1)
    [x,y,phi,J] = fk_3dof(configs(i,:), L);
    plot(J(:,1), J(:,2), '-o', 'Color', colors(i,:), 'LineWidth', 2, ...
         'MarkerFaceColor','w', 'DisplayName', sprintf('Config %d',i));
    fprintf('Config %d: q = [%4d %4d %4d] deg -> x = %.3f, y = %.3f, phi = %.1f deg\n', ...
            i, configs_deg(i,:), x, y, rad2deg(phi));
end
xlabel('x (m)'); ylabel('y (m)'); title('Forward kinematics: arm poses');
legend('Location','best'); xlim([-reach reach]); ylim([-reach reach]);

%% 2) INVERSE KINEMATICS - check by round trip (FK -> IK -> FK)
fprintf('\n--- IK check ---\n');
target = [1.2, 0.9];  phi_t = deg2rad(40);
for elbow = [1 -1]
    [q, ok] = ik_3dof(target(1), target(2), phi_t, L, elbow);
    if ok
        [x,y,phi] = fk_3dof(q, L);
        fprintf('elbow %+d: q = [%.1f %.1f %.1f] deg -> FK gives (%.3f, %.3f), error = %.2e\n', ...
            elbow, rad2deg(q), x, y, norm([x y]-target));
    end
end

figure('Name','IK - two solutions'); hold on; axis equal; grid on;
names = {'Elbow down','Elbow up'}; k = 0;
for elbow = [1 -1]
    k = k + 1;
    q = ik_3dof(target(1), target(2), phi_t, L, elbow);
    [~,~,~,J] = fk_3dof(q, L);
    plot(J(:,1), J(:,2), '-o', 'LineWidth', 2, 'MarkerFaceColor','w', 'DisplayName', names{k});
end
plot(target(1), target(2), 'rx', 'MarkerSize', 12, 'LineWidth', 2, 'DisplayName','Target');
xlabel('x (m)'); ylabel('y (m)'); title('Inverse kinematics: two solutions, same target');
legend; xlim([-reach reach]); ylim([-reach reach]);

%% 3) SIMULATION - end-effector follows a circle (solved with IK)
N = 100;  t = linspace(0, 2*pi, N);
cx = 1.2; cy = 0.5; r = 0.5;
px = cx + r*cos(t);  py = cy + r*sin(t);
phi_des = deg2rad(30);

Q = zeros(N,3);
for i = 1:N
    [q, ok] = ik_3dof(px(i), py(i), phi_des, L, 1);
    if ~ok, error('Point %d is outside the workspace', i); end
    Q(i,:) = q;
end

figure('Name','Circle tracking'); 
subplot(1,2,1); hold on; axis equal; grid on;
plot(px, py, 'r--', 'LineWidth', 1.5);
for i = 1:5:N
    [~,~,~,J] = fk_3dof(Q(i,:), L);
    plot(J(:,1), J(:,2), '-', 'Color', [0.2 0.4 0.9 0.4]);
end
xlabel('x (m)'); ylabel('y (m)'); title('Arm sweeping a circle'); xlim([-reach reach]); ylim([-reach reach]);
subplot(1,2,2);
plot(t, rad2deg(unwrap(Q)), 'LineWidth', 1.5); grid on;
xlabel('Time parameter t (rad)'); ylabel('Joint angle (deg)');
legend('q_1','q_2','q_3'); title('Joint angles from IK');

%  animation
 figure; for i = 1:N
     [~,~,~,J] = fk_3dof(Q(i,:), L); clf; hold on; axis equal; grid on;
     plot(px,py,'r--'); plot_arm(J); xlim([-reach reach]); ylim([-reach reach]); drawnow;
 end

%% 4) WORKSPACE - random sampling of all joint angles
M = 20000;
lim = deg2rad([-170 170; -150 150; -150 150]);   % joint limits
Qs = lim(:,1)' + rand(M,3) .* (lim(:,2)-lim(:,1))';
P = zeros(M,2);
for i = 1:M
    [P(i,1), P(i,2)] = fk_3dof(Qs(i,:), L);
end

figure('Name','Workspace'); 
scatter(P(:,1), P(:,2), 2, 'filled'); axis equal; grid on; hold on;
th = linspace(0,2*pi,200);
plot(reach*cos(th), reach*sin(th), 'r--', 'LineWidth', 1.2);
xlabel('x (m)'); ylabel('y (m)');
title(sprintf('Reachable workspace (outer radius = %.2f m)', reach));
