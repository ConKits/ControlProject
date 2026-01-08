function [pEE]=robot(qt,param)

%% Robot parameters
% links lenghts
L1 = param.l1*100; L2 = param.l2*100;

% Unit twists of the joints T_i^{(i-1), (i-1)}
T0_1 = [1; 0; 0; 0; 0; 0];
T1_2 = [1; 0; 0; 0; L1; 0];

% Reference configurations of the joints H_i^{i-1}(0)
H0_1 = [eye(3), [0; 0; 0];
    0 0 0 1];
H1_2 = [eye(3), [0; 0; L1];
    0 0 0 1];
H2_E = [eye(3), [0; 0; L2];
    0 0 0 1];

unit_twists = {T0_1, T1_2};
H0s = {H0_1, H1_2, H2_E};

% Create figure and axes for the interactive robot
fig1 = figure('Name', 'Interactive 6-DOF Robot Manipulator', 'NumberTitle', 'off');
ax1 = axes('Parent', fig1, 'Projection', 'perspective'); % Set projection to perspective
hold(ax1, 'on');
grid(ax1, 'on');
axis(ax1, 'equal');
xlabel(ax1, 'X');
ylabel(ax1, 'Y');
zlabel(ax1, 'Z');
view(ax1, [-1, -0.2, 0.75]);

xlim(ax1, [-100, 100]);
ylim(ax1, [-100, 100]);
zlim(ax1, [-100, 100]);
axis(ax1, 'manual');


for i=1:length(qt)
%Calculate the configuration matrix and plot it.
Hs = direct_kinematics(unit_twists, H0s, qt(i,:)');
plot_robot(ax1, Hs);
pEE(i,:)=(Hs{end}(1:3, 4));
plot3(ax1, pEE(:, 1), pEE(:, 2), pEE(:, 3), 'k--', 'LineWidth', 2);
pause(0.1)
end
% xlim([-100 100]);
% ylim([-100 100]);
% zlim([-100 100]);
% axis(ax1, 'manual');

pEE=pEE/100;
end