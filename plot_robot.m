function plot_robot(ax, Hs)
% Check if ax is a valid axes handle
if ~ishandle(ax) || ~strcmp(get(ax, 'Type'), 'axes')
    error('Invalid axes handle (programme interrupted)');
end
% Clear the axes without resetting properties
cla(ax);

% Number of frames (including the base frame)
num_frames = length(Hs);

% Extract positions and orientations
frame_positions = zeros(3, num_frames);
frame_orientations = cell(num_frames, 1);

for i = 1:num_frames
    H = Hs{i};
    frame_positions(:, i) = H(1:3, 4);
    frame_orientations{i} = H(1:3, 1:3); % Rotation matrix
end

% Extract X, Y, Z coordinates
X = frame_positions(1, :);
Y = frame_positions(2, :);
Z = frame_positions(3, :);

% Plot the links
plot3(ax, X, Y, Z, '-o', 'LineWidth', 8, 'MarkerSize', 6, 'MarkerFaceColor', 'r');

% Plot coordinate frames
scale = 100; % Adjust scale as needed
plotCoordinateFrame(ax, frame_positions(:, 1), frame_orientations{1}, scale); % Base frame
plotCoordinateFrame(ax, frame_positions(:, num_frames), frame_orientations{num_frames}, scale); % End-effector frame

% Keep the axis limits fixed
% xlim(ax, [-500, 500]);
% ylim(ax, [-500, 500]);
% zlim(ax, [-100, 1000]);


% Determine extents from current axes limits
xl = xlim(ax);
yl = ylim(ax);

% Create grid for surf (2x2 is enough)
[xg, yg] = meshgrid([xl(1), xl(2)], [yl(1), yl(2)]);
zg = ones(size(xg))*(-30);  % z = -100 plane

% Check for existing ground using tag, update if present
existing = findobj(ax, '-regexp', 'Tag', '^plot_robot_ground$');
if ~isempty(existing)
    hGround = existing(1);
    set(hGround, 'XData', xg, 'YData', yg, 'ZData', zg);
else
    % Create new transparent red ground; no edges, not pickable
    hGround = surf(ax, xg, yg, zg, ...
        'FaceColor', 'red', ...
        'EdgeColor', 'none', ...
        'FaceAlpha', 0.5, ...
        'Tag', 'plot_robot_ground', ...
        'HitTest', 'off', ...
        'PickableParts', 'none');
    % Keep ground behind other objects
    uistack(hGround, 'bottom');
end

% Set labels and grid
xlabel(ax, 'X');
ylabel(ax, 'Y');
zlabel(ax, 'Z');
grid(ax, 'on');
axis(ax, 'equal');

% No need to restore view since we're not changing it
end
