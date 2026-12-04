function simulate_arm(record)
%SIMULATE_ARM  3D animation of the pick-and-place task.
%   simulate_arm         -> plays in a figure window
%   simulate_arm(true)   -> also saves results\arm_sim.gif (runs without showing the window)
if nargin < 1, record = false; end
here = fileparts(mfilename('fullpath'));
P = arm_params();
T = pick_place_plan(P, 1/30);
f = figure('Name', '4 DOF arm - pick and place', 'Color', 'w', 'Position', [100 80 900 720]);
if record, set(f, 'Visible', 'off'); end
ax = axes(f);
gif = fullfile(here, 'results', 'arm_sim.gif');
if record && ~exist(fullfile(here, 'results'), 'dir'), mkdir(fullfile(here, 'results')); end
step = 1 + record;                                     % 15 fps when recording
segIdx = arrayfun(@(t) max(2, find(t <= T.tw, 1)), T.t);
yawA = deg2rad(T.Q(3, 1)); yaw = yawA; first = true;
for k = 1:step:numel(T.t)
    if T.carry(k), yaw = deg2rad(T.q(k, 1)); end
    o.cube = T.cube(k, :); o.cube_yaw = yaw; o.trail = T.tip(1:k, :); o.targets = [T.A; T.B];
    draw_arm(ax, P, T.q(k, :), T.grip(k), o);
    view(ax, 135, 24);
    title(ax, sprintf('t = %4.1f s    step: %s', T.t(k), T.names{segIdx(k)}), 'FontSize', 13);
    if record
        exportgraphics(f, gif, 'Append', ~first, 'Resolution', 70); first = false;
    else
        drawnow; pause(step / 30);
        if ~isvalid(f), return; end
    end
end
if record, fprintf('saved %s\n', gif); close(f); end
end
