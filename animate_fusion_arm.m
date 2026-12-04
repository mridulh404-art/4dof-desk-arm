function animate_fusion_arm(record)
%ANIMATE_FUSION_ARM  Pick-and-place with the real Fusion 360 parts (current design).
%   animate_fusion_arm        -> plays in a window: full view + gripper close-up side by side
%   animate_fusion_arm(true)  -> saves results\arm_pick_place.gif and results\gripper_closeup.gif
%   Needs fusion_model\ (python fusion\export_for_matlab.py).
if nargin < 1, record = false; end
here = fileparts(mfilename('fullpath'));
M = fusion_arm_load(); Lm = M.L; P = arm_params();
T = pick_place_plan(P, 1/30);
carryIdx = find(T.carry);
yawA = T.q(carryIdx(1), 1); yawB = T.q(carryIdx(end), 1);
gh = 1000 * T.grip / 2;

views = {'full', 'closeup'};
files = {fullfile(here, 'results', 'arm_pick_place.gif'), fullfile(here, 'results', 'gripper_closeup.gif')};
if ~record
    f = figure('Name', '4 DOF arm - current Fusion design', 'Color', 'w', 'Position', [60 80 1500 680]);
    ax = [subplot(1, 2, 1, 'Parent', f), subplot(1, 2, 2, 'Parent', f)];
    H = {scene(ax(1), M, T, 'full'), scene(ax(2), M, T, 'closeup')};
    for k = 1:numel(T.t)
        for v = 1:2, pose(ax(v), H{v}, M, Lm, T, k, gh(k), yawA, yawB, carryIdx, views{v}); end
        drawnow; pause(1/30);
        if ~isvalid(f), return; end
    end
    return
end
for v = 1:2
    if v == 1, pos = [80 80 900 720]; else, pos = [80 80 620 520]; end
    f = figure('Color', 'w', 'Position', pos, 'Visible', 'off');
    ax = axes(f, 'Position', [0.02 0.02 0.96 0.9]);
    H = scene(ax, M, T, views{v});
    first = true;
    for k = 1:(1 + v):numel(T.t)
        pose(ax, H, M, Lm, T, k, gh(k), yawA, yawB, carryIdx, views{v});
        exportgraphics(f, files{v}, 'Append', ~first, 'Resolution', 72); first = false;
    end
    close(f); fprintf('saved %s\n', files{v});
end
end

function H = scene(ax, M, T, view_)
hold(ax, 'on'); axis(ax, 'equal'); axis(ax, 'off');
patch(ax, 'XData', [-120 280 280 -120], 'YData', [-260 -260 160 160], 'ZData', [0 0 0 0], ...
      'FaceColor', [0.92 0.91 0.88], 'EdgeColor', 'none');
for g = -120:20:280, plot3(ax, [g g], [-260 160], [0.1 0.1], 'Color', [0.86 0.85 0.81]); end
for g = -260:20:160, plot3(ax, [-120 280], [g g], [0.1 0.1], 'Color', [0.86 0.85 0.81]); end
th = linspace(0, 2 * pi, 60);
plot3(ax, 1000 * T.A(1) + 16 * cos(th), 1000 * T.A(2) + 16 * sin(th), 0.3 + 0 * th, 'Color', [0.18 0.55 0.34], 'LineWidth', 2.5);
plot3(ax, 1000 * T.B(1) + 16 * cos(th), 1000 * T.B(2) + 16 * sin(th), 0.3 + 0 * th, 'Color', [0.75 0.22 0.17], 'LineWidth', 2.5);
H.tf = gobjects(numel(M.parts), 1);
for i = 1:numel(M.parts)
    H.tf(i) = hgtransform(ax);
    patch(H.tf(i), 'Vertices', M.parts(i).V, 'Faces', M.parts(i).F, 'FaceColor', M.parts(i).rgb, 'EdgeColor', 'none', ...
          'FaceLighting', 'gouraud', 'AmbientStrength', 0.45, 'DiffuseStrength', 0.7, 'SpecularStrength', 0.25);
end
H.trail = plot3(ax, nan, nan, nan, '-', 'Color', [0.23 0.49 0.85], 'LineWidth', 1.4);
H.title = title(ax, '', 'FontSize', 13, 'FontWeight', 'normal');
H.light = light(ax, 'Style', 'infinite', 'Position', [0.4 -0.6 1]);
light(ax, 'Style', 'infinite', 'Position', [-0.6 0.5 0.4], 'Color', [0.45 0.45 0.45]);
if strcmp(view_, 'full')
    xlim(ax, [-120 280]); ylim(ax, [-260 160]); zlim(ax, [-50 300]);
    view(ax, 135, 24); camtarget(ax, [70 -45 70]); camva(ax, 6.2);
else
    xlim(ax, [-400 600]); ylim(ax, [-600 400]); zlim(ax, [-300 600]);
    camproj(ax, 'perspective'); camva(ax, 6.5); camup(ax, [0 0 1]);
end
end

function pose(ax, H, M, Lm, T, k, gh, yawA, yawB, carryIdx, view_)
F = fusion_frames(Lm, T.q(k, :), gh);
if ~T.carry(k)                                         % cube on the table
    yaw = yawA; if k > carryIdx(end), yaw = yawB; end
    c = 1000 * T.cube(k, :);
    F.TestCube = [cosd(yaw) -sind(yaw) 0 c(1); sind(yaw) cosd(yaw) 0 c(2); 0 0 1 c(3); 0 0 0 1];
end
for i = 1:numel(M.parts), H.tf(i).Matrix = F.(M.parts(i).frame); end
tp = F.Hand * [Lm.L4; 0; 0; 1];
set(H.trail, 'XData', [H.trail.XData tp(1)], 'YData', [H.trail.YData tp(2)], 'ZData', [H.trail.ZData tp(3)]);
seg = T.names{max(2, find(T.t(k) <= T.tw, 1))};
if strcmp(view_, 'full')
    H.title.String = sprintf('4 DOF arm (Fusion 360 parts)   t = %4.1f s   %s', T.t(k), seg);
else
    w = F.Hand * [58; 0; 0; 1];                        % follow the gripper, look side-on at the finger gap
    zH = F.Hand(1:3, 3)'; xH = F.Hand(1:3, 1)';
    yH = F.Hand(1:3, 2)'; d = 0.75 * zH + 0.6 * yH + 0.12 * [0 0 1] - 0.1 * xH; d = d / norm(d);
    camtarget(ax, w(1:3)'); campos(ax, w(1:3)' + 1000 * d); camup(ax, [0 0 1]);
    H.title.String = sprintf('Rack-and-pinion gripper   %s   finger gap %.0f mm', seg, 2 * gh);
end
end
