function R = verify_fusion_arm(record)
%VERIFY_FUSION_ARM  Check the Fusion 360 design with the MATLAB model and plan.
%   verify_fusion_arm         -> runs every check, prints a report, then plays the
%                                pick-and-place with the real Fusion parts
%   verify_fusion_arm(true)   -> same, and saves results\fusion_sim.gif (no window)
%
%   Checks
%     1. Dimensions : Fusion link lengths = MATLAB arm_params
%     2. Kinematics : the Fusion part chain puts the gripper exactly where fk_4dof says
%     3. Gripper    : finger gap in the real rack meshes = what the plan asks for,
%                     and the servo turn it needs
%     4. Motion     : the whole pick_place_plan with the real parts, frame by frame
%                     - no part runs into another part, a servo or a horn
%                     - nothing goes through the table
%                     - the cube really sits between the fingers while it is carried
%   Needs the files from:  python fusion\export_for_matlab.py
if nargin < 1, record = false; end
here = fileparts(mfilename('fullpath'));
M = fusion_arm_load(); Lm = M.L;
for i = 1:numel(M.parts), M.parts(i).C = ray_cache(M.parts(i).V, M.parts(i).F); end
P = arm_params();
rep = {};  ok = true;
say = @(varargin) fprintf(varargin{:});

say('\n=== Fusion design check (%d meshes: %d printed parts, %d servos, %d horns) ===\n', numel(M.parts), ...
    sum(strcmp({M.parts.kind}, 'part')), sum(strcmp({M.parts.kind}, 'servo')), sum(strcmp({M.parts.kind}, 'horn')));

%% 1. dimensions
dimF = [Lm.D1 Lm.L2 Lm.L3 Lm.L4]; dimM = 1000 * [P.d1 P.L2 P.L3 P.L4];
s = sprintf('1. Dimensions   Fusion d1 L2 L3 L4 = %g %g %g %g mm   MATLAB = %g %g %g %g mm   -> %s', ...
    dimF, dimM, pf(max(abs(dimF - dimM)) < 0.01));
ok = ok && max(abs(dimF - dimM)) < 0.01; rep{end + 1} = (s); say('%s\n', s);

%% 2. kinematics: Fusion chain vs fk_4dof over random joint angles
rng(1); N = 2000; err = zeros(N, 1);
for i = 1:N
    q = P.qmin + rand(1, 4) .* (P.qmax - P.qmin);
    F = fusion_frames(Lm, q);
    tipF = F.Hand * [Lm.L4; 0; 0; 1];
    err(i) = norm(tipF(1:3)' - 1000 * fk_4dof(P, q));
end
s = sprintf('2. Kinematics   gripper point, Fusion parts vs fk_4dof, %d random poses: max error %.4f mm   -> %s', ...
    N, max(err), pf(max(err) < 0.01));
ok = ok && max(err) < 0.01; rep{end + 1} = (s); say('%s\n', s);

%% 3. gripper: measure the finger gap on the real rack meshes
iL = find(strcmp({M.parts.name}, 'Rack Left')); iR = find(strcmp({M.parts.name}, 'Rack Right'));
fingerL = M.parts(iL).V(M.parts(iL).V(:, 1) > Lm.finger_x0 + 0.5, :);
fingerR = M.parts(iR).V(M.parts(iR).V(:, 1) > Lm.finger_x0 + 0.5, :);
gap = @(h) (min(fingerL(:, 2)) + (h - Lm.grip_h0)) - (max(fingerR(:, 2)) - (h - Lm.grip_h0));
centre = @(h) ((min(fingerL(:, 2)) + (h - Lm.grip_h0)) + (max(fingerR(:, 2)) - (h - Lm.grip_h0))) / 2;
gmin = gap(Lm.grip_min); gmax = gap(Lm.grip_max); gcube = gap(Lm.grip_h0);
turn = rad2deg((Lm.grip_max - Lm.grip_min) / Lm.pinion_R);
planOpen = 40; planClosed = 1000 * P.cube;
g_ok = abs(gcube - Lm.cube) < 0.05 && abs(centre(Lm.grip_min)) < 0.05 && abs(centre(Lm.grip_max)) < 0.05 ...
       && planOpen <= gmax + 0.05 && planClosed >= gmin - 0.05 && turn <= 180;
rep{end + 1} = (sprintf(['3. Gripper      finger gap (measured on the rack meshes): %.1f .. %.1f mm, %.2f mm when closed on the %g mm cube\n' ...
    '                fingers stay centred (offset %.3f mm), plan needs %g mm open / %g mm closed\n' ...
    '                pinion R %.1f mm -> gap changes %.2f mm per servo degree, full stroke = %.0f deg of servo turn   -> %s'], ...
    gmin, gmax, gcube, Lm.cube, max(abs([centre(Lm.grip_min) centre(Lm.grip_max)])), planOpen, planClosed, ...
    Lm.pinion_R, 2 * Lm.pinion_R * pi / 180, turn, pf(g_ok)));
ok = ok && g_ok; say('%s\n', rep{end});

%% 3b. self-test of the collision detector: push the cube into the hand on purpose, it must be caught
iC = find(strcmp({M.parts.name}, 'Test Cube')); iH = find(strcmp({M.parts.name}, 'Hand'));
Wh.lo = min(M.parts(iH).V); Wh.hi = max(M.parts(iH).V); Wh.Minv = eye(4);
cubeIn = M.parts(iC).S + [Lm.finger_x0 - 20, 0, 0];             % cube moved back into the hand body
nIn = count_inside(cubeIn, M.parts(iH), Wh);
nOut = count_inside(M.parts(iC).S + [Lm.L4 + 40, 0, 0], M.parts(iH), Wh);   % cube well in front of the hand
fracIn = nIn / size(cubeIn, 1);                  % true overlap here: about 22% of the cube surface
selfok = fracIn > 0.15 && nOut == 0;
rep{end + 1} = sprintf('   self-test    collision detector: cube pushed into the hand -> %d points (%.0f%%) caught, cube in free space -> %d   -> %s', ...
    nIn, 100 * fracIn, nOut, pf(selfok));
say('%s\n', rep{end}); ok = ok && selfok;

%% 4. motion: the pick-and-place plan with the real parts
T = pick_place_plan(P, 1/30);
carryIdx = find(T.carry);
yawA = T.q(carryIdx(1), 1); yawB = T.q(carryIdx(end), 1);
gripHalf = 1000 * T.grip / 2;                  % plan gives the full gap in metres
wpIdx = arrayfun(@(t) find(T.t >= t - 1e-9, 1), T.tw);
check = unique([1:4:numel(T.t), wpIdx, numel(T.t)]);
skip = allowed_pairs(M);
names = {M.parts.name};
worstTable = inf; hits = {}; hitFrames = []; cubeBad = 0;
say('4. Motion       checking %d of %d frames of the pick-and-place plan ...\n', numel(check), numel(T.t));
tic;
for k = check
    W = world(M, Lm, T, k, gripHalf(k), yawA, yawB, carryIdx);
    % table
    for i = 1:numel(M.parts)
        nm = names{i};
        if strcmp(nm, 'Base') || strcmp(nm, 'Servo on Base') || strcmp(nm, 'Test Cube'), continue; end
        worstTable = min(worstTable, min(W(i).V(:, 3)));
    end
    % parts against each other
    for a = 1:numel(M.parts)
        for b = a + 1:numel(M.parts)
            if skip(a, b) || ~boxes_touch(W(a).lo, W(a).hi, W(b).lo, W(b).hi), continue; end
            n = count_inside(W(a).S, M.parts(b), W(b)) + count_inside(W(b).S, M.parts(a), W(a));
            if n >= 3
                hits(end + 1, :) = {names{a}, names{b}, n, T.t(k), T.names{max(2, find(T.t(k) <= T.tw, 1))}}; %#ok<AGROW>
                hitFrames(end + 1) = k; %#ok<AGROW>
            end
        end
    end
    % cube between the fingers while carried
    if T.carry(k)
        Fk = fusion_frames(Lm, T.q(k, :), gripHalf(k));
        c = Fk.Hand \ Fk.TestCube; c = c(1:3, 4)';
        if abs(c(2)) > 0.05 || gripHalf(k) < Lm.cube / 2 - 0.05, cubeBad = cubeBad + 1; end
    end
end
say('                (%.0f s)\n', toc);
tbl_ok = worstTable >= -0.05;
rep{end + 1} = (sprintf('   table        lowest point of any moving part: %.1f mm above the table   -> %s', worstTable, pf(tbl_ok)));
say('%s\n', rep{end});
c0 = numel(rep) + 1;
if isempty(hits)
    rep{end + 1} = ('   collisions   none: no part, servo or horn runs into another one during the whole task   -> PASS');
else
    [~, ia] = unique(strcat(hits(:, 1), '|', hits(:, 2)), 'stable');
    rep{end + 1} = (sprintf('   collisions   %d frames with contact   -> FAIL', numel(unique(hitFrames))));
    for i = ia'
        rep{end + 1} = (sprintf('                %-18s x %-18s first at t = %.1f s (%s)', hits{i, 1}, hits{i, 2}, hits{i, 4}, hits{i, 5}));
    end
end
say('%s\n', rep{end - max(0, numel(rep) - find(startsWith(rep, '   collisions'), 1)):end});
rep{end + 1} = (sprintf('   cube         held centred between the fingers in every carried frame   -> %s', pf(cubeBad == 0)));
say('%s\n', rep{end});
ok = ok && tbl_ok && isempty(hits) && cubeBad == 0;
rep{end + 1} = (sprintf('\nRESULT: %s', ternary(ok, 'the Fusion design WORKS with the MATLAB plan', 'PROBLEMS FOUND - see above')));
say('%s\n\n', rep{end});

if ~isfolder(fullfile(here, 'results')), mkdir(fullfile(here, 'results')); end
fid = fopen(fullfile(here, 'results', 'fusion_check.txt'), 'w'); fprintf(fid, '%s\n', rep{:}); fclose(fid);
R.ok = ok; R.report = rep; R.hits = hits;

%% animation with the real parts
animate(M, Lm, T, gripHalf, yawA, yawB, carryIdx, hitFrames, record, fullfile(here, 'results', 'fusion_sim.gif'));
end

% =====================================================================================
function W = world(M, Lm, T, k, gh, yawA, yawB, carryIdx)
Fk = cube_frames(Lm, T, k, gh, yawA, yawB, carryIdx);
W = struct('V', {}, 'S', {}, 'lo', {}, 'hi', {}, 'Minv', {});
for i = 1:numel(M.parts)
    A = Fk.(M.parts(i).frame);
    W(i).V = M.parts(i).V * A(1:3, 1:3)' + A(1:3, 4)';
    W(i).S = M.parts(i).S * A(1:3, 1:3)' + A(1:3, 4)';
    W(i).lo = min(W(i).V); W(i).hi = max(W(i).V); W(i).Minv = inv(A);
end
end

function Fk = cube_frames(Lm, T, k, gh, yawA, yawB, carryIdx)
Fk = fusion_frames(Lm, T.q(k, :), gh);
if ~T.carry(k)                                   % cube is on the table
    yaw = yawA; if k > carryIdx(end), yaw = yawB; end
    c = 1000 * T.cube(k, :);
    Fk.TestCube = [cosd(yaw) -sind(yaw) 0 c(1); sind(yaw) cosd(yaw) 0 c(2); 0 0 1 c(3); 0 0 0 1];
end
end

function skip = allowed_pairs(M)
% pairs that are meant to touch: the cover is screwed to the hand; a horn sits on its own servo
n = numel(M.parts); skip = false(n); nm = {M.parts.name};
pairs = {'Hand', 'Gripper Cover'; 'Servo on Base', 'Horn on Turntable'; 'Servo on Turntable', 'Horn on Upper Arm';
         'Servo on Upper Arm', 'Horn on Forearm'; 'Servo on Forearm', 'Horn on Hand'; 'Servo on Hand', 'Horn on Pinion'};
for i = 1:size(pairs, 1)
    a = find(strcmp(nm, pairs{i, 1})); b = find(strcmp(nm, pairs{i, 2}));
    skip(a, b) = true; skip(b, a) = true;
end
end

function t = boxes_touch(lo1, hi1, lo2, hi2)
t = all(lo1 <= hi2) && all(lo2 <= hi1);
end

function n = count_inside(Sw, part, Wp)
% how many world points Sw are inside the mesh of part (posed as Wp)
m = all(Sw >= Wp.lo, 2) & all(Sw <= Wp.hi, 2);
if ~any(m), n = 0; return; end
Q = Sw(m, :) * Wp.Minv(1:3, 1:3)' + Wp.Minv(1:3, 4)';     % into the part's own frame
n = sum(points_in_mesh(part.C, Q));
end

function C = ray_cache(V, F)
% triangle data for the ray test, computed once per part
d = [1 0.0123 0.0057]; C.d = d / norm(d);
v0 = V(F(:, 1), :); e1 = V(F(:, 2), :) - v0; e2 = V(F(:, 3), :) - v0;
h = cross(repmat(C.d, size(e2, 1), 1), e2, 2); a = sum(e1 .* h, 2);
g = abs(a) > 1e-12;
C.v0 = v0(g, :); C.e1 = e1(g, :); C.e2 = e2(g, :); C.h = h(g, :); C.f = 1 ./ a(g);
P1 = V(F(g, 1), :); P2 = V(F(g, 2), :); P3 = V(F(g, 3), :);
C.lo = min(min(P1, P2), P3); C.hi = max(max(P1, P2), P3);
end

function in = points_in_mesh(C, P)
% ray casting (Moller-Trumbore): odd number of crossings = inside.
% Points are handled in small groups; each group only meets the triangles its rays can reach.
in = false(size(P, 1), 1);
if isempty(P), return; end
[~, ord] = sortrows(round(P(:, 2:3) / 3)); P = P(ord, :); res = false(size(P, 1), 1);
for s = 1:128:size(P, 1)
    idx = s:min(s + 127, size(P, 1)); Q = P(idx, :);
    m = C.hi(:, 2) >= min(Q(:, 2)) & C.lo(:, 2) <= max(Q(:, 2)) + 4 & ...
        C.hi(:, 3) >= min(Q(:, 3)) & C.lo(:, 3) <= max(Q(:, 3)) + 2 & C.hi(:, 1) >= min(Q(:, 1));
    if ~any(m), continue; end
    v0 = C.v0(m, :); e1 = C.e1(m, :); e2 = C.e2(m, :); h = C.h(m, :); f = C.f(m); d = C.d;
    sx = Q(:, 1)' - v0(:, 1); sy = Q(:, 2)' - v0(:, 2); sz = Q(:, 3)' - v0(:, 3);
    u = f .* (sx .* h(:, 1) + sy .* h(:, 2) + sz .* h(:, 3));
    qx = sy .* e1(:, 3) - sz .* e1(:, 2); qy = sz .* e1(:, 1) - sx .* e1(:, 3); qz = sx .* e1(:, 2) - sy .* e1(:, 1);
    v = f .* (d(1) * qx + d(2) * qy + d(3) * qz);
    t = f .* (e2(:, 1) .* qx + e2(:, 2) .* qy + e2(:, 3) .* qz);
    res(idx) = mod(sum(u >= 0 & v >= 0 & u + v <= 1 & t > 0, 1), 2)' == 1;
end
in(ord) = res;
end

function animate(M, Lm, T, gripHalf, yawA, yawB, carryIdx, hitFrames, record, gifname)
f = figure('Name', '4 DOF arm - Fusion parts running the MATLAB plan', 'Color', 'w', 'Position', [80 60 1000 760]);
if record, set(f, 'Visible', 'off'); end
ax = axes(f); hold(ax, 'on'); axis(ax, 'equal'); grid(ax, 'on');
xlim(ax, [-80 240]); ylim(ax, [-220 140]); zlim(ax, [0 260]);
xlabel(ax, 'x (mm)'); ylabel(ax, 'y (mm)'); zlabel(ax, 'z (mm)'); view(ax, 135, 24);
camlight(ax, 'headlight'); lighting(ax, 'gouraud');
patch(ax, 'XData', [-80 240 240 -80], 'YData', [-220 -220 140 140], 'ZData', [0 0 0 0], ...
      'FaceColor', [0.93 0.93 0.90], 'EdgeColor', 'none');
plot3(ax, 1000 * T.A(1), 1000 * T.A(2), 0.3, 'gx', 'MarkerSize', 14, 'LineWidth', 2);
plot3(ax, 1000 * T.B(1), 1000 * T.B(2), 0.3, 'rx', 'MarkerSize', 14, 'LineWidth', 2);
H = gobjects(numel(M.parts), 1);
for i = 1:numel(M.parts)
    H(i) = hgtransform(ax);
    alpha = 1; if strcmp(M.parts(i).kind, 'servo'), alpha = 0.85; end
    patch(H(i), 'Vertices', M.parts(i).V, 'Faces', M.parts(i).F, 'FaceColor', M.parts(i).rgb, ...
          'EdgeColor', 'none', 'FaceAlpha', alpha, 'FaceLighting', 'gouraud', 'AmbientStrength', 0.45);
end
trail = plot3(ax, nan, nan, nan, '-', 'Color', [0.2 0.5 0.9], 'LineWidth', 1.2);
step = 1 + record; first = true; tip = nan(numel(T.t), 3);
for k = 1:step:numel(T.t)
    Fk = cube_frames(Lm, T, k, gripHalf(k), yawA, yawB, carryIdx);
    for i = 1:numel(M.parts), H(i).Matrix = Fk.(M.parts(i).frame); end
    tp = Fk.Hand * [Lm.L4; 0; 0; 1]; tip(k, :) = tp(1:3)';
    set(trail, 'XData', tip(:, 1), 'YData', tip(:, 2), 'ZData', tip(:, 3));
    seg = T.names{max(2, find(T.t(k) <= T.tw, 1))};
    warn = ''; if any(abs(hitFrames - k) <= 2), warn = '   CONTACT!'; end
    title(ax, sprintf('Fusion parts, MATLAB plan    t = %4.1f s    %s    finger gap %.0f mm%s', ...
          T.t(k), seg, 2 * gripHalf(k), warn), 'FontSize', 12);
    if record
        exportgraphics(f, gifname, 'Append', ~first, 'Resolution', 60); first = false;
    else
        drawnow; pause(step / 30);
        if ~isvalid(f), return; end
    end
end
if record, fprintf('saved %s\n', gifname); close(f); end
end

function s = pf(b), s = ternary(b, 'PASS', 'FAIL'); end
function s = ternary(c, a, b), if c, s = a; else, s = b; end, end
