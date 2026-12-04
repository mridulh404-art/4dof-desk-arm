function draw_arm(ax, P, q, grip_open, opts)
%DRAW_ARM  Draws the arm (3D boxes and cylinders) at joint angles q (deg).
%   grip_open = finger gap in metres (0 = closed on nothing).
%   opts.cube = [x y z] centre of the test cube to draw (or [] for none)
%   opts.trail = Nx3 tool path to draw (or [])
if nargin < 5, opts = struct(); end
if ~isfield(opts, 'cube'), opts.cube = []; end
if ~isfield(opts, 'trail'), opts.trail = []; end
if ~isfield(opts, 'targets'), opts.targets = []; end

cla(ax); hold(ax, 'on');
[~, pts] = fk_4dof(P, q);
qr = deg2rad(q);
nax = [-sin(qr(1)), cos(qr(1)), 0];          % joint axis direction (horizontal)

c.base = [0.25 0.25 0.28]; c.link = [0.93 0.42 0.62]; c.link2 = [0.98 0.60 0.74];
c.servo = [0.12 0.12 0.14]; c.grip = [0.35 0.35 0.38]; c.cube = [0.20 0.55 0.95];

% table
[X, Y] = meshgrid([-0.15 0.30], [-0.25 0.25]);
surf(ax, X, Y, zeros(size(X)), 'FaceColor', [0.94 0.92 0.88], 'EdgeColor', 'none', 'FaceAlpha', 0.9);
% base + turntable
cyl(ax, [0 0 0], [0 0 1], 0.055, 0.035, c.base);
cyl(ax, [0 0 0.035], [0 0 1], 0.045, 0.012, c.servo);
% shoulder bracket (two plates up to the shoulder axis)
for s = [-1 1]
    off = s * 0.022 * nax;
    box(ax, [0 0 0.045] + off, pts(2, :) + off, 0.04, 0.004, nax, c.link2);
end
% servos as joint hubs
cyl(ax, pts(2, :) - 0.02 * nax, nax, 0.016, 0.04, c.servo);     % shoulder MG996R
cyl(ax, pts(3, :) - 0.02 * nax, nax, 0.016, 0.04, c.servo);     % elbow MG996R
cyl(ax, pts(4, :) - 0.014 * nax, nax, 0.011, 0.028, c.servo);   % wrist SG90
% links
box(ax, pts(2, :), pts(3, :), P.link_w, P.link_t, nax, c.link);
box(ax, pts(3, :), pts(4, :), P.link_w * 0.9, P.link_t, nax, c.link);
% hand + gripper
d4 = (pts(5, :) - pts(4, :)) / norm(pts(5, :) - pts(4, :));
palm = pts(4, :) + 0.030 * d4;
box(ax, pts(4, :), palm, 0.022, 0.012, nax, c.link2);
box(ax, palm - 0.003 * d4, palm + 0.006 * d4, 0.012, 0.05, cross(d4, nax), c.grip);   % cross bar
g = max(grip_open, 0.004) / 2 + 0.003;
for s = [-1 1]
    a = palm + s * g * nax; b = pts(5, :) + s * g * nax;
    box(ax, a, b, 0.012, 0.005, cross(d4, nax), c.grip);
end
% test cube
if ~isempty(opts.cube)
    h = P.cube / 2;
    if ~isfield(opts, 'cube_yaw'), opts.cube_yaw = 0; end
    cubebox(ax, opts.cube, h, opts.cube_yaw, c.cube);
end
for k = 1:size(opts.targets, 1)
    t = opts.targets(k, :);
    plot3(ax, t(1) + 0.02 * cos(linspace(0, 2*pi, 40)), t(2) + 0.02 * sin(linspace(0, 2*pi, 40)), ...
        0.0005 + 0 * linspace(0, 1, 40), '-', 'Color', [0.2 0.6 0.3], 'LineWidth', 1.5);
end
if size(opts.trail, 1) > 1
    plot3(ax, opts.trail(:, 1), opts.trail(:, 2), opts.trail(:, 3), '-', 'Color', [0.85 0.2 0.2], 'LineWidth', 1.2);
end
axis(ax, 'equal'); grid(ax, 'on');
xlim(ax, [-0.10 0.28]); ylim(ax, [-0.22 0.22]); zlim(ax, [0 0.30]);
xlabel(ax, 'x (m)'); ylabel(ax, 'y (m)'); zlabel(ax, 'z (m)');
lighting(ax, 'gouraud'); material(ax, [0.75 0.55 0.08]);
if isempty(findobj(ax, 'Type', 'light')), camlight(ax, 'headlight'); end
end

% ---------------------------------------------------------------------------------------
function box(ax, a, b, w, t, n, col)
d = b - a; L = norm(d); if L < 1e-9, return; end
d = d / L; n = n - dot(n, d) * d; n = n / norm(n); m = cross(d, n);
V = zeros(8, 3); k = 0;
for i = [0 1], for j = [-1 1], for l = [-1 1]
    k = k + 1; V(k, :) = a + i * L * d + j * w / 2 * n + l * t / 2 * m;
end, end, end
F = [1 2 4 3; 5 6 8 7; 1 2 6 5; 3 4 8 7; 1 3 7 5; 2 4 8 6];
patch(ax, 'Vertices', V, 'Faces', F, 'FaceColor', col, 'EdgeColor', col * 0.6, 'LineWidth', 0.3);
end

function cyl(ax, c0, axisv, r, len, col)
axisv = axisv(:)' / norm(axisv);
[X, Y, Z] = cylinder(r, 24); Z = Z * len;
tmp = [1 0 0]; if abs(dot(tmp, axisv)) > 0.9, tmp = [0 1 0]; end
e1 = cross(axisv, tmp); e1 = e1 / norm(e1); e2 = cross(axisv, e1);
R = [e1; e2; axisv];
pts = [X(:) Y(:) Z(:)] * R + c0;
surf(ax, reshape(pts(:, 1), size(X)), reshape(pts(:, 2), size(X)), reshape(pts(:, 3), size(X)), ...
    'FaceColor', col, 'EdgeColor', 'none');
th = linspace(0, 2*pi, 25)';
for zz = [0 len]
    cap = (r * cos(th)) * e1 + (r * sin(th)) * e2 + c0 + zz * axisv;
    patch(ax, cap(:, 1), cap(:, 2), cap(:, 3), col, 'EdgeColor', 'none');
end
end

function cubebox(ax, c, h, yaw, col)
R = [cos(yaw) -sin(yaw) 0; sin(yaw) cos(yaw) 0; 0 0 1];
[a, b, d] = ndgrid([-h h], [-h h], [-h h]);
V = [a(:) b(:) d(:)] * R' + c;
F = [1 2 4 3; 5 6 8 7; 1 2 6 5; 3 4 8 7; 1 3 7 5; 2 4 8 6];
patch(ax, 'Vertices', V, 'Faces', F, 'FaceColor', col, 'EdgeColor', col * 0.6);
end
