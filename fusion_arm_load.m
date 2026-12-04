function M = fusion_arm_load()
%FUSION_ARM_LOAD  Load the Fusion 360 parts (STL) for MATLAB.
%   The files come from fusion\exports (written by the ArmParts script in Fusion) and are put
%   back into each part's joint frame by:   python fusion\export_for_matlab.py
%   M.parts(i): name, frame (which joint frame it rides on), V, F (mm), rgb, kind, S (test points)
%   M.L       : D1 L2 L3 L4, pinion_R, grip_h0/min/max, cube, finger_x0, finger_tip (mm)
here = fileparts(mfilename('fullpath'));
d = fullfile(here, 'fusion_model');
if ~isfile(fullfile(d, 'parts.csv'))
    error(['No Fusion model found. In a terminal run:\n' ...
           '   python "%s"'], fullfile(here, 'fusion', 'export_for_matlab.py'));
end
t = readtable(fullfile(d, 'parts.csv'), 'TextType', 'string', 'Delimiter', ',');
lay = readtable(fullfile(d, 'layout.csv'), 'TextType', 'string', 'Delimiter', ',');
for i = 1:height(lay), M.L.(char(lay.key(i))) = lay.value(i); end

parts = cell(height(t), 1);
for i = 1:height(t)
    tr = stlread(fullfile(d, t.file(i)));
    V = tr.Points; F = tr.ConnectivityList;
    [V, ~, j] = uniquetol(V, 1e-6, 'ByRows', true, 'DataScale', 1); F = j(F);   % weld vertices
    if signed_volume(V, F) < 0, F = F(:, [1 3 2]); end                       % normals point out
    p.name  = char(t.name(i));
    p.frame = matlab.lang.makeValidName(erase(t.frame(i), ' '));
    p.V = V; p.F = F; p.rgb = [t.r(i) t.g(i) t.b(i)] / 255;
    if startsWith(p.name, 'Servo'), p.kind = 'servo';
    elseif startsWith(p.name, 'Horn'), p.kind = 'horn';
    else, p.kind = 'part'; end
    p.S = inner_samples(V, F, 0.3);
    parts{i} = p;
end
M.parts = [parts{:}];
end

function v = signed_volume(V, F)
a = V(F(:, 1), :); b = V(F(:, 2), :); c = V(F(:, 3), :);
v = sum(dot(a, cross(b, c, 2), 2)) / 6;
end

function S = inner_samples(V, F, depth, spacing)
% points just under the surface (depth mm inside), on a grid of about `spacing` mm over every
% triangle; used for the collision test. Sitting slightly inside means two parts that only
% touch face-to-face are not reported.
if nargin < 4, spacing = 2.0; end
a = V(F(:, 1), :); b = V(F(:, 2), :); c = V(F(:, 3), :);
n = cross(b - a, c - a, 2); area2 = vecnorm(n, 2, 2);
keep = area2 > 0.02; a = a(keep, :); b = b(keep, :); c = c(keep, :); n = n(keep, :) ./ area2(keep);
edge = max([vecnorm(b - a, 2, 2), vecnorm(c - b, 2, 2), vecnorm(a - c, 2, 2)], [], 2);
m = max(1, ceil(edge / spacing));                 % subdivisions per triangle
S = cell(max(m), 1);
for k = unique(m)'
    r = m == k;
    [I, J] = meshgrid(0:k - 1, 0:k - 1); ok = I + J <= k - 1;
    W1 = (I(ok) + 1/3) / k; W2 = (J(ok) + 1/3) / k; W0 = 1 - W1 - W2;   % centres of the sub-triangles
    A = a(r, :); B = b(r, :); Cc = c(r, :); N = n(r, :); nr = nnz(r);
    P = zeros(nr * numel(W0), 3);
    for t = 1:numel(W0)
        P((t - 1) * nr + (1:nr), :) = W0(t) * A + W1(t) * B + W2(t) * Cc - depth * N;
    end
    S{k} = P;
end
S = vertcat(S{:});
end
