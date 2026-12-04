function T = pick_place_plan(P, dt)
%PICK_PLACE_PLAN  Pick a 25 mm cube at A, place it at B, return home.
%   Smooth quintic (5th order) joint trajectories: start and stop every move with zero
%   velocity and acceleration, so the servos are not jerked.
if nargin < 2, dt = 0.01; end
h = P.cube / 2;
A = [0.160  0.070 h];        % cube start (centre)
B = [0.080 -0.160 h];        % cube goal
up = 0.06;                   % approach height above the grip point
down = -90;                  % gripper pointing straight down

home = [0 90 -90 0];
wp = {  'home',        home,                    0.0,  'open'
        'above A',     ik(P, A + [0 0 up], down), 1.5, 'open'
        'at A',        ik(P, A, down),           1.0, 'open'
        'grip',        ik(P, A, down),           0.6, 'close'
        'lift',        ik(P, A + [0 0 up], down), 1.0, 'carry'
        'above B',     ik(P, B + [0 0 up], down), 1.8, 'carry'
        'at B',        ik(P, B, down),           1.0, 'carry'
        'release',     ik(P, B, down),           0.6, 'open'
        'leave',       ik(P, B + [0 0 up], down), 1.0, 'open'
        'home',        home,                    1.5, 'open' };
n = size(wp, 1);
Q = cell2mat(wp(:, 2));                    % n x 4 waypoint joint angles (deg)
tw = cumsum(cell2mat(wp(:, 3)))';          % waypoint times
t = 0:dt:tw(end);
[q, qd, qdd] = quinticpolytraj(Q', tw, t); % 4 x N each

T.t = t; T.q = q'; T.qd = qd'; T.qdd = qdd';
T.names = wp(:, 1); T.Q = Q; T.tw = tw; T.A = A; T.B = B;
N = numel(t);
T.grip = zeros(N, 1); T.carry = false(N, 1); T.cube = zeros(N, 3); T.tip = zeros(N, 3);
open_gap = 0.040; closed_gap = P.cube;
for k = 1:N
    seg = find(t(k) <= tw, 1); seg = max(seg, 2);
    mode = wp{seg, 4}; s = (t(k) - tw(seg - 1)) / (tw(seg) - tw(seg - 1));
    switch mode
        case 'open',  T.grip(k) = open_gap;
            if strcmp(wp{seg, 1}, 'release'), T.grip(k) = closed_gap + s * (open_gap - closed_gap); end
        case 'close', T.grip(k) = open_gap - s * (open_gap - closed_gap);
        case 'carry', T.grip(k) = closed_gap;
    end
    T.carry(k) = strcmp(mode, 'carry') || (strcmp(mode, 'close') && s > 0.6);
    T.tip(k, :) = fk_4dof(P, T.q(k, :));
end
% where the cube is: on the table at A, in the gripper while carried, then on the table at B
placed = false;
for k = 1:N
    if T.carry(k)
        T.cube(k, :) = T.tip(k, :);
    elseif placed || (k > 1 && T.carry(k - 1))
        placed = true; T.cube(k, :) = B;
    else
        T.cube(k, :) = A;
    end
end
end

function q = ik(P, p, phi)
[q, ok, why] = ik_4dof(P, p, phi);
if ~ok, error('Waypoint [%.3f %.3f %.3f] not reachable: %s', p, why); end
end
