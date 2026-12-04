%CALC_REPORT  All the design calculations for the 4 DOF arm.
%   Run:  calc_report       -> prints everything, writes results\calculations.txt and the figures.
clc; close all;
here = fileparts(mfilename('fullpath')); cd(here);
out = fullfile(here, 'results'); if ~exist(out, 'dir'), mkdir(out); end
logf = fullfile(out, 'calculations.txt'); if exist(logf, 'file'), delete(logf); end
diary(logf); diary on;
P = arm_params();
line = repmat('-', 1, 78);
fprintf('4 DOF DESK ARM - DESIGN CALCULATIONS   (%s)\n%s\n', datestr(now, 'yyyy-mm-dd HH:MM'), line);

%% 1. Geometry + DH table
fprintf('1) GEOMETRY\n');
fprintf('   shoulder height d1 = %.0f mm, upper arm L2 = %.0f mm, forearm L3 = %.0f mm, hand+gripper L4 = %.0f mm\n', ...
    1000 * [P.d1 P.L2 P.L3 P.L4]);
fprintf('\n   Standard DH table\n   %-3s %-12s %8s %8s %8s %8s   %s\n', 'i', 'joint', 'a(mm)', 'alpha', 'd(mm)', 'theta', 'limits (deg)');
J = {'base yaw', 'shoulder', 'elbow', 'wrist pitch'};
a = 1000 * [0 P.L2 P.L3 P.L4]; al = [90 0 0 0]; d = 1000 * [P.d1 0 0 0];
for i = 1:4
    fprintf('   %-3d %-12s %8.0f %8.0f %8.0f %8s   %4.0f .. %4.0f\n', i, J{i}, a(i), al(i), d(i), sprintf('q%d', i), P.qmin(i), P.qmax(i));
end

%% 2. Forward kinematics + Jacobian (symbolic)
fprintf('\n%s\n2) FORWARD KINEMATICS (symbolic, from the DH table)\n', line);
syms q1 q2 q3 q4 real; syms d1 L2 L3 L4 positive
A = @(a, al, d, th) [cos(th) -sin(th)*cos(al)  sin(th)*sin(al) a*cos(th);
                     sin(th)  cos(th)*cos(al) -cos(th)*sin(al) a*sin(th);
                     0        sin(al)          cos(al)         d;
                     0        0                0               1];
T04 = simplify(A(0, sym(pi)/2, d1, q1) * A(L2, 0, 0, q2) * A(L3, 0, 0, q3) * A(L4, 0, 0, q4));
p = T04(1:3, 4);
r = L2*cos(q2) + L3*cos(q2+q3) + L4*cos(q2+q3+q4);
fprintf('   r   = %s   (horizontal reach)\n', char(r));
fprintf('   x   = r*cos(q1)        check: %d\n', isAlways(simplify(p(1) - r*cos(q1)) == 0));
fprintf('   y   = r*sin(q1)        check: %d\n', isAlways(simplify(p(2) - r*sin(q1)) == 0));
fprintf('   z   = %s\n', char(p(3)));
fprintf('   phi = q2 + q3 + q4     (gripper pitch)\n');
Jx = simplify([jacobian(p, [q1 q2 q3 q4]); 0 1 1 1]);
dJ = simplify(det(Jx));
fprintf('\n   Jacobian for (x, y, z, phi):  det(J) = -L2*L3*sin(q3)*r      (check: %d)\n', ...
    isAlways(simplify(dJ + L2*L3*sin(q3)*r) == 0));
fprintf('   -> SINGULAR (the arm loses a direction) when\n');
fprintf('      sin(q3) = 0 : elbow fully straight (edge of the reach), or\n');
fprintf('      r = 0       : gripper tip right above the base axis (base angle undefined).\n');

% numeric FK check: analytic vs rigidBodyTree
robot = build_arm(P, true); robot0 = build_arm(P, false);
rng(1); errFK = 0;
for k = 1:500
    q = P.qmin + rand(1, 4) .* (P.qmax - P.qmin);
    Tm = getTransform(robot, deg2rad(q), 'hand');
    errFK = max(errFK, norm(Tm(1:3, 4)' - fk_4dof(P, q)));
end
fprintf('\n   check: closed-form FK vs Robotics Toolbox model, 500 random poses: max error %.2e mm\n', 1000 * errFK);

%% 3. Inverse kinematics check
fprintf('\n%s\n3) INVERSE KINEMATICS (closed form, elbow up)\n', line);
fprintf('   q1 = atan2(y, x)\n   rw = r - L4 cos(phi),  zw = z - d1 - L4 sin(phi)          (wrist point)\n');
fprintf('   cos(q3) = (rw^2 + zw^2 - L2^2 - L3^2) / (2 L2 L3),  q3 = -acos(...)\n');
fprintf('   q2 = atan2(zw, rw) - atan2(L3 sin q3, L2 + L3 cos q3),  q4 = phi - q2 - q3\n');
errIK = 0; nok = 0;
for k = 1:2000
    q = P.qmin + rand(1, 4) .* (P.qmax - P.qmin); q(3) = min(q(3), -1);
    [tp, ~, phi] = fk_4dof(P, q);
    [qi, ok] = ik_4dof(P, tp, phi);
    if ok
        nok = nok + 1; errIK = max(errIK, norm(fk_4dof(P, qi) - tp));
    end
end
fprintf('   check: FK -> IK -> FK on %d random reachable poses: max error %.2e mm\n', nok, 1000 * errIK);

%% 4. Workspace
fprintf('\n%s\n4) WORKSPACE (no part of the arm below the table)\n', line);
[g2, g3, g4] = ndgrid(linspace(P.qmin(2), P.qmax(2), 61), linspace(P.qmin(3), P.qmax(3), 61), linspace(P.qmin(4), P.qmax(4), 31));
G = [g2(:) g3(:) g4(:)];
R = zeros(size(G, 1), 2); keep = false(size(G, 1), 1);
for k = 1:size(G, 1)
    [~, pts] = fk_4dof(P, [0 G(k, :)]);
    keep(k) = all(pts(3:5, 3) >= 0);
    R(k, :) = [pts(5, 1) pts(5, 3)];
end
R = R(keep, :);
fprintf('   max reach from base axis : %.0f mm\n', 1000 * max(R(:, 1)));
fprintf('   max height               : %.0f mm\n', 1000 * max(R(:, 2)));
% reach on the table with gripper pointing down (picking)
rr = 0:0.001:0.35; okDown = false(size(rr));
for k = 1:numel(rr), [~, okDown(k)] = ik_4dof(P, [rr(k) 0 P.cube / 2], -90); end
fprintf('   pick from the table, gripper straight down: %.0f .. %.0f mm from the base axis\n', 1000 * min(rr(okDown)), 1000 * max(rr(okDown)));
for k = 1:numel(rr), [~, okDown(k)] = ik_4dof(P, [rr(k) 0 P.cube / 2], -45); end
fprintf('   pick from the table, gripper at -45 deg   : %.0f .. %.0f mm\n', 1000 * min(rr(okDown)), 1000 * max(rr(okDown)));
fprintf('   base turns -90..+90 deg -> working area = half ring in front of the robot\n');

f = figure('Visible', 'off', 'Position', [100 100 1100 450]);
subplot(1, 2, 1);
scatter(1000 * R(:, 1), 1000 * R(:, 2), 2, [0.93 0.42 0.62], 'filled'); hold on;
[~, pts] = fk_4dof(P, [0 90 -90 0]); plot(1000 * pts(:, 1), 1000 * pts(:, 3), 'k-o', 'LineWidth', 2);
yline(0, 'k'); axis equal; grid on; xlabel('reach r (mm)'); ylabel('height z (mm)');
title('Side view: every point the gripper tip can reach');
subplot(1, 2, 2);
th = linspace(-pi/2, pi/2, 60); rmax = max(R(:, 1)); rmin = 0.0;
fill(1000 * [rmax * cos(th) fliplr(rmin * cos(th))], 1000 * [rmax * sin(th) fliplr(rmin * sin(th))], ...
    [0.98 0.80 0.88], 'EdgeColor', [0.85 0.3 0.5]); hold on;
for k = 1:numel(rr), [~, okDown(k)] = ik_4dof(P, [rr(k) 0 P.cube / 2], -90); end
r1 = min(rr(okDown)); r2 = max(rr(okDown));
fill(1000 * [r2 * cos(th) fliplr(r1 * cos(th))], 1000 * [r2 * sin(th) fliplr(r1 * sin(th))], ...
    [0.93 0.42 0.62], 'EdgeColor', 'none', 'FaceAlpha', 0.8);
plot(0, 0, 'ks', 'MarkerFaceColor', 'k', 'MarkerSize', 10);
axis equal; grid on; xlabel('x (mm)'); ylabel('y (mm)');
title('Top view: light = reach, dark = can pick from table (pointing down)');
exportgraphics(f, fullfile(out, 'workspace.png'), 'Resolution', 130); close(f);

%% 5. Static torque (gravity) - the servo sizing
fprintf('\n%s\n5) SERVO TORQUE - holding still (gravity only), worst pose over the workspace\n', line);
[g2, g3, g4] = ndgrid(linspace(P.qmin(2), P.qmax(2), 37), linspace(P.qmin(3), P.qmax(3), 37), linspace(P.qmin(4), P.qmax(4), 19));
G = [zeros(numel(g2), 1) g2(:) g3(:) g4(:)];
tauMax = zeros(2, 4); worst = zeros(4, 4);
for w = 1:2
    rb = robot0; if w == 2, rb = robot; end
    for k = 1:size(G, 1)
        tau = abs(gravityTorque(rb, deg2rad(G(k, :))));
        upd = tau > tauMax(w, :);
        tauMax(w, upd) = tau(upd);
        if w == 2, worst(upd, :) = repmat(G(k, :), sum(upd), 1); end
    end
end
% hand calculation for the shoulder at full horizontal stretch (cross-check)
mL = [P.m_link2 P.m_mg996r P.m_link3 P.m_sg90 P.m_link4 P.m_gripper P.payload];
xL = [P.L2/2, P.L2, P.L2 + P.L3/2, P.L2 + P.L3, P.L2 + P.L3 + 0.01, P.L2 + P.L3 + P.c_gripper, P.L2 + P.L3 + P.L4 - 0.01];
hand = 9.81 * sum(mL .* xL);
fprintf('   hand check, shoulder, arm straight out horizontally:\n');
fprintf('     tau = g * sum(m_i * x_i) = 9.81 * %.4f kg*m = %.3f N*m = %.1f kg*cm\n', sum(mL .* xL), hand, hand / 0.0981);
fprintf('\n   %-12s %-8s %10s %10s %10s %8s %8s   %s\n', 'joint', 'servo', 'empty', 'with 100g', 'stall', 'load%', 'load%6V', 'verdict');
for i = 1:4
    pct = 100 * tauMax(2, i) / P.stall_Nm(i); pct6 = 100 * tauMax(2, i) / P.stall6_Nm(i);
    if i == 1
        v = 'no gravity load (vertical axis)';
    elseif pct <= 100 * P.safe_frac
        v = 'OK';
    elseif pct6 <= 100 * P.safe_frac
        v = 'OK only at 6 V';
    elseif pct < 100
        v = 'TIGHT: avoid long holds at full stretch';
    else
        v = 'TOO WEAK';
    end
    fprintf('   %-12s %-8s %7.1f kgcm %7.1f kgcm %7.1f kgcm %7.0f%% %7.0f%%   %s\n', J{i}, P.servo{i}, ...
        tauMax(1, i) / 0.0981, tauMax(2, i) / 0.0981, P.stall_Nm(i) / 0.0981, pct, pct6, v);
end
fprintf('   (stall = datasheet stall torque at 4.8 V; rule: continuous load below %.0f%% of stall)\n', 100 * P.safe_frac);
fprintf('   worst pose for the shoulder: q = [%.0f %.0f %.0f %.0f] deg\n', worst(2, :));

f = figure('Visible', 'off', 'Position', [100 100 760 420]);
bh = bar(categorical(J(2:4), J(2:4)), [tauMax(1, 2:4); tauMax(2, 2:4)]' / 0.0981, 'BarWidth', 0.8);
bh(1).FaceColor = [0.98 0.70 0.80]; bh(2).FaceColor = [0.85 0.25 0.50];
hold on;
for i = 2:4
    xpos = i - 1;
    plot(xpos + [-0.4 0.4], P.stall_Nm(i) / 0.0981 * [1 1], 'k-', 'LineWidth', 2);
    plot(xpos + [-0.4 0.4], P.safe_frac * P.stall_Nm(i) / 0.0981 * [1 1], 'k--', 'LineWidth', 1.2);
end
ylabel('torque (kg*cm)'); grid on;
legend({'arm only', 'with 100 g object', 'servo stall torque', '50% safe limit'}, 'Location', 'northeast');
title('Worst-case holding torque per joint vs servo strength');
exportgraphics(f, fullfile(out, 'torque.png'), 'Resolution', 130); close(f);

%% 6. Pick-and-place trajectory: speed + dynamic torque
fprintf('\n%s\n6) PICK AND PLACE TRAJECTORY (quintic polynomials between waypoints)\n', line);
Tp = pick_place_plan(P, 0.01);
fprintf('   cube from A = [%.0f %.0f] mm to B = [%.0f %.0f] mm, total time %.1f s\n', 1000 * Tp.A(1:2), 1000 * Tp.B(1:2), Tp.t(end));
fprintf('   waypoints (deg):\n');
for k = 1:numel(Tp.names)
    fprintf('     %-9s t=%4.1fs  q = [%6.1f %6.1f %6.1f %6.1f]   servo cmd = [%3.0f %3.0f %3.0f %3.0f]\n', Tp.names{k}, Tp.tw(k), Tp.Q(k, :), Tp.Q(k, :) + P.servo_offset);
end
tauDyn = zeros(numel(Tp.t), 4);
for k = 1:numel(Tp.t)
    rb = robot0; if Tp.carry(k), rb = robot; end
    tauDyn(k, :) = inverseDynamics(rb, deg2rad(Tp.q(k, :)), deg2rad(Tp.qd(k, :)), deg2rad(Tp.qdd(k, :)));
end
fprintf('\n   %-12s %12s %12s %8s %14s %8s\n', 'joint', 'max speed', 'servo max', 'use%', 'max torque', 'load%');
for i = 1:4
    fprintf('   %-12s %8.0f d/s %8.0f d/s %7.0f%% %9.2f kgcm %7.0f%%\n', J{i}, max(abs(Tp.qd(:, i))), P.speed_dps(i), ...
        100 * max(abs(Tp.qd(:, i))) / P.speed_dps(i), max(abs(tauDyn(:, i))) / 0.0981, 100 * max(abs(tauDyn(:, i))) / P.stall_Nm(i));
end
fprintf('   servo command = joint angle + [%d %d %d %d] deg (servo 0..180)\n', P.servo_offset);

f = figure('Visible', 'off', 'Position', [100 100 900 720]);
cols = [0.30 0.45 0.85; 0.85 0.25 0.50; 0.95 0.55 0.10; 0.25 0.65 0.35];
ttl = {'joint angle (deg)', 'joint speed (deg/s)', 'joint torque (kg*cm)'};
dat = {Tp.q, Tp.qd, tauDyn / 0.0981};
for s = 1:3
    subplot(3, 1, s); hold on;
    for i = 1:4, plot(Tp.t, dat{s}(:, i), 'Color', cols(i, :), 'LineWidth', 1.6); end
    for k = 2:numel(Tp.tw), xline(Tp.tw(k), ':', 'Color', [0.6 0.6 0.6]); end
    ylabel(ttl{s}); grid on; xlim([0 Tp.t(end)]);
    if s == 1, legend(J, 'Location', 'eastoutside'); title('Pick and place: what each servo has to do'); end
    if s == 3
        yline(P.safe_frac * P.stall_Nm(2) / 0.0981, 'k--', 'MG996R 50%'); xlabel('time (s)');
        yline(-P.safe_frac * P.stall_Nm(2) / 0.0981, 'k--');
    end
end
exportgraphics(f, fullfile(out, 'trajectory.png'), 'Resolution', 130); close(f);

%% 7. Power
fprintf('\n%s\n7) POWER SUPPLY\n', line);
fprintf('   MG996R stall current ~2.5 A each, SG90 ~0.7 A. Worst case 3 x 2.5 + 2 x 0.7 = %.1f A.\n', 3 * 2.5 + 2 * 0.7);
fprintf('   Normal moving: ~0.5-1 A per MG996R.  -> use a 5-6 V, 5 A supply for the servos,\n');
fprintf('   NOT the ESP32/USB 5 V pin. Connect grounds together. Add a 1000 uF capacitor across the servo supply.\n');
fprintf('%s\nfigures: results\\workspace.png, results\\torque.png, results\\trajectory.png\n', line);
diary off;
save(fullfile(out, 'results.mat'), 'P', 'tauMax', 'worst', 'Tp', 'tauDyn');
