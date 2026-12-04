function arm_gui()
%ARM_GUI  Interactive control panel for the 4 DOF arm.
%   - sliders move each joint (forward kinematics)
%   - type a target x, y, z + gripper pitch and press "Move there" (inverse kinematics)
%   - "Pick & place demo" plays the planned task
%   - live readout: tip position, servo commands, holding torque of every servo
P = arm_params(); robot = build_arm(P, true);
S.q = [0 90 -90 0]; S.grip = 0.040; S.busy = false; S.target = [];
names = {'Base', 'Shoulder', 'Elbow', 'Wrist'};

fig = uifigure('Name', '4 DOF Arm - control panel', 'Position', [60 60 1220 720], 'Color', 'w');
gl = uigridlayout(fig, [1 2]); gl.ColumnWidth = {'2x', '1x'}; gl.BackgroundColor = 'w';
ax = uiaxes(gl); ax.BackgroundColor = 'w';
pn = uigridlayout(gl, [15 3]); pn.BackgroundColor = [0.98 0.95 0.97];
pn.RowHeight = {'fit', 45, 45, 45, 45, 'fit', 26, 26, 26, 26, 32, 32, 32, '1x', 'fit'};
pn.ColumnWidth = {80, '1x', 62};

t = uilabel(pn, 'Text', 'Joints (drag)', 'FontWeight', 'bold', 'FontSize', 14); place(t, 1, [1 3]);
sl = gobjects(1, 4); vl = gobjects(1, 4);
for i = 1:4
    place(uilabel(pn, 'Text', names{i}, 'FontWeight', 'bold'), i + 1, 1);
    sl(i) = uislider(pn, 'Limits', [P.qmin(i) P.qmax(i)], 'Value', S.q(i), ...
        'ValueChangingFcn', @(s, e) onSlide(i, e.Value), 'ValueChangedFcn', @(s, e) onSlide(i, s.Value));
    place(sl(i), i + 1, 2);
    vl(i) = uilabel(pn, 'Text', '', 'HorizontalAlignment', 'right'); place(vl(i), i + 1, 3);
end
t = uilabel(pn, 'Text', 'Move the gripper tip to (inverse kinematics)', 'FontWeight', 'bold', 'FontSize', 14);
place(t, 6, [1 3]);
lbl = {'x', 'y', 'z', 'pitch'}; unit = {'mm', 'mm', 'mm', 'deg'}; def = [160 70 12.5 -90];
ef = gobjects(1, 4);
for i = 1:4
    place(uilabel(pn, 'Text', lbl{i}), 6 + i, 1);
    ef(i) = uieditfield(pn, 'numeric', 'Value', def(i)); place(ef(i), 6 + i, 2);
    place(uilabel(pn, 'Text', unit{i}), 6 + i, 3);
end
b = uibutton(pn, 'Text', 'Move there', 'FontWeight', 'bold', 'BackgroundColor', [0.93 0.42 0.62], ...
    'FontColor', 'w', 'ButtonPushedFcn', @(~, ~) onMove()); place(b, 11, [1 3]);
b = uibutton(pn, 'Text', 'Open / close gripper', 'ButtonPushedFcn', @(~, ~) onGrip()); place(b, 12, [1 3]);
b = uibutton(pn, 'Text', 'Pick & place demo', 'ButtonPushedFcn', @(~, ~) onDemo()); place(b, 13, [1 3]);
info = uilabel(pn, 'Text', '', 'FontName', 'Consolas', 'VerticalAlignment', 'top', 'WordWrap', 'on');
place(info, 14, [1 3]);
status = uilabel(pn, 'Text', 'pitch -90 = gripper pointing down, 0 = pointing forward', 'WordWrap', 'on');
place(status, 15, [1 3]);
redraw(); view(ax, 135, 24);

    function onSlide(i, v)
        if S.busy, return; end
        S.q(i) = v; redraw();
    end

    function onGrip()
        if S.grip > 0.02, S.grip = 0.012; else, S.grip = 0.040; end
        redraw();
    end

    function onMove()
        if S.busy, return; end
        p = [ef(1).Value ef(2).Value ef(3).Value] / 1000;
        [qt, ok, why] = ik_4dof(P, p, ef(4).Value);
        if ~ok
            status.Text = sprintf('Cannot reach [%.0f %.0f %.0f] mm at pitch %.0f deg: %s', 1000 * p, ef(4).Value, why);
            status.FontColor = [0.8 0.1 0.1]; return;
        end
        status.Text = sprintf('Moving to [%.0f %.0f %.0f] mm, pitch %.0f deg', 1000 * p, ef(4).Value);
        status.FontColor = [0.1 0.5 0.2];
        S.target = p; animateTo(qt, 1.2);
    end

    function animateTo(qt, dur)
        S.busy = true; q0 = S.q; n = max(2, round(dur * 30));
        for k = 1:n
            s = k / n; s = 10 * s^3 - 15 * s^4 + 6 * s^5;      % smooth start + stop (quintic)
            S.q = q0 + s * (qt - q0); redraw(); drawnow limitrate; pause(1 / 30);
            if ~isvalid(fig), return; end
        end
        S.busy = false;
    end

    function onDemo()
        if S.busy, return; end
        animateTo([0 90 -90 0], 0.8);
        S.busy = true;
        T = pick_place_plan(P, 1/30);
        seg = arrayfun(@(tt) max(2, find(tt <= T.tw, 1)), T.t);
        yaw = deg2rad(T.Q(3, 1));
        for k = 1:numel(T.t)
            if ~isvalid(fig), return; end
            if T.carry(k), yaw = deg2rad(T.q(k, 1)); end
            S.q = T.q(k, :); S.grip = T.grip(k);
            o.cube = T.cube(k, :); o.cube_yaw = yaw; o.trail = T.tip(1:k, :); o.targets = [T.A; T.B];
            redraw(o); status.Text = sprintf('demo  t = %.1f s   %s', T.t(k), T.names{seg(k)});
            status.FontColor = [0.2 0.2 0.2];
            drawnow limitrate; pause(1 / 30);
        end
        S.grip = 0.040; S.busy = false;
    end

    function redraw(o)
        if nargin < 1
            o = struct();
            if ~isempty(S.target), o.targets = S.target; end
        end
        [az, el] = view(ax);
        draw_arm(ax, P, S.q, S.grip, o);
        view(ax, az, el);
        for jj = 1:4
            sl(jj).Value = min(max(S.q(jj), P.qmin(jj)), P.qmax(jj));
            vl(jj).Text = sprintf('%.0f%s', S.q(jj), char(176));
        end
        [tip, ~, phi] = fk_4dof(P, S.q);
        tau = abs(gravityTorque(robot, deg2rad(S.q)));
        pct = 100 * tau ./ P.stall_Nm;
        txt = {sprintf('tip  x=%5.0f  y=%5.0f  z=%5.0f mm', 1000 * tip), ...
               sprintf('gripper pitch %5.0f deg', phi), '', ...
               sprintf('servo cmd  %3.0f %3.0f %3.0f %3.0f  (0-180)', S.q + P.servo_offset), '', ...
               'holding torque with 100 g (stall %):'};
        for jj = 2:4
            warn = ''; if pct(jj) > 100 * P.safe_frac, warn = '  <- HIGH'; end
            txt{end + 1} = sprintf('  %-8s %4.1f kg*cm  %3.0f%%%s', names{jj}, tau(jj) / 0.0981, pct(jj), warn); %#ok<AGROW>
        end
        info.Text = txt;
    end
end

function place(h, row, col)
h.Layout.Row = row; h.Layout.Column = col;
end
