function [q, ok, why] = ik_4dof(P, p, phi_deg)
%IK_4DOF  Inverse kinematics (closed form, elbow-up).
%   p       = [x y z] target for the gripper tip (m)
%   phi_deg = gripper pitch from horizontal (deg): -90 = pointing straight down, 0 = forward
%   q       = [q1 q2 q3 q4] (deg);  ok = reachable and inside the joint limits
%
%   Steps:  1) q1 = atan2(y, x)                       (turn the base towards the target)
%           2) wrist point = tip pulled back by L4 along the gripper direction
%           3) 2-link planar IK (law of cosines) for the shoulder + elbow
%           4) q4 = phi - q2 - q3                      (wrist makes the gripper angle)
x = p(1); y = p(2); z = p(3); phi = deg2rad(phi_deg);
q1 = atan2(y, x);
r  = hypot(x, y);
rw = r - P.L4 * cos(phi);                 % wrist point, horizontal distance from base axis
zw = z - P.d1 - P.L4 * sin(phi);          % wrist point, height above the shoulder axis
c3 = (rw^2 + zw^2 - P.L2^2 - P.L3^2) / (2 * P.L2 * P.L3);
why = '';
if abs(c3) > 1
    ok = false; why = 'out of reach';
    c3 = max(-1, min(1, c3));
else
    ok = true;
end
q3 = -acos(c3);                                               % elbow up
q2 = atan2(zw, rw) - atan2(P.L3 * sin(q3), P.L2 + P.L3 * cos(q3));
q4 = phi - q2 - q3;
q  = rad2deg([q1 q2 q3 q4]);
q(4) = mod(q(4) + 180, 360) - 180;
if ok && (any(q < P.qmin - 1e-6) || any(q > P.qmax + 1e-6))
    ok = false;
    bad = find(q < P.qmin - 1e-6 | q > P.qmax + 1e-6, 1);
    names = {'base', 'shoulder', 'elbow', 'wrist'};
    why = sprintf('%s joint limit (%.0f deg)', names{bad}, q(bad));
end
end
