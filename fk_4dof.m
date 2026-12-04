function [tip, pts, phi] = fk_4dof(P, q)
%FK_4DOF  Forward kinematics (closed form).
%   q   = [q1 q2 q3 q4] in degrees
%   tip = [x y z] of the gripper tip (m)
%   pts = 5x3 points: base, shoulder, elbow, wrist, tip
%   phi = gripper pitch from horizontal (deg)
q = deg2rad(q(:)');
u = @(th) [cos(th)*cos(q(1)), cos(th)*sin(q(1)), sin(th)];   % unit vector in the arm plane
p0 = [0 0 0];
p1 = [0 0 P.d1];
p2 = p1 + P.L2 * u(q(2));
p3 = p2 + P.L3 * u(q(2) + q(3));
p4 = p3 + P.L4 * u(q(2) + q(3) + q(4));
pts = [p0; p1; p2; p3; p4];
tip = p4;
phi = rad2deg(q(2) + q(3) + q(4));
end
