function robot = build_arm(P, withPayload)
%BUILD_ARM  Robotics System Toolbox model (rigidBodyTree) with masses and inertias.
%   Standard DH table (a, alpha, d, theta):
%     1: 0    +90deg  d1  q1      base yaw
%     2: L2    0      0   q2      shoulder
%     3: L3    0      0   q3      elbow
%     4: L4    0      0   q4      wrist  -> frame 4 = gripper tip
%   Every body frame sits at the FAR end of its link, x axis along the link.
if nargin < 2, withPayload = true; end
robot = rigidBodyTree('DataFormat', 'row', 'MaxNumBodies', 4);
robot.Gravity = [0 0 -9.81];

dh = [0     pi/2  P.d1  0;
      P.L2  0     0     0;
      P.L3  0     0     0;
      P.L4  0     0     0];
jn = {'base_yaw', 'shoulder', 'elbow', 'wrist'};
bn = {'turntable', 'upper_arm', 'forearm', 'hand'};

% mass parts per body:  {mass, centre [x y z] in body frame, rod length along x (0 = point)}
parts = cell(1, 4);
parts{1} = {P.m_turntable, [0 -0.03 0], 0};
parts{2} = {P.m_link2, [-P.L2/2 0 0], P.L2;   P.m_mg996r, [0 0 0], 0};
parts{3} = {P.m_link3, [-P.L3/2 0 0], P.L3;   P.m_sg90,   [0 0 0], 0};
parts{4} = {P.m_link4, [-P.L4 + 0.01 0 0], 0; P.m_gripper, [-(P.L4 - P.c_gripper) 0 0], 0};
if withPayload
    parts{4}(end + 1, :) = {P.payload, [-0.010 0 0], 0};
end

parent = robot.BaseName;
for i = 1:4
    b = rigidBody(bn{i});
    j = rigidBodyJoint(jn{i}, 'revolute');
    setFixedTransform(j, dh(i, :), 'dh');
    j.PositionLimits = deg2rad([P.qmin(i) P.qmax(i)]);
    b.Joint = j;
    [m, com, I] = combine_parts(parts{i});
    b.Mass = m; b.CenterOfMass = com;
    b.Inertia = [I(1,1) I(2,2) I(3,3) I(2,3) I(1,3) I(1,2)];   % about the body frame origin
    addBody(robot, b, parent);
    parent = bn{i};
end
end

function [m, com, I] = combine_parts(pp)
m = 0; s = [0 0 0]; I = zeros(3);
for k = 1:size(pp, 1)
    mk = pp{k, 1}; ck = pp{k, 2}; Lk = pp{k, 3};
    if Lk > 0
        Ic = diag([1e-7, mk * Lk^2 / 12, mk * Lk^2 / 12]);     % thin rod along x
    else
        Ic = 1e-7 * eye(3);                                   % small block ~ point mass
    end
    r = ck(:);
    I = I + Ic + mk * ((r' * r) * eye(3) - r * r');         % parallel axis theorem
    m = m + mk; s = s + mk * ck;
end
com = s / m;
end
