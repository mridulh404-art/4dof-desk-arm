function P = arm_params()
%ARM_PARAMS  All design numbers of the 4 DOF desk arm in one place.
%   Lengths in metres, masses in kg, angles in degrees.
%   Joints: 1 base yaw, 2 shoulder pitch, 3 elbow pitch, 4 wrist pitch (+ gripper, not a DOF).
%   Angle convention: q2 is measured from horizontal (0 = arm pointing forward, 90 = straight up),
%   q3 and q4 are relative to the previous link, gripper pitch phi = q2+q3+q4 (-90 = pointing down).

% ---- geometry --------------------------------------------------------------------------
P.d1 = 0.080;    % table -> shoulder axis height
P.L2 = 0.105;    % shoulder axis -> elbow axis   (upper arm)
P.L3 = 0.100;    % elbow axis -> wrist axis      (forearm)
P.L4 = 0.070;    % wrist axis -> gripper tip     (hand + gripper, the tool point)

% ---- masses (PLA parts at 20-30% infill, datasheet servo masses) -------------------------
P.m_turntable = 0.060;
P.m_link2   = 0.030;     % printed upper arm
P.m_link3   = 0.025;     % printed forearm
P.m_link4   = 0.012;     % printed wrist bracket
P.m_mg996r  = 0.055;     % elbow servo sits at the elbow (end of the upper arm)
P.m_sg90    = 0.009;     % wrist servo sits at the wrist (end of the forearm)
P.m_gripper = 0.040;     % gripper incl. its own SG90
P.c_gripper = 0.045;     % gripper centre of mass, measured from the wrist axis
P.payload   = 0.100;     % object in the gripper (100 g)

% ---- joint limits (deg) = the 180 deg travel of each servo -------------------------------
P.qmin = [-90    0  -165  -90];
P.qmax = [ 90  180    15   90];
P.servo_offset = [90 0 165 90];   % servo angle (0..180) = q + offset

% ---- servos -------------------------------------------------------------------------------
P.servo     = {'MG996R', 'MG996R', 'MG996R', 'SG90'};
P.stall_Nm  = [0.92 0.92 0.92 0.176];   % 9.4 kg*cm (MG996R @4.8 V), 1.8 kg*cm (SG90)
P.stall6_Nm = [1.08 1.08 1.08 0.176];   % 11 kg*cm (MG996R @6 V)
P.speed_dps = [353 353 353 600];        % no-load speed: 0.17 s/60deg, 0.10 s/60deg
P.safe_frac = 0.50;                     % keep continuous load below 50% of stall

% ---- drawing sizes ------------------------------------------------------------------------
P.link_w = 0.026;  P.link_t = 0.012;
P.cube = 0.025;                         % test object: 25 mm cube
end
