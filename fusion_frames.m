function F = fusion_frames(Lm, q, grip)
%FUSION_FRAMES  Where every Fusion part sits for joint angles q, as 4x4 transforms (mm).
%   Lm   = layout numbers from fusion_arm_load (M.L)
%   q    = [q1 q2 q3 q4] in degrees, same convention as fk_4dof / arm_params
%   grip = half of the finger opening in mm (default: closed on the cube)
%   This is the same chain the Fusion script uses to assemble the parts.
if nargin < 3 || isempty(grip), grip = Lm.grip_h0; end
d = grip - Lm.grip_h0;                       % how far each rack has slid from "closed on the cube"
F.Base      = eye(4);
F.Turntable = Rz(q(1));
F.UpperArm  = Rz(q(1)) * Tr(0, 0, Lm.D1) * Ry(-q(2));
F.Forearm   = F.UpperArm * Tr(Lm.L2, 0, 0) * Ry(-q(3));
F.Hand      = F.Forearm * Tr(Lm.L3, 0, 0) * Ry(-q(4));
F.GripperCover = F.Hand;
F.Pinion    = F.Hand * Rx(-rad2deg(d / Lm.pinion_R));   % rack slides d -> pinion turns d/R
F.RackLeft  = F.Hand * Tr(0,  d, 0);
F.RackRight = F.Hand * Tr(0, -d, 0);
F.TestCube  = F.Hand * Tr(Lm.L4, 0, 0);                 % tool point = centre of the held cube
end

function M = Tr(x, y, z), M = eye(4); M(1:3, 4) = [x; y; z]; end
function M = Rz(a), c = cosd(a); s = sind(a); M = [c -s 0 0; s c 0 0; 0 0 1 0; 0 0 0 1]; end
function M = Ry(a), c = cosd(a); s = sind(a); M = [c 0 s 0; 0 1 0 0; -s 0 c 0; 0 0 0 1]; end
function M = Rx(a), c = cosd(a); s = sind(a); M = [1 0 0 0; 0 c -s 0; 0 s c 0; 0 0 0 1]; end
