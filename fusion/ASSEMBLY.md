# 4 DOF arm: printed parts and how they go together

## Printed parts (10 STL files in `fusion/exports/`)

| Part | Holds | Print |
|---|---|---|
| Base | base MG996R (standing, shaft up) | flat, flange down |
| Turntable | screws onto the base servo horn, holds the shoulder MG996R | flat, disc down |
| Upper Arm (105 mm) | shoulder horn at one end, elbow MG996R at the other | flat |
| Forearm (100 mm) | elbow horn at one end, wrist SG90 at the other | flat |
| Hand | wrist horn, gripper SG90, rack guides | as exported |
| Gripper Cover | closes the top of the rack guide | flat |
| Pinion (12 teeth, module 1.5) | gripper SG90 horn | standing on its face, horn pocket up |
| Rack Left | finger 1, its teeth mesh with the top of the pinion | on its back, teeth up |
| Rack Right | finger 2, its teeth mesh with the bottom of the pinion | on its back, teeth up |
| Test Cube (25 mm) | the object the gripper is sized for | flat |

PLA, 0.2 mm layers, 30–40% infill, 4 walls for the arms. No supports needed. The servo windows have small bridges, which print fine.

## Screws
- MG996R tabs: M3 × 10 self-tapping screws (pilot holes 2.5 mm), 4 per servo.
- SG90 tabs: the 2 small screws from the servo bag (pilot holes 1.6 mm).
- Round MG996R horns: the small horn screws go through the horn into the printed part (4 holes on an 8.5 mm radius). If your horn's holes are different, drill new ones through the horn's holes.
- SG90 single-arm horns: press into the pocket, then 2 small screws or a thin wire through the 2 tie holes.
- Gripper cover: 3 × M2 × 8 self-tapping screws (pilot holes 1.6 mm).
- **Gripper horn:** cut the SG90 single-arm horn down to about 6 mm from the centre so it fits inside the pinion.

## Assembly order
1. **Centre every servo first.** Run the ESP32 sketch, or a servo tester, at these angles: base 90, shoulder 90, elbow 75, wrist 90, gripper 90 (middle). These are the MATLAB "home" angles.
2. **Base:** put the base MG996R into the cradle, shaft up, wire towards the cable exit. Screw down the 4 tabs.
3. **Turntable:** screw the round horn into the pocket underneath. Press it onto the base servo spline with the turntable pointing forward, then put the horn screw in through the hole in the middle.
4. **Shoulder servo:** slide it into the turntable from the side, under the tab plate, with the shaft facing the arm side. Screw the tabs to the plate.
5. **Upper arm:** screw the round horn into the pocket at the round end. Mount the elbow MG996R through the window at the other end, with the shaft on the same side as the pocket. Press the arm onto the shoulder spline so it points straight up, then put in the horn screw.
6. **Forearm:** horn into the round-end pocket. Mount the wrist SG90 through the window, shaft on the other side. Press onto the elbow spline pointing forward (horizontal).
7. **Hand:** SG90 arm horn into the pocket at the wrist hub, pointing along the hand. Mount the gripper SG90 through the mount plate from underneath. Press the hand onto the wrist spline in line with the forearm.
8. **Parallel gripper (rack and pinion):**
   - Push the cut-down horn into the pinion pocket and screw it on.
   - Set the gripper servo to its middle position (90).
   - Slide Rack Right into the lower guide and Rack Left into the upper guide. Set them so the two fingers are 25 mm apart and centred on the hand.
   - Press the pinion onto the servo spline between the two racks so its teeth mesh with both. Put in the horn screw.
   - Screw the Gripper Cover on top of the guide.
   - Turning the servo now moves both fingers the same amount in opposite directions. The opening goes from 10 to 40 mm and always stays centred, the same as in the MATLAB simulation. If the fingers close when you expect them to open, swap the servo direction in code.
9. Tie the servo wires along the arms. Leave slack at every joint.

Power the servos from a separate 6 V, 5 A supply (see `results/calculations.txt`).
