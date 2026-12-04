# 4 DOF Desk Robot Arm

A 3D-printed 4-axis desk arm with a parallel (rack-and-pinion) gripper. It is designed in **MATLAB**, modelled in **Fusion 360**, checked against the MATLAB plan with the real CAD parts, and driven from a **web page** through an **ESP32**.

![The current Fusion 360 design running the MATLAB pick-and-place plan](results/arm_pick_place.gif)

| | |
|---|---|
| Joints | base yaw, shoulder, elbow, wrist pitch + gripper |
| Servos | 3 × MG996R (base, shoulder, elbow), 2 × SG90 (wrist, gripper) |
| Reach | 275 mm (picks from the table at 28–204 mm with the gripper pointing down) |
| Payload | 100 g |
| Gripper | rack and pinion, both fingers move together, 10–40 mm opening, always centred |
| Controller | ESP32 over WiFi, 6 V 5 A servo supply |

---

## Workflow

```mermaid
flowchart LR
    A["MATLAB<br/>arm_params.m<br/>kinematics, torque, plan"] --> B["Fusion 360<br/>ArmParts.py script<br/>builds every part"]
    B --> C["STL / STEP<br/>fusion/exports"]
    C --> D["export_for_matlab.py<br/>parts back in their joint frames"]
    D --> E["MATLAB<br/>verify_fusion_arm.m<br/>collisions, table, gripper"]
    E -->|problems| B
    E -->|all PASS| F["3D print + assemble<br/>fusion/ASSEMBLY.md"]
    D --> G["Web control page<br/>web/ (three.js)"]
    G -->|WiFi HTTP| H["ESP32<br/>arm_controller.ino"]
    H --> I["Servos<br/>real arm"]
```

1. **Design in MATLAB.** All numbers live in `arm_params.m`: link lengths, masses, joint limits and servo data. `calc_report` works out reach, holding torque and the trajectory.
2. **Build the parts in Fusion 360.** The `ArmParts` script builds the printable parts from the same numbers and exports STL and STEP files.
3. **Check the CAD in MATLAB.** `verify_fusion_arm` loads the real Fusion parts and runs the full pick-and-place. It checks collisions, table clearance and the gripper.
4. **Print and assemble.** Follow [fusion/ASSEMBLY.md](fusion/ASSEMBLY.md).
5. **Control it.** The web page shows the arm in 3D and sends the servo angles to the ESP32.

---

## Pictures

### The design

| Assembled (Fusion parts) | Parallel gripper: closed on the 25 mm cube / fully open |
|---|---|
| ![assembled](fusion/preview/assembled.png) | ![gripper](fusion/preview/gripper.png) |

![All printed parts, laid out the way they print](fusion/preview/parts.png)

### Simulation (current design: Fusion 360 parts, MATLAB plan)

| Rack-and-pinion gripper close-up: open, grip, carry, release | Whole task: pick at A (green), place at B (red) |
|---|---|
| ![gripper close-up](results/gripper_closeup.gif) | ![pick and place](results/fusion_sim.gif) |

### Calculations

| Workspace | Servo torque during the task |
|---|---|
| ![workspace](results/workspace.png) | ![torque](results/torque.png) |

![Joint trajectories](results/trajectory.png)

### Fusion parts checked in MATLAB

![Fusion parts in MATLAB, gripping at A and carrying to B](docs/images/fusion_in_matlab.png)

```
1. Dimensions   Fusion d1 L2 L3 L4 = 80 105 100 70 mm   MATLAB = 80 105 100 70 mm         -> PASS
2. Kinematics   Fusion parts vs fk_4dof, 2000 random poses: max error 0.0000 mm            -> PASS
3. Gripper      finger gap 10.0 .. 40.0 mm, 25.00 mm on the cube, centred, 95 deg servo turn -> PASS
   self-test    collision detector catches a cube pushed into the hand                    -> PASS
4. Motion       no part, servo or horn collides; lowest point 6.5 mm above the table      -> PASS
RESULT: the Fusion design WORKS with the MATLAB plan
```

### Web control page

| Control panel | Pick & place demo (cube carried from A to B) |
|---|---|
| ![web control page](docs/images/web_control.png) | ![web demo](docs/images/web_demo.png) |

---

## Quick start

### 1. MATLAB simulation (R2024b + Robotics System Toolbox)
```matlab
% open the repository folder in MATLAB first
animate_fusion_arm    % pick-and-place with the Fusion parts + gripper close-up
                      % (animate_fusion_arm(true) saves the two GIFs in results/)
simulate_arm          % quick stick-model animation (no CAD needed)
arm_gui               % sliders, move-to-point (IK), live servo torque
calc_report           % every calculation -> results/calculations.txt
```

### 2. Fusion 360 parts
1. Copy `fusion/ArmParts/` to `%APPDATA%\Autodesk\Autodesk Fusion 360\API\Scripts\`.
2. In Fusion, press Shift+S, choose ArmParts and click Run. It creates a "PARTS" design (laid out for printing) and an "ASSEMBLED" design, and exports to `fusion/exports/`.

Ready-made STL files and `4DOF_Arm_all_parts.step` are already in [fusion/exports](fusion/exports).

### 3. Check the Fusion design in MATLAB
```bash
python fusion/export_for_matlab.py      # needs numpy, scikit-image
```
```matlab
verify_fusion_arm          % report + animation with the real parts (about 6-8 min)
verify_fusion_arm(true)    % also saves results/fusion_sim.gif
```

### 4. Control page (works as a simulation with no hardware)
```bash
python web/serve.py        # opens http://localhost:8000/web/
```
- Joint sliders, a gripper slider (10–40 mm) and "Move there" (x, y, z, pitch, using the same IK as MATLAB).
- Home, the pick & place demo, and a cube you can pick up.
- It never sends a pose where the gripper would hit the table.
- Servo trim and gripper direction can be calibrated and are saved in the browser.

### 5. Real arm (ESP32)
1. In the Arduino IDE, choose the ESP32 Dev Module board and install the **ESP32Servo** library.
2. Set your WiFi name and password at the top of [esp32/arm_controller/arm_controller.ino](esp32/arm_controller/arm_controller.ino), then upload.
3. The serial monitor (115200 baud) prints the IP address. Type it into the web page, click **Connect**, and tick **Move the real arm**.

| Servo | ESP32 pin | Servo angle |
|---|---|---|
| Base MG996R | GPIO 13 | q1 + 90 |
| Shoulder MG996R | GPIO 14 | q2 |
| Elbow MG996R | GPIO 27 | q3 + 165 |
| Wrist SG90 | GPIO 26 | q4 + 90 |
| Gripper SG90 | GPIO 25 | 90 ± pinion turn |

> **Power:** run the servos from a separate 6 V, 5 A supply, never from the ESP32 pins. Join the grounds and put a 1000 µF capacitor across the servo supply. The ESP32 limits servo speed, and **STOP** makes every servo go limp.

---

## Key results ([results/calculations.txt](results/calculations.txt))

- **Reach:** 275 mm. Picks from the table with the gripper pointing down from 28 to 204 mm (at −45°: 70 to 252 mm).
- **Holding torque**, worst case (100 g at full stretch), as a share of stall torque:
  - shoulder 5.2 kg·cm: 56% of the MG996R at 4.8 V, 47% at 6 V, so **use 6 V**
  - elbow 27%
  - wrist 44%
- **Pick and place** takes 10 s with quintic trajectories. The servos stay under 30% of their top speed, and the peak dynamic shoulder torque is 4.0 kg·cm.
- **Singularities:** det J = −L2·L3·sin(q3)·r. They occur when the elbow is straight or the gripper is directly above the base.

---

## Repository layout

```
arm4dof/
├── arm_params.m           all design numbers
├── fk_4dof.m, ik_4dof.m   forward / inverse kinematics (closed form)
├── build_arm.m            rigidBodyTree model with masses and inertias
├── pick_place_plan.m      waypoints + quintic trajectories
├── animate_fusion_arm.m   animation with the Fusion parts (current design)
├── simulate_arm.m         stick-model animation   arm_gui.m   control panel
├── calc_report.m          calculations report and figures
├── verify_fusion_arm.m    checks the Fusion parts against the MATLAB plan
├── fusion_arm_load.m      loads fusion_model/   fusion_frames.m  part poses
├── fusion/
│   ├── ArmParts/          Fusion 360 script that builds every part
│   ├── exports/           STL + STEP files, ready to print
│   ├── preview/           offline renders
│   ├── check_arm.py       offline collision checker (voxels)
│   ├── export_for_matlab.py
│   └── ASSEMBLY.md        print settings, screws, assembly order
├── fusion_model/          parts in their joint frames (for MATLAB and the web page)
├── web/                   control page (three.js, works offline)
├── esp32/arm_controller/  ESP32 firmware
├── results/               calculations, figures, animations
└── docs/images/           screenshots
```

## Bill of materials

| Qty | Part |
|---|---|
| 3 | MG996R servo with round horn |
| 2 | SG90 micro servo with single-arm horn (the gripper horn is cut down to about 6 mm) |
| 1 | ESP32 dev board |
| 1 | 6 V 5 A power supply, 1000 µF capacitor |
| — | M3 × 10 self-tapping screws (MG996R tabs), 3 × M2 × 8 (gripper cover) |
| — | PLA filament |

Third-party code: [three.js](https://threejs.org) (MIT), bundled in `web/lib`.
