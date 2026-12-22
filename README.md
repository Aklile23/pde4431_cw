# PDE4431 CW2 – Industrial Manipulator Kinematics Modelling

A 4-joint **R-R-P-R** robot arm, simulated in Python in 3D with solid links. It picks **three objects from the floor** and places them on **three shelves** at different heights and locations.

**Video demonstration:** _[YouTube link here]_

![Robot releasing object 2 on shelf 2](screenshot.png)

## The robot

The robot is a short column with a boom on top that slides in and out (the prismatic joint), mounted on a fixed base at the origin (z up, floor at z = 0). It is the Stanford arm (R-R-P) from the lecture slides (slide 10) with a wrist joint added, so the boom tilts and extends like a crane, and the hand always points straight down at the object.

| Joint | Type | What it does |
|---|---|---|
| 1 | Revolute (θ1) | Base: rotates the whole robot about the vertical axis |
| 2 | Revolute (θ2) | Shoulder: tilts the boom up and down. θ2 is the boom's angle above horizontal |
| 3 | Prismatic (d) | The boom slides out along its own length, stroke 0 – 0.5 m |
| 4 | Revolute (θ4) | Wrist: tilts the hand. At θ4 = 0 the hand is in line with the boom. The tip of the hand is the end effector |

Link lengths: L1 = 0.5 m (base column, floor to shoulder), L2 = 0.5 m (boom when fully retracted), L3 = 0.2 m (hand). The boom is 0.5 m long retracted and 1.0 m fully extended. Link 2 has zero length (the shoulder and the start of the boom are at the same point), so it is not drawn.

The robot is drawn with solid parts placed on the joint positions from forward kinematics: a base turntable, a column, round housings at the shoulder and wrist, a square outer beam with a thinner inner beam that slides out of it (the prismatic joint), and a two-finger gripper. The end effector is the point between the fingertips.

## DH parameters (standard DH)

| Axis (i) | a<sub>i</sub> | α<sub>i</sub> | d<sub>i</sub> | θ<sub>i</sub> |
|---|---|---|---|---|
| 1 (R) | 0 | 90° | L1 | θ1 |
| 2 (R) | 0 | 90° | 0 | θ2 + 90° |
| 3 (P) | 0 | −90° | L2 + d | 0° |
| 4 (R) | L3 | 0° | 0 | θ4 − 90° |

- α1 = 90° twists z from vertical to horizontal, so the shoulder tilts the boom in a vertical plane.
- α2 = 90° twists z again so it points along the boom. Joint 3 is the prismatic joint: its variable d is added to the fixed length L2 and slides along that z axis.
- α3 = −90° twists z back to horizontal, so the wrist turns in the same vertical plane as the shoulder.
- The fixed +90° and −90° in the θ column only set where zero is: θ2 = 0 means the boom is horizontal, and θ4 = 0 means the hand is in line with the boom.

## How it works

- **Forward kinematics:**
  - `dh_transform(a, alpha, d, theta)` builds each link's 4×4 matrix (lecture slide 44).
  - The four matrices are multiplied together, ⁰T₄ = ⁰T₁·¹T₂·²T₃·³T₄, to get every joint position and the end effector.
- **Inverse kinematics:** given a target (x, y, z), with the hand pointing straight down:
  1. θ1 = atan2(y, x), the base angle (slide 52).
  2. The wrist must sit L3 directly above the target. Seen from the shoulder, the wrist is r = √(x² + y²) away horizontally and h = z + L3 − L1 vertically.
  3. θ2 = atan2(h, r), the angle between horizontal and the line from the shoulder to the wrist (positive when the wrist is higher than the shoulder).
  4. d = √(r² + h²) − L2, the length of that line minus the retracted boom.
  5. A target that needs d outside the 0 – 0.5 m stroke raises an error.
  6. θ4 = −90° − θ2, so the wrist cancels the boom's tilt and the hand stays vertical.
  7. Every IK answer is checked by running it back through forward kinematics (slide 54).
- **Pick-and-place task:** for each object the arm does these steps, and after the last object it returns home:
  1. approach (15 cm above the object)
  2. reach
  3. pick & lift
  4. carry to 15 cm above the shelf
  5. place
  6. release

  A carried object moves with the end effector. Each target is converted to joint values with IK, and the base turns the short way round between targets.
- **Independent study – smooth cubic trajectory (not taught in class):**
  - Joints are interpolated with the cubic polynomial s(t) = 3t² − 2t³ instead of a straight line.
  - Because s′(0) = s′(1) = 0, every joint starts and stops at zero speed, so motion speeds up and slows down smoothly instead of jerking.

## Scene (metres)

The three objects sit in a straight row on the floor, 0.5 m, 0.7 m and 0.9 m from the base. The base faces the same way for every pick-up and only the boom slides further out each time, which shows the prismatic joint at work. The shelves are at three heights in three directions.

| | Position (x, y, z) |
|---|---|
| Object 1 / 2 / 3 (floor) | (0.4, −0.3, 0) / (0.56, −0.42, 0) / (0.72, −0.54, 0) |
| Shelf 1 | (0.4, 0.4, **0.3**) |
| Shelf 2 | (0, 0.8, **0.6**) |
| Shelf 3 | (−0.45, 0.45, **0.9**) |

Each shelf is drawn as a 24 cm square board on four legs. The position in the table is the centre of the board's top surface.

## How to run

```
pip install numpy matplotlib
python robot.py
```

- **Floor / Shelf 1 / Shelf 2 / Shelf 3** buttons show the robot pose reaching each position.
- **Run task** animates the full sequence of moving all three objects onto their shelves.
- **Reset** puts the objects back on the floor, the robot back at home and the camera back to the default view. Drag with the mouse to rotate the view.
- Buttons are ignored while the robot is moving.

## Limitations

- This is a kinematics-only model. The solid parts are only for display: there is no gripper, dynamics or collision checking.
