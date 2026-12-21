# PDE4431 Industrial Manipulator Kinematics Modelling: R-R-P-R-R Pick and Place Arm

A fixed-base 5-joint robot arm, simulated in 3D, that picks three balls from the floor and places them on three shelves at different heights and positions.

The arm has a **telescopic upper arm**: the joint between the shoulder and the elbow is a prismatic (sliding) joint, so the arm can stretch out for far targets and pull in for near ones.

The three objects and where they go:

1. **Ball 1 (red)**: from the floor to the **low shelf** (0.20 m high)
2. **Ball 2 (orange)**: from the floor to the **mid shelf** (0.50 m high)
3. **Ball 3 (purple)**: from the floor to the **high shelf** (0.80 m high)

Everything is written in **Python**, using **NumPy** for the maths and **Matplotlib** for the 3D simulation.

## Demo video

**Watch on YouTube: https://youtu.be/tRXN2xLDT50**

The video explains the robot design, the DH parameters, the code and the full pick and place simulation.

## GitHub repository link

https://github.com/Havinesh-Kumar/PDE4431-Industrial-Manipulator-Kinematics-Modelling-Coursework.git

---

## Contents

- [Screenshots](#screenshots)
- [The robot](#the-robot)
- [The scene: balls and shelves](#the-scene-balls-and-shelves)
- [Repository structure](#repository-structure)
- [Installation](#installation)
- [How to run](#how-to-run)
- [Controls](#controls)
- [How I approached it](#how-i-approached-it)
- [DH parameters](#dh-parameters)
- [Where the link lengths are entered](#where-the-link-lengths-are-entered)
- [Forward kinematics](#forward-kinematics)
- [Inverse kinematics](#inverse-kinematics)
- [Motion planning](#motion-planning)
- [How the code works](#how-the-code-works)
- [Testing and results](#testing-and-results)
- [Limitations and future work](#limitations-and-future-work)

---

## Screenshots

**The full pick and place task**: the arm moves each ball from the floor to its shelf, then goes back home.

![Pick and place animation](images/pick_and_place.gif)

**The simulator window** during the task:

- **left**: the 3D view with the caption of the current step, the gripper path (dotted pink line) and a live readout of all joint values, the gripper position and the manipulability.
- **top right**: a graph of every joint over the whole task. The revolute joints are in degrees (left axis); the prismatic slide is the dashed green line in cm (right axis). The black line is the current time.
- **right**: buttons, a text box and sliders to control the arm by hand.

![Simulator window](images/simulator_window.png)

**DH frames** at the home position (x red, y green, z blue). Each frame sits on a joint, as given by the DH table.

![DH frames](images/dh_frames.png)

---

## The robot

The robot is a **fixed-base, 5-joint arm with joint sequence R-R-P-R-R** (R = revolute, P = prismatic).

![Joint sequence](images/robot_joints.png)

| # | Joint | Type | What it does | Range |
|---|---|---|---|---|
| 1 | Waist | Revolute | Turns the whole arm around the vertical axis of the base | -180° to 180° |
| 2 | Shoulder | Revolute | Lifts and lowers the upper arm | -30° to 150° |
| 3 | Upper-arm slide | **Prismatic** | Slides the upper arm out of its sleeve, so the upper arm is 0.30 m to 0.70 m long | 0 to 0.40 m |
| 4 | Elbow | Revolute | Bends the forearm | -170° to 10° |
| 5 | Wrist | Revolute | Tilts the gripper so it always points straight down | -150° to 150° |

| Part | Length |
|---|---|
| Base tower (floor to shoulder) | 0.35 m |
| Upper arm, fixed sleeve | 0.30 m |
| Upper arm, slide stroke | 0.40 m |
| Forearm (elbow to wrist) | 0.40 m |
| Tool (wrist to gripper centre) | 0.15 m |

**Why this design:**

- **The prismatic joint is in the upper arm.** Putting the slide between the shoulder and the elbow lets the arm change its reach without moving the elbow much. The far ball (0.85 m away on the floor) and the high shelf (0.80 m up) both need the arm fully stretched, while the near ball needs it pulled in.
- **Real robots use this idea.** The Stanford Arm (1969) and the Unimate (1961), two of the first industrial manipulators, both put a sliding joint straight after the shoulder to extend the reach.
- **The wrist keeps the gripper vertical.** The gripper points straight down for every pick and every place, so the ball always comes in from directly above.
- **One extra joint.** The arm has 5 joints but only needs to control 4 things (x, y, z and the tool angle). The spare joint (the slide) is chosen by a rule I made, explained in [Inverse kinematics](#inverse-kinematics).

## The scene: balls and shelves

The balls and shelves are placed around the robot in a half circle, so the waist has to turn a lot between picking and placing. Positions are given as distance from the robot base and angle around it (0° is the x axis).

| Object | Distance from base | Angle | Height of top | Picked from / placed at |
|---|---|---|---|---|
| Ball 1 (red) | 0.60 m | 120° | on floor | (-0.300, 0.520, 0.045) m |
| Ball 2 (orange) | 0.75 m | 150° | on floor | (-0.650, 0.375, 0.045) m |
| Ball 3 (purple) | 0.85 m | 175° | on floor | (-0.847, 0.074, 0.045) m |
| Low shelf | 0.70 m | -25° | 0.20 m | (0.634, -0.296, 0.245) m |
| Mid shelf | 0.55 m | 25° | 0.50 m | (0.498, 0.232, 0.545) m |
| High shelf | 0.50 m | 75° | 0.80 m | (0.129, 0.483, 0.845) m |

The balls have a radius of 4.5 cm. The z value in the last column is the centre of the ball, so the ball sits exactly on the floor or on the centre of the shelf top (top height + radius). Each shelf is a 22 cm square top on a single post.

## Repository structure

| File / folder | Purpose |
|---|---|
| `config.py` | **All the numbers**: link lengths, joint limits, DH table, home position, ball and shelf positions |
| `kinematics.py` | DH matrix, forward kinematics, Jacobian, manipulability, both inverse kinematics methods |
| `motion.py` | Builds the pick and place motion frame by frame (joint moves and straight-line moves) |
| `main.py` | **Main program**: the 3D simulator window with buttons, sliders and the joint graph; also saves the GIF |
| `test_arm.py` | Checks that the kinematics are correct and that every ball reaches its shelf |
| `requirements.txt` | Python packages needed |
| `images/` | The animation and screenshots used in this README |

## Installation

1. Install **Python 3.10 or newer** from [python.org](https://www.python.org/downloads/) (tick "Add Python to PATH").
2. Download this repository (**Code → Download ZIP**, then extract it) or clone it:
   ```
   git clone https://github.com/Havinesh-Kumar/PDE4431-Industrial-Manipulator-Kinematics-Modelling-Coursework.git
   cd PDE4431-Industrial-Manipulator-Kinematics-Modelling-Coursework
   ```
3. Install the required packages:
   ```
   pip install -r requirements.txt
   ```
   or individually:
   ```
   pip install numpy matplotlib pillow
   ```

## How to run

Run from the project folder:

```
python main.py
```

The simulator window opens with the arm at its home position. Press **Start pick & place** to run the full task.

Other ways to run it:

| Command | What it does |
|---|---|
| `python main.py` | Opens the 3D simulator |
| `python main.py --gif demo.gif` | Saves the full pick and place task as an animated GIF (no window) |
| `python test_arm.py` | Runs the checks on the kinematics and the task |

## Controls

| Control | Action |
|---|---|
| **Home** | Moves the arm back to the home position |
| **Floor** | Moves the gripper down to the first ball on the floor (inverse kinematics) |
| **Low shelf / Mid shelf / High shelf** | Moves the gripper to the top centre of that shelf (inverse kinematics) |
| **Start pick & place** | Runs the full task: all three balls from the floor to the shelves |
| **Pause / Play** | Pauses or continues the current motion |
| **Reset balls** | Puts the balls back on the floor and the arm at home |
| **Show DH frames** | Draws the x, y, z axes of every DH frame on the arm |
| **Show workspace** | Shows a cloud of 3000 points the gripper can reach |
| **Clear path** | Clears the dotted gripper path |
| **Go to x, y, z** | Type any point (for example `0.4, -0.4, 0.3`) and press Enter: the arm solves the inverse kinematics and moves there, or says the point is out of reach |
| **Sliders q1 to q5** | Move one joint at a time (forward kinematics); the readout shows the new gripper position |
| **Mouse drag** | Left-drag rotates the 3D view; right-drag zooms |

---

## How I approached it

1. **Chose the joint sequence.** The brief asks for at least 4 joints with one prismatic. I sketched a few layouts and picked R-R-P-R-R because a telescopic upper arm reaches both the far floor ball and the high shelf with short links, and it is a layout real arms have used.
2. **Wrote the DH table first.** I drew the frames on the arm, filled in the DH table, and put every length and limit in `config.py`, so the rest of the code never has a number typed in it.
3. **Forward kinematics and checks.** I wrote the DH matrix and chained the five matrices. I checked the result by hand at the home position, and later against my own closed-form equation (see [Forward kinematics](#forward-kinematics)).
4. **Inverse kinematics.** I solved it geometrically (cosine rule) first. Because the arm has one more joint than it needs, I added a rule to choose the slide. I then added a numerical method for the straight-line moves.
5. **Placed the scene.** I placed the balls and shelves around the robot, then used the tests to make sure every pick and place point is inside the joint limits.
6. **Motion and simulator.** I built the motion from smooth joint moves and straight-line moves, then built the 3D window with controls and the joint graph.
7. **Tested everything** with `test_arm.py` after every change.

---

## DH parameters

I used the **standard DH convention**. Each link's transform is:

```
A_i = Rot_z(θ_i) · Trans_z(d_i) · Trans_x(a_i) · Rot_x(α_i)
```

**Frame assignment:**

- **Frame 0**: on the floor at the centre of the base, z pointing up.
- **Frame 1**: at shoulder height (0.35 m up), turned with the waist.
- **Frame 2**: at the shoulder, z along the upper arm (the slide direction).
- **Frame 3**: at the elbow, at the end of the sliding upper arm. z is the elbow axis.
- **Frame 4**: at the wrist, x along the forearm.
- **Frame 5**: at the gripper centre, x along the tool (pointing down when picking).

**DH table:**

| Link i | Joint | Type | θ_i | d_i (m) | a_i (m) | α_i |
|---|---|---|---|---|---|---|
| 1 | Waist | R | **q1** | 0.35 | 0 | 90° |
| 2 | Shoulder | R | **q2** + 90° | 0 | 0 | 90° |
| 3 | Upper-arm slide | P | 0 | 0.30 + **q3** | 0 | -90° |
| 4 | Elbow | R | **q4** - 90° | 0 | 0.40 | 0 |
| 5 | Wrist | R | **q5** | 0 | 0.15 | 0 |

The joint variables are in **bold**. For the four revolute joints, the variable is in θ. For the prismatic joint, the variable is in d.

**Why the offsets:**

- **+90° on the shoulder**: so q2 is the angle of the upper arm above the horizontal (q2 = 0 means the arm points straight out).
- **0.30 m on the slide**: the fixed sleeve length. When q3 = 0 the upper arm is 0.30 m, and at full stroke (q3 = 0.40 m) it is 0.70 m.
- **-90° on the elbow**: so q4 = 0 means the forearm is in line with the upper arm, and a negative q4 bends the elbow up.

## Where the link lengths are entered

All the link lengths are entered **once**, at the top of [`config.py`](config.py) (lines 13 to 17):

```python
BASE_HEIGHT = 0.35      # d1 : floor -> shoulder
UPPER_MIN = 0.30        # fixed sleeve of the upper arm
UPPER_STROKE = 0.40     # slide of the upper arm (prismatic q3)
FOREARM = 0.40          # a4 : elbow -> wrist
TOOL = 0.15             # a5 : wrist -> gripper centre
```

These names are then used to build the DH table in the same file (joint types on line 28, DH table on lines 30 to 37):

```python
JOINT_TYPES = ["R", "R", "P", "R", "R"]

DH = [
    # theta_off      d_off         a           alpha
    [0.0,            BASE_HEIGHT,  0.0,        deg(90)],    # 1 waist     (R)
    [deg(90),        0.0,          0.0,        deg(90)],    # 2 shoulder  (R)
    [0.0,            UPPER_MIN,    0.0,        deg(-90)],   # 3 slide     (P)
    [deg(-90),       0.0,          FOREARM,    0.0],        # 4 elbow     (R)
    [0.0,            0.0,          TOOL,       0.0],        # 5 wrist     (R)
]
```

Each row holds the **fixed** part of θ, d, a and α. The joint value is added when the arm moves. The function `link_params` in `kinematics.py` does this: for a revolute joint it adds q to θ, and for the prismatic joint it adds q to d:

```python
def link_params(i, q):
    theta_off, d_off, a, alpha = cfg.DH[i]
    if cfg.JOINT_TYPES[i] == "R":
        return q + theta_off, d_off, a, alpha
    return theta_off, q + d_off, a, alpha        # prismatic: q is added to d
```

So to change the robot, I only edit `config.py`. The joint limits (lines 19 to 25), the home position (line 39) and the ball and shelf positions (lines 44 to 61) are in the same file. The forward kinematics, inverse kinematics, motion and drawing all read from it.

## Forward kinematics

Each row of the DH table gives one 4x4 matrix. Multiplying all five gives the pose of the gripper relative to the base:

![DH matrices](images/dh_matrices.png)

A2 and A4 look different from the plain DH form because of the +90° and -90° offsets: cos(q2 + 90°) = -sin q2, and cos(q4 - 90°) = sin q4.

The code does exactly this in `forward_kinematics` (`kinematics.py`), keeping every frame on the way so the simulator can draw each link:

```python
def forward_kinematics(q):
    T = np.eye(4)
    frames = [T]
    for i in range(len(q)):
        T = T @ dh_matrix(*link_params(i, q[i]))
        frames.append(T)
    return frames
```

**Gripper position as equations.** Multiplying the matrices out gives a simple result. All of joints 2 to 5 move the arm in one vertical plane, and the waist turns that plane:

```
Lu = 0.30 + q3                  (upper arm length)

r  =        Lu·cos(q2)
     + 0.40·cos(q2 + q4)
     + 0.15·cos(q2 + q4 + q5)   (distance out from the base)

z  = 0.35 + Lu·sin(q2)
     + 0.40·sin(q2 + q4)
     + 0.15·sin(q2 + q4 + q5)   (height)

x  = r·cos(q1)
y  = r·sin(q1)
```

The tool angle in that plane is q2 + q4 + q5 (-90° means pointing straight down). I checked these equations against the matrix code at 500 random joint values: they agree to within 1e-15 m.

**Check at the home position** q = (0°, 75°, 0.05 m, -105°, -60°):

Here Lu = 0.30 + 0.05 = 0.35 m, q2 + q4 = -30° and q2 + q4 + q5 = -90°.

| Part | r (out) | z (height) |
|---|---|---|
| Base tower | 0 | 0.350 |
| Upper arm, 0.35 m at 75° | 0.35·cos 75° = 0.091 | 0.35·sin 75° = 0.338 |
| Forearm, 0.40 m at -30° | 0.40·cos(-30°) = 0.346 | 0.40·sin(-30°) = -0.200 |
| Tool, 0.15 m at -90° | 0.15·cos(-90°) = 0 | 0.15·sin(-90°) = -0.150 |
| **Gripper** | **0.437 m** | **0.338 m** |

The simulator shows the gripper at (0.437, 0, 0.338) m at home, which matches.

**Jacobian.** The code also builds the 6x5 geometric Jacobian (`jacobian` in `kinematics.py`). For a revolute joint the column is (z × (p - o), z), and for the prismatic joint it is (z, 0), where z and o are the axis and origin of the frame before that joint and p is the gripper position. It is used by the numerical IK and for the **manipulability** w = sqrt(det(Jv·Jvᵀ)) shown in the readout. w goes to 0 when the arm is at a singularity (for example fully stretched), so a higher value means the arm can move more freely in every direction.

## Inverse kinematics

Forward kinematics answers: *"for these joint values, where is the gripper?"*
Inverse kinematics (IK) answers the opposite: *"I want the gripper **here**, so what should each joint be?"*
This is what the robot needs to pick a ball or reach a shelf. I solved it in two ways.

### Method 1: geometric (using triangles)

Used for every pick point, place point and button. The picture shows the whole method: the drawing on top, and the six steps with their equations underneath.

![IK geometry](images/ik_geometry.png)

The trick is to split the 3D problem into simple 2D steps. Each step is explained below, followed by a worked example with real numbers.

**Step 1: waist (top view).** Turn the arm to face the target. Looking down from above, the target is at (x, y), so the angle is

```
q1 = atan2(y, x)
```

After this, the whole arm works in one flat vertical plane (the side view), which makes the rest 2D.

**Step 2: find the wrist.** The gripper must point straight down, and the tool is 0.15 m long, so the wrist must be **0.15 m straight above the target**. Now the problem is only: *get the wrist to that point.*

**Step 3: the triangle.** In the side view, the shoulder, the elbow and the wrist make a triangle:

- one side is the upper arm, length **Lu = 0.30 + q3** (it changes with the slide)
- one side is the forearm, **0.40 m**
- the third side **D** is the straight distance from the shoulder to the wrist (red dashed line). D is known, because I know where the shoulder is (0.35 m up) and where the wrist must be.

**Step 4: choose the slide (my rule).** The arm has 5 joints but only 4 things to control (x, y, z and the gripper pointing down). That leaves one joint "free", so there are many possible answers. I fix it with a simple rule: **slide the upper arm until the elbow makes a right angle (90°)**. With a right angle, Pythagoras gives the upper-arm length straight away:

```
D² = Lu² + 0.40²
Lu = √(D² − 0.40²)
q3 = Lu − 0.30
```

So a far target makes the arm slide out, and a near target makes it pull in. A 90° elbow is also in the middle of its range, far from being fully stretched or fully folded (where an arm loses control in some directions).

**Step 5: shoulder angle.** In the right-angled triangle, the shoulder angle is the angle of the line D, plus the triangle's corner angle at the shoulder:

```
q2 = (angle of D above horizontal) + atan(0.40 / Lu)
```

**Step 6: elbow and wrist.** The elbow is the right angle, so **q4 = −90°** (bent upwards). The wrist then cancels the other angles so the gripper points straight down:

```
q5 = −90° − q2 − q4
```

(The angles add up along the arm: q2 + q4 + q5 is the gripper angle, and −90° is straight down.)

**Worked example: the low shelf**, target (0.634, −0.296, 0.245) m:

| Step | Calculation | Result |
|---|---|---|
| 1. Waist | atan2(−0.296, 0.634) | **q1 = −25.0°** |
| 2. Wrist point | distance out r = √(0.634² + 0.296²) = 0.70 m; wrist height = 0.245 + 0.15 = 0.395 m | wrist at r = 0.70, z = 0.395 |
| 3. D | from the shoulder (z = 0.35): across 0.70, up 0.045 → D = √(0.70² + 0.045²) | D = 0.701 m |
| 4. Slide | Lu = √(0.701² − 0.40²) = 0.576 m → q3 = 0.576 − 0.30 | **q3 = 27.6 cm** |
| 5. Shoulder | atan(0.045 / 0.70) + atan(0.40 / 0.576) = 3.7° + 34.8° | **q2 = 38.4°** |
| 6. Elbow, wrist | q4 = −90°; q5 = −90° − 38.4° + 90° | **q4 = −90°, q5 = −38.4°** |

Putting these back into the forward kinematics gives the target again, to within 1e-16 m.

**When the slide runs out.** For the furthest points (ball 3 and the high shelf), the rule asks for more than the 40 cm the slide has. Then the slide stays at 40 cm, and the elbow is no longer 90°. Its angle is found with the **cosine rule**, which is Pythagoras for a triangle without a right angle:

```
cos(q4) = (D² − Lu² − 0.40²) / (2 · Lu · 0.40)
```

The code (`ik_for_slide` and `choose_slide` in `kinematics.py`) does exactly these steps. If a point still cannot be reached inside the joint limits, the arm does not move and the screen says "Out of reach".

### Method 2: numerical (small steps)

Used for the straight-line moves (straight down to a ball, straight up, and so on). Instead of solving with triangles, it **corrects the joints a little at a time**:

1. Start from the joint values of the previous frame.
2. Use the forward kinematics to see where the gripper is now, and how far it is from where it should be (the error).
3. The **Jacobian** says how much the gripper moves when each joint moves a little. Use it to work out a small joint change that reduces the error.
4. Repeat until the error is less than 0.001 mm (usually 2 or 3 repeats).

The joint change in step 3 is

```
Δq = Jᵀ (J Jᵀ + λ² I)⁻¹ · error        with λ = 0.05
```

This is called **damped least squares** (Levenberg-Marquardt). The small number λ (the damping) keeps the steps from becoming huge when the arm is nearly straight.

**Why two methods?** The geometric method is exact and fast, so it is used to find each pick and place pose. For a straight-line move, though, the joints must change smoothly from one frame to the next. Starting the numerical method from the previous frame guarantees that, because it always finds the answer closest to where the arm already is.

**Joint values found by the IK** at each grip point (gripper pointing down at the centre of the ball):

| Target | q1 waist | q2 shoulder | q3 slide | q4 elbow | q5 wrist |
|---|---|---|---|---|---|
| Ball 1 on floor | 120.0° | 25.7° | 17.3 cm | -90.0° | -25.7° |
| Ball 2 on floor | 150.0° | 19.8° | 35.3 cm | -90.0° | -19.8° |
| Ball 3 on floor | 175.0° | 16.8° | 40.0 cm | -80.1° | -26.7° |
| Low shelf | -25.0° | 38.4° | 27.6 cm | -90.0° | -38.4° |
| Mid shelf | 25.0° | 70.1° | 21.1 cm | -90.0° | -70.1° |
| High shelf | 75.0° | 81.6° | 40.0 cm | -88.4° | -83.2° |

The elbow is at -90° wherever the 90° rule works. For ball 3 and the high shelf the slide is at its full 40 cm, so the elbow angle is worked out by the cosine rule instead.

## Motion planning

The task is built in `motion.py` as a list of frames at 30 frames per second. For each ball the steps are:

![Pick and place sequence](images/task_sequence.png)

- **Joint moves** (for example from above the ball to above the shelf): every joint moves together and they all start and stop at the same time. The time is set by the joint that has to move the most, using top speeds of 70°/s for the revolute joints and 0.20 m/s for the slide.
- **Straight-line moves** (going down to pick or place, and back up): the gripper moves in a straight vertical line, solved with the numerical IK at every frame. This stops the gripper from swinging into the ball or shelf from the side.
- **Quintic time scaling**: both kinds of move follow `s(t) = 10t³ - 15t⁴ + 6t⁵`, which goes from 0 to 1 with zero speed and zero acceleration at both ends. The arm starts and stops smoothly, with no jerk.
- **Carrying the ball**: while a ball is in the gripper, its position is set to the gripper position every frame (from the forward kinematics), so it moves with the arm.
- The arm approaches every ball and shelf from **12 cm above** it.

The whole task is 1092 frames, about 36 seconds.

## How the code works

Each file uses the one before it: `config.py` → `kinematics.py` → `motion.py` → `main.py`.

1. **`config.py`** holds every number: link lengths, limits, DH table and scene. Nothing else has a hard-coded length.
2. **`kinematics.py`**
   - `dh_matrix(θ, d, a, α)` builds one DH matrix.
   - `link_params(i, q)` puts the joint value into θ or d.
   - `forward_kinematics(q)` chains the five matrices and returns every frame.
   - `jacobian(q)` and `manipulability(q)` as above.
   - `ik(target)` is the geometric IK with the 90° elbow rule; `ik_numeric(target, q_start)` is the damped least squares IK.
3. **`motion.py`**: the `Motion` class stores, for every frame, the joint values, a caption, which ball is held and where all the balls are. `joint_move`, `line_move` and `wait` add frames. `pick_and_place()` builds the whole task.
4. **`main.py`**: the `ArmSim` class draws the world (floor grid, shelves, balls as 3D spheres) and the robot. On every frame it runs the forward kinematics and redraws each link between its frame origins:
   - base tower: frame 0 to frame 1
   - upper arm sleeve: shoulder to 0.30 m along the slide axis
   - sliding part: end of the sleeve to the elbow (its length changes with q3)
   - forearm: elbow to wrist
   - tool and gripper fingers: wrist to gripper centre

   The orange circles are revolute joints and the green square is the prismatic joint. The buttons call the IK, the sliders call the forward kinematics, and a timer plays the frames at 30 FPS.
5. **`test_arm.py`** checks it all (below).

## Testing and results

`python test_arm.py` runs these checks:

| Check | What it tests | Result |
|---|---|---|
| Home position | Gripper points straight down at home | Gripper at (0.437, 0, 0.338) m, pointing down |
| All targets | Every ball and shelf point (and 12 cm above each) is reachable inside the joint limits; IK then FK returns the same point | All 6 reachable, error about 1e-16 m |
| Random IK round trip | Random reachable points: IK then FK gives back the point | 261 of 261 points matched |
| Jacobian | Jacobian compared with a numerical (finite difference) derivative of the FK | Match |
| Full task | Runs the whole pick and place; each ball must end on the centre of its shelf | All three balls on their shelves, 1092 frames (36 s) |

Output:

```
home pose gripper at [ 0.437 -0.     0.338]
ball 1      reachable, IK->FK error 1.9e-16 m, slide 14.9 cm
ball 2      reachable, IK->FK error 2.1e-16 m, slide 33.5 cm
ball 3      reachable, IK->FK error 8.9e-17 m, slide 40.0 cm
Low shelf   reachable, IK->FK error 1.7e-16 m, slide 29.8 cm
Mid shelf   reachable, IK->FK error 5.6e-17 m, slide 29.9 cm
High shelf  reachable, IK->FK error 1.3e-16 m, slide 40.0 cm
random IK round trip: 261 reachable points all matched
Jacobian matches finite differences
pick and place: 1092 frames (36 s), all balls on shelves
ALL CHECKS PASSED
```

(The slide values in this output are for the approach point 12 cm above each target. The values at the grip point itself are in the IK table above.)

The joint graph in the simulator shows the slide changing from about 5 cm to 40 cm during the task, so the prismatic joint is used for every pick and place, not left fixed.

## Limitations and future work

- **No collision checking.** The path goes high enough to clear the shelves in this layout, but the code does not check if a link hits a shelf post. Adding this would let any layout be used safely.
- **Gripper always points down.** A sixth joint (wrist roll) would allow any gripper orientation.
- **No dynamics.** Move times come from top joint speeds; motor torque, payload and grip force are not modelled.
