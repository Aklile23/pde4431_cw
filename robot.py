import numpy as np
import matplotlib.pyplot as plt
from matplotlib.widgets import Button
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

# Link lengths
L1 = 0.5   # base column: floor to shoulder
L2 = 0.5   # boom when fully retracted
L3 = 0.2   # hand: wrist to end effector

def dh_transform(a, alpha, d, theta):
    ct, st = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)
    return np.array([
        [ct, -st*ca,  st*sa, a*ct],
        [st,  ct*ca, -ct*sa, a*st],
        [0,      sa,     ca,    d],
        [0,       0,      0,    1]
    ])

def dh_table(q):
    t1, t2, d, t4 = q
    return [
        (0,   np.pi/2, L1,     t1),            # 1 (R) base rotates about vertical z0
        (0,   np.pi/2, 0,      t2 + np.pi/2),  # 2 (R) shoulder tilts the boom up/down
        (0,  -np.pi/2, L2 + d, 0),             # 3 (P) boom slides out along its own length
        (L3,  0,       0,      t4 - np.pi/2),  # 4 (R) wrist tilts the hand
    ]

def forward_kinematics(q):
    """Return 5 points: the base, then the origin of each joint frame 1..4 (last point = end effector)."""
    T = np.eye(4)
    points = [T[:3, 3]]
    for row in dh_table(q):
        T = T @ dh_transform(*row)
        points.append(T[:3, 3])
    return np.array(points)

def pose(t1_deg, t2_deg, d, t4_deg):
    return np.array([np.radians(t1_deg), np.radians(t2_deg), d, np.radians(t4_deg)])

D_MAX = 0.5  # prismatic stroke 0..0.5 m

def inverse_kinematics(target):
    """(x, y, z) -> q = [theta1, theta2, d, theta4], with the hand pointing straight down."""
    x, y, z = target
    t1 = np.arctan2(y, x)                        # base angle (slide 52)
    r, h = np.hypot(x, y), z + L3 - L1           # wrist (L3 above the target) seen from the shoulder
    t2 = np.arctan2(h, r)                        # boom tilt: angle of the shoulder-to-wrist line
    d = np.hypot(r, h) - L2                      # boom extension: length of that line (Pythagoras)
    if d < 0 or d > D_MAX:
        raise ValueError(f'target {target} is out of reach')
    t4 = -np.pi/2 - t2                           # wrist cancels the tilt so the hand points down
    q = np.array([t1, t2, d, t4])
    assert np.allclose(forward_kinematics(q)[-1], target), 'IK check with FK failed'  # slide 54
    return q

# Scene (metres): 3 objects on the floor and 3 shelves at different heights/places
OBJECTS = [np.array(p) for p in ([0.4, -0.3, 0], [0.56, -0.42, 0], [0.72, -0.54, 0])]  # a row, 0.5 / 0.7 / 0.9 m from the base
SHELVES = [np.array(p) for p in ([0.4, 0.4, 0.3], [0, 0.8, 0.6], [-0.45, 0.45, 0.9])]
HOME = pose(0, 60, 0.0, -150)
LIFT = np.array([0, 0, 0.15])  # go 15 cm above a target before/after touching it
obj_pos = [o.copy() for o in OBJECTS]  # current object positions (they move when carried)

def bar(a, b, radius, sides):
    """Faces of a bar from point a to point b. sides=4 gives a square beam, sides=24 looks round."""
    axis = (b - a) / np.linalg.norm(b - a)                   # direction along the bar
    side1 = np.cross(axis, [0, 0, 1])                        # a direction across the bar
    if np.linalg.norm(side1) < 1e-6:                         # bar is vertical: any sideways direction works
        side1 = np.array([1.0, 0, 0])
    side1 = side1 / np.linalg.norm(side1)
    side2 = np.cross(axis, side1)                            # second direction across the bar
    angle = np.linspace(0, 2*np.pi, sides + 1) + np.pi/sides  # the shift makes a square beam sit flat
    outline = radius * (np.outer(np.cos(angle), side1) + np.outer(np.sin(angle), side2))
    A, B = a + outline, b + outline                          # the outline at each end of the bar
    walls = [[A[i], A[i+1], B[i+1], B[i]] for i in range(sides)]
    return walls + [A[:-1], B[:-1]]                          # side walls plus the two end caps

BODY, JOINT, SLIDER, GRIP, BOX = 'darkorange', 'dimgray', 'deepskyblue', 'navy', 'gold'
BOARD, LEG = 'burlywood', 'saddlebrown'

def shelf_parts():
    """Each shelf is a square board on four legs. Same format as the robot parts."""
    up = np.array([0, 0, 1.0])
    parts = []
    for shelf in SHELVES:
        floor = shelf * [1, 1, 0]                                   # the point on the floor under the shelf
        parts.append((shelf - 0.02*up, shelf, 0.17, 4, BOARD))      # board, 24 cm square, top surface at shelf height
        for dx, dy in [(-0.1, -0.1), (-0.1, 0.1), (0.1, -0.1), (0.1, 0.1)]:
            corner = floor + [dx, dy, 0]
            parts.append((corner, corner + (shelf[2] - 0.02)*up, 0.012, 4, LEG))
    return parts
BACKGROUND, WALL, FLOOR = '#eef1f5', '#f8f9fb', '#cfd6df'  # window, back walls and floor colours

def draw_robot(ax, q, title):
    ax.cla()
    ax.set_xlim(-1, 1); ax.set_ylim(-1, 1); ax.set_zlim(0, 1.3)
    ax.set_box_aspect((2, 2, 1.3))  # same scale on all three axes, so shapes are not squashed
    ax.set_xlabel('X (m)'); ax.set_ylabel('Y (m)'); ax.set_zlabel('Z (m)')
    ax.set_facecolor(BACKGROUND)
    ax.xaxis.set_pane_color(WALL); ax.yaxis.set_pane_color(WALL); ax.zaxis.set_pane_color(FLOOR)
    p = forward_kinematics(q)
    base, shoulder, wrist, tip = p[0], p[1], p[3], p[4]   # p[2] is the shoulder again (link 2 has no length)
    up = np.array([0, 0, 1.0])
    boom = (wrist - shoulder) / np.linalg.norm(wrist - shoulder)  # direction the boom points
    hand = (tip - wrist) / L3                                     # direction the hand points
    pin = np.array([np.sin(q[0]), -np.cos(q[0]), 0])              # horizontal axis the shoulder and wrist turn about
    sleeve = shoulder + boom * L2                                 # where the fixed part of the boom ends
    palm = tip - hand * 0.08                                      # where the two fingers start
    # each part: start point, end point, radius (m), number of sides, colour
    parts = [(base, base + 0.05*up, 0.16, 24, JOINT),                    # joint 1: base turntable
             (base + 0.05*up, shoulder, 0.07, 24, BODY),                 # link 1: column
             (shoulder - 0.09*pin, shoulder + 0.09*pin, 0.10, 24, JOINT),  # joint 2: shoulder
             (shoulder, sleeve, 0.065, 4, BODY),                         # boom, fixed outer beam
             (sleeve - 0.04*boom, sleeve, 0.08, 4, JOINT),               # collar at the end of the outer beam
             (sleeve, wrist, 0.04, 4, SLIDER),                           # joint 3: inner beam that slides out
             (wrist - 0.05*pin, wrist + 0.05*pin, 0.05, 24, JOINT),      # joint 4: wrist
             (wrist, palm, 0.02, 12, GRIP),                              # hand
             (palm - 0.06*pin, palm + 0.06*pin, 0.02, 4, GRIP),          # gripper palm
             (palm - 0.05*pin, tip - 0.05*pin, 0.012, 8, GRIP),          # gripper finger
             (palm + 0.05*pin, tip + 0.05*pin, 0.012, 8, GRIP)]          # gripper finger
    parts += [(o, o + 0.06*up, 0.042, 4, BOX) for o in obj_pos]         # the three objects, as small boxes
    parts += shelf_parts()
    faces, colors = [], []
    for a, b, radius, sides, color in parts:
        if np.linalg.norm(b - a) > 1e-6:  # skip the inner beam when the boom is fully retracted
            new = bar(a, b, radius, sides)
            faces += new
            colors += [color] * len(new)
    # one collection for everything, so nearer parts are drawn in front of farther ones
    # flat colours with thin outlines (no lighting), so a part keeps the same colour as it moves
    ax.add_collection3d(Poly3DCollection(faces, facecolors=colors, edgecolors='black', linewidths=0.3))
    ax.scatter(*tip, color='purple', s=40, label='End effector')
    for i, (x, y, z) in enumerate(SHELVES):
        ax.text(x, y, z + 0.12, f'Shelf {i+1}', ha='center', fontsize=8, fontweight='bold')
    for color, name in [(BODY, 'Links (column, boom)'), (JOINT, 'Revolute joints (base, shoulder, wrist)'),
                        (SLIDER, 'Prismatic joint (boom slides out)'), (GRIP, 'Hand and gripper'), (BOX, 'Objects'), (BOARD, 'Shelves')]:
        ax.plot([], [], [], color=color, lw=5, label=name)  # legend entries
    ax.legend(loc='upper left', bbox_to_anchor=(-0.08, 1.0), fontsize=8, facecolor='white', framealpha=0.9)
    x, y, z = np.round(tip, 2) + 0.0  # + 0.0 stops a tiny rounding error printing as -0.00
    ax.set_title(f'{title}\nEnd effector = ({x:.2f}, {y:.2f}, {z:.2f}) m', fontweight='bold')
    plt.draw()

def move(ax, q_a, q_b, carry, title, steps=12):
    """Move joints from q_a to q_b; object number `carry` (or None) rides on the tip."""
    dq = q_b - q_a
    dq[0] = (dq[0] + np.pi) % (2 * np.pi) - np.pi  # base turns the short way round
    # Independent study (not taught in class): cubic polynomial trajectory s(t) = 3t^2 - 2t^3.
    # s(0)=0, s(1)=1, s'(0)=s'(1)=0, so instead of linear interpolation every joint
    # speeds up and slows down smoothly, with no sudden start or stop.
    for t in np.linspace(0, 1, steps):
        s = 3*t**2 - 2*t**3
        q = q_a + dq * s
        if carry is not None:
            obj_pos[carry] = forward_kinematics(q)[-1]
        draw_robot(ax, q, title)
        plt.pause(0.01)
    return q_b

def run_task(ax):
    """Pick each floor object and place it on its shelf, then go home."""
    obj_pos[:] = [o.copy() for o in OBJECTS]
    q = HOME
    for i in range(3):
        o, s = OBJECTS[i], SHELVES[i]
        path = [(o + LIFT, None, 'approach'), (o, None, 'reach'), (o + LIFT, i, 'pick & lift'),
                (s + LIFT, i, 'carry'), (s, i, 'place'), (s + LIFT, None, 'release')]
        for target, carry, step in path:
            q = move(ax, q, inverse_kinematics(target), carry, f'Object {i+1} -> Shelf {i+1}: {step}')
    move(ax, q, HOME, None, 'Task complete')
    assert np.allclose(obj_pos, SHELVES), 'an object did not end on its shelf'

busy = False  # True while the robot is moving

def click(action):
    """Run a button's action, ignoring clicks while the robot is already moving."""
    global busy
    if busy:
        return
    busy = True
    try:
        action()
    finally:
        busy = False

def reset(ax):
    """Put the objects back on the floor, the robot back at home and the camera back to the default view."""
    obj_pos[:] = [o.copy() for o in OBJECTS]
    ax.view_init(elev=30, azim=-60, roll=0)  # matplotlib's default 3D view
    draw_robot(ax, HOME, 'Home')

def main():
    plt.rcParams['toolbar'] = 'None'  # hide matplotlib's own toolbar
    fig = plt.figure(figsize=(10, 7.5), facecolor=BACKGROUND)
    fig.canvas.manager.set_window_title('PDE4431 CW2 - R-R-P-R robot arm')
    ax = fig.add_axes([0.0, 0.10, 1.0, 0.82], projection='3d')
    POSE, RUN, RESET = ('#2f3b52', '#4a5d80'), ('#e8590c', '#ff7f32'), ('#6c757d', '#8d969e')  # (colour, hover colour)
    # each button: label, colours, what it does
    actions = [('Floor', POSE, lambda: draw_robot(ax, inverse_kinematics(OBJECTS[0]), 'Floor')),
               ('Shelf 1', POSE, lambda: draw_robot(ax, inverse_kinematics(SHELVES[0]), 'Shelf 1')),
               ('Shelf 2', POSE, lambda: draw_robot(ax, inverse_kinematics(SHELVES[1]), 'Shelf 2')),
               ('Shelf 3', POSE, lambda: draw_robot(ax, inverse_kinematics(SHELVES[2]), 'Shelf 3')),
               ('Run task', RUN, lambda: run_task(ax)),
               ('Reset', RESET, lambda: reset(ax))]
    buttons = []
    for i, (name, (color, hover), action) in enumerate(actions):
        b = Button(fig.add_axes([0.065 + i*0.148, 0.03, 0.13, 0.06]), name, color=color, hovercolor=hover)
        b.label.set_color('white'); b.label.set_fontweight('bold')
        for edge in b.ax.spines.values():
            edge.set_visible(False)  # no border line around the button
        b.on_clicked(lambda _, action=action: click(action))
        buttons.append(b)  # keep references so buttons stay clickable
    draw_robot(ax, HOME, 'Home')
    plt.show()

if __name__ == '__main__':
    main()
