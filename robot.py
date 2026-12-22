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
OBJECTS = [np.array(p) for p in ([0.45, -0.45, 0], [0.15, -0.8, 0], [-0.35, -0.35, 0])]
SHELVES = [np.array(p) for p in ([0.4, 0.4, 0.3], [0, 0.8, 0.6], [-0.45, 0.45, 0.9])]
HOME = pose(0, 60, 0.0, -150)
LIFT = np.array([0, 0, 0.15])  # go 15 cm above a target before/after touching it
obj_pos = [o.copy() for o in OBJECTS]  # current object positions (they move when carried)

def draw_scene(ax):
    s = 0.12  # half size of a shelf plate
    for x, y, z in SHELVES:
        plate = [[x-s, y-s, z], [x+s, y-s, z], [x+s, y+s, z], [x-s, y+s, z]]
        ax.add_collection3d(Poly3DCollection([plate], color='tan', alpha=0.6))
        lx, ly = x + s*np.sign(x), y + s*np.sign(y)           # leg on the side away from the robot
        ax.plot([lx, lx], [ly, ly], [0, z], color='tan')
    for x, y, z in obj_pos:
        ax.scatter(x, y, z, color='orange', marker='s', s=120)

def draw_robot(ax, q, title):
    ax.cla()
    ax.set_xlim(-1, 1); ax.set_ylim(-1, 1); ax.set_zlim(0, 1.3)
    ax.set_xlabel('X'); ax.set_ylabel('Y'); ax.set_zlabel('Z')
    draw_scene(ax)
    p = forward_kinematics(q)
    base, shoulder, wrist, tip = p[0], p[1], p[3], p[4]   # p[2] is the shoulder again (link 2 has no length)
    sleeve = shoulder + (wrist - shoulder) * L2 / (L2 + q[2])  # where the fixed part of the boom ends
    parts = [(base, shoulder, 'red', 3, 'Link 1 (base column)'),
             (shoulder, sleeve, 'black', 6, 'Link 3 (boom, fixed part)'),
             (sleeve, wrist, 'green', 2, 'Link 3 (boom extension, prismatic)'),
             (wrist, tip, 'blue', 3, 'Link 4 (hand)')]
    for a, b, color, lw, name in parts:
        ax.plot([a[0], b[0]], [a[1], b[1]], [a[2], b[2]], '-o', color=color, lw=lw, label=name)
    ax.scatter(*tip, color='purple', s=30, label='End effector')
    ax.legend(loc='upper left', fontsize=7)
    x, y, z = np.round(tip, 2) + 0.0  # + 0.0 stops a tiny rounding error printing as -0.00
    ax.set_title(f'{title}\nEnd effector = ({x:.2f}, {y:.2f}, {z:.2f}) m')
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

def main():
    fig = plt.figure(figsize=(9, 7))
    ax = fig.add_subplot(projection='3d')
    fig.subplots_adjust(bottom=0.15)
    buttons = []
    targets = [('Floor', inverse_kinematics(OBJECTS[0]))]
    targets += [(f'Shelf {i+1}', inverse_kinematics(s)) for i, s in enumerate(SHELVES)]
    for i, (name, q) in enumerate(targets):
        b = Button(fig.add_axes([0.1 + i*0.2, 0.03, 0.17, 0.06]), name)
        b.on_clicked(lambda _, n=name, q=q: draw_robot(ax, q, n))
        buttons.append(b)  # keep references so buttons stay clickable
    run = Button(fig.add_axes([0.85, 0.12, 0.12, 0.06]), 'Run task')
    run.on_clicked(lambda _: run_task(ax))
    buttons.append(run)
    draw_robot(ax, HOME, 'Home')
    plt.show()

if __name__ == '__main__':
    main()
