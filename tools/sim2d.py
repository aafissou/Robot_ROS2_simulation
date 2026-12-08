#!/usr/bin/env python3
"""Simulateur 2D léger, sans ROS ni Gazebo.

Il reproduit l'arène de worlds/obstacles.sdf, simule un lidar 360° par lancer
de rayons et une cinématique différentielle, puis pilote le robot avec
exactement la même logique que le nœud goal_follower (robot_sim.control).

Utile pour régler les paramètres et visualiser l'algorithme rapidement.

    pip install matplotlib pillow
    python3 tools/sim2d.py                         # fenêtre animée
    python3 tools/sim2d.py --goal 4.5 1.8
    python3 tools/sim2d.py --save media/sim2d.gif  # export GIF
"""
import argparse
import math
import os
import signal
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'robot_sim'))

from robot_sim.control import (AVOID, ESCAPE, GO, Navigator, REACHED,  # noqa: E402
                               sector_min)

# --- Monde (identique à worlds/obstacles.sdf) -------------------------------


def rect(cx, cy, sx, sy, yaw=0.0):
    """Polygone (liste de sommets) d'un rectangle centré et orienté."""
    c, s = math.cos(yaw), math.sin(yaw)
    pts = [(-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2), (-sx / 2, sy / 2)]
    return [(cx + c * x - s * y, cy + s * x + c * y) for x, y in pts]


WALLS = [rect(2.25, 3.0, 7.5, 0.1), rect(2.25, -3.0, 7.5, 0.1),
         rect(-1.5, 0.0, 0.1, 6.0), rect(6.0, 0.0, 0.1, 6.0)]
OBSTACLES = [
    ('poly', rect(1.6, 0.1, 0.5, 0.8), '#d9402f'),
    ('circle', (3.0, -0.6, 0.3), '#f29a1a'),
    ('poly', rect(3.9, 0.6, 0.4, 0.4, 0.4), '#33a64d'),
]
SHAPES = [('poly', w, '#8c8c99') for w in WALLS] + OBSTACLES

ROBOT_RADIUS = 0.22           # rayon d'encombrement pour la détection de collision
LIDAR_MIN, LIDAR_MAX = 0.12, 8.0
N_RAYS = 360
ANGLE_MIN, ANGLE_INC = -math.pi, 2 * math.pi / N_RAYS

STATE_COLORS = {GO: '#3399ff', AVOID: '#ff8000', ESCAPE: '#e6c200', REACHED: '#1acc33'}


# --- Géométrie --------------------------------------------------------------

def ray_segment(ox, oy, dx, dy, ax, ay, bx, by):
    """Distance le long du rayon jusqu'au segment [A, B], ou inf."""
    ex, ey = bx - ax, by - ay
    den = dx * ey - dy * ex
    if abs(den) < 1e-12:
        return math.inf
    t = ((ax - ox) * ey - (ay - oy) * ex) / den
    u = ((ax - ox) * dy - (ay - oy) * dx) / den
    return t if t >= 0 and 0 <= u <= 1 else math.inf


def ray_circle(ox, oy, dx, dy, cx, cy, r):
    fx, fy = ox - cx, oy - cy
    b = fx * dx + fy * dy
    c = fx * fx + fy * fy - r * r
    disc = b * b - c
    if disc < 0:
        return math.inf
    t = -b - math.sqrt(disc)
    return t if t >= 0 else math.inf


def cast(ox, oy, angle):
    dx, dy = math.cos(angle), math.sin(angle)
    best = math.inf
    for kind, shape, _ in SHAPES:
        if kind == 'circle':
            best = min(best, ray_circle(ox, oy, dx, dy, *shape))
        else:
            for i in range(len(shape)):
                (ax, ay), (bx, by) = shape[i], shape[(i + 1) % len(shape)]
                best = min(best, ray_segment(ox, oy, dx, dy, ax, ay, bx, by))
    return best if best <= LIDAR_MAX else math.inf


def scan(x, y, yaw):
    return [cast(x, y, yaw + ANGLE_MIN + i * ANGLE_INC) for i in range(N_RAYS)]


def point_segment_dist(px, py, ax, ay, bx, by):
    ex, ey = bx - ax, by - ay
    t = max(0.0, min(1.0, ((px - ax) * ex + (py - ay) * ey) / (ex * ex + ey * ey)))
    return math.hypot(px - ax - t * ex, py - ay - t * ey)


def clearance(x, y):
    """Distance du centre du robot à l'obstacle le plus proche."""
    best = math.inf
    for kind, shape, _ in SHAPES:
        if kind == 'circle':
            cx, cy, r = shape
            best = min(best, math.hypot(x - cx, y - cy) - r)
        else:
            for i in range(len(shape)):
                best = min(best, point_segment_dist(x, y, *shape[i],
                                                    *shape[(i + 1) % len(shape)]))
    return best


# --- Simulation -------------------------------------------------------------

def simulate(goal, start=(0.0, 0.0, 0.0), dt=0.1, max_time=120.0, half=0.8):
    nav = Navigator(goal)
    x, y, yaw = start
    frames, min_clear, t = [], math.inf, 0.0
    while t < max_time:
        ranges = scan(x, y, yaw)
        args = (ranges, ANGLE_MIN, ANGLE_INC, LIDAR_MIN, LIDAR_MAX)
        front = sector_min(*args, -half, half)
        left = sector_min(*args, half, 1.6)
        right = sector_min(*args, -1.6, -half)
        v, w, dist = nav.step(x, y, yaw, front, left, right, t)
        frames.append((t, x, y, yaw, ranges, nav.state, dist))
        if nav.state == REACHED:
            break
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw += w * dt
        min_clear = min(min_clear, clearance(x, y))
        t += dt
    return frames, min_clear


def report(frames, min_clear):
    t, *_, state, dist = frames[-1]
    collision = min_clear < ROBOT_RADIUS
    print(f'état final : {state}  |  temps : {t:.1f} s  |  distance restante : {dist:.2f} m')
    print(f'dégagement minimal : {min_clear:.2f} m  ->  '
          f'{"COLLISION" if collision else "aucune collision"}')
    return state == REACHED and not collision


def animate(frames, goal, save=None, step=2):
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation
    from matplotlib.patches import Circle, Polygon

    fig, ax = plt.subplots(figsize=(8, 6.4))
    fig.patch.set_facecolor('#1e2028')
    ax.set_facecolor('#262833')
    ax.set_aspect('equal')
    ax.set_xlim(-1.7, 6.2)
    ax.set_ylim(-3.2, 3.2)
    ax.tick_params(colors='#aaaaaa')
    for side in ax.spines.values():
        side.set_color('#555')
    ax.grid(color='#3a3c48', lw=0.5)
    ax.set_title('robot_sim : suivi de cible avec évitement (simulateur 2D)',
                 color='white')

    for kind, shape, color in SHAPES:
        patch = Circle(shape[:2], shape[2]) if kind == 'circle' else Polygon(shape)
        patch.set_color(color)
        ax.add_patch(patch)
    ax.add_patch(Circle(goal, 0.15, color='#1acc33', alpha=0.5))
    ax.plot(*goal, marker='x', color='#1acc33', ms=10, mew=2)
    ax.annotate('cible', goal, (goal[0] - 0.2, goal[1] + 0.3), color='#1acc33')

    rays = ax.scatter([], [], s=3, c='#ff4040')
    path, = ax.plot([], [], color='#50c8ff', lw=2)
    body = Circle((0, 0), ROBOT_RADIUS, fc='#2166cc', ec='white', lw=1.5, zorder=5)
    ax.add_patch(body)
    heading, = ax.plot([], [], color='white', lw=2, zorder=6)
    label = ax.text(-1.55, 2.65, '', color='white', fontsize=11, family='monospace',
                    bbox=dict(fc='#1e2028', ec='#555'))
    xs, ys = [f[1] for f in frames], [f[2] for f in frames]
    sel = list(range(0, len(frames), step)) + [len(frames) - 1]

    def update(k):
        t, x, y, yaw, ranges, state, dist = frames[sel[k]]
        pts = [(x + r * math.cos(yaw + ANGLE_MIN + i * ANGLE_INC),
                y + r * math.sin(yaw + ANGLE_MIN + i * ANGLE_INC))
               for i, r in enumerate(ranges) if math.isfinite(r)]
        rays.set_offsets(pts)
        path.set_data(xs[:sel[k] + 1], ys[:sel[k] + 1])
        body.center = (x, y)
        body.set_edgecolor(STATE_COLORS[state])
        heading.set_data([x, x + 0.3 * math.cos(yaw)], [y, y + 0.3 * math.sin(yaw)])
        label.set_text(f't = {t:5.1f} s\n{state}\ncible : {dist:.2f} m')
        label.get_bbox_patch().set_edgecolor(STATE_COLORS[state])
        return rays, path, body, heading, label

    # repeat=False : l'animation s'arrête sur la position finale.
    anim = FuncAnimation(fig, update, frames=len(sel), interval=60, blit=False,
                         repeat=False)
    if save:
        os.makedirs(os.path.dirname(save) or '.', exist_ok=True)
        anim.save(save, writer='pillow', fps=15, dpi=80)
        update(len(sel) - 1)
        fig.savefig(os.path.splitext(save)[0] + '.png', dpi=100,
                    facecolor=fig.get_facecolor())
        print(f'enregistré : {save}')
    else:
        # Ctrl+C dans le terminal ferme la fenêtre proprement (sans trace
        # d'erreur) ; la touche q ou la croix fonctionnent aussi.
        signal.signal(signal.SIGINT, lambda *_: plt.close('all'))
        # Petit minuteur pour que Tk rende la main à Python et voie Ctrl+C,
        # même une fois l'animation terminée.
        keepalive = fig.canvas.new_timer(interval=200)
        keepalive.add_callback(lambda: None)
        keepalive.start()
        print('Fermez la fenêtre (q) ou Ctrl+C pour quitter.')
        plt.show()


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--goal', nargs=2, type=float, default=(5.0, 0.0),
                        metavar=('X', 'Y'))
    parser.add_argument('--save', help='chemin du GIF à générer')
    parser.add_argument('--no-gui', action='store_true', help='résultat texte seulement')
    args = parser.parse_args()

    frames, min_clear = simulate(tuple(args.goal))
    ok = report(frames, min_clear)
    if not args.no_gui:
        animate(frames, tuple(args.goal), args.save)
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
