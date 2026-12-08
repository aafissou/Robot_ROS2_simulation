"""Fonctions pures (sans ROS) utilisées par les nœuds.

Elles sont isolées ici pour pouvoir être testées avec pytest sans lancer
la simulation.
"""
import math


def normalize_angle(angle):
    """Ramène un angle dans l'intervalle ]-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(x, y, z, w):
    """Extrait le lacet (rotation autour de z) d'un quaternion."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def valid_range(r, range_min, range_max):
    """Vrai si la mesure lidar est exploitable (ni inf, ni nan, ni hors bornes)."""
    return math.isfinite(r) and range_min <= r <= range_max


def nearest_obstacle(ranges, angle_min, angle_increment, range_min, range_max):
    """Retourne (distance, angle) de l'obstacle le plus proche, ou None."""
    best = None
    for i, r in enumerate(ranges):
        if valid_range(r, range_min, range_max) and (best is None or r < best[0]):
            best = (r, normalize_angle(angle_min + i * angle_increment))
    return best


def sector_min(ranges, angle_min, angle_increment, range_min, range_max,
               start, end):
    """Distance minimale mesurée dans le secteur angulaire [start, end] (rad).

    Retourne math.inf si aucune mesure valide dans le secteur.
    """
    best = math.inf
    for i, r in enumerate(ranges):
        a = normalize_angle(angle_min + i * angle_increment)
        if start <= a <= end and valid_range(r, range_min, range_max):
            best = min(best, r)
    return best


def clamp(value, low, high):
    """Borne value dans [low, high]."""
    return max(low, min(high, value))


def avoidance_command(front, left, right, safe_dist, stop_dist,
                      linear_speed, angular_speed):
    """Commande réactive d'évitement (F3).

    Retourne (v, w, état) où état vaut 'AVANCE', 'CONTOURNE' ou 'ARRET'.
    - rien devant à moins de safe_dist : on avance tout droit ;
    - obstacle entre stop_dist et safe_dist : on ralentit et on tourne
      du côté le plus dégagé ;
    - obstacle à moins de stop_dist : on s'arrête et on pivote sur place.
    """
    turn = angular_speed if left >= right else -angular_speed
    if front > safe_dist:
        return linear_speed, 0.0, 'AVANCE'
    if front > stop_dist:
        ratio = (front - stop_dist) / (safe_dist - stop_dist)
        return linear_speed * ratio, turn, 'CONTOURNE'
    return 0.0, turn, 'ARRET'


def goal_command(dx, dy, yaw, k_lin, k_ang, max_lin, max_ang,
                 heading_tolerance=0.6):
    """Contrôleur proportionnel de suivi de point (F4).

    dx, dy : vecteur robot -> cible dans le repère odom.
    Retourne (v, w, distance, erreur_cap).
    Le robot n'avance franchement que s'il est à peu près orienté vers la
    cible (le facteur cos réduit v quand l'erreur de cap augmente).
    """
    distance = math.hypot(dx, dy)
    heading_error = normalize_angle(math.atan2(dy, dx) - yaw)
    w = clamp(k_ang * heading_error, -max_ang, max_ang)
    if abs(heading_error) > heading_tolerance:
        v = 0.0
    else:
        v = clamp(k_lin * distance, 0.0, max_lin) * math.cos(heading_error)
    return v, w, distance, heading_error


GO, AVOID, ESCAPE, REACHED = 'VERS_CIBLE', 'EVITEMENT', 'DEGAGEMENT', 'ATTEINT'


class Navigator:
    """Machine à états « aller à la cible en évitant les obstacles » (F3 + F4).

        VERS_CIBLE --(obstacle devant < safe)--> EVITEMENT
        EVITEMENT  --(voie libre)--------------> DEGAGEMENT
        DEGAGEMENT --(escape_time écoulé)------> VERS_CIBLE
        *          --(distance < tolerance)----> ATTEINT

    Indépendante de ROS : utilisée par le nœud goal_follower et par le
    simulateur 2D tools/sim2d.py.
    """

    def __init__(self, goal, tolerance=0.15, k_lin=0.5, k_ang=1.5,
                 max_lin=0.3, max_ang=1.0, safe=0.7, stop=0.35, escape_time=1.5):
        self.goal = goal
        self.tolerance = tolerance
        self.k_lin, self.k_ang = k_lin, k_ang
        self.max_lin, self.max_ang = max_lin, max_ang
        self.safe, self.stop = safe, stop
        self.escape_time = escape_time
        self.state = GO
        self.turn_sign = 1.0
        self.escape_until = 0.0

    def set_goal(self, goal):
        self.goal = goal
        self.state = GO

    def step(self, x, y, yaw, front, left, right, t):
        """Calcule (v, w, distance) pour la pose et les secteurs lidar donnés.

        t : temps courant en secondes (pour la phase de dégagement).
        """
        v, w, distance, heading_error = goal_command(
            self.goal[0] - x, self.goal[1] - y, yaw,
            self.k_lin, self.k_ang, self.max_lin, self.max_ang)

        if distance < self.tolerance:
            self.state = REACHED
        elif self.state == REACHED:
            self.state = GO

        if self.state != REACHED and front < self.safe:
            if self.state != AVOID:
                # Côté le plus dégagé ; à égalité, côté de la cible.
                if abs(left - right) > 0.1:
                    self.turn_sign = 1.0 if left > right else -1.0
                else:
                    self.turn_sign = 1.0 if heading_error >= 0 else -1.0
            self.state = AVOID
        elif self.state == AVOID:
            self.escape_until = t + self.escape_time
            self.state = ESCAPE
        elif self.state == ESCAPE and t >= self.escape_until:
            self.state = GO

        if self.state == REACHED:
            v, w = 0.0, 0.0
        elif self.state == AVOID:
            ratio = max(0.0, (front - self.stop) / (self.safe - self.stop))
            v = self.max_lin * 0.5 * ratio
            w = self.turn_sign * self.max_ang
        elif self.state == ESCAPE:
            v, w = self.max_lin * 0.7, 0.0
        return v, w, distance
