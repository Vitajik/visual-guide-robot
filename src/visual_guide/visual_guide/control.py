"""Независимый от ROS контроллер. Углы в радианах, расстояния в метрах."""
from dataclasses import dataclass
from math import atan, cos, sin, tan, pi, isfinite, inf, atan2


def clamp(value, lo, hi):
    return min(hi, max(lo, value))


def wrap(angle):
    return atan2(sin(angle), cos(angle))


@dataclass(frozen=True)
class Target:
    bearing: float     # положительный угол = цель слева
    distance: float    # оценка глубины по высоте bounding box
    confidence: float


def target_from_box(box, width, height, confidence, hfov=1.5708, person_height=1.70):
    """Модель pinhole; приближенная дальность, НЕ измерение физическим дальномером."""
    x1, y1, x2, y2 = box
    if width <= 0 or height <= 0 or x2 <= x1 or y2 <= y1 or confidence <= 0.5:
        return None
    fx = width / (2 * tan(hfov / 2))
    bearing = atan((width / 2 - (x1 + x2) / 2) / fx)
    depth = fx * person_height / (y2-y1)
    return Target(bearing, depth / max(0.3, cos(bearing)), confidence)


@dataclass(frozen=True)
class Scan:
    front: float = inf
    left: float = inf
    right: float = inf
    all_min: float = inf


def summarize_scan(ranges, angle_min, angle_increment, range_min=0.05, range_max=12.0):
    """360° scan, фронт ±70° проверяется по проекции на коридор движения."""
    front, left, right, all_min = inf, inf, inf, inf
    valid = 0
    for i, d in enumerate(ranges):
        if d == inf or (isfinite(d) and d > range_max):
            valid += 1
            continue
        if not isfinite(d) or d < range_min:
            continue
        valid += 1
        a = wrap(angle_min + i*angle_increment)
        all_min = min(all_min, d)
        # Полуширина робота 0.27 м + запас 0.15 м.
        x, y = d*cos(a), d*sin(a)
        if x > 0 and abs(y) < 0.42:
            front = min(front, x)
        if 0 < a < pi/2:
            left = min(left, d)
        if -pi/2 < a < 0:
            right = min(right, d)
    if not valid:
        return None
    return Scan(front, left, right, all_min)


@dataclass(frozen=True)
class Command:
    v: float
    w: float
    state: str
    error: str = ''


@dataclass
class Config:
    desired_distance: float = 2.3
    max_speed: float = 0.65
    max_turn: float = 0.80
    search_speed: float = 0.32
    stop_before_search: float = 0.45
    obstacle_enter: float = 0.95
    obstacle_exit: float = 1.15
    emergency_front: float = 0.50
    rotation_clearance: float = 0.40


class Controller:
    """WAIT_SENSORS → FOLLOW / AVOID → LOST_STOP → SEARCH → ERROR."""
    def __init__(self, config=None):
        self.cfg = config or Config()
        self.reset()

    def reset(self):
        self.state = 'WAIT_SENSORS'
        self.v = self.w = 0.0
        self.lost_since = None
        self.last_yaw = None
        self.search_angle = 0.0
        self.search_direction = 1
        self.avoid_direction = 0
        self.avoid_clear_since = None
        self.avoid_since = None
        self.error = ''
        self.last_bearing = 0.0

    def _command(self, v, w, state, dt, immediate_stop=False):
        self.state = state
        # Ограничение ускорения; аварийное торможение без сглаживания.
        self.v = 0.0 if immediate_stop else self.v + clamp(v-self.v, -1.4*dt, 0.55*dt)
        self.w += clamp(w-self.w, -1.8*dt, 1.8*dt)
        if state in ('ERROR', 'WAIT_SENSORS', 'LOST_STOP', 'HOLD'):
            self.v = self.w = 0.0
        return Command(self.v, self.w, self.state, self.error)

    def _fail(self, text, dt):
        self.error = text
        return self._command(0, 0, 'ERROR', dt, True)

    def step(self, target, scan, yaw, now, dt=0.1, sensors_ok=True):
        c = self.cfg
        dt = clamp(dt, 0.001, 0.3)
        if self.error:
            return self._command(0, 0, 'ERROR', dt, True)
        if not sensors_ok or scan is None or yaw is None:
            self.lost_since = None
            self.last_yaw = None
            self.search_angle = 0.0
            self.avoid_direction = 0
            self.avoid_clear_since = None
            self.avoid_since = None
            return self._command(0, 0, 'WAIT_SENSORS', dt, True)

        if target is None:
            self.avoid_direction = 0
            self.avoid_clear_since = None
            self.avoid_since = None
            if self.lost_since is None:
                self.lost_since = now
                self.search_angle = 0.0
                self.search_direction = 1 if self.last_bearing >= 0 else -1
                self.last_yaw = yaw
            if now-self.lost_since < c.stop_before_search:
                self.last_yaw = yaw
                return self._command(0, 0, 'LOST_STOP', dt, True)
            if scan.all_min < c.rotation_clearance:
                return self._fail('SEARCH_BLOCKED: rotation clearance too small', dt)
            if self.last_yaw is not None:
                self.search_angle = max(0.0, self.search_angle +
                                        self.search_direction*wrap(yaw-self.last_yaw))
            self.last_yaw = yaw
            if self.search_angle >= 2*pi:
                return self._fail('TARGET_NOT_FOUND: 360 degree search complete', dt)
            return self._command(0, self.search_direction*c.search_speed, 'SEARCH', dt, True)

        # Цель снова найдена: поиск отменяется, сопровождение возобновляется.
        self.lost_since = None
        self.last_yaw = None
        self.search_angle = 0.0
        self.last_bearing = target.bearing
        bearing = target.bearing
        follow_w = clamp(1.65*bearing, -c.max_turn, c.max_turn)
        distance_error = target.distance-c.desired_distance
        # Небольшая мертвая зона; назад не движемся.
        follow_v = clamp(0.65*(distance_error-0.10), 0.0, c.max_speed)
        follow_v *= max(0.0, cos(2.0*bearing))
        if target.distance < c.desired_distance-0.45:
            self.avoid_direction = 0
            self.avoid_clear_since = None
            self.avoid_since = None
            return self._command(0, 0, 'HOLD', dt, True)

        # Лидар имеет приоритет над управлением от камеры.
        if scan.all_min < c.rotation_clearance:
            return self._command(0, 0, 'HOLD', dt, True)

        if self.avoid_direction == 0 and scan.front < c.obstacle_enter:
            self.avoid_direction = 1 if scan.left >= scan.right else -1
            self.avoid_clear_since = None
            self.avoid_since = now
        if self.avoid_direction:
            # Гистерезис и выдержка не позволяют менять сторону на каждом кадре.
            if scan.front > c.obstacle_exit:
                if self.avoid_clear_since is None:
                    self.avoid_clear_since = now
                if now-self.avoid_clear_since >= 0.9:
                    self.avoid_direction = 0
                    self.avoid_clear_since = None
                    self.avoid_since = None
            else:
                self.avoid_clear_since = None
            if self.avoid_direction:
                if now-self.avoid_since > 12.0:
                    return self._fail('AVOID_TIMEOUT: passage blocked', dt)
                danger = scan.front < c.emergency_front
                side = scan.left if self.avoid_direction > 0 else scan.right
                # Если выбранный проход тоже занят, останавливаем поступательное движение.
                v = 0.0 if danger or side < 0.50 else min(0.22, follow_v)
                return self._command(v, self.avoid_direction*0.52, 'AVOID', dt, danger or side < 0.50)
        if scan.front < c.emergency_front:
            return self._command(0, 0, 'HOLD', dt, True)
        return self._command(follow_v, follow_w, 'FOLLOW', dt)
