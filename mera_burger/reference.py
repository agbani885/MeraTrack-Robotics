"""Analytic planar references, independent of ROS and simulation libraries."""

from dataclasses import dataclass
import math


def _finite(name, value):
    try:
        valid = math.isfinite(value)
    except (TypeError, ValueError):
        valid = False
    if not valid:
        raise ValueError(f"{name} must be finite")


@dataclass(frozen=True)
class ReferenceState:
    x: float
    y: float
    theta: float
    v: float
    omega: float

    def __post_init__(self):
        for name in ("x", "y", "theta", "v", "omega"):
            _finite(name, getattr(self, name))


@dataclass(frozen=True)
class ReferenceConfig:
    trajectory: str = "circle"
    radius: float = 0.35
    angular_rate: float = 0.12
    origin_x: float = 0.0
    origin_y: float = 0.0
    heading: float = 0.0

    def __post_init__(self):
        if self.trajectory not in ("circle", "lemniscate"):
            raise ValueError("trajectory must be 'circle' or 'lemniscate'")
        for name in ("radius", "angular_rate", "origin_x", "origin_y", "heading"):
            _finite(name, getattr(self, name))
        if self.radius <= 0.0 or self.angular_rate <= 0.0:
            raise ValueError("radius and angular_rate must be positive")
        speed = self.radius * self.angular_rate
        if not math.isfinite(speed) or speed <= 0.0:
            raise ValueError("radius * angular_rate must be finite and positive")


def reference_at(t_s, config=ReferenceConfig()):
    """Return position and velocity from analytic first/second derivatives.

    Both trajectories start at the configured origin with tangent ``heading``.
    The circle occupies local x in [-R,R], y in [0,2R].  The lemniscate is
    x=A*sin(q), y=A/2*sin(2q), rotated by heading-pi/4.
    """
    _finite("t_s", t_s)
    if t_s < 0.0:
        raise ValueError("t_s must be nonnegative")
    q = config.angular_rate * t_s
    _finite("reference phase", q)
    s, c = math.sin(q), math.cos(q)
    if config.trajectory == "circle":
        local_x = config.radius * s
        local_y = config.radius * (1.0 - c)
        tangent_x, tangent_y = c, s
        rotation = config.heading
        v = config.radius * config.angular_rate
        omega = config.angular_rate
    else:
        # Derivatives with respect to phase; the common A*q_dot factor
        # cancels from the curvature numerator/denominator.
        s2, c2 = math.sin(2.0 * q), math.cos(2.0 * q)
        local_x = config.radius * s
        local_y = 0.5 * config.radius * s2
        tangent_x, tangent_y = c, c2
        rotation = config.heading - math.pi / 4.0
        norm_squared = c * c + c2 * c2  # Never zero for this curve.
        v = config.radius * config.angular_rate * math.sqrt(norm_squared)
        omega = config.angular_rate * (-2.0 * c * s2 + c2 * s) / norm_squared
    cr, sr = math.cos(rotation), math.sin(rotation)
    return ReferenceState(
        x=config.origin_x + cr * local_x - sr * local_y,
        y=config.origin_y + sr * local_x + cr * local_y,
        theta=math.atan2(sr * tangent_x + cr * tangent_y,
                         cr * tangent_x - sr * tangent_y),
        v=v,
        omega=omega,
    )
