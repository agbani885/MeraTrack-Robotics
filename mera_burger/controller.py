"""Mera kinematic tracking law with explicit Burger command constraints."""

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
class ControllerConfig:
    rho1: float = 0.055
    rho2: float = 0.35
    delta1: float = 0.10
    delta2: float = 3.0
    beta: float = 0.03
    v_limit: float = 0.18
    omega_limit: float = 1.2
    wheel_track: float = 0.160

    def __post_init__(self):
        for name in ("rho1", "rho2", "delta1", "delta2", "beta",
                     "v_limit", "omega_limit", "wheel_track"):
            value = getattr(self, name)
            _finite(name, value)
            if value <= 0.0:
                raise ValueError(f"{name} must be positive")
        if self.delta1 >= 1.0:
            raise ValueError("delta1 must be strictly between 0 and 1")


@dataclass(frozen=True)
class ControlResult:
    v: float
    omega: float
    raw_v: float
    raw_omega: float
    e1: float
    e2: float
    e3: float
    sigma1: float
    sigma2: float
    saturated: bool


def compute_control(pose, ref, config=ControllerConfig()):
    """Map (x,y,theta) and a reference to a curvature-preserving command.

    ``v_limit`` also bounds each wheel's equivalent linear speed.  This
    limiter is an engineering addition; the paper's continuous-time proof
    does not establish stability after command saturation.
    """
    if len(pose) != 3:
        raise ValueError("pose must contain x, y, theta")
    x, y, theta = pose
    for name, value in zip(("x", "y", "theta"), pose):
        _finite(name, value)
    for name in ("x", "y", "theta", "v", "omega"):
        _finite(f"reference {name}", getattr(ref, name))
    dx, dy = ref.x - x, ref.y - y
    c, s = math.cos(theta), math.sin(theta)
    e1 = c * dx + s * dy
    e2 = -s * dx + c * dy
    difference = ref.theta - theta
    _finite("heading difference", difference)
    e3 = math.atan2(math.sin(difference), math.cos(difference))
    for name, value in (("e1", e1), ("e2", e2)):
        _finite(name, value)
    f = -max(-config.delta1, min(config.delta1, config.delta2 * e2))
    sigma1 = e1
    sigma2 = e3 - math.asin(f)

    def smooth_sign(value):
        return value / (abs(value) + config.beta)

    raw_v = ref.v * math.cos(e3) + config.rho1 * smooth_sign(sigma1)
    raw_omega = ref.omega + config.rho2 * smooth_sign(sigma2)
    _finite("raw_v", raw_v)
    _finite("raw_omega", raw_omega)
    # max(|v-b*w/2|, |v+b*w/2|) = |v|+b*|w|/2.
    wheel_peak = abs(raw_v) + 0.5 * config.wheel_track * abs(raw_omega)
    scale = max(1.0, abs(raw_omega) / config.omega_limit,
                wheel_peak / config.v_limit)
    return ControlResult(
        v=raw_v / scale, omega=raw_omega / scale,
        raw_v=raw_v, raw_omega=raw_omega,
        e1=e1, e2=e2, e3=e3, sigma1=sigma1, sigma2=sigma2,
        saturated=scale > 1.0,
    )
