"""What a simulated target's GPS gets wrong — applied by the target unit's
flyer (drone_stack/target_flyer.py) to the GPS it PUBLISHES (MAVLink) only;
Gazebo and the ground truth stay exact.

Two parts:

* **Noise** — the drone sensor-error model (bf_sim_bridge/sensor_errors.h),
  per source: white σ (fresh every published fix) + a bias with random-walk
  intensity q and correlation time τ (0 = pure random walk; > 0 = first-order
  Gauss-Markov, steady σ = q·√(τ/2)). Sources: GPS position horizontal (E and
  N each) / vertical, GPS velocity horizontal / vertical. Settings keys
  ``target_<src>_<noise|rw|rw_tau_s>`` + ``target_gps_noise_seed`` (0 = a
  fresh seed per start). One RNG stream per channel, so enabling one never
  changes another's sequence; a seed reproduces a run.

* **Bias curve** — a deliberate deviation drawn along a waypoints target's lap:
  handles ``[[s, lateral_m, vertical_m], ...]`` with s = 0..1 of the solved
  loop from its first waypoint, lateral + = left of travel, vertical + = up.
  The curve through them is a periodic Catmull-Rom spline in s (a cubic
  Bézier per span whose control points follow from the neighbours: smooth,
  passes through every handle, wraps across s = 1 → 0). No handles = no bias.
"""
from __future__ import annotations

import math
import random

TARGET_GPS_SOURCES = (
    # (key prefix, label, unit)
    ("gps_pos_h", "GPS position, horizontal (E and N, each)", "m"),
    ("gps_pos_v", "GPS position, vertical", "m"),
    ("gps_vel_h", "GPS velocity, horizontal (E and N, each)", "m/s"),
    ("gps_vel_v", "GPS velocity, vertical", "m/s"),
)
FIELDS = ("noise", "rw", "rw_tau_s")
SEED_KEY = "target_gps_noise_seed"
KEY_PREFIX = "target_"


def keys() -> list[str]:
    """Every settings key of the target GPS noise (seed last)."""
    return [f"{KEY_PREFIX}{src}_{f}" for src, _l, _u in TARGET_GPS_SOURCES for f in FIELDS] + [SEED_KEY]


def values_from(d: dict | None) -> dict:
    """The noise values of a settings dict, every key present, junk / negatives → 0."""
    d = dict(d or {})
    out = {}
    for k in keys():
        try:
            x = float(d.get(k, 0.0) or 0.0)
        except (TypeError, ValueError):
            x = 0.0
        x = x if math.isfinite(x) and x > 0.0 else 0.0
        out[k] = int(x) if k == SEED_KEY else x
    return out


def active(d: dict | None) -> bool:
    v = values_from(d)
    return any(v[f"{KEY_PREFIX}{s}_{f}"] > 0.0 for s, _l, _u in TARGET_GPS_SOURCES
               for f in ("noise", "rw"))


class Channel:
    """sensor_errors.h Channel: bias (RW / Gauss-Markov) + white noise."""

    def __init__(self, sigma, rw, tau_s, rng):
        self.sigma, self.rw, self.tau = float(sigma), float(rw), float(tau_s)
        self.rng = rng
        self.bias = 0.0
        self.t = None

    def on(self):
        return self.sigma > 0.0 or self.rw > 0.0

    def sample(self, t):
        if not self.on():
            return 0.0
        if self.rw > 0.0:
            if self.t is not None and t > self.t:
                dt = t - self.t
                if self.tau > 0.0:
                    a = math.exp(-dt / self.tau)
                    self.bias = a * self.bias + self.rw * math.sqrt(
                        0.5 * self.tau * (1.0 - a * a)) * self.rng.gauss(0.0, 1.0)
                else:
                    self.bias += self.rw * math.sqrt(dt) * self.rng.gauss(0.0, 1.0)
            self.t = t
        return self.bias + (self.sigma * self.rng.gauss(0.0, 1.0) if self.sigma > 0.0 else 0.0)


class GpsNoise:
    """The six channels (pos E/N/U, vel E/N/U) of one target. ``seed`` 0 =
    a fresh one (``self.seed`` holds the one used)."""

    _TAGS = {"pos_e": 1, "pos_n": 2, "pos_u": 3, "vel_e": 4, "vel_n": 5, "vel_u": 6}

    def __init__(self, settings: dict | None, seed_offset: int = 0):
        v = values_from(settings)
        seed = v[SEED_KEY]
        self.seed = (seed + seed_offset) if seed else random.SystemRandom().randrange(1, 2 ** 31)
        self.active = active(settings)

        def ch(src, name):
            p = [v[f"{KEY_PREFIX}{src}_{f}"] for f in FIELDS]
            return Channel(*p, random.Random(self.seed * 1000 + self._TAGS[name]))

        self.pos = (ch("gps_pos_h", "pos_e"), ch("gps_pos_h", "pos_n"), ch("gps_pos_v", "pos_u"))
        self.vel = (ch("gps_vel_h", "vel_e"), ch("gps_vel_h", "vel_n"), ch("gps_vel_v", "vel_u"))

    def apply(self, t, pos, vel):
        """(pos, vel) ENU with the errors at time t (s)."""
        if not self.active:
            return pos, vel
        return (tuple(p + c.sample(t) for p, c in zip(pos, self.pos)),
                tuple(u + c.sample(t) for u, c in zip(vel, self.vel)))


# ── bias curve along the lap ────────────────────────────────────────────────
def normalize_handles(handles) -> list[list[float]]:
    """[[s, lateral, vertical], ...] sorted by s in [0, 1), junk dropped."""
    out = []
    for h in handles or []:
        try:
            s, lat, vert = (float(x) for x in list(h)[:3])
        except (TypeError, ValueError):
            continue
        if all(math.isfinite(x) for x in (s, lat, vert)):
            out.append([s % 1.0, lat, vert])
    out.sort(key=lambda h: h[0])
    return out


class BiasCurve:
    """Periodic Catmull-Rom through the handles: ``at(s)`` → (lateral, vertical)."""

    def __init__(self, handles):
        self.h = normalize_handles(handles)

    def __bool__(self):
        return bool(self.h)

    def at(self, s: float) -> tuple[float, float]:
        h = self.h
        if not h:
            return 0.0, 0.0
        if len(h) == 1:
            return h[0][1], h[0][2]
        s %= 1.0
        n = len(h)
        # span i: handle i → i+1 (wrapping), s measured on the unrolled axis
        i = n - 1
        for j in range(n):
            if h[j][0] > s:
                i = j - 1
                break
        knots = [h[(i + d) % n] for d in (-1, 0, 1, 2)]
        base = [knots[0][0], knots[1][0], knots[2][0], knots[3][0]]
        # unroll the parameters across the wrap so they increase
        for k in range(1, 4):
            while base[k] <= base[k - 1]:
                base[k] += 1.0
        s1 = base[1]
        while s < s1:
            s += 1.0
        while s >= s1 + 1.0:
            s -= 1.0
        span = max(base[2] - base[1], 1e-9)
        u = (s - base[1]) / span
        out = []
        for c in (1, 2):
            p0, p1, p2, p3 = (k[c] for k in knots)
            # tangents scaled to the span (non-uniform Catmull-Rom)
            m1 = (p2 - p0) / max(base[2] - base[0], 1e-9) * span
            m2 = (p3 - p1) / max(base[3] - base[1], 1e-9) * span
            u2, u3 = u * u, u * u * u
            out.append((2 * u3 - 3 * u2 + 1) * p1 + (u3 - 2 * u2 + u) * m1
                       + (-2 * u3 + 3 * u2) * p2 + (u3 - u2) * m2)
        return out[0], out[1]
