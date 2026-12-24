"""How a simulated target moves — one generator per kind of world.

Every target of every world is a target UNIT (drone_stack target-<id>, its own
container); its flyer (drone_stack/target_flyer.py) owns ONE generator and
publishes what it produces (Gazebo pose, ground truth, MAVLink). The generator
is picked by the world (target_plan.WORLD_GENERATORS):

  * ``waypoints`` — moving_target: the PX4 plane loop of the unit's DB mission
                    (flown by common.TrajectoryFlyer in the flyer itself);
  * ``static``    — collision_test / shake_test: a fixed GPS position;
  * ``wind``      — windy_target: Lissajous drift or per-axis harmonic motion
                    about a centre;
  * ``pilot``     — pilot_controlled_target: steered by the operator's stick /
                    keyboard, which reach the flyer as PILOT_INPUT datagrams
                    from pilot_target.py (the console, on the host);
  * ``external``  — moving_target, per target instead of waypoints: follows
                    an EXTERNAL vehicle (a real target's MAVLink, one Sys /
                    Comp ID, heard by the flyer on a UDP port published from
                    the host), which the flyer decodes into ENU fixes.

A generator is I/O free: ``step(dt) -> (x, y, z, (qw, qx, qy, qz))`` in the
world's ENU frame (z above the home ground), ``reset()`` = a world reset. The
motion models are the ones the launchers' threads and pilot_target.py used
before targets became units, unchanged.
"""
from __future__ import annotations

import math
import random
import struct

_G = 9.80665


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def quat_from_euler(roll, pitch, yaw):
    """RPY (rad, Gazebo ENU/FLU: +pitch = nose DOWN, +roll = left wing up)
    -> quaternion (w, x, y, z). Same formula as common._euler_zyx_to_quat."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )


class StaticTarget:
    """A target that holds still: the same pose every step."""

    kind = "static"

    def __init__(self, x=30.0, y=0.0, z=10.0, yaw_deg=0.0):
        self.pose = (float(x), float(y), float(z))
        self.yaw = math.radians(float(yaw_deg))
        self.quat = quat_from_euler(0.0, 0.0, self.yaw)

    def reset(self):
        pass

    def step(self, dt):
        return (*self.pose, self.quat)

    def describe(self):
        x, y, z = self.pose
        return f"static at E {x:.1f} N {y:.1f} U {z:.1f}, yaw {math.degrees(self.yaw):.1f} deg"


class WindTarget:
    """Wind-driven target about a centre (mean_x, mean_y, mean_z).

    * ``harmonic=False``: smooth multi-sine Lissajous drift — ``intensity``
      horizontal amplitude, ``randomness`` vertical bob, ``drift_speed`` rate;
      the 9 sine phases are random (``seed`` 0 = fresh, else reproducible).
    * ``harmonic=True``: per-axis simple-harmonic motion,
      ``x = cx + amp_x·sin(2π·rate_x·t)``, ``y = cy + amp_y·sin(2π·rate_y·t +
      phase_y)``, ``z = cz``.

    A world reset restarts the clock (t = 0), the phases stay."""

    kind = "wind"

    def __init__(self, mean_x=30.0, mean_y=0.0, mean_z=10.0, intensity=2.0, randomness=1.0,
                 drift_speed=20.0, harmonic=False, amp_x=10.0, amp_y=10.0, rate_x=0.05,
                 rate_y=0.05, phase_y_deg=90.0, seed=0):
        self.c = (float(mean_x), float(mean_y), float(mean_z))
        self.harmonic = bool(harmonic)
        self.amp, self.amp_z, spd = float(intensity), float(randomness), float(drift_speed)
        self.amp_x, self.amp_y = float(amp_x), float(amp_y)
        self.rate_x, self.rate_y, self.phase_y_deg = float(rate_x), float(rate_y), float(phase_y_deg)
        self.wx, self.wy = 2.0 * math.pi * self.rate_x, 2.0 * math.pi * self.rate_y
        self.phy = math.radians(self.phase_y_deg)
        rng = random.Random(int(seed)) if int(seed) else random.Random()
        self.px = [rng.uniform(0, 2 * math.pi) for _ in range(3)]
        self.py = [rng.uniform(0, 2 * math.pi) for _ in range(3)]
        self.pz = [rng.uniform(0, 2 * math.pi) for _ in range(3)]
        self.fx = [0.13 * spd, 0.31 * spd, 0.53 * spd]
        self.fy = [0.17 * spd, 0.41 * spd, 0.67 * spd]
        self.fz = [0.11 * spd, 0.29 * spd, 0.47 * spd]
        self.drift_speed = spd
        self.t = 0.0

    def reset(self):
        self.t = 0.0

    def position(self, t):
        cx, cy, cz = self.c
        if self.harmonic:
            return (cx + self.amp_x * math.sin(self.wx * t),
                    cy + self.amp_y * math.sin(self.wy * t + self.phy), cz)
        px, py, pz, fx, fy, fz = self.px, self.py, self.pz, self.fx, self.fy, self.fz
        return (cx + self.amp * (0.5 * math.sin(fx[0] * t + px[0])
                                 + 0.3 * math.sin(fx[1] * t + px[1])
                                 + 0.2 * math.sin(fx[2] * t + px[2])),
                cy + self.amp * (0.5 * math.sin(fy[0] * t + py[0])
                                 + 0.3 * math.sin(fy[1] * t + py[1])
                                 + 0.2 * math.sin(fy[2] * t + py[2])),
                cz + self.amp_z * (0.4 * math.sin(fz[0] * t + pz[0])
                                   + 0.35 * math.sin(fz[1] * t + pz[1])
                                   + 0.25 * math.sin(fz[2] * t + pz[2])))

    def step(self, dt):
        self.t += dt
        return (*self.position(self.t), (1.0, 0.0, 0.0, 0.0))

    def describe(self):
        cx, cy, cz = self.c
        if self.harmonic:
            return (f"wind harmonic about E {cx:.1f} N {cy:.1f} U {cz:.1f}: amp "
                    f"({self.amp_x:.1f}, {self.amp_y:.1f}) m, rate ({self.rate_x:.3f}, "
                    f"{self.rate_y:.3f}) Hz, phase_y {self.phase_y_deg:.0f} deg")
        return (f"wind drift about E {cx:.1f} N {cy:.1f} U {cz:.1f}: amp {self.amp:.1f} m, "
                f"bob {self.amp_z:.1f} m, speed {self.drift_speed:.1f}x")


# ── pilot ─────────────────────────────────────────────────────────────────────
_ROLL_MAX = math.radians(60.0)     # coordinated-bank clamp
_BANK_TAU = 0.3                    # s — roll 1-pole filter
_PITCH_TAU = 0.25                  # s — pitch spring-back filter
_SPEED_TAU = 0.4                   # s — actual speed toward the latched setpoint
_MIN_ALT = 2.0                     # m — ground clamp

# pilot_target.py (the console, on the host) → the target's flyer: the stick /
# keyboard deflections, each in [-1, 1], at the console's rate. flags bit 0 =
# "trim the speed setpoint back to nominal" (the console's `n`).
PILOT_INPUT_PORT = 9031
PILOT_INPUT = struct.Struct("<4sIfffB")        # magic, seq, speed, pitch, heading, flags
PILOT_INPUT_MAGIC = b"PINP"
PILOT_FLAG_NOMINAL = 0x01
# The flyer answers every input datagram with the target's state, so the
# console can show it: speed, setpoint, nominal, max (km/h), compass heading,
# climb angle (deg), altitude, east, north (m).
PILOT_STATE = struct.Struct("<4sI9f")
PILOT_STATE_MAGIC = b"PSTA"
PILOT_INPUT_TIMEOUT_S = 0.3        # no input for this long = sticks centred


class PilotTarget:
    """The manually steered target (I/O free).

    set_input(speed_trim, pitch_in, heading_in) with inputs in [-1, 1]:
      speed_trim  — LATCHED: moves the speed setpoint at trim_rate; 0 keeps it.
      pitch_in    — SPRING-BACK: commands climb angle pitch_in*max_pitch;
                    0 returns to level.
      heading_in  — RATE: +1 = turn left/CCW at heading_rate (deg/s).
    Kinematics: vh = v·cos(pitch), vz = v·sin(pitch) in ENU; attitude yaw =
    heading, Gazebo pitch = −climb, coordinated-turn bank
    roll = −atan2(vh·ψ̇, g)."""

    kind = "pilot"

    def __init__(self, x=0.0, y=0.0, z=50.0, heading_deg=0.0, nominal_kmh=40.0, max_kmh=80.0,
                 trim_rate_kmh_s=10.0, max_pitch_deg=20.0, heading_rate_dps=45.0):
        self.x0, self.y0, self.z0 = float(x), float(y), float(z)
        self.psi0 = math.radians(float(heading_deg))
        self.nominal = float(nominal_kmh) / 3.6         # m/s
        self.vmax = float(max_kmh) / 3.6
        self.trim_rate = float(trim_rate_kmh_s) / 3.6   # m/s per s
        self.max_pitch = math.radians(float(max_pitch_deg))
        self.psi_rate_max = math.radians(float(heading_rate_dps))
        self.v_set = self.nominal                       # latched setpoint (m/s)
        self.v = self.nominal                           # actual speed (m/s)
        self.inputs = (0.0, 0.0, 0.0)
        self.reset()

    def reset(self):
        """World reset: re-home the POSE and attitude only. The latched speed
        setpoint (and the current speed) survive — speed belongs to the stick
        trim; the console's `n` brings it back to nominal."""
        self.x, self.y, self.z = self.x0, self.y0, self.z0
        self.psi = self.psi0
        self.theta = 0.0                                # climb angle (rad, + = up)
        self.roll = 0.0                                 # filtered bank (rad, Gazebo)

    def trim_to_nominal(self):
        self.v_set = self.nominal

    def set_input(self, speed_trim=0.0, pitch_in=0.0, heading_in=0.0):
        self.inputs = (clamp(speed_trim, -1.0, 1.0), clamp(pitch_in, -1.0, 1.0),
                       clamp(heading_in, -1.0, 1.0))

    def step(self, dt):
        speed_trim, pitch_in, heading_in = self.inputs
        self.v_set = clamp(self.v_set + speed_trim * self.trim_rate * dt, 0.0, self.vmax)
        self.v += (dt / (_SPEED_TAU + dt)) * (self.v_set - self.v)
        theta_cmd = pitch_in * self.max_pitch
        self.theta += (dt / (_PITCH_TAU + dt)) * (theta_cmd - self.theta)
        psi_dot = heading_in * self.psi_rate_max
        self.psi = (self.psi + psi_dot * dt) % (2.0 * math.pi)
        vh = self.v * math.cos(self.theta)
        vz = self.v * math.sin(self.theta)
        self.x += vh * math.cos(self.psi) * dt
        self.y += vh * math.sin(self.psi) * dt
        self.z += vz * dt
        if self.z < _MIN_ALT:                           # ground clamp: fly level
            self.z = _MIN_ALT
            if self.theta < 0.0:
                self.theta = 0.0
        roll_raw = clamp(-math.atan2(vh * psi_dot, _G), -_ROLL_MAX, _ROLL_MAX)
        self.roll += (dt / (_BANK_TAU + dt)) * (roll_raw - self.roll)
        return (self.x, self.y, self.z, quat_from_euler(self.roll, -self.theta, self.psi))

    def state(self, seq=0):
        """PILOT_STATE datagram for the console."""
        return PILOT_STATE.pack(PILOT_STATE_MAGIC, seq & 0xFFFFFFFF, self.v * 3.6,
                                self.v_set * 3.6, self.nominal * 3.6, self.vmax * 3.6,
                                (90.0 - math.degrees(self.psi)) % 360.0,
                                math.degrees(self.theta), self.z, self.x, self.y)

    def describe(self):
        return (f"pilot from E {self.x0:.1f} N {self.y0:.1f} U {self.z0:.1f}, heading "
                f"{math.degrees(self.psi0):.1f} deg (ENU), nominal {self.nominal * 3.6:.0f} km/h, "
                f"max {self.vmax * 3.6:.0f}, input on UDP :{PILOT_INPUT_PORT}")


EXTERNAL_DEAD_RECKON_S = 1.0   # an external fix is carried forward by its velocity this long at most
EXTERNAL_LOST_S = 3.0         # no fix for this long = the source is lost (no-fix output, pose held)
EXTERNAL_ATTITUDE_S = 1.0     # an ATTITUDE older than this is not used (attitude from the track)
EXTERNAL_PITCH_MAX = math.radians(45.0)


class ExternalTarget:
    """A target that follows an external vehicle (``kind`` external).

    The flyer listens for MAVLink on UDP ``port``, keeps the frames sent as
    (``sysid``, ``compid``) and feeds them here already in the world frame:
    ``feed_fix(e, n, u, ve, vn, vu, yaw)`` (ENU metres / m/s, u above the
    home ground, yaw ENU rad or None) and ``feed_attitude(roll, pitch, yaw)``
    (Gazebo ENU/FLU RPY). Between fixes the pose is carried forward by the
    fix's velocity for at most EXTERNAL_DEAD_RECKON_S, then held. Attitude =
    the latest ATTITUDE while fresh, else yaw along the track (the fix's
    heading when nearly still), pitch from the climb, wings level. Before
    the first fix: the spawn pose. ``lost()`` = nothing for EXTERNAL_LOST_S
    (the flyer then publishes PX4's no-fix output). A world reset changes
    nothing: it goes where the external vehicle is."""

    kind = "external"

    def __init__(self, sysid=1, compid=1, port=15100, x=0.0, y=0.0, z=50.0, yaw_deg=0.0):
        self.sysid, self.compid, self.port = int(sysid), int(compid), int(port)
        if not 0 <= self.sysid <= 255 or not 0 <= self.compid <= 255:
            raise ValueError(f"external source sys {self.sysid} / comp {self.compid}: "
                             "outside 0..255")
        if not 1024 <= self.port <= 65535:
            raise ValueError(f"external UDP port {self.port}: outside 1024..65535")
        self.spawn = (float(x), float(y), float(z))
        self.spawn_yaw = math.radians(float(yaw_deg))
        self.t = 0.0
        self.fix = None            # (t, (e, n, u), (ve, vn, vu), yaw or None)
        self.att = None            # (t, roll, pitch, yaw)
        self.yaw = self.spawn_yaw
        self.fixes = 0

    def reset(self):
        pass

    def feed_fix(self, e, n, u, ve, vn, vu, yaw=None):
        self.fix = (self.t, (float(e), float(n), float(u)),
                    (float(ve), float(vn), float(vu)), yaw)
        self.fixes += 1

    def feed_attitude(self, roll, pitch, yaw):
        self.att = (self.t, float(roll), float(pitch), float(yaw))

    def age(self):
        return None if self.fix is None else self.t - self.fix[0]

    def lost(self):
        return self.fix is None or self.t - self.fix[0] > EXTERNAL_LOST_S

    def velocity(self):
        if self.fix is None or self.t - self.fix[0] > EXTERNAL_DEAD_RECKON_S:
            return (0.0, 0.0, 0.0)
        return self.fix[2]

    def step(self, dt):
        self.t += max(0.0, dt)
        if self.fix is None:
            return (*self.spawn, quat_from_euler(0.0, 0.0, self.spawn_yaw))
        t_fix, pos, vel, fix_yaw = self.fix
        carry = min(self.t - t_fix, EXTERNAL_DEAD_RECKON_S)
        x, y, z = (p + v * carry for p, v in zip(pos, vel))
        if self.att is not None and self.t - self.att[0] <= EXTERNAL_ATTITUDE_S:
            _t, roll, pitch, yaw = self.att
            self.yaw = yaw
            return x, y, z, quat_from_euler(roll, pitch, yaw)
        ve, vn, vu = vel
        vh = math.hypot(ve, vn)
        if vh > 1.0:
            self.yaw = math.atan2(vn, ve)
        elif fix_yaw is not None:
            self.yaw = fix_yaw
        pitch = clamp(-math.atan2(vu, max(vh, 1e-3)), -EXTERNAL_PITCH_MAX, EXTERNAL_PITCH_MAX) \
            if vh > 1.0 else 0.0
        return x, y, z, quat_from_euler(0.0, pitch, self.yaw)

    def feed_text(self):
        """How the external feed is doing (Launch Control)."""
        if self.fix is None:
            return "no fix heard yet"
        return (f"last fix {self.t - self.fix[0]:.1f} s ago ({self.fixes} fixes)"
                + (" — LOST" if self.lost() else ""))

    def describe(self):
        return (f"external: follows MAVLink sys {self.sysid} / comp {self.compid} "
                f"heard on UDP :{self.port}")


def make_generator(kind: str, params: dict):
    """The generator a target plan entry names (static / wind / pilot / external)."""
    p = dict(params or {})
    if kind == "static":
        return StaticTarget(**p)
    if kind == "wind":
        return WindTarget(**p)
    if kind == "pilot":
        return PilotTarget(**p)
    if kind == "external":
        return ExternalTarget(**p)
    raise ValueError(f"unknown target generator {kind!r} (waypoints is flown by the flyer)")
