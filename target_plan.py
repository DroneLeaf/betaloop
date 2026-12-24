#!/usr/bin/env python3
"""The targets of a world, as target UNITS — the ONE definition SimControl
(leaf-sim-ui backend/fleet.py), launch.sh / launch_px4.sh (this file's CLI) and
drone_ctl.py (`targets up`) share.

Every world's target is a unit (drone_stack target-<id>, its own container and
DB); target k of a world is unit TARGET_ID_BASE + k at <prefix>.<id>, MAVLink
sysid = id. The world picks how it moves (WORLD_GENERATORS); this module turns
the world's target settings (the SimControl store keys, which the CLI flags
below mirror) into a PLAN:

  {"world": W, "home": {lat, lon, alt}, "db_profile": "sitl-px4_plane",
   "targets": [{"id": 101, "index": 1, "ip": "172.30.0.101",
                "generator": "waypoints" | "external" | "static" | "wind" | "pilot",
                "params": {...},             # the flyer's: the generator's
                                             # (target_generators) + gps_noise,
                                             # gps_fix (+ start_pos, bias)
                "spawn": {x, y, z, yaw},     # Gazebo spawn pose (ENU, yaw rad)
                "db": {table: {key: value}}  # written into the unit's DB on
               }, ...]}                      # EVERY `targets up` (Initialize)

`db` = what a real target's DB holds that the SimControl card sets: its
MAVLink identity and output (config-racer_target_gps_service: sysid = id,
compid 1, send rate, destinations) and, for a waypoints target, its GPS
mission (config-gps_guidance: waypoints, REPEAT_MISSION, desired speed) and
speed limits (config-px4_plane_guidance). The card is the truth: it overwrites
those keys at every Initialize; everything else in the unit's DB (guidance
gains, …) stays the DB's.

moving_target targets fly WAYPOINTS (store key traj_waypoints = [[east, north,
altitude above the home ground], ...], at least 2): the unit's flyer solves the
loop HEAR's fixed-wing guidance flies through them (the Controller Dashboard's
construction, plane_loop.js) and starts at traj_start_pos (0..1 of that loop
from the first waypoint). A moving_target target can instead follow an
EXTERNAL source (traj_source "external"): a real vehicle's MAVLink sent as
traj_ext_sysid / traj_ext_compid to UDP traj_ext_port on THIS host, which
drone_ctl publishes into the target's container; the unit flies (Gazebo pose,
ground truth) where that vehicle is and still sends its OWN MAVLink identity
(sysid = its id). Its card is then its identity only (no mission).

drone_ctl.py reads a plan as its targets file; start.py / start_px4.py read
`units_spec(plan)` ([{id, index, ip, spawn}]) as --target-units and only render
the models.

CLI (the launch scripts):
  target_plan.py --world W [target flags] --targets-out FILE --units-out FILE
prints one line `TARGET_HOSTS ip[,ip...]` (reset_world.py --target-hosts).
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import common  # noqa: E402
from sim_geodetic import enu_to_latlon  # noqa: E402

TARGET_ID_BASE = 100                      # target k of a world = unit 100 + k
TARGET_IDS = range(101, 131)              # drone_ctl.TARGET_IDS
DEFAULT_DB_PROFILE = "sitl-px4_plane"
DEFAULT_HOME = (24.1833703, 55.8765762, 0.0)
# A waypoints target's card defaults: a 400 x 240 m rectangle at 50 m, flown
# at the sitl-px4_plane desired speed (15 m/s) within its limits (10–25 m/s).
DEFAULT_WAYPOINTS = [[-200.0, -120.0, 50.0], [200.0, -120.0, 50.0],
                     [200.0, 120.0, 50.0], [-200.0, 120.0, 50.0]]
DEFAULT_SPEED_KMH = 54.0
DEFAULT_SPEED_MIN_KMH = 36.0
DEFAULT_SPEED_MAX_KMH = 90.0
MISSION_END = "REPEAT_MISSION"            # a target flies its loop forever
# Every target's MAVLink output (config-racer_target_gps_service).
DEFAULT_GPS_RATE_HZ = 10.0
DEFAULT_GPS_DESTINATIONS = "172.30.0.254:15000"
# How often a target's flyer steps its motion and sends its Gazebo pose +
# ground truth (sim-only; its MAVLink goes at the DB's send_rate_hz).
DEFAULT_POSE_RATE_HZ = 60.0

# How each world's target moves (target_generators).
WORLD_GENERATORS = {
    "moving_target": "waypoints",
    "collision_test": "static",
    "shake_test": "static",
    "windy_target": "wind",
    "pilot_controlled_target": "pilot",
}
WORLD_ALIASES = {"balloon_test": "windy_target"}
# A world's fixed spawn yaw for its static target (collision_test's plane sits
# 90 deg clockwise of east, as its world always placed it).
STATIC_YAW_DEG = {"collision_test": -90.0}
# Per-world defaults when a value is unset (what the launchers used before
# targets became units): position E/N (m) and altitude (m above home ground).
WORLD_POSITION_DEFAULTS = {
    "shake_test": (8.0, 0.0, 2.0),
    "pilot_controlled_target": (60.0, 0.0, 50.0),
}
WIND_DEFAULTS = dict(wind_intensity=2.0, wind_randomness=1.0, drift_speed=20.0,
                     balloon_harmonic=False, balloon_amp_x=10.0, balloon_amp_y=10.0,
                     balloon_rate_x=0.05, balloon_rate_y=0.05, balloon_phase_y_deg=90.0,
                     wind_seed=0)
PILOT_DEFAULTS = dict(pilot_heading_deg=0.0, pilot_nominal_speed=40.0, pilot_max_speed=80.0,
                      pilot_speed_trim_rate=10.0, pilot_max_pitch_deg=20.0,
                      pilot_heading_rate=45.0)


def simnet_prefix() -> str:
    return os.environ.get("LEAF_SIMNET_PREFIX", "172.30.0")


def target_ip(tid: int) -> str:
    return f"{simnet_prefix()}.{int(tid)}"


def world_of(name: str) -> str:
    return WORLD_ALIASES.get(name, name)


def has_targets(world: str) -> bool:
    return world_of(world) in WORLD_GENERATORS


def _num(values: dict, key: str, default: float) -> float:
    v = values.get(key)
    return float(default if v is None else v)


def target_position(world: str, values: dict) -> tuple[float, float, float]:
    """A world's (static / wind / pilot) target position: E, N, altitude."""
    dx, dy, dz = WORLD_POSITION_DEFAULTS.get(
        world, (30.0, 0.0, common.default_target_altitude(world)))
    return (_num(values, "target_distance_x", dx), _num(values, "target_distance_y", dy),
            _num(values, "target_altitude", dz))


# ── waypoints (moving_target) ───────────────────────────────────────────────
def waypoints_of(t: dict) -> list[list[float]]:
    """A target store dict's waypoints [[e, n, alt], ...] (≥ 2), validated."""
    raw = t.get("traj_waypoints")
    if raw is None:
        raw = DEFAULT_WAYPOINTS
    out = []
    for i, w in enumerate(raw):
        try:
            e, n, alt = (float(x) for x in list(w)[:3])
        except (TypeError, ValueError):
            raise ValueError(f"waypoint {i + 1} needs numeric east, north, altitude")
        if not all(math.isfinite(x) for x in (e, n, alt)):
            raise ValueError(f"waypoint {i + 1} is not finite")
        out.append([e, n, alt])
    if len(out) < 2:
        raise ValueError("a waypoints target needs at least 2 waypoints")
    return out


def polygon_pose(wps, frac: float) -> tuple[float, float, float, float]:
    """(x, y, z, yaw) at fraction ``frac`` of the closed waypoint polygon —
    the spawn pose until the unit's flyer (which flies the solved loop)
    sends its first pose."""
    segs = [(wps[i], wps[(i + 1) % len(wps)]) for i in range(len(wps))]
    lens = [math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in segs]
    total = sum(lens) or 1.0
    d = (float(frac) % 1.0) * total
    for (a, b), L in zip(segs, lens):
        if d <= L or L == lens[-1]:
            u = d / L if L > 1e-9 else 0.0
            return (a[0] + u * (b[0] - a[0]), a[1] + u * (b[1] - a[1]),
                    a[2] + u * (b[2] - a[2]), math.atan2(b[1] - a[1], b[0] - a[0]))
        d -= L
    a = wps[0]
    return a[0], a[1], a[2], 0.0


def speed_limits(values: dict) -> tuple[float, float]:
    """(min, max) km/h of the waypoints targets (config-px4_plane_guidance)."""
    lo = _num(values, "target_speed_min_kmh", DEFAULT_SPEED_MIN_KMH)
    hi = _num(values, "target_speed_max_kmh", DEFAULT_SPEED_MAX_KMH)
    if not (0.0 < lo <= hi):
        raise ValueError(f"target speed limits {lo:g}..{hi:g} km/h: need 0 < min <= max")
    return lo, hi


def flown_speed_kmh(t: dict, values: dict) -> float:
    """The speed a waypoints target flies (HEAR clamps the desired speed to
    the limits — FixedWingThrottleControl)."""
    lo, hi = speed_limits(values)
    return min(hi, max(lo, _num(t, "target_speed", DEFAULT_SPEED_KMH)))


def mission_db(t: dict, values: dict, home) -> dict:
    """A waypoints target's DB keys (config-gps_guidance + config-px4_plane_guidance)."""
    lat0, lon0, alt0 = (float(v) for v in home)
    wps = []
    for e, n, alt in waypoints_of(t):
        la, lo = enu_to_latlon(lat0, lon0, e, n)
        wps.append({"lat_deg": round(la, 9), "lon_deg": round(lo, 9),
                    "alt_m": round(alt0 + alt, 3)})
    speed = _num(t, "target_speed", DEFAULT_SPEED_KMH)
    if not speed > 0.0:
        raise ValueError(f"target speed {speed:g} km/h: must be > 0")
    lo, hi = speed_limits(values)
    return {
        "config-gps_guidance": {
            "gps_guidance_waypoint_predefined": wps,
            "gps_guidance_mission_end_behaviour": MISSION_END,
            "executing_home_desired_speed_mps": round(speed / 3.6, 4),
        },
        "config-px4_plane_guidance": {
            "speed_setpoint_min_m_s": round(lo / 3.6, 4),
            "speed_setpoint_max_m_s": round(hi / 3.6, 4),
        },
    }


def mav_ids(values: dict, k: int) -> tuple[int, int]:
    """Target k's (1-based) MAVLink (sysid, compid): the settings' list
    ``target_mav_ids`` [[sys, comp], ...] (target 1 first), else the default =
    its unit ID (100 + k) / 1."""
    ids = values.get("target_mav_ids") or []
    try:
        sysid, compid = (int(x) for x in ids[k - 1][:2])
    except (IndexError, TypeError, ValueError):
        return TARGET_ID_BASE + k, 1
    if not (1 <= sysid <= 255 and 0 <= compid <= 255):
        raise ValueError(f"target {k}: MAVLink sys {sysid} / comp {compid} outside 1..255 / 0..255")
    return sysid, compid


def identity_db(tid: int, values: dict) -> dict:
    """Every target's MAVLink identity + output (config-racer_target_gps_service)."""
    rate = _num(values, "target_gps_rate_hz", DEFAULT_GPS_RATE_HZ)
    if not 0.1 <= rate <= 100.0:
        raise ValueError(f"target GPS rate {rate:g} Hz: outside 0.1..100")
    dests = str(values.get("target_gps_destinations") or DEFAULT_GPS_DESTINATIONS).strip()
    sysid, compid = mav_ids(values, int(tid) - TARGET_ID_BASE)
    return {"config-racer_target_gps_service": {
        "mavlink_system_id": sysid, "mavlink_component_id": compid,
        "send_rate_hz": rate, "extra_destinations": dests}}


NOISE_SWITCH = "target_gps_noise_enabled"   # central switches (missing = on);
BIAS_SWITCH = "target_gps_bias_enabled"     # both off = the solved kinematic path


def gps_params(values: dict) -> dict:
    """The flyer's GPS noise + fix state (every target). The noise master
    switch off = no noise (the typed values are kept in the settings)."""
    import target_gps_errors as tge
    noise = tge.values_from(values if values.get(NOISE_SWITCH, True) else {})
    rate = _num(values, "target_pose_rate_hz", DEFAULT_POSE_RATE_HZ)
    if not 1.0 <= rate <= 1000.0:
        raise ValueError(f"target pose rate {rate:g} Hz: outside 1..1000")
    return {"gps_noise": noise, "gps_fix": bool(values.get("target_gps_fix", True)),
            "pose_rate_hz": rate}


def bias_of(t: dict, values: dict) -> list:
    """A waypoints target's bias handles — none while the bias switch is off."""
    import target_gps_errors as tge
    return tge.normalize_handles(t.get("traj_gps_bias")) if values.get(BIAS_SWITCH, True) else []


def waypoint_targets(values: dict, extra_targets=()) -> list[dict]:
    """moving_target's targets as store dicts, target 1 first (its keys are
    flat in ``values``; targets 2..N are ``extra_targets``)."""
    t1 = {k: values[k] for k in PER_TARGET_KEYS if k in values}
    return [t1] + [dict(e) for e in (extra_targets or []) if isinstance(e, dict)]


# A moving_target target's own store keys (the rest of the card is shared).
PER_TARGET_KEYS = ("traj_waypoints", "target_speed", "traj_start_pos", "traj_gps_bias",
                   "traj_source", "traj_ext_sysid", "traj_ext_compid", "traj_ext_port")
TRAJ_SOURCES = ("waypoints", "external")
DEFAULT_EXT_SYSID = 1
DEFAULT_EXT_COMPID = 1
DEFAULT_EXT_PORT_BASE = 15100             # target k listens on 15100 + k − 1 by default
FLYER_UDP_PORTS = (common.TARGET_RESET_PORT, 9031)   # the flyer's own (reset / pilot input)


def source_of(t: dict) -> str:
    src = str(t.get("traj_source") or "waypoints")
    if src not in TRAJ_SOURCES:
        raise ValueError(f"trajectory source {src!r} (one of {', '.join(TRAJ_SOURCES)})")
    return src


def external_of(t: dict, k: int) -> dict:
    """An external target's source: {sysid, compid, port} (port = the UDP port
    published on this host into the target's container), validated."""
    def num(key, default):
        v = t.get(key)
        return int(default if v is None else v)
    ext = {"sysid": num("traj_ext_sysid", DEFAULT_EXT_SYSID),
           "compid": num("traj_ext_compid", DEFAULT_EXT_COMPID),
           "port": num("traj_ext_port", DEFAULT_EXT_PORT_BASE + k - 1)}
    if not 0 <= ext["sysid"] <= 255 or not 0 <= ext["compid"] <= 255:
        raise ValueError(f"external source sys {ext['sysid']} / comp {ext['compid']}: "
                         "outside 0..255")
    if not 1024 <= ext["port"] <= 65535 or ext["port"] in FLYER_UDP_PORTS:
        raise ValueError(f"external UDP port {ext['port']}: 1024..65535, not "
                         + " / ".join(str(p) for p in FLYER_UDP_PORTS))
    return ext


# ── the plan ────────────────────────────────────────────────────────────────
def _entry(k: int, generator: str, params: dict, spawn: tuple, db: dict) -> dict:
    tid = TARGET_ID_BASE + k
    if tid not in TARGET_IDS:
        raise ValueError(f"at most {len(TARGET_IDS)} targets")
    x, y, z, yaw = spawn
    return {"id": tid, "index": k, "ip": target_ip(tid), "generator": generator,
            "params": params, "spawn": {"x": float(x), "y": float(y), "z": float(z),
                                        "yaw": float(yaw)}, "db": db}


def build_plan(world: str, values: dict | None = None, extra_targets=(), home=DEFAULT_HOME,
               db_profile: str = DEFAULT_DB_PROFILE) -> dict:
    """The world's targets (see the module docstring). ``values`` = the world's
    target settings under the SimControl store keys; ``extra_targets`` =
    moving_target's targets 2..N (store dicts); ``home`` = (lat, lon, alt)."""
    world = world_of(world)
    gen = WORLD_GENERATORS.get(world)
    v = dict(values or {})
    home = tuple(float(x) for x in home)
    targets = []
    gps = gps_params(v)
    ident = lambda k: identity_db(TARGET_ID_BASE + k, v)   # noqa: E731
    if gen == "waypoints":
        specs = waypoint_targets(v, extra_targets)
        if len(specs) > common.MAX_TARGETS:
            raise ValueError(f"at most {common.MAX_TARGETS} targets")
        ports = {}
        for k, t in enumerate(specs, start=1):
            try:
                if source_of(t) == "external":
                    ext = external_of(t, k)
                    if ext["port"] in ports:
                        raise ValueError(f"external UDP port {ext['port']} is also target "
                                         f"{ports[ext['port']]}'s")
                    ports[ext["port"]] = k
                    try:
                        x, y, z, yaw = polygon_pose(waypoints_of(t), 0.0)
                    except ValueError:
                        x, y, z, yaw = 0.0, 0.0, 50.0, 0.0
                    params = {**ext, "x": x, "y": y, "z": z, "yaw_deg": math.degrees(yaw), **gps}
                    targets.append(_entry(k, "external", params, (x, y, z, yaw), ident(k)))
                    continue
                wps = waypoints_of(t)
                start = _num(t, "traj_start_pos", 0.0)
                params = {"start_pos": start % 1.0, "bias": bias_of(t, v), **gps}
                targets.append(_entry(k, gen, params, polygon_pose(wps, start),
                                      {**mission_db(t, v, home), **ident(k)}))
            except ValueError as ex:
                raise ValueError(f"target {k}: {ex}") from None
    elif gen == "static":
        x, y, z = target_position(world, v)
        yaw_deg = STATIC_YAW_DEG.get(world, 0.0)
        targets.append(_entry(1, gen, {"x": x, "y": y, "z": z, "yaw_deg": yaw_deg, **gps},
                              (x, y, z, math.radians(yaw_deg)), ident(1)))
    elif gen == "wind":
        x, y, z = target_position(world, v)
        w = {k: (WIND_DEFAULTS[k] if v.get(k) is None else v[k]) for k in WIND_DEFAULTS}
        targets.append(_entry(1, gen, {
            "mean_x": x, "mean_y": y, "mean_z": z,
            "intensity": float(w["wind_intensity"]), "randomness": float(w["wind_randomness"]),
            "drift_speed": float(w["drift_speed"]), "harmonic": bool(w["balloon_harmonic"]),
            "amp_x": float(w["balloon_amp_x"]), "amp_y": float(w["balloon_amp_y"]),
            "rate_x": float(w["balloon_rate_x"]), "rate_y": float(w["balloon_rate_y"]),
            "phase_y_deg": float(w["balloon_phase_y_deg"]), "seed": int(w["wind_seed"]),
            **gps}, (x, y, z, 0.0), ident(1)))
    elif gen == "pilot":
        x, y, z = target_position(world, v)
        p = {k: float(PILOT_DEFAULTS[k] if v.get(k) is None else v[k]) for k in PILOT_DEFAULTS}
        targets.append(_entry(1, gen, {
            "x": x, "y": y, "z": z, "heading_deg": p["pilot_heading_deg"],
            "nominal_kmh": p["pilot_nominal_speed"], "max_kmh": p["pilot_max_speed"],
            "trim_rate_kmh_s": p["pilot_speed_trim_rate"],
            "max_pitch_deg": p["pilot_max_pitch_deg"],
            "heading_rate_dps": p["pilot_heading_rate"], **gps,
        }, (x, y, z, math.radians(p["pilot_heading_deg"])), ident(1)))
    return {"world": world, "home": {"lat": home[0], "lon": home[1], "alt": home[2]},
            "db_profile": db_profile, "targets": targets}


def units_spec(plan: dict) -> list[dict]:
    """start.py / start_px4.py --target-units: [{id, index, ip, spawn}]."""
    return [{k: t[k] for k in ("id", "index", "ip", "spawn")} for t in plan["targets"]]


def target_hosts(plan: dict) -> list[str]:
    """reset_world.py --target-hosts."""
    return [t["ip"] for t in plan["targets"]]


# ── CLI flags (the launch scripts pass the world's target flags here) ───────
_FLOAT_FLAGS = [
    # flag, store key, help
    ("--target-distance-x", "target_distance_x", "target position / centre east (m)"),
    ("--target-distance-y", "target_distance_y", "target position / centre north (m)"),
    ("--target-altitude", "target_altitude", "target altitude above the home ground (m)"),
    ("--target-speed-min-kmh", "target_speed_min_kmh",
     "moving_target: slowest a target flies (config-px4_plane_guidance)"),
    ("--target-speed-max-kmh", "target_speed_max_kmh",
     "moving_target: fastest a target flies (config-px4_plane_guidance)"),
    ("--target-gps-rate-hz", "target_gps_rate_hz", "every target: MAVLink send rate (Hz)"),
    ("--target-pose-rate-hz", "target_pose_rate_hz",
     "every target: motion step + Gazebo pose / ground-truth rate (Hz, default 60)"),
    ("--wind-intensity", "wind_intensity", "windy_target: drift amplitude (m)"),
    ("--wind-randomness", "wind_randomness", "windy_target: vertical bob (m)"),
    ("--drift-speed", "drift_speed", "windy_target: drift rate factor"),
    ("--balloon-amp-x", "balloon_amp_x", "windy_target harmonic: X amplitude (m)"),
    ("--balloon-amp-y", "balloon_amp_y", "windy_target harmonic: Y amplitude (m)"),
    ("--balloon-rate-x", "balloon_rate_x", "windy_target harmonic: X rate (Hz)"),
    ("--balloon-rate-y", "balloon_rate_y", "windy_target harmonic: Y rate (Hz)"),
    ("--balloon-phase-y-deg", "balloon_phase_y_deg", "windy_target harmonic: Y phase (deg)"),
    ("--pilot-heading-deg", "pilot_heading_deg", "pilot world: initial heading (ENU yaw, deg)"),
    ("--pilot-nominal-speed", "pilot_nominal_speed", "pilot world: nominal speed (km/h)"),
    ("--pilot-max-speed", "pilot_max_speed", "pilot world: speed ceiling (km/h)"),
    ("--pilot-speed-trim-rate", "pilot_speed_trim_rate", "pilot world: trim rate (km/h per s)"),
    ("--pilot-max-pitch-deg", "pilot_max_pitch_deg", "pilot world: climb angle at full stick"),
    ("--pilot-heading-rate", "pilot_heading_rate", "pilot world: turn rate at full stick (deg/s)"),
]


def _noise_flags():
    import target_gps_errors as tge
    out = []
    for src, label, unit in tge.TARGET_GPS_SOURCES:
        for f, what in (("noise", f"white sigma ({unit})"),
                        ("rw", f"bias random-walk intensity ({unit}/sqrt(s))"),
                        ("rw_tau_s", "bias correlation time (s, 0 = pure random walk)")):
            key = f"{tge.KEY_PREFIX}{src}_{f}"
            out.append(("--" + key.replace("_", "-"), key, f"every target, {label}: {what}"))
    return out


def add_target_args(ap: argparse.ArgumentParser) -> None:
    g = ap.add_argument_group("targets")
    for flag, key, hlp in _FLOAT_FLAGS + _noise_flags():
        g.add_argument(flag, dest=key, type=float, default=None, help=hlp)
    g.add_argument("--moving-targets", default=None, metavar="TARGETS.json",
                   help="moving_target: its targets, a JSON list of store dicts (target 1 "
                        "first): traj_waypoints [[e, n, alt], ...], target_speed (km/h), "
                        "traj_start_pos (0..1), traj_gps_bias [[s, lateral, vertical], ...]; "
                        "or traj_source \"external\" + traj_ext_sysid / traj_ext_compid / "
                        "traj_ext_port (UDP on this host)")
    g.add_argument("--target-gps-destinations", dest="target_gps_destinations", default=None,
                   help=f"every target: MAVLink host:port list (default {DEFAULT_GPS_DESTINATIONS})")
    g.add_argument("--no-target-gps-fix", dest="target_gps_fix", action="store_false",
                   default=None, help="every target starts with NO GPS fix")
    g.add_argument("--no-target-gps-noise", dest=NOISE_SWITCH, action="store_false",
                   default=None, help="every target: GPS noise OFF (central switch)")
    g.add_argument("--no-target-gps-bias", dest=BIAS_SWITCH, action="store_false",
                   default=None, help="moving_target: GPS bias curves OFF (central switch); "
                                      "with the noise off too a target publishes its exact "
                                      "solved path")
    g.add_argument("--target-gps-noise-seed", dest="target_gps_noise_seed", type=int,
                   default=None, help="every target: GPS noise seed (0 = a fresh one)")
    g.add_argument("--balloon-harmonic", dest="balloon_harmonic", action="store_true",
                   default=None, help="windy_target: per-axis harmonic motion")
    g.add_argument("--wind-seed", dest="wind_seed", type=int, default=None,
                   help="windy_target drift: phase seed (0 = random)")
    g.add_argument("--home-lat", type=float, default=DEFAULT_HOME[0])
    g.add_argument("--home-lon", type=float, default=DEFAULT_HOME[1])
    g.add_argument("--home-alt", type=float, default=DEFAULT_HOME[2])
    g.add_argument("--target-db-profile", default=DEFAULT_DB_PROFILE)


def plan_from_args(world: str, ns: argparse.Namespace) -> dict:
    keys = [k for _, k, _ in _FLOAT_FLAGS + _noise_flags()] + [
        "target_gps_destinations", "target_gps_fix", "target_gps_noise_seed",
        NOISE_SWITCH, BIAS_SWITCH,
        "balloon_harmonic", "wind_seed"]
    values = {k: getattr(ns, k) for k in keys if getattr(ns, k, None) is not None}
    extra = []
    if ns.moving_targets:
        with open(ns.moving_targets, encoding="utf-8") as f:
            specs = json.load(f)
        if not isinstance(specs, list) or not specs or not all(isinstance(t, dict) for t in specs):
            raise ValueError(f"{ns.moving_targets}: expected a JSON list of target dicts")
        values.update({k: specs[0][k] for k in PER_TARGET_KEYS if k in specs[0]})
        extra = specs[1:]
    return build_plan(world, values, extra, (ns.home_lat, ns.home_lon, ns.home_alt),
                      ns.target_db_profile)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--world", required=True)
    ap.add_argument("--targets-out", required=True, metavar="FILE",
                    help="the plan (drone_ctl.py targets --file)")
    ap.add_argument("--units-out", required=True, metavar="FILE",
                    help="start.py / start_px4.py --target-units")
    add_target_args(ap)
    ns = ap.parse_args(argv)
    if not has_targets(ns.world):
        print("TARGET_HOSTS ")
        return 0
    try:
        plan = plan_from_args(ns.world, ns)
    except (OSError, ValueError) as ex:
        ap.error(str(ex))
    for path, doc in ((ns.targets_out, plan), (ns.units_out, units_spec(plan))):
        with open(path, "w", encoding="utf-8") as f:
            json.dump(doc, f, indent=2)
            f.write("\n")
    print("TARGET_HOSTS " + ",".join(target_hosts(plan)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
