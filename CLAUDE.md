# CLAUDE.md — Agent Handover (`betaloop/`)

## Session Addendum (2026-12-24) — targets out of the launchers; target_plan / generators / GPS errors

- `start.py` / `start_px4.py`: `--target-units UNITS.json` ([{id, index, ip, spawn}]) in
  EVERY world with a target model — they only spawn the models; every target flag /
  thread is gone (trajectory, balloon, static, `--extra-targets`, `--fleet-target-mirror`).
  `compute_world_vars(target_spawns=)` → `target_x/y/z/yaw` + `extra_targets`.
- New: `target_plan.py` (the ONE plan + CLI), `target_generators.py` (static / wind /
  pilot, exact ports of the old threads), `target_gps_errors.py` (noise + bias curve).
- `TrajectoryFlyer(geom, speed, z)`: no perturbation; flown bank, `s` exposed.
- Generator `external` (`ExternalTarget`, I/O free: the flyer feeds ENU fixes + attitude);
  target_plan: per-target `traj_source` external + `traj_ext_*` → an `external` entry (card =
  identity only), ports validated 1024..65535, one per target, not 9017 / 9031.

## Session Addendum (2026-12-23b) — `--target-units` (targets flown by their own containers)

- start.py / start_px4.py `--target-units UNITS.json` ([{id, index, ip}], index 1..N):
  `common.load_target_units(path, extra_specs)` → `args.target_unit_list` and the extra
  specs cut / padded to N − 1 (`parse_extra_targets`, which `load_extra_targets` now
  wraps), so N Gazebo models spawn; NO trajectory thread and no leader-path files (the
  units' flyers write them). start.py's fleet fanout listens on 0.0.0.0:9018 when units
  are present (their ground truth arrives from simnet).
- `TrajectoryFlyer` is module-level (the thread's per-target flyer; packets
  byte-identical) and `write_leader_path_file` writes one file — both used by
  drone_stack/target_flyer.py. `write_leader_path_files(..., keep=())`.
- Parsers verified with a 3-unit file; not yet run in Gazebo.

## Session Addendum (2026-12-23) — `path` trajectory type (closed point path)

- `TRAJ_TYPES` += `path`: a closed polyline `path_points` ((e, n) about its centre)
  × `path_scale`, rotated by `rotation_deg` about the centre, placed at
  `offset_ew/ns`; every vertex filleted by `corner_radius` (tangent clamped to half
  the shorter leg). Arc length 0 = the exit of vertex 0's fillet toward vertex 1;
  `start_pos` / `reverse` as for the oval. `_path_segments` (lru_cached on the
  points tuple) + `_path_local`; `trajectory_sample` / `trajectory_perimeter` /
  `leader_path_points` / spawn pose / the flight thread all take
  `path_points=` + `path_scale=` — one definition, as before. Helpers:
  `normalize_path_points` (≥ 3 points, drops duplicates + the closing repeat),
  `load_path_file` (`{"points": [...]}` or a bare list).
- start.py / start_px4.py: `--traj-type path --traj-path-file PATH.json
  [--traj-path-scale K]` (the file is required for path); targets 2..N carry
  `traj_path_points` / `traj_path_scale` in the `--extra-targets` JSON.
- The oval / circle / line are untouched: `trajectory_sample` and
  `leader_path_points` equal the previous commit exactly over 300 / 100 random
  geometries. The 4-corner rectangle `(±(a/2 + r), ±(b/2 + r))` with fillet r
  flies EXACTLY the oval (1e-12 m) — what SimControl's "Shape → points" uses.
- **FIX (pre-existing): `leader_path_points` hung on an oval with corner radius ~0**
  (its fine scan step r·2.5°/10 → ~1e9 samples; start.py writes these files at
  startup). The step is now floored at 5 cm: r = 0 → 4 points in 0.1 s; every
  loop with r ≥ 12 m gives the identical file as before.
- Verified: square perimeter = 4·80 + 2π·10 exactly, no position / heading
  jump; both parsers + spawn pose; the thread on the wire in `unshare -rn`
  (20.000 m/s, first packet = s 0).

## Session Addendum (2026-11-04) — `--gimbal` (simulated camera gimbal)

- start.py: `--gimbal/--no-gimbal`, `--gimbal-link` (default
  `/dev/shm/leaffc/gimbal` — a private dir, NOT /dev/shm itself: protected
  symlinks), `--gimbal-{pan,tilt}-{delay,tau}-ms` (5/8) → bf_sim_bridge;
  DroneLeaf axis names, never roll/pitch (pan = C-40D pitch, tilt = C-40D roll;
  root CLAUDE.md 2026-11-05);
  `compute_model_vars(gimbal_enabled=)` → the drone templates. Fleet mode only
  renders the models (drone bridges get it via drone_ctl).
- `common.camera_link(args)` / `GIMBAL_CAMERA_LINK`: the cameras' link for topic
  PATHS (`fleet_camera_topic(..., link)`, tracker + fleet pilot bridges); SHM
  names are model + sensor, unchanged. start_px4.py untouched (no gimbal on PX4).

## Session Addendum (2026-10-25) — camera FPS controls the normal pipeline

- `common.camera_visualization_step(args)` is shared by BF and PX4 launchers:
  1/max(enabled camera FPS), clamped to [0.5 ms, 1/30 s], fallback 4 ms when
  no enabled positive rate exists. The old 4 ms minimum capped render at 250 Hz.
  Only visualizer pacing changes; independent Simulink dynamics stay 250 Hz.
- Shake Lab no longer overrides rates or sends set_physics on Apply. Its native
  presenter reads the existing bridge's clean RGB. The existing camera update
  flags / template rate propagation remain the original path; no new feed or
  world-map entry. Set normal camera FPS before Initialize.
- Regression `tracker-shake-lab/test_integration.py` checks shared BF/PX4 helper,
  disabled-camera exclusion, 30/90/120/240/360/480 rates and default fallback.

## Session Addendum (2026-10-23) — Shake Lab build dependencies

- `build_check.py` tracks the exporter's new `Recovery*.hh` headers, plus a
  tagged `shake-lab` check for `tracker-shake-lab/build/shake_presenter`.
  No flight launcher / WORLD_MAP changes: the lab's optional owned Gazebo scene
  is a standalone visual-only tool; normal BF / PX4 worlds use attachment mode.

Python launchers for the drone SITL stacks. Two entry points share one utility
module so BF and PX4 stay in feature parity.

## Files

| File | Purpose |
|------|---------|
| `start.py` | Betaflight (BF) stack launcher — BF SITL + `bf_sim_bridge` + Gazebo + OSD |
| `start_px4.py` | PX4 stack launcher (host side) — `px4_sim_bridge` + Gazebo + MAVLink OSD |
| `common.py` | **Shared** utilities: Gazebo env, process mgmt, camera topics, image-bridge metadata, cleanup, and **target trajectory threads** |

**Rule of thumb:** any logic needed by both stacks lives in `common.py`. Do not
duplicate it across `start.py` / `start_px4.py`.

## WORLD_MAP

Each launcher has a `WORLD_MAP` dict mapping a short world name → config:
`sim_world` (SDF file), `gz_name`, and optional target fields:
- `target_model` — passes `--target-model` to `gz_image_bridge` so `onPoseV()`
  tracks the target (required for proximity OSD + tracking).
- `orbit_drive` → `start_orbit_thread` (park_chase)
- `patrol_joint` → `start_patrol_thread` (patrol_park)
- `balloon_wind` → `start_balloon_thread` (balloon_test)

## Target trajectory threads (in `common.py`)

All send a 72-byte `VisualPosePacket` (`struct "<Qd3d4d"`: seq, t, pos[3], quat[4])
at ~60 Hz to an `ExternalPosePlugin` UDP port:

| Function | UDP port | Motion |
|----------|----------|--------|
| `start_orbit_thread` | 9017 reset / `TARGET_UDP_PORT` | circular orbit |
| `start_patrol_thread` | — | back-and-forth + optional sine |
| `start_balloon_thread` | 9014 (`BALLOON_UDP_PORT`) | smooth Lissajous drift |

## Recent Work

### MAVLink OSD wiring (PX4)
`start_px4.py` injects `--mavlink-port` (default **14560**) and OSD args into
`start_fpv_bridge`; `gz_image_bridge` parses MAVLink over UDP. `common.start_fpv_bridge`
supports `osd_args` and drains the bridge's stderr via a daemon thread (see fix below).

### Balloon target parity (BF ↔ PX4)
Previously the balloon target was static in the PX4 stack. Root cause:
`start_px4.py`'s `WORLD_MAP["balloon_test"]` was missing `target_model` and
`balloon_wind`. Fixed by:
1. Adding `"target_model": "balloon_target"` + `"balloon_wind": True` to PX4 WORLD_MAP.
2. Adding `--wind-intensity`, `--wind-randomness`, `--drift-speed` CLI args to `start_px4.py`.
3. **Centralizing** the Lissajous drift loop into `common.start_balloon_thread()`
   (previously an inline `_wind_loop` closure in `start.py`). Both launchers now call it.

The balloon model is `balloon_target` in `rocket_drone_balloon_test_vis.sdf`, driven
by `ExternalPosePlugin` on UDP **9014**.

### stderr pipe deadlock fix
The parent launcher opened the FPV bridge with `stderr=PIPE` but never drained it
after reading IMGMETA. `gz_image_bridge`'s MAVLink thread blocked on `fprintf`
(stderr 64KB pipe full) while holding `g_telem_mutex`, deadlocking the render loop
→ cameras froze on disarm/land. Fix: drain stderr in a daemon thread in `common.py`
(and removed per-packet debug prints in the C++ side).

### Intermittent `ARM denied BOOT GRACE` (BF stack)
Symptom: sometimes arming is blocked by `BOOT GRACE` and never clears; other
times it's never seen. Two compounding causes:

1. **SITL sim-time clock.** BF's `millis()` is driven by `fdm_packet`
   timestamps from `bf_sim_bridge`. The grace check is
   `millis() >= pwr_on_arm_grace * 1000`. With the BF default of 5 s, the
   condition can never be met in the window before the bridge starts feeding
   packets (sim time stays ~0) → grace appears stuck forever.
2. **Stale eeprom.** The setting `set pwr_on_arm_grace = 0` lives in
   `configure_betaflight.py` COMMON_COMMANDS, but it only takes effect if
   eeprom.bin was actually (re)written with it. A flaky `--config` write left
   the old 5 s default in place → intermittent behavior.

**Runtime guard (in `start.py`):** `send_bf_cli_commands()` opens the BF CLI
(TCP 5761) right after the port comes up and sends `set pwr_on_arm_grace = 0`
every launch. This enforces grace=0 even if eeprom is stale. See
`send_bf_cli_commands()` and the call right after `wait_for_port(... 5761 ...)`.

See also the root `CLAUDE.md` and `configure_betaflight.py` notes on the
non-destructive eeprom write.

## Quick test

```bash
python3 start_px4.py --world balloon_test --gazebo --chase-cam
python3 start.py     --world balloon_test --gazebo --chase-cam
```

Import sanity check:
```bash
python3 -c "import start, start_px4; from common import start_balloon_thread"
```

## Adding a new world (checklist)

A new world short-name must be registered in **several** maps or it half-works:
1. Both launchers' `WORLD_MAP` (`start.py` **and** `start_px4.py`) — keep parity.
2. `reset_world.py`'s separate `WORLD_MAP` (short name → Gazebo `<world>` name),
   or SPACE/RC resets silently no-op for that world.
3. `leaf-sim-ui/ui/screens/settings.py` `WORLDS`, plus per-world widget
   visibility + `get_settings`/`restore` branches, `backend/supervisor.py`
   flag mapping, and `ui/i18n.py` (en + ar). See `leaf-sim-ui/CLAUDE.md`.

Target-trajectory threads (orbit/patrol/balloon) are daemon threads stopped via
a `threading.Event` and `join(timeout=…)` on shutdown — follow that pattern for
any new motion so Ctrl-C exits cleanly.

## Session Addendum (2026-06-13)

- No launcher code changes were required in `betaloop/`, but BF defaults consumed
   by the BF startup flow were updated upstream in `configure_betaflight.py`.
- ANGLE mode AUX mapping is now CH11 (AUX7), not CH10:
   `aux 1 1 6 1200 2100 0 0`.
- Thaqib profile defaults were synced to `F7_104_tuning.txt` profile 0/rateprofile 0.
   If a transmitter still toggles CH10 for ANGLE, mode engagement will no longer
   match expectations; use CH11 for ANGLE with current defaults.

## Session Addendum (2026-06-22)

- `--physics` retained but simulink-only (`choices=["simulink"]`); physics-world
  rendering removed from `_render_all_templates`; `bf_sim_bridge` always runs.
- Cameras: per-feed BooleanOptional toggles (`--pilot-cam` / `--tracker-wide-cam`
  / `--tracker-narrow-cam` / `--thermal-cam` / `--chase-cam`). Wide tracker
  renamed `fpv_tracker_cam`→`fpv_tracker_wide_cam`; narrow geometry
  `--tracker-narrow-*`. Clean tracker/thermal feeds spawn via shared
  `common.start_tracker_bridges()`. `compute_model_vars` gained per-camera enable
  flags + `tracker_wide_*` / `tracker_narrow_*` vars.
- Targets: `common.TARGET_REFS` (prop_plane/stingjet);
  `compute_world_vars(target_drone=)` emits `target_mesh_uri` /
  `target_model_uri` / `target_visual_pose` / `target_scale`. `--target-drone` on
  both launchers; WORLD_MAP marks drone-target worlds `"target_drone": True`
  (proximity bbox then comes from `TARGET_REFS`, not WORLD_MAP).

## Session Addendum (2026-06-23) — per-camera fisheye toggle

- `--tracker-wide-fisheye` / `--tracker-narrow-fisheye` / `--thermal-fisheye`
  (BooleanOptional on both `start.py` and `start_px4.py`) pick fisheye
  (wideanglecamera) vs rectilinear per feed; defaults wide=fisheye,
  narrow=rectilinear, thermal=rectilinear. `compute_model_vars` gained
  `tracker_wide_fisheye` / `tracker_narrow_fisheye` / `thermal_fisheye`, emitted to
  the model templates. `launch.sh`/`launch_px4.sh` forward the flags via their
  catch-all `*)` case (no explicit case needed).

## Session Addendum (2026-06-23) — utility camera

- `--utility-cam` (+ `--utility-cam-pitch/-roll`, `--utility-hfov/-vfov`,
  `--utility-cam-width/-height/-fps`, `--utility-fisheye`, and BF-only
  `--utility-rtsp[...]`) add a 4th clean tracker-style feed `fpv_utility_cam`, cloned
  from the wide tracker. `compute_model_vars` gained `utility_*` params/vars;
  `start_tracker_bridges` feeds tuple got
  `("utility_cam","fpv_utility_cam",[],"utility","Utility")` → SHM + (BF) RTSP.
  start_px4.py mirrors enable+geometry+fisheye (no per-feed RTSP, like the other px4
  feeds). Defaults seeded from wide (fisheye on, 114.6/98.9), enable default off.

## Session Addendum (2026-06-23) — parameterised target scale (all targets)

- `TARGET_REFS` entries gained `base_scale` (scale at which `bbox` was measured) +
  `default_scale` (applied default; prop_plane 1.8, stingjet 0.154 = 2.9 m span).
  `compute_world_vars(target_scale=)` applies to **any** target: effective =
  override else `default_scale`; scales `target_bbox` by `scale/base_scale`; emits
  `target_model_name`. `render_vis_templates` also renders
  `models/<target>/model.sdf.j2` (both prop_plane + stingjet) with `target_scale`.
  `--target-scale` on start.py + start_px4.py; both use the scaled
  `world_vars["target_bbox"]` for `--target-bbox`.

## Session Addendum (2026-06-23) — parametric moving_target trajectory

- `common.py`: `start_orbit_thread`/`start_patrol_thread` superseded by
  `start_trajectory_thread` (60 Hz, `<Qd3d4d` to 9016 + mirror 9018, reset on 9017
  → s=0). Pure helpers `_traj_local_path` (oval/circle/line, path(0)=(0,0), +X start),
  `trajectory_sample` (world E/N/yaw after rotation+offset), `trajectory_start_pose`
  (s=0, for the world spawn). `TRAJ_TYPES = (oval,circle,line)`.
- `compute_world_vars` gained `traj_type/traj_rotation_deg/traj_offset_ew/ns/
  oval_ew_len/oval_ns_len/corner_radius/circle_radius/line_length/player_heading_deg`
  (all None-coalesced) → emits `target_spawn_x/y/yaw` + `player_heading_rad`.
- WORLD_MAP collapsed to `moving_target` (`trajectory_drive: True`,
  target_model `moving_target`); `park_chase`/`patrol_park` removed from both
  start.py + start_px4.py + reset_world.py. Dispatch is a single
  `if trajectory_drive: start_trajectory_thread(...)`. `DEFAULT_WORLD=moving_target`
  (start.py). The legacy `--target-orbit-*`/`--patrol-*` args remain defined but unused.

## Session Addendum (2026-06-24) — RTSP CRF flag

- `_append_rtsp` gained a `crf` param (after `bitrate`) → emits `--stream-crf` to the
  bridge. New per-feed CLI args `--tracker-wide-rtsp-crf` / `--tracker-narrow-rtsp-crf`
  / `--thermal-rtsp-crf` / `--utility-rtsp-crf` (int, default **23**; 0 = off/ABR).
  RTSP stays BF-only (px4 passes no `*_rtsp` url → `_append_rtsp` no-ops). Fixes 480p+
  RTSP macroblocking (bitrate starvation, not CPU). See `aeroloop_gazebo/CLAUDE.md`.

## Session Addendum (2026-06-24) — per-camera fisheye lens intrinsics

- `common.py`: `compute_model_vars` gained 16 lens params (`<cam>_lens_c1/c2/c3/fun`
  for wide/narrow/thermal/utility; defaults 1.05/4.0/0.0/"tan") → emitted to the model
  templates (fun sanitized via `sanitize_lens_fun`). New module consts `LENS_FUNS`
  (tan/sin/id), `LENS_DEFAULT`, `LENS_PRESETS` (stereographic/equidistant/equisolid/
  orthographic). Shared helpers `add_lens_args(group)` (adds `--<cam>-lens-c1/c2/c3/fun`
  to a parser) and `lens_kwargs_from_args(args)` (collects them) keep both launchers DRY.
- `start.py` + `start_px4.py` both call `add_lens_args(drn/sim)` and pass
  `**lens_kwargs_from_args(args)` into `compute_model_vars`. Lens only affects fisheye
  feeds (it's inside the `{%- if <cam>_fisheye %}` block). See `aeroloop_gazebo/CLAUDE.md`.

## Session Addendum (2026-06-28) — balloon harmonic-oscillation mode

- `common.start_balloon_thread` gained a **harmonic** mode (default off → existing
  Lissajous drift preserved). Params `harmonic`, `amp_x`, `amp_y`, `rate_x`, `rate_y`
  (Hz), `phase_y_deg`. Motion: `x = cx + amp_x·sin(2π·rate_x·t)`,
  `y = cy + amp_y·sin(2π·rate_y·t + phase_y)`, `z = cz` (constant). The **centre is
  the target position** (`mean_x/y/z` ← `--target-distance-x/-y` + `--target-altitude`),
  so no new centre args. Equal amp/rate + phase 90° = circle (verified: traces a circle
  of radius=amp about the centre to machine precision).
- CLI on **both** launchers: `--balloon-harmonic` (store_true) + `--balloon-amp-x/-y`,
  `--balloon-rate-x/-y`, `--balloon-phase-y-deg`. start.py reads centre from
  `world_vars["target_*"]`; start_px4.py from `args.target_distance_*`/`target_altitude`.

## Session Addendum (2026-06-28) — balloon target type + windy_target rename

- `common.TARGET_REFS` gained **`balloon`** (a primitive: `primitive:"sphere"`,
  `radius`, `color`; no mesh). `compute_world_vars` now also emits
  `target_primitive` / `target_radius` / `target_color`. `--target-drone` choices
  include `balloon`; its default scale is 1.0.
- World **`balloon_test` → `windy_target`** in both `WORLD_MAP`s. New keys on the
  entry: `target_drone:True`, `default_target:"balloon"` (keeps `balloon_wind:True`).
  `shake_test` gained `target_model:"shake_target"`, `target_drone:True`,
  `force_target:"balloon"`, `static_target:True`.
- New `WORLD_ALIASES = {"balloon_test":"windy_target"}`; `parse_args` (both
  launchers) resolves the alias, then resolves the **effective target**:
  `force_target` > explicit `--target-drone` > `default_target` > DEFAULT. So
  shake_test is always balloon, windy_target defaults to balloon, others prop_plane.
  `--target-drone` default is now `None`. shake_test also defaults the look-at
  balloon to x=8, alt=2 when unset.
- The balloon (drift/harmonic) thread is unchanged — it now drives whatever
  target the windy_target world spawns (balloon sphere or a drifting mesh).

## Session Addendum (2026-07-16) — terrain theme + sky brightness

- `common.TERRAIN_THEMES` (desert/lush: `label`, `ground_color`) +
  `apply_terrain_theme(theme)` — copies `models/baylands_terrain/media/Textures/
  themes/<theme>/{Grass,Sand,DirtPath}.png` over the live textures (the DAE
  hardcodes the filenames; filecmp no-op when already applied). Called from
  `render_vis_templates` using `world_vars["terrain_theme"]`, so both stacks get
  it with no launcher-specific code.
- `common._sky_vars(brightness)`: 0.15–1.0 scalar → `sky_time`, `sun_diffuse`,
  `sun_specular`, `sun_direction`, `background_color` (warmer/lower sun + darker
  sky as it drops; 1.0 reproduces the previous hardcoded values exactly).
  Merged into `compute_world_vars(...)` output.
- New flags on **both** launchers: `--terrain-theme {desert,lush}` and
  `--sky-brightness F` (defaults None → desert / 1.0). Only the moving_target
  world template consumes the vars so far.

## Session Addendum (2026-07-16b) — sky brightness actually dims the skybox

- **Why:** Harmonic's ogre2 sky is a static cubemap; `<sky><time>/<humidity>`
  are dead SDF params (RenderUtil only calls `SetSkyEnabled(bool)`, no
  cubemap_uri in the sensors path). The `_sky_vars` sun/background dimming
  alone left the sky at full noon brightness.
- `common.ensure_sky_media(brightness)`: builds+caches a
  `GZ_RENDERING_RESOURCE_PATH` override tree per 5% brightness step
  (`aeroloop_gazebo/media_cache/gz_rendering_bNNN`, symlink mirror of
  `/usr/share/gz/gz-rendering8` + a real dimmed `skybox.dds`). Called from
  `render_vis_templates` (exports the env var; gz inherits). Returns None at
  100% (stock media, env untouched). Stale caches auto-rebuild via a stamp
  (source path/size/mtime + curve version `v3`).
- `common._scale_dxt1_dds(src, dst, factors)`: vectorised numpy DXT1 cubemap
  decode → per-channel scale → **uncompressed A8R8G8B8** cubemap DDS write.
  Uncompressed on purpose: scaling DXT1's 5/6-bit endpoints far down causes
  severe banding (tried first — ugly). Factors are display-ratio ** 2.2
  (ogre2 PBR tone-mapping compensation, measured) with a subtle warm shift
  (G × (1-0.10w), B × (1-0.18w)) so the dusk sky stays bluish, not olive.
- Verified via headless `gz sim -s` + camera sensor frame capture: mean sky
  RGB 167/187/207 (stock) → 113/120/128 (50%) → 79/81/84 (20%), smooth.

## Session Addendum (2026-07-16c) — cloud density implemented via skybox synthesis

- `ensure_sky_media(brightness, cloud_density)` (was brightness-only): cache
  dirs are now `gz_rendering_b{key}_c{dkey}` (density quantized to 10%);
  returns None only when BOTH knobs are stock. `render_vis_templates` passes
  `world_vars["cloud_density"]` — note compute_world_vars defaults it to 0.7,
  so default launches now build+use `b100_c070` (clouds ~30% thinner than the
  stock texture). Stamp `v7`.
- Pipeline split into `_dxt1_faces` (vectorised DXT1 cubemap decode),
  `_thin_clouds`, `_box_blur` (cumsum box blur), `_write_argb_cubemap`.
- `_thin_clouds`: per face, seed a clear-sky estimate from strongly-saturated
  blue texels (sat>0.26, v>0.30) via normalized convolution (3× box blur r=64 —
  ONE pass leaves rectangular kernel artifacts), then fade each texel by its
  **luminance excess** over that estimate (excess/25, clamped). A color-only
  cloud classifier fails here — the skybox's clouds are wispy blue-tinted
  (sat 0.2-0.4). Sun disc/glow protected via a v>0.78 highlight guard; ground
  silhouettes (darker than sky) untouched by construction.
- Source-resolution guard: an inherited GZ_RENDERING_RESOURCE_PATH is used as
  the SOURCE tree only if it isn't inside our media_cache (else a rebuild would
  decode its own uncompressed output as DXT1 and fail); when the override is
  stock, a stale cache-pointing env var is actively unset.
- Cloud MOTION is not implementable this way (static cubemap) — needs a custom
  plugin (e.g. scrolling cloud-layer dome) if ever wanted.
- **v9 correction (same session):** three approaches were tried and the first
  two look bad — (1) per-face normalized-convolution fill turns mostly-cloudy
  faces gray with visible face seams; (2) uniformly fading deviations leaves
  flat "ghost" patches at low density. Final algorithm: fit ONE global
  elevation→color ramp from saturated-blue sky texels across all faces
  (`_cube_dirs` gives per-texel directions; up axis = opposite the darkest
  face; ramp evaluated CONTINUOUSLY via np.interp — nearest-bin lookup leaves
  concentric zenith rings), then treat density as cloud COVERAGE: smooth
  |deviation| field → keep the top `d` fraction of cloud energy at full
  contrast (soft threshold at the energy quantile), replace the rest with the
  ramp. Guards: sun glow (v>0.78), dark ground (v<0.25), below-horizon
  (elev<0.05). Verified in-engine: density 0.1 = clear blue zenith with a few
  natural clouds; no seams, no ghost patches. Stamp `v9`.

## Session Addendum (2026-07-16d) — cloud wispiness + darkness (skybox v10)

- `_thin_clouds(faces, density, darkness=0)`, stamp/curve **v10**, cache dirs
  now `gz_rendering_b{b}_c{d}_k{k}` (darkness quantized 10%).
- **Wispiness:** as density drops, the cloud deviation layer is blended toward
  an anisotropically streaked copy (`blur(dev, rv=2, ru=36)`, u ≈ world-
  horizontal on side faces) BEFORE the coverage threshold — stock cirrocumulus
  decays into thin cirrus wisps instead of chopped cotton blobs. Protected
  texels (sun/ground/below-horizon, now a combined `protect` field) are
  excluded from the layer so they never smear.
- **Darkness** (`--cloud-darkness` 0-1, UI "Cloud darkness" slider next to
  Cloud density, key `cloud_darkness`, supervisor emits in both builders):
  kept cloud texels are multiplied by `1 - 0.55*k*cloudy` — cloudy weight uses
  an ABSOLUTE smoothed-deviation scale (clip((strength-10)/20)), NOT the
  density threshold t (at density 1.0 t→min and the whole sky would darken).
- `_write_argb_cubemap` now dithers (±0.75 LSB uniform, seeded rng) before
  8-bit quantization — the synthetic gradient is smooth enough that plain
  rounding showed concentric elevation rings in-engine.
- Verified in-engine: density 30% = sparse wispy whites; density 80% +
  darkness 80% = grey nimbus with dark shadow patches; density 100% +
  darkness 0 = byte-stock behaviour (override skipped entirely).
- **v12 correction (same session):** two more fixes after in-the-loop review.
  (1) The concentric zenith rings were NOT quantization (dither didn't kill
  them) but wiggles in the fitted ramp itself — cloud contamination biases a
  per-bin MEAN at specific elevations, and each wiggle renders as a ring. Ramp
  is now per-bin **median** + heavy smoothing (3× width-9 box) + evaluated on
  a 1024-knot fine grid. (2) The coverage/streak field is now rasterised into
  an **elevation×azimuth grid** (512×256, azimuth wraps) and smoothed/streaked
  there, then bilinearly sampled back — per-face blurs cut clouds with
  straight edges at cube-face seams, and grid-space streaking is true
  world-horizontal. Kept clouds show ORIGINAL texture (only the coverage
  footprint stretches into wisps as density drops — blurring the layer itself
  made out-of-focus smudges). (3) Sun protection is now **geometric** (a
  7°→16° cone around the brightness-weighted sun direction) — the old
  v>0.78 brightness guard shielded the whole cloud bank around the sun from
  thinning. Stamp `v12`. Verified in-engine at density 10%: near-clear smooth
  sky, one textured cloud, no rings/seams/banks.
- **v13/v14 (same session) — density scale extended beyond stock:** STOCK
  cloud cover now sits at the **80% pivot** (`_PIVOT = 0.8`; ensure_sky_media
  skips the override only at b100/d80/k0). Below the pivot = coverage thinning
  as before; above it the faint inter-cloud veil deviations are amplified
  (gain 2.4 bright / 0.9 dark, scaled by 20/(|dev|+20) so cores don't blow
  out) → 100% reads as a denser cirrocumulus deck. Enhancement shaping learned
  the hard way: no boost near the horizon (the warm haze band amplifies into a
  salmon stripe), feathered off 30°→60° around the sun (its faint glare rays
  amplify into a visible fan), negative deviations at reduced gain (full gain
  turns the blue sky navy). Darkness deepens slightly with enhancement
  (0.55 + 0.15*enh). Stamp `v14`. In-engine verified: 100% clearly denser
  than stock, no salmon band / sun fan / navy sky.

## Session Addendum (2026-07-18) — TARGET_REFS: bbox axis order was wrong for 3 of 4 worlds

- **Bug:** `TARGET_REFS[...]["bbox"]` stored ONE half-extent string, but
  `gz_image_bridge` rotates the drone→target delta by the **inverse of the
  tracked entity's quaternion** and tests `|lx|<=bx, |ly|<=by, |lz|<=bz`, so the
  half-extents live in that entity's LOCAL frame — and the mesh sits differently
  in it per world:
  * inline-visual worlds (`moving_target`, `windy_target`, `shake_test`) apply
    `visual_pose` (`1.57079 0 1.5708`) INSIDE the tracked link ⇒ **length on body
    X, span on body Y**;
  * `<include>` worlds (`collision_test`) inherit `model.sdf`'s link pose
    (`-1.5708 0 0`) ⇒ **span on body X, length on body Y**.
  The stored value used the `<include>` order, so the proximity OBB was **X/Y
  transposed in the 3 inline worlds** — for both prop_plane and stingjet (not just
  stingjet). `moving_target` passes `--target-link geranium_link`, but that link
  has no `<pose>` in the inline worlds, so `link_rel_q` is identity and the test
  frame is still the model frame.
- **Fix:** `TARGET_REFS` now stores `dims` = FULL extents at scale 1.0 on the
  target's own body axes `(length, span, height)`, measured from the `.glb`
  (node transforms included); new `target_bbox_extents(target, world, scale)`
  derives the half-extents and ORDERS them per path, using the new
  `TARGET_INCLUDE_WORLDS = {"collision_test"}` set. `compute_world_vars` calls it.
  **A new `<include>`-based world must be added to that set** or its hit box comes
  out transposed.
- `base_scale` and `bbox` keys are **gone** (only `compute_world_vars` read them):
  `dims` is at scale 1.0, so half-extents are just `dims*scale/2` — no
  measured-at-this-scale bookkeeping. `target_radius` (balloon) now scales by
  `target_scale` directly (identical result; its base_scale was 1.0).
- Values are now **exact** — the old prop_plane entry carried a silent ~10% pad.
  Margin belongs to the user-facing `--hit-box-scale` (default **6.5**), which
  multiplies these, so the pad was both redundant and hid the true size.
- Net effect (defaults): `moving_target`+prop_plane `0.792,1.047,0.186` →
  `0.9491,0.7182,0.16865`; `moving_target`+stingjet `0.94,0.54,0.16` →
  `0.53432,0.93963,0.161305`. `collision_test` ordering unchanged (was correct);
  balloon unchanged (sphere ⇒ isotropic, order-independent).
- Verified: all 4 worlds × 3 targets × 2 scales asserted against the measured
  mesh dims, plus the exact `--target-bbox` string reaching the bridge per world.

## Session Addendum (2026-07-19) — ensure_ground_mesh (tiled far ground)

- `common.ensure_ground_mesh(tile_m=GROUND_TILE_M)` writes
  `aeroloop_gazebo/models/ground_tiled/ground.obj` — a 20 km quad whose UVs
  repeat every **6 m** (`GROUND_TILE_M`; `GROUND_HALF_SIZE_M = 10000`).
  Content-compared before writing, so repeat launches don't touch it.
  Gitignored: the tiling period is baked into the UVs, so it's generated, not
  committed. Called from `render_vis_templates` — **after**
  `apply_terrain_theme`, since the material points at the live theme texture.
- `compute_world_vars` emits `ground_mesh_uri` + `ground_texture_uri`
  (`GROUND_TEXTURE_REL` = the terrain's own `Grass.png`). Both are absolute
  `file://` URIs — the mesh lives outside any model dir, so `model://` would
  not resolve. `ground_color` is still emitted for the template's fallback path.
- Why the texture is the terrain's own grass: it makes the far ground follow
  `--terrain-theme` with no extra plumbing AND match the baylands tiles it
  abuts (desert `Grass.png` is sandy, lush is green).

## Session Addendum (2026-07-25) — per-feed RTSP codec (h264/h265)

- `common._append_rtsp` gained a `codec="h264"` param → emits `--stream-codec`
  to the bridge. `start_tracker_bridges` passes
  `getattr(args, f"{rp}_rtsp_codec", "h264")` for each feed.
- Four new `start.py` args: `--tracker-wide-rtsp-codec` / `--tracker-narrow-rtsp-codec`
  / `--thermal-rtsp-codec` / `--utility-rtsp-codec` (`choices=["h264","h265"]`,
  default h264). RTSP is BF-only, so **start_px4.py is untouched** (its feeds pass
  no `*_rtsp` URL → `_append_rtsp` no-ops). Requires the bridge rebuild to take
  effect (the flag reaches `gz_image_bridge --stream-codec`).

## Session Addendum (2026-08-01) — trajectory sinusoidal perturbation

- `start_trajectory_thread(perturb=, perturb_lat_amp=, perturb_lat_rate=,
  perturb_vert_amp=, perturb_vert_rate=, perturb_phase_deg=)`: lateral weave +
  altitude sinusoid about the nominal loop, with a FLOWN attitude (yaw follows
  velocity, pitch = −atan2(vz,vh), roll = coordinated bank −atan(vh·ψ̇/g) —
  banks into the weave and the corners). FD attitude + 1-pole smoothing
  (τ=0.3 s), clamps ±60°/±45°. `trajectory_sample` is untouched (UI mirror
  stays byte-identical); perturbation rides on top in the thread. Reset (9017)
  re-zeros the phase and drops the FD state. Perturb off = legacy packets
  exactly (yaw-only quat, constant z).
- Sign traps documented on `_euler_zyx_to_quat`: Gazebo ENU/FLU RPY has +pitch
  = nose DOWN and +roll = left-wing-up (bank right); both attitude formulas
  carry a minus. Verified against the analytic coordinated bank on a circle.
- `--traj-perturb*` flags on BOTH `start.py` and `start_px4.py` (parity), passed
  through to the thread with the same defaults (10 m @ 0.1 Hz lat, 5 m @ 0.1 Hz
  vert, phase 0°).

## Session Addendum (2026-08-20) — falcon_trainer target (red/black-checker RC plane)

- `TARGET_REFS` gained **`falcon_trainer`**: a ~1.8 m HobbyKing Falcon Trainer
  20cc (real specs: span 1860 mm, length 1550 mm — the user's aircraft) in its
  red / black-checkerboard scheme. `dims (1.550, 1.860, 0.500)`, default scale
  1.0. The mesh is a **generated OBJ of lofted convex solids**
  (`aeroloop_gazebo/models/falcon_trainer/meshes/`, COMMITTED — regenerable via
  `generate_falcon.py` next to it, an asset like the .glbs): fuselage tapering
  to the tail boom, wing/elevator tapered toward the tips with ROUNDED leading
  edges (arc-profile ribs), swept rounded fin; checkered wing/stab as separate
  red/black solids (no textures → no loader dependencies, and the checkers
  double as high-contrast tracker features), prop + spinner, aluminum
  taildragger legs + 12-gon wheels. Face winding is auto-corrected per face
  against the solid centroid (all solids convex) — safe for single-sided
  rendering. Attachment gotcha (bit twice): parts that mated with the OLD
  square fuselage (fin root, tail-gear leg) must reach INTO the tapered boom
  or they float — verified with a tail close-up render.
- **GT pose = geometric (AABB) centre, verified in-engine:** the generator
  asserts the mesh AABB centre is exactly the origin, and identity
  visual/link poses keep the model origin there — so the pose driven over UDP
  (and mirrored as ground truth on 9018) IS the bounding-box centre at any
  scale. Measured from a top-down capture: silhouette bbox centre within
  **2.0 cm / 0.0 cm** (nose/span axes) of the commanded pose. The silhouette
  pixel CENTROID sits ~9 cm ahead of it (wing mass forward vs thin tail boom)
  — inherent airframe asymmetry, same class as any aircraft mesh, not an
  origin error. Measurement gotchas that faked a 19.5 cm offset first: the
  nose-marker's anti-aliased edge ring passes a colour-diff mask even when
  pure blue is excluded, and top-down projected size must use the depth of the
  WING plane, not the model origin — remove the marker and use per-part depth
  before trusting silhouette centres.
- **Frame convention differs from the .glb targets — deliberately.** The OBJ is
  modeled DIRECTLY in the Gazebo body frame (+X nose, +Y span, +Z up, AABB
  centred at origin), so `visual_pose` is identity AND
  `models/falcon_trainer/model.sdf.j2`'s link pose is identity. Consequence:
  the include-world bbox transposition does not apply — `target_bbox_extents`
  now honours a per-target **`include_swap`** key (default True = the .glb
  behaviour; falcon sets False). A future generated body-frame target should
  copy that; a future .glb target should NOT.
- Everything else was already derived: `--target-drone` choices from
  TARGET_REFS keys, model template rendering from `target_model_name`,
  `target-mesh-color` override works on the OBJ too (SDF material fully
  replaces MTL materials — default keeps the baked red/black scheme).
  leaf-sim-ui `TARGET_DRONES` + `TARGET_DEFAULT_SCALES` gained the entry.
- The provided `v_max`/`a_max` fields are NOT consumed by this stack (target
  speed limits are per-world settings, e.g. the pilot world's speed knobs).
- **Verified in-engine, not assumed:** headless `gz sim -s` + camera-topic
  captures (top-down + three-quarter) show the checkered planform matching the
  user's tracker screenshot, MTL colours honoured by ogre2, upright, nose on
  +X; bbox asserted for both world paths at 2 scales, glb targets' bboxes
  regression-checked byte-identical. Capture gotcha: camera `<save>` writes
  nothing headless on this box — subscribe with
  `gz topic -e -n 1 --json-output -t .../image` and decode base64 instead
  (with `__EGL_VENDOR_LIBRARY_FILENAMES=.../10_nvidia.json` + DISPLAY set).

## Session Addendum (2026-09-01) — camera mount offsets

- `compute_model_vars` gained `tracker_wide/tracker_narrow/thermal
  _cam_offset_x_mm/_y_mm` (operator convention: mm, x forward, y RIGHT) and
  emits `<cam>_cam_x/_y` in body-FLU metres (y negated; `+ 0.0` kills −0.0) for
  the model templates. `--<feed>-cam-offset-x/-y` flags on both launchers,
  passed through both `compute_model_vars` call sites. Offsets ADD to each
  drone's base mount (iris: 0.15 0 0.03); pose translation is parent-frame so
  the tilt/twist never rotates it.

## Session Addendum (2026-09-02) — fisheye VFOV is now honest (lens-aware source height)

- `compute_model_vars` derives each camera's SOURCE image height via the new
  `_img_height(width, hfov, vfov, fisheye, c2, c3, fun)`: pinhole tan-ratio
  when rectilinear (unchanged), but through the ACTUAL lens curve when that
  feed's fisheye flag is on — `height/width = fun(v/2/c2+c3)/fun(h/2/c2+c3)`
  (c1 and the scale_to_hfov f cancel; equidistant ⇒ simply v/h). Previously the
  tan formula was used regardless, so a fisheye feed's VFOV never meant its
  true vertical coverage (e.g. equidistant 88×47 @ 854 rendered only ~43° and
  then got stretched).
- **Consequence:** fisheye feeds' SHM/source frame sizes change for the same
  spins (default tan/4 lens 114.6×98.9 @ 640 → height 480 → **549**). SHM
  consumers read w/h from the header, but anything with hardcoded frame-size
  expectations (leaf-tracker configs, recordings) should be re-checked.
- **Registration rule (from the live two-camera debugging):** for a
  narrow-in-wide slice, both feeds need the same lens model + same relative
  twist handling (180° flip when rolls are +90/−90), and the same
  source→output stretch. Equal HFOV:VFOV ratios at equal output aspect give
  identical stretch on both feeds, which cancels in the slice — e.g. wide
  88×47 + narrow 42×22.43 (= 42·47/88) at 854×480 out ⇒ uniform ×88/42 slice.
  Verified by NCC registration on live SHM frames at each step (anisotropy
  measured 2.5/2.0 → 2.1/1.7 → predicted uniform 2.095).

## Session Addendum (2026-09-03) — sensor-seating misalignment rotations

- `compute_model_vars` gained `<cam>_cam_rotation_about_y_deg` /
  `_about_x_deg` for wide/narrow/thermal (defaults 0): an improperly-SEATED
  sensor, i.e. rotations applied AFTER the mount tilt/twist, about the
  **DRONE BODY axes in the operator convention** (x forward, y positive
  RIGHT — the same frame as the offset params), **y first then x** (the
  order is the spec): `R = Rx(−rot_x)·Ry(−rot_y)·Ry(pitch)·Rx(roll)`
  (extrinsic pre-multiplication). Signs verified empirically by the
  operator (final, after two flips): +rot_y = nose UP, +rot_x = bank LEFT;
  the emitted SDF x offset is also NEGATED (`-offset_x_mm/1000`, like y) —
  all four signs are the operator's observed convention, do not "fix" them
  back to axis-label intuition.
  **(2026-09-03b — REVISED from the first cut, which post-multiplied about
  the mounted sensor's own axes. That made rot-about-x a roll around the
  boresight — near-zero image shift for a centred target — while
  rot-about-y tilted the boresight at full px/° rate; user spec is body
  frame, matching the offsets. With body axes both rotations deflect an
  up-looking camera's boresight 1:1.)**
- A single SDF `<pose>` can't express the composition, so `_cam_mount_rpy`
  composes the matrix and re-extracts Z-Y-X euler (gimbal-lock branch for the
  ±90 mounts); the sensor pose's previously-hardcoded yaw slot is now
  `<cam>_cam_yaw_rad` in the 3 drone vis templates. **Zero deltas bypass
  composition and return the raw angles — legacy renders byte-identical**
  (yaw formats as literal `0`).
- Degenerate cases that LOOK wrong but aren't: with mount roll=0, rot-about-y
  folds exactly into pitch (yaw stays 0) — e.g. thermal −80° + rot_y 3° →
  pose pitch −77°. Verified: rebuilt rotation matches the spec product to
  1e-14 over 556 cases incl. pitch −90/roll ±90 mounts; rendered poses
  rebuild the spec to 5e-10.
- Flags `--<feed>-cam-rotation-about-y/-x` on BOTH launchers, passed through
  both call sites; launch.sh/launch_px4.sh forward via catch-all (headers doc'd).

## Session Addendum (2026-09-15) — `--camera-transport {shm,topic}` (default shm)

- Both launchers: `--camera-transport` (default **shm**). `common._shm_source_flags(args)`
  returns `["--shm-source"]` for shm, `[]` for topic, and is spliced into ALL
  five `gz_image_bridge` argv builders — `start.py` pilot (BF OSD) bridge +
  chase, `common.start_fpv_bridge`'s pilot bridge (PX4 path), `common`'s chase
  helper, and `start_tracker_bridges`. The 3 drone vis templates now carry
  `ShmCameraExportPlugin`, rendered on every launch, so no other wiring is
  needed (launch.sh catch-all forwards the flag; supervisor emits nothing —
  the default is shm). Result: 2 tracker cams at 854×480 go 45 → 90 fps.
- `topic` = legacy gz-transport subscription; required for a camera that is
  NOT in a drone model (the standalone `target_chase/` rig world drives its
  own bridge and is untouched).

## Session Addendum (2026-09-16) — `sim_step` = 1/max(enabled camera fps)

- Both launchers compute `_sim_step = clamp(1/max(fps of ENABLED cameras),
  4 ms, 1/30 s)` right before `compute_world_vars(..., sim_step=)`, which
  emits `sim_step` (default 0.004 when None) into the 5 world templates'
  `<max_step_size>`. Reason: the Sensors system lock-steps the sim to the
  render thread; with ShmCameraExportPlugin a pass where every camera is due
  must fit inside one step or RTF droops (88 → 90.0 fps measured). Vis-only
  worlds — the step paces rendering + external pose application only, never
  the Simulink dynamics. `camera_shm_export` (True in shm transport) gates the
  export plugin in the drone templates.

## Session Addendum (2026-09-16b) — `--scene-shadows` (default OFF)

- `compute_world_vars(scene_shadows: bool = False)` emits `scene_shadows`
  (consumed by the 5 world templates' `<scene><shadows>` + sun
  `<cast_shadows>`). Both launchers: `--scene-shadows` (store_true, default
  False) and `--no-scene-shadows` (store_false, same dest — so the supervisor
  can emit either explicitly); forwarded as
  `scene_shadows=getattr(args, "scene_shadows", False)` next to the cloud
  kwargs. `launch.sh`/`launch_px4.sh` forward it via the catch-all.
- Why off: the shadow-map pass is ~30% of every camera's render time and is
  what pushed a two-camera 90 Hz pass past the 11.1 ms step on a loaded CPU
  (root CLAUDE.md 2026-09-16b). Turning it on costs every enabled camera,
  including the tracker feeds that never see a shadow.

## Session Addendum (2026-09-16c) — `boost_gz_priority` (gz server nice −10)

- `common.boost_gz_priority(pid, nice_level=-10)` runs
  `sudo -n <repo>/boost_sim_priority.sh <pid> <nice>` right after each
  launcher's `pm.spawn(gz_args)` (both start.py and start_px4.py; the name
  is in both from-common import lists). Root is needed twice over: negative
  renice, and the `/proc/<pid>/autogroup` write that makes nice effective
  across terminal sessions on stock Ubuntu (sched_autogroup_enabled=1).
- Best-effort by design: no sudoers line → one log.warning with the exact
  enable command, launch continues at normal priority. Never raises.
- The script refuses pids whose cmdline lacks "gz". `gz sim -s` is ONE
  process (the ruby CLI does not fork a separate server), so boosting
  `gz_proc.pid` covers it; the render thread spawns later during world
  load and inherits the boosted nice from the main thread.
- Sudoers line (HOST_SETUP §8, /etc/sudoers.d/simcontrol-bridges):
  `<user> ALL=(root) NOPASSWD: $HOME/betaflight-docker/boost_sim_priority.sh`

## Session Addendum (2026-10-03) — `--fleet-target-mirror`

- `start.py --fleet-target-mirror [HOST:]PORT` (repeatable, fleet mode only):
  extra destinations for the target ground-truth fanout, which otherwise
  only reaches each drone's `<ip>:9018` (the fanout itself holds
  127.0.0.1:9018). SimControl passes `127.0.0.1:9019` for its host
  sitl_redis_bridge that emits the target as MAVLink for the ground station.

## Session Addendum (2026-10-03b) — multiple targets (`--extra-targets`)

- Both launchers: `--extra-targets FILE.json` (list of per-target dicts, keys
  as in leaf-sim-ui's moving_target store) → `common.load_extra_targets()` in
  parse_args (`args.extra_target_specs`, moving_target only) → passed to
  `compute_world_vars(extra_targets=)` (emits `extra_targets` spawn poses),
  `start_trajectory_thread(extra_targets=)` and the OSD bridge
  (`--extra-target-model`). Ports: target k pose `EXTRA_TARGET_PORT_BASE + k`
  (9050+k); GT mirror shares 9018 with the indexed 76-byte
  `TARGET_INDEXED_STRUCT` packet. `load_extra_targets` is in BOTH from-common
  import lists (py_compile does not catch a missing one).
- `start_trajectory_thread` refactor: per-target `_Flyer` (arc length,
  perturbation clock, FD attitude); target 1's packets are byte-identical to
  before (fake-clock regression, 3 configs).

## Session Addendum (2026-10-04) — `--gpu-warp`, `--ogre-workers`

- **`--gpu-warp/--no-gpu-warp`** (both launchers, default ON):
  `compute_model_vars(gpu_warp=)` builds the `shm_warp` list (sensor, out_w,
  out_h, spec) inside each of the four warp blocks (wide/narrow/thermal/
  utility) and emits it for the drone templates' `<warp>` children;
  `start_tracker_bridges` omits the bridge's `--warp-fisheye` for exactly
  those feeds. Both decisions go through ONE predicate,
  `gpu_warp_applies(gpu_warp, shm_export, supersample)` (= on + shm
  transport + supersample ≤ 1), and ONE spec builder, `warp_spec_string(…)`,
  so plugin and bridge can never disagree about who warps. Supersample > 1
  and `--camera-transport topic` keep the bridge's CPU warp.
- **`--ogre-workers N`** (both launchers, default `DEFAULT_OGRE_WORKERS` = 2;
  0 = stock one-per-logical-core): `common.gz_spawn_env(N)` returns a copy of
  the environment with `libOgreWorkerThreads.so` prepended to `LD_PRELOAD`
  and `GZ_OGRE_WORKER_THREADS=N`, passed ONLY to the gz spawn
  (`pm.spawn(gz_args, env=…)`). Returns None (inherit, stock) at N ≤ 0 or
  when the shim isn't built (logs the build command). Both names are in both
  from-common import lists.

## Session Addendum (2026-10-04b) — `build_check.py` + `warn_stale_builds`

- New stdlib module `build_check.py` (`stale_builds(root)`, `rebuild_commands`,
  `CHECKS` = artifact → source globs → rebuild command). `common.
  warn_stale_builds()` logs the stale list + commands; called first thing in
  both launchers' `main()` (name in both from-common import lists). leaf-sim-ui
  imports the same module by path for its Initialize dialog. Add a new
  compiled artifact to `CHECKS` when you add one.

## Session Addendum (2026-10-05) — Prop-plane default scale 1.0 → 1.8

- `TARGET_REFS["prop_plane"]["default_scale"]` = **1.8** (mirrored in leaf-sim-ui
  `TARGET_DEFAULT_SCALES` + `_COMMON_WORLD_DEFAULTS`): the raw mesh is ~54% of
  the full-size airframe (1.90 × 1.44 × 0.34 m at 1.0 vs 3.5 × 2.5 × 0.55 m); 1.8
  gives 3.42 × 2.59 × 0.61 m. Defaults only — a world's SAVED target_scale
  still wins. StingJet stays 0.1 (≈0.18 matches a 2.3 × 2.9 m airframe's
  planform; its MQ-9 proportions can't match all three dims at once).

## Session Addendum (2026-10-20) — `--single-launcher` (single drone rides its launcher)

- `start.py --single-launcher SPEC.json` ({id, east_m, north_m,
  mount_heading_deg, course, rig_ip}; written by SimControl; exclusive with
  `--fleet-world`): `common.single_launcher_layout(spec)` = drone_ctl.load_fleet's
  rule for a one-drone launcher (fixed → its E/N facing its mount heading;
  driven → its course start facing along the course). world vars
  `single_pedestal` {x, y, yaw, port} + `single_drone` {x, y, yaw} (the 5 world
  templates branch on them; absent = byte-identical renders, verified),
  bf_sim_bridge `--origin-e/-n --bay-offset 0` (+ `--rig-pose-port 9026` for a
  driven rig), and the launcher-course thread for a driven rig (RIGP →
  127.0.0.1:9026, RHDG → its rig :9027, pedestal → 9060+(id−230)) or, with
  `--launcher-gt-mirror`, a fixed rig's ground truth.
- The fleet branch's rig building moved into `_start_launcher_rigs()` (shared
  by both modes); verified it hands the course thread identical rigs to the old
  inline code (3 launchers incl. moving + sea state, mirror on and off).
- start_px4.py is untouched: px4_sim_bridge has no placement / rig-pose
  support, so SimControl pins a PX4 single launcher at the origin.
