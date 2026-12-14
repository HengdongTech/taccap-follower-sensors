# Changelog

## 0.4.1 (2026-12-14)

### Fixed

- `*_camera_optical_link` is now the camera viewpoint, the outer apex of the
  lens window, which matches real fisheye images. In 0.4.0 it shared the origin
  of `*_camera_link`, 25.7 mm behind the window apex. It now sits
  `xyz="0 0 0.0257"` from `*_camera_link` on every model: RS00 and EL05
  slaves, bare and with the adapter, and both masters. Its rotation is
  unchanged.

  | Model | `camera_optical_link` from the root (m), 0.4.0 → 0.4.1 |
  | --- | --- |
  | RS00 slave (`taccap_base_link`) | `[-0.02465, 0, 0.06685]` → `[-0.02465, 0, 0.09255]` |
  | EL05 slave (`taccap_base_link`) | `[-0.02275, 0, 0.0585]` → `[-0.02275, 0, 0.0842]` |
  | Master (`<side>_base_link`) | `[-0.02285, 0, 0.047]` → `[-0.02285, 0, 0.0727]` |

  Use `*_camera_optical_link` for camera extrinsics and simulated cameras. A
  renderer that added its own viewpoint offset on top of the old frame should
  set it to 0. `*_camera_link`, the flange, EEF, inertia and all other frames
  are unchanged, as are the RS00–master offsets.

## 0.4.0 (2026-12-10)

### Added

- RS00 slave (RobStride RS00 finger motor, model `slave-v2026.12.05`), with
  separate left and right models, in the new ROS package
  `taccap_slave_rs00_description` and Python module
  `taccap_description.slave_rs00`:
  - `slave_rs00.get_urdf_path(side=..., with_mount=...)`, and likewise
    `get_xacro_path`, `get_mjcf_path`, `get_usd_path`, `get_config_path`.
    `side` is required.
  - Xacro macro `taccap_g1_slave_rs00` with `side`, `prefix`, `with_mount` and
    `mesh_root`; it can be combined with the EL05 macro in one robot.
  - `ros2 launch taccap_slave_rs00_description display.launch.py side:=left`.
  - URDF, MJCF and USD per side, bare and with the adapter. Masses: body
    0.199 kg, motor 0.397 kg, fingers 0.158 kg each, camera 0.018 kg, mount
    0.035 kg; 0.930 kg bare, 0.965 kg with mount. Finger effort 3.6 N·m.
  - EEF `[0.03485, 0, 0.2092578]` m from `taccap_base_link`. Relative to the
    master's `<side>_follower_link`, the EEF is offset by (−1.725, 0, +8.336) mm
    and the camera by (−1.80, 0, +8.35) mm (see
    [frames](docs/TACCAP_FLANGE_FRAMES.md)).
  - Material `taccap_al6061_t6_anodized` for the RS00 adapter.

### Fixed

- RViz showed each link in a single colour, because RViz2 applies a link's first
  material to all its visuals. `display.launch.py` in all three packages now
  moves each extra visual onto a fixed child link `<link>__visual<N>`. The
  shipped models are unchanged.
- USD principal inertia axes no longer depend on the CPU. Products of inertia
  that are numerical noise are treated as zero, so the near-axisymmetric
  adapters (`taccap_mount_link`) get identity principal axes. Their moments are
  unchanged.

### Changed

- Wrist camera mount datum (`*_camera_link`) aligned across all models to the
  RS00 datum: on the dome-window axis, 22.7 mm behind the window ring.
  `taccap_camera_link` on the EL05 slave moves from
  `[-0.02275, 0, 0.06125]` to `[-0.02275, 0, 0.0585]` m, and
  `<side>_camera_link` on the masters from `[-0.02285, 0, 0.04975]` to
  `[-0.02285, 0, 0.047]` m: 2.75 mm along −Z, axes unchanged. (Superseded for
  the optical frame by 0.4.1.)
- The EL05 slave (`taccap_slave_description`, `taccap_description.slave`) is
  otherwise unchanged and stays supported for existing units.

## 0.3.0 (2026-11-30)

### Breaking changes

- `<side>_pico_link` and `<side>_pico_joint` are removed from the masters. The
  PICO puck mesh now hangs on `<side>_tracker_link`, at exactly the same place.
  That link was only the puck mesh's CAD part frame, an export artefact with no
  physical meaning, and it was easy to mistake for the tracker pose. Use
  `<side>_tracker_link`, which reproduces the TacCap-Gripper SDK's built-in
  tracker → EE extrinsic.

## 0.2.0 (2026-11-25)

### Breaking changes

- The slave ROS package is now `taccap_slave_description` (was
  `taccap_description`), matching `taccap_master_description`. Update
  `package://` URIs, `$(find ...)` and launch commands.
- One Python package, `taccap_description`, with `slave` and `master` modules:
  `slave.get_urdf_path(with_mount=...)`, `master.get_urdf_path(side=...)`, and
  likewise `get_xacro_path`, `get_mjcf_path`, `get_usd_path`. The old
  `taccap_description.get_*` functions and `taccap_master_description` are gone.
- Visual meshes are split per material (`<stem>__<material>.STL`), so visual
  names and mesh files changed. Collision meshes are unchanged.

### Added

- `<side>_tracker_link` on the masters: the PICO tracker datum, reproducing the
  TacCap-Gripper SDK built-in tracker → EE extrinsic exactly.
- Colours matching the hardware in URDF, MJCF and USD (see
  [appearance](docs/APPEARANCE.md)), and the XENSE silkscreen on every
  fingertip cap.

### Slave model v2026.10.23

The TacCap G1 slave URDF, meshes and physical properties are imported from
the Xense slave model release `slave-v2026.10.23`. MJCF and USD are regenerated
from the adapted URDF. See the [model update workflow](docs/UPSTREAM_SLAVE.md).

#### Changed

- Physical model split into six parts. Masses: body 0.153 kg, motor 0.299 kg,
  left/right finger 0.140 kg each, camera body 0.018 kg; mount 0.035 kg.
  Total 0.750 kg bare, 0.785 kg with mount (previously 1.14856 kg for both).
- New links `taccap_motor_link` and `taccap_camera_body_link`, each fixed to
  `taccap_base_link` with zero offset.
- COMs and full inertia tensors (including off-diagonal terms) taken verbatim
  from upstream. The camera body COM is
  `[-0.02305604, 0.00009135, 0.06677412]` m in `taccap_camera_body_link`.
- Six new visual meshes and five simplified collision meshes; the camera reuses
  its visual mesh for collision.
- Finger visual/collision placement rotated by about ±3.308724° about the
  hinge axis to match the upstream CAD. Joint origins, axes, limits and mimic
  are unchanged.
- MJCF/USD exclude internal motor–finger contacts; external collisions are
  kept.

#### Unchanged

- Root frames: `taccap_base_link` (bare) and `taccap_mount_link` /
  `taccap_mount_joint` (with mount, +12 mm along Z). The bare model is the
  upstream model shifted −12 mm along Z.
- Finger effort limit 1.1 N·m (RobStride EL05); upstream uses 4 N·m.
- EEF, camera reference and optical frames, and launch arguments.
