# XTac-UMI-Description

[中文](README-zh.md)

Robot descriptions of the **XTac-UMI G1** tactile data-collection gripper, in
URDF, Xacro, MJCF and USD:

- **Master** (handheld, the leader): left and right.
- **Slave** (arm-mounted, the follower), bare or with the flange adapter, in two
  models: **RS00** (current; separate left and right models) and **EL05**
  (earlier; one model for both sides, maintained for existing units).

![RS00 slave, left and right, closed and open](ros/taccap_slave_rs00_description/preview.png)

## Layout

```
ros/taccap_slave_rs00_description/  ROS 2 package: RS00 slave, left and right
ros/taccap_slave_description/       ROS 2 package: EL05 slave
ros/taccap_master_description/      ROS 2 package: master, left and right
python/taccap_description/          Python package: path helpers over the ROS packages
vendor/                             Hash-locked slave model snapshots
scripts/                            Generators for every derived file
docs/                               Frames, appearance, model updates
tests/                              Model and generator tests
```

Each ROS package holds the URDF, Xacro, MJCF, USD, meshes and an RViz launch
file. The Python package holds no data of its own: its wheel installs the ROS
package directories as `taccap_description.share`, so a pip install and a ROS
install read the same files.

## Quick start

ROS 2 (Humble/Jazzy):

```bash
cd ~/ws/src && git clone https://github.com/XenseRobotics-AI/xtac-umi-description.git
cd ~/ws && rosdep install --from-paths src --ignore-src -y
colcon build && source install/setup.bash
ros2 launch taccap_slave_rs00_description display.launch.py side:=left with_mount:=true
ros2 launch taccap_slave_description display.launch.py with_mount:=true   # EL05
ros2 launch taccap_master_description display.launch.py side:=left
```

Attach a slave to your arm. RS00 (`side` is required):

```xml
<xacro:include filename="$(find taccap_slave_rs00_description)/urdf/taccap_g1_slave_rs00_macro.xacro"/>
<xacro:taccap_g1_slave_rs00 side="left" prefix="left_" with_mount="false"/>
<joint name="arm_to_gripper" type="fixed">
  <parent link="tool0"/><child link="left_taccap_base_link"/>
  <origin xyz="0 0 0" rpy="0 0 0"/>  <!-- clocking about Z per installation -->
</joint>
```

For EL05, include `$(find taccap_slave_description)/urdf/taccap_g1_slave_macro.xacro`
and use `<xacro:taccap_g1_slave prefix="right_" with_mount="false"/>`; the link
names are the same.

Python, no ROS needed:

```bash
pip install git+https://github.com/XenseRobotics-AI/xtac-umi-description.git
```

```python
from taccap_description import master, slave, slave_rs00

slave_rs00.get_urdf_path(side="left", with_mount=True)   # RS00
slave.get_urdf_path(with_mount=True)                     # EL05
master.get_usd_path(side="right", animated=True)
```

Each module offers `get_urdf_path`, `get_xacro_path`, `get_mjcf_path` and
`get_usd_path`. `slave` takes `with_mount=`; `master` takes `side=` (and
`animated=` for USD); `slave_rs00` takes `side=` and `with_mount=`, has one
Xacro macro for both sides and adds `get_config_path(side=)`. Plain `.urdf`
files use relative mesh paths and open directly in URDF viewers.

## Key parameters

| Item | RS00 slave | EL05 slave |
| --- | --- | --- |
| Finger motor | RobStride RS00, 3.6 N·m continuous stall torque | RobStride EL05, 1.1 N·m maximum output torque |
| Mass (bare / with adapter) | 0.930 / 0.965 kg | 0.750 / 0.785 kg |
| EEF from `taccap_base_link` | `[0.03485, 0, 0.2092578]` m | `[0.036575, 0, 0.2009217]` m |
| Offset from the master, in `<side>_follower_link` | EEF (−1.725, 0, +8.336) mm, camera (−1.80, 0, +8.35) mm | within 0.1 mm |

- Axes on every link: +Z along the tool axis toward the fingertips, +Y toward
  the left finger.
- Fingers open from 0 to 0.5047 rad (28.92°); the right finger drives, the left
  mirrors it.
- The EEF is the centre of the closed fingertips. With the adapter,
  `taccap_mount_link` sits 12 mm below `taccap_base_link`.
- `*_camera_optical_link` is the wrist camera viewpoint, on the outer apex of
  the lens window; use it for camera extrinsics and simulated cameras.
- The master's `<side>_follower_link` equals the slave's `taccap_base_link`.
  `<side>_tracker_link` reproduces TacCap-Gripper's built-in tracker → EE
  extrinsic exactly.

Specification: [frames, flanges and naming](docs/TACCAP_FLANGE_FRAMES.md) ·
[appearance](docs/APPEARANCE.md).

## Development

```bash
pip install -e '.[dev]'
python scripts/import_slave_rs00.py         # RS00 Xacro and meshes from its snapshot
python scripts/import_slave.py              # EL05 Xacro and meshes from its snapshot
python scripts/generate_appearance_parts.py # per-material mesh parts and silkscreen
python scripts/generate_models.py           # slave URDF and MJCF
python scripts/generate_usd.py              # slave USD
python scripts/generate_master_models.py    # master Xacro, MJCF and USD
python -m pytest -q
```

Run the generators in this order. Every generator accepts `--check`, which CI
uses to reject stale files.

- The slave models come from the hash-locked snapshots in `vendor/`. See the
  [model update workflow](docs/UPSTREAM_SLAVE.md) (in Chinese).
- For master changes, edit the URDFs in `ros/taccap_master_description/urdf/`.
- Colours come from the data files described in [appearance](docs/APPEARANCE.md).
- Everything else is generated.

## Related

- [XTac-UMI G1 documentation](https://xenserobotics-ai.github.io/xtac-umi-g1-docs/)
- [TacCap-Gripper SDK](https://github.com/XenseRobotics-AI/taccap-gripper): motor
  control, IMU/encoder readout and per-device camera intrinsics

## License and contact

MIT, see [LICENSE](LICENSE). Source and third-party notices:
[RS00 slave](ros/taccap_slave_rs00_description/NOTICE.md),
[EL05 slave](ros/taccap_slave_description/NOTICE.md),
[master](ros/taccap_master_description/NOTICE.md).

Questions: open a GitHub issue or contact dylan@xenserobotics.com.
