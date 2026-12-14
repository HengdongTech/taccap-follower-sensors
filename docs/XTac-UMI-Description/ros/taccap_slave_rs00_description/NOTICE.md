# TacCap G1 RS00 slave: source and notices

## Current model (RS00)

The left and right URDFs, per-material visual meshes with the XENSE fingertip
silkscreen, collision meshes and physical properties are the Xense TacCap G1
slave model release `slave-v2026.12.05`, kept in
`vendor/taccap_slave_rs00/source/` with only authoring comments removed. [config/upstream.json](config/upstream.json)
records the SHA-256 of every snapshot file. See
[the update workflow](../../docs/UPSTREAM_SLAVE.md).

The geometry of each side is derived from its own RS00 CAD assembly. The right
slave's masses are weighed (930 g bare), with CAD centres of mass and inertia
tensors; the left slave's are mirrored from the right. The robosuite and XTac-UMI license texts remain in the snapshot;
`LICENSES/robosuite.txt` remains in this package.

## Local changes

- Merge the left and right URDF pairs into one prefixable Xacro macro,
  `taccap_g1_slave_rs00`, selected by `side`; the adapter link and joint are optional (`with_mount`).
  Mesh paths become `${mesh_root}/<side>/...`.
- Move `taccap_camera_optical_link` 25.7 mm along the optical axis from
  `taccap_camera_link` to the outer apex of the lens window.
- Preserve mesh bytes, masses, COMs, full inertia tensors, local geometry
  transforms, hinge axes, limits (3.6 N·m RS00 effort) and mimic.
- Generate URDF, MJCF and USD locally per side. MuJoCo actuator, sensor and
  contact settings come from `config/mujoco.xml`, including exclusions for
  internal motor/finger convex-hull overlap.

## EL05 slave

The RobStride EL05 slave (`slave-v2026.10.23`) remains available unchanged in
the separate package `taccap_slave_description`; see its own NOTICE.
