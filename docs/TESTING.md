# Testing and supported mappings

The automated suite covers configuration-name lookup, axis mapping, units, follower graphs,
unrelated-axis preservation, coalescing, recursion suppression, and fatal Release assertions.
Adapter regressions compile the production discovery and scheduling code against SDK doubles
to exercise definition changes, verification deadlines, execution suspension, reconnection,
station lifecycle, redraw cleanup, and pending SDK task ownership.
Locked-axis regressions cover controller joint membership, arbitrary joint names and logical axes,
noncontiguous station joints, multiple followers, conflicting mappings, and cache reset on restart.

These tests and the installer parser do not establish behavior inside RobotStudio.

## RobotStudio acceptance

For a release, load the exact package in RobotStudio 2025.5 and use a station with linked motors:

1. With motors off, disable synchronization and reproduce the stale follower during dragging.
2. Enable synchronization and drag in both directions, including fast and consecutive drags.
   Check smooth station following and matching final values on the Virtual FlexPendant.
3. Confirm independent controller readback and preservation of unrelated joint positions.
4. Save/reopen the station and restart the virtual controller; check rediscovery and the next edit.
5. Check suspension during an existing controlled RAPID run or simulation, then confirm that
   the first edit immediately after stopping synchronizes correctly.
6. Check enable/disable, mapping refresh, and diagnostics. Record the package version and results.

## Supported mappings

Pairs must resolve to active joints of the same type in one mechanism. Multiple followers
and acyclic chains are supported. Offsets, cross-mechanism links, and `MultiAxisRobot` split-unit
mappings are unsupported. A controller position-readback unit must cover all linked joints,
using at most six position fields. Invalid mappings and cycles produce diagnostics.
For a locked follower represented by `-1` in the station's ordinary logical-axis array, discovery
uses the controller's `MECHANICAL_UNIT.use_robot` and `ROBOT.use_joint_*` records. Visible axes
must agree with that joint order. A genuinely missing station mechanism is never inferred by name.

Limits are 8 station controllers, 32 linked mechanisms, 32 pairs per mechanism, 12 active joints,
and 128 configuration joints or mapping/unit entries per controller. Readback tolerance is
0.01 mm for linear joints or 0.00001 rad for angular joints.

## Diagnostics

The add-in writes `status.txt` and a fixed 256-sample `position_trace.txt` beside its installed
assembly. The panel shows its current version, detected pairs, and errors. Trace coordinates
are labeled in millimeters or degrees; timestamps are monotonic milliseconds since startup.
`ControllerReadback` samples are read through PC SDK, independently of station graphics.
`StationExternal` identifies a notification outside the synchronous add-in setter; it does not
identify the originating writer. A completed SDK task alone does not establish matching positions.

Review diagnostic files before sharing them; they contain controller and mechanism names.
