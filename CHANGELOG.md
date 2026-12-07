# Changelog

## 1.0.1

- Resolve controller-defined locked follower joints when the station has no separate follower
  mechanical-unit mapping. Discovery reads the live Motion configuration's robot joint membership
  and validates it against the station's visible axes before selecting the joint.
- Include the joint name and logical-axis number in unresolved-mapping diagnostics.
- Keep controller writes on the existing SDK path with independent controller readback.

## 1.0.0

- Discover linked motor pairs from virtual-controller Motion configuration.
- Follow master joints live in the station and synchronize controller positions after release.
- Verify actual controller positions independently of station graphics.
- Support multiple followers and acyclic follower chains, preserving unrelated joint values.
- Suspend synchronization during RAPID execution, simulation, loading, and disconnects.
- Refresh mappings after controller and mechanism changes.
- Provide an Add-Ins launcher, a docked status panel, and bounded position diagnostics.
