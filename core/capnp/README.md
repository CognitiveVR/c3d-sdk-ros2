# Vendored Cap'n Proto schemas

These seven files are **copies** of the schemas the Cognitive3D platform uses to read the camera,
camera stills, lidar, pose and clips bodies this SDK writes. Cognitive3D maintains the canonical copies.
They are vendored here because `core/` takes no dependency it could not ship to a non-ROS consumer,
so a schema is a file in this tree rather than a package.

`camera_payload.capnp`, `camera_still_payload.capnp`, `lidar_payload.capnp`,
`pose_payload.capnp` and `session_payload.capnp`, whose `ClipsPayload` carries clips, are the five
bodies. The pose body is an envelope only: each block it carries
is in the pose block format, which no schema describes (`c3d/pose.hpp`). `common_payload.capnp`
holds `Pose`, the one struct the camera, camera stills and lidar bodies need: shared rather than
duplicated because the generated C++ headers have to be includable in a single translation unit,
and two files each defining a global `Pose` is a redefinition error there. `java.capnp` is the
annotation schema the other six import, unchanged from
[capnproto-java](https://github.com/capnproto/capnproto-java).

`pose_payload.capnp`, `session_payload.capnp` and `camera_still_payload.capnp` each declare a
`struct Property`, all in C++ namespace `cvr::capnp`, so their generated headers cannot be included
together. `core/CMakeLists.txt` therefore compiles the pose and session schemas from build-time
copies whose `$Cxx.namespace` is `cvr::capnp::pose` and `cvr::capnp::session`. The files here stay the platform's, byte for byte, and the wire does not change.

Never edit a `.capnp` file here by hand. `tools/test_capnp_vendored.py` runs in CI and fails on
any byte that `CHECKSUMS` does not record. The platform reads what this SDK writes, so a field
added, renamed or renumbered on one side alone is a wire break that neither side's own tests can
see. A schema change starts in the canonical copy and reaches this directory through
`tools/sync_capnp.sh <schema-dir>`, which copies the seven files in and rewrites `CHECKSUMS`;
`tools/sync_capnp.sh --check <schema-dir>` reports drift in either direction and exits non-zero.
If you need a schema change, open an issue describing it.
