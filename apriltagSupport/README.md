# apriltag (vendored)

- Upstream: https://github.com/AprilRobotics/apriltag
- Commit: `8948f956fe271014948eeb87f7f9bbc25646fd0a`
- License: BSD-2-Clause (`apriltag/LICENSE.md`)

`apriltag/` is a plain copy of the upstream tree at that commit, without `.git/` and `.github/`. Do not edit files in it.

`Makefile` builds the `apriltag` library with EPICS build rules. CMake is not used.

- Built: `apriltag.c`, `apriltag_pose.c`, `apriltag_quad_thresh.c`, `common/*.c`, `tag*.c`, `aruco/tag*.c`.
- Not built: `apriltag_pywrap.c`, `example/`, `test/`.
- Headers are not installed. Module code uses `USR_INCLUDES += -I$(TOP)/apriltagSupport/apriltag`.

To update: replace `apriltag/` with a new upstream copy, then update the commit above.
