# ADPluginAprilTag

EPICS areaDetector plugin to detect April Tags in images

## Work in Progress

Design: [SPEC.md](SPEC.md). Section numbers below refer to it.

### Implemented and tested

- **Build (§3, §3.1, §3.2):** module skeleton, `configure/`, copied apriltag built as `libapriltag` with `-DNDEBUG`, `ADPluginAprilTag` library, `tests/`.
- **Tag Config File (§6.5):** `TagTable` JSON parser (yajl, JSON5), all 5 parser rules, error messages with the entry index, `(family, id)` lookup with family-specific over generic entries, `load_file()`.
- **Detector (§6.2):** `AprilTagProcessor` with all 8 families and all tuning settings. `MaxHamming` clamped to 0-3. The family is rebuilt only when the family or `MaxHamming` changes.
- **Image formats (§6.1):** Mono8 zero copy (copied when `QuadDecimate <= 1 && QuadSigma != 0`). RGB1/2/3 to gray with BT.601. Stride larger than width.
- **Sorting and truncation (§6.6):** `sort_and_truncate()`.
- **Pose (§7, §7.1):** rational-model undistortion (20 iterations), `H` recomputed with `homography_compute`, orthogonal iteration (50), `PoseError`, `PoseAmbiguity`, quaternion with `Qw >= 0`, ZYX RPY with gimbal lock handling. OpenCV pixel convention throughout.
- **Tests (§9.1 in-memory renderer, §9.2 items 1-7):** `testTagConfig` (33 checks), `testAprilTagProcessor` (56 checks). Corners within about 0.05 px; pose within 1 mm and 1 deg at 1 m.

### Not yet implemented

- **Plugin class (§4, §5, §11.5):** `apriltag_plugin.{hpp,cpp}`, `NDPluginAprilTag.dbd`, iocsh registration.
- **Per-frame plugin logic:**
  - NDArray format checks (§6.1).
  - `MinDecisionMargin` filter and `NumRejected` (§5, §6.2).
  - Intrinsics from PVs or NDAttributes (§6.3).
  - A+ array geometry check (§6.4).
  - `TagConfigLoad` table swap and tag size lookup (§6.5).
  - Publishing the Detection Set with `TSE = -2` and `DetectionSetId` last (§8.2, §8.3).
- **Templates (§8.1, §8.4):** `NDAprilTag.template`, `NDAprilTag_settings.req`.
- **Tests:** Layer 2 plugin tests (§9.3), Layer 3 dbUnitTest (§9.4), TIFF test images and `makeTestImages` (§9.1).
- **Open items (§10):** O2 (Orbbec distortion model) and the license.
