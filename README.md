# ADPluginAprilTag

EPICS areaDetector plugin to detect April Tags in images

## Work in Progress

Design: [SPEC.md](SPEC.md). Section numbers below refer to it.

### Implemented and tested

- **Build ([§3](SPEC.md#3-dependencies-and-build), [§3.1](SPEC.md#31-module-layout), [§3.2](SPEC.md#32-copied-apriltag)):** module skeleton, `configure/`, copied apriltag built as `libapriltag` with `-DNDEBUG`, `ADPluginAprilTag` library, `tests/`.
- **Tag Config File ([§6.5](SPEC.md#65-tag-size-and-tag-config-file)):** `TagTable` JSON parser (yajl, JSON5), all 5 parser rules, error messages with the entry index, `(family, id)` lookup with family-specific over generic entries, `load_file()`.
- **Detector ([§6.2](SPEC.md#62-detector)):** `AprilTagProcessor` with all 8 families and all tuning settings. `MaxHamming` clamped to 0-3. The family is rebuilt only when the family or `MaxHamming` changes.
- **Image formats ([§6.1](SPEC.md#61-image-formats)):** Mono8 zero copy (copied when `QuadDecimate <= 1 && QuadSigma != 0`). RGB1/2/3 to gray with BT.601. Stride larger than width.
- **Sorting and truncation ([§6.6](SPEC.md#66-sorting-and-truncation)):** `sort_and_truncate()`.
- **Pose ([§7](SPEC.md#7-pose-estimation), [§7.1](SPEC.md#71-frames-from-apriltagreadmemd)):** rational-model undistortion (20 iterations), `H` recomputed with `homography_compute`, orthogonal iteration (50), `PoseError`, `PoseAmbiguity`, quaternion with `Qw >= 0`, ZYX RPY with gimbal lock handling. OpenCV pixel convention throughout.
- **Tests ([§9.1](SPEC.md#91-test-image-renderer) in-memory renderer, [§9.2](SPEC.md#92-layer-1-apriltagprocessor--tagconfig-no-asyn) items 1-7):** `testTagConfig` (33 checks), `testAprilTagProcessor` (56 checks). Corners within about 0.05 px; pose within 1 mm and 1 deg at 1 m.

### Not yet implemented

- **Plugin class ([§4](SPEC.md#4-plugin-construction), [§5](SPEC.md#5-processing-pipeline-per-frame), [§11.5](SPEC.md#115-iocsh-registration)):** `apriltag_plugin.{hpp,cpp}`, `NDPluginAprilTag.dbd`, iocsh registration.
- **Per-frame plugin logic:**
  - NDArray format checks ([§6.1](SPEC.md#61-image-formats)).
  - `MinDecisionMargin` filter and `NumRejected` ([§5](SPEC.md#5-processing-pipeline-per-frame), [§6.2](SPEC.md#62-detector)).
  - Intrinsics from PVs or NDAttributes ([§6.3](SPEC.md#63-camera-intrinsics)).
  - A+ array geometry check ([§6.4](SPEC.md#64-array-geometry-check-a)).
  - `TagConfigLoad` table swap and tag size lookup ([§6.5](SPEC.md#65-tag-size-and-tag-config-file)).
  - Publishing the Detection Set with `TSE = -2` and `DetectionSetId` last ([§8.2](SPEC.md#82-publishing), [§8.3](SPEC.md#83-frame-consistency-atomicity)).
- **Templates ([§8.1](SPEC.md#81-records), [§8.4](SPEC.md#84-template-conventions)):** `NDAprilTag.template`, `NDAprilTag_settings.req`.
- **Tests:** Layer 2 plugin tests ([§9.3](SPEC.md#93-layer-2-plugin-class-adcore-plugintests-style)), Layer 3 dbUnitTest ([§9.4](SPEC.md#94-layer-3-dbunittest-integration)), TIFF test images and `makeTestImages` ([§9.1](SPEC.md#91-test-image-renderer)).
- **Open items ([§10](SPEC.md#10-open-items-deferred-by-the-user)):** O2 (Orbbec distortion model) and the license.
