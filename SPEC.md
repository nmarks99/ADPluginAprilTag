# ADPluginAprilTag Specification (v1)

Terms in **bold** are defined in [CONTEXT.md](CONTEXT.md).

## 1. Purpose

`NDPluginAprilTag` is an areaDetector plugin. It detects AprilTags in an NDArray stream and publishes:

- **Tier 0:** a 2D **Detection** for each tag (pixel coordinates in the **Detection Image**).
- **Tier 1:** a **Monocular Pose** for each detection, when **Camera Intrinsics** and **Tag Size** are known.

It works with any camera. It does not need a depth sensor.

## 2. Scope

### In scope (v1)

- 2D detection, one **Tag Family** active at a time.
- Monocular pose with corner-only lens undistortion.
- **Intrinsics Source** from PVs or NDAttributes.
- Global **Tag Size**, plus an optional **Tag Config File** (JSON).
- Results as per-field array records (CA/PVA through normal record access).
- Library and tests only. Linux only.

### Out of scope (v1), planned later

| Item | Planned approach |
|---|---|
| Tier 2 **Depth-Assisted Pose** | Upstream `NDPluginGather` merges color (addr 0) and depth (addr 1). The plugin pairs arrays by `uniqueId`. Needs `maxThreads = 1` (already true in v1). |
| Drawing on the image | In-plugin drawing (outline, id, pose axes) on a copy of the array. For first tests, use `NDPluginOverlay` set up only in the IOC. |
| Full ROI/binning correction | Map pixels to sensor coordinates with `NDDimension.offset/binning/reverse`. v1 only detects the condition (section 6.4). |
| Example IOC `iocs/aprilTagIOC` | TIFF ReadFile → AprilTag → Overlay → StdArrays. |
| Atomic Detection Set delivery | Preferred: attach the Detection Set as NDAttributes on the passed-through array, read through `NDPluginPva` or stored by HDF5 (the areaDetector convention). Alternative: `info(Q:group ...)` tags in the template. See 8.3. |
| Per-detection `Name` in records | asyn has no string arrays. The name stays in the processor result only. |
| More than one family at the same time; ArUco families | none |
| Temporal filtering/smoothing; ambiguity threshold | none |
| Camera-to-world transform | none (do it in clients) |
| Windows/macOS | none |

## 3. Dependencies and Build

| Item | Value |
|---|---|
| EPICS base | `/APSshare/epics/base-7.0.8` |
| asyn | `asyn-R4-44-2` |
| ADCore / ADSupport | `areaDetector-R3-13` (same as ADOrbbec). Use no R3-14-only API. |
| JSON | `yajl` from EPICS libCom. No new dependency. |
| apriltag | Copied into the module (BSD-2). |
| QSRV / PVXS | **Not** a dependency in v1. |

### 3.1 Module layout

```
ADPluginAprilTag/
  SPEC.md  CONTEXT.md
  configure/                      RELEASE: ASYN, ADCORE, ADSUPPORT
  apriltagSupport/
    Makefile                      LIBRARY_IOC = apriltag
    README.md                     upstream URL + commit
    apriltag/                     plain copy of upstream, without .git and .github
  aprilTagApp/
    src/
      apriltag_processor.{hpp,cpp}  class AprilTagProcessor, EPICS-free core
      tag_config.{hpp,cpp}          class TagConfig, JSON tag table (yajl)
      apriltag_plugin.{hpp,cpp}     class NDPluginAprilTag, NDPluginDriver wrapper
      scope_exit.hpp                small RAII scope guard (section 11)
      NDPluginAprilTag.dbd
    Db/NDAprilTag.template          ADCore name pattern, includes NDPluginBase.template
    Db/NDAprilTag_settings.req      autosave
  tests/                            section 9 (top level, SRC_DIRS += $(TOP)/aprilTagApp/src)
```

### 3.2 Copied apriltag

- Upstream: `https://github.com/AprilRobotics/apriltag`, commit `8948f956fe271014948eeb87f7f9bbc25646fd0a`. Write this in `apriltagSupport/README.md`.
- Sources built: `apriltag.c apriltag_pose.c apriltag_quad_thresh.c common/*.c tag*.c aruco/tag*.c`.
- Not built: `apriltag_pywrap.c`, `example/`, `test/`, CMake files.
- Flags: `-std=gnu99`. Link `pthread` and `m`. Do not use `-Werror`.
- Headers are not installed. Consumers in the module use `USR_INCLUDES += -I$(TOP)/apriltagSupport/apriltag`, because apriltag uses `#include "common/..."` paths.

## 4. Plugin Construction

```
NDAprilTagConfigure(portName, queueSize, blockingCallbacks, NDArrayPort, NDArrayAddr,
                    maxDetections, maxBuffers, maxMemory, priority, stackSize)
```

- Base class `NDPluginDriver`. `maxAddr = 1`. `asynFlags = 0` (not `ASYN_CANBLOCK`).
- `maxThreads` is fixed at **1** and is not exposed. A single `apriltag_detector_t` is not safe for concurrent `detect()` calls. Parallel work uses the detector's own `NumThreads`.
- `maxDetections` (default 32) sets the length of every result array.
- Interfaces: the ones NDPluginDriver needs, plus `asynInt32ArrayMask | asynFloat64ArrayMask`.
- Registrar: `NDAprilTagRegister`.
- The plugin does not modify the image. It passes the input NDArray downstream unchanged (`endProcessCallbacks(pArray, false)`).

## 5. Processing Pipeline (per frame)

1. `beginProcessCallbacks(pArray)`.
2. **Format check and grayscale conversion** (6.1). If the format is not supported: publish an empty **Detection Set**, set `Status = Error`, and go to step 8.
3. If `DetectorDirty` is set, rebuild the detector (6.2).
4. `apriltag_detector_detect()`. Filter by `MinDecisionMargin` (count the dropped ones in `NumRejected`).
5. Sort and truncate (6.6).
6. Resolve intrinsics (6.3), check array geometry (6.4), and get the tag size for each detection (6.5).
7. For each detection that has valid inputs: undistort, then estimate the pose (section 7).
8. Publish the Detection Set (section 8).
9. `endProcessCallbacks(pArray, false)`.

Locking:

- At step 1, under the port lock, the plugin thread copies all parameters it needs, the `DetectorDirty` flag, and a reference to the current tag table.
- Steps 2-7, including the detector rebuild, run **without** the lock.
- Only the plugin thread touches the detector (`td`). This is safe because `maxThreads = 1`. `writeInt32`/`writeFloat64` only set params and `DetectorDirty`.
- Step 8 takes the lock again.

## 6. Inputs and Configuration

### 6.1 Image formats

| NDArray | Handling |
|---|---|
| `NDUInt8`, 2D, Mono | Zero copy. Wrap `pData` as `image_u8_t`. Exception: if `QuadDecimate <= 1` and `QuadSigma != 0`, copy into the reused buffer, because apriltag then blurs or sharpens the input in place (`apriltag.c:1075-1106`) and would modify the array sent downstream. |
| `NDUInt8`, 3D, RGB1/RGB2/RGB3 | Convert to 8-bit grayscale into a reused buffer. BT.601 weights: `Y = 0.299R + 0.587G + 0.114B`. |
| Anything else (Mono16, Bayer, float, ...) | Rejected. The user converts upstream (`NDPluginColorConvert`, `NDPluginProcess`). |

### 6.2 Detector

| PV (base name) | Type | Default | Maps to |
|---|---|---|---|
| `TagFamily` | mbbo | tag36h11 | one of: tag36h11, tag25h9, tag16h5, tagCircle21h7, tagCircle49h12, tagStandard41h12, tagStandard52h13, tagCustom48h12 |
| `MaxHamming` | longout | 1 | `apriltag_detector_add_family_bits(..., bits)`. Range 0-3 (`DRVL`/`DRVH`, also clamped in the driver). apriltag rejects values > 3 (`apriltag.c:214`) and the family then detects nothing. |
| `QuadDecimate` | ao | 2.0 | `td->quad_decimate` |
| `QuadSigma` | ao | 0.0 | `td->quad_sigma` |
| `RefineEdges` | bo | 1 | `td->refine_edges` |
| `DecodeSharpening` | ao | 0.25 | `td->decode_sharpening` |
| `NumThreads` | longout | 1 | `td->nthreads` |
| `MinDecisionMargin` | ao | 0.0 | post-filter (0 = off) |

- A change to `TagFamily` or `MaxHamming` sets `DetectorDirty`. The next frame rebuilds the family in the plugin thread, without the lock (section 5). At the vendored commit, the decode table is small (chunked lookup, `quick_decode_init`) and fast to build for all families.
- The other fields are applied directly to `td` between frames.
- Users should use `QuadDecimate` instead of binning upstream (see 6.4).

### 6.3 Camera Intrinsics

| PV | Type | Notes |
|---|---|---|
| `IntrinsicsSource` | mbbo | `PV` (default) / `Attribute` |
| `Fx`, `Fy`, `Cx`, `Cy` | ao | pixels, used in PV mode |
| `K1`..`K6`, `P1`, `P2` | ao | distortion, used in PV mode |
| `AttrFx`, `AttrFy`, `AttrCx`, `AttrCy` | stringout | NDAttribute names (default empty) |
| `AttrK1`..`AttrK6`, `AttrP1`, `AttrP2` | stringout | NDAttribute names (default empty; empty = 0) |
| `Fx_RBV` .. `P2_RBV` | ai | values actually used for the last frame |

- ADOrbbec attribute names: `OrbbecFx`, `OrbbecFy`, `OrbbecCx`, `OrbbecCy`, `OrbbecK1`..`OrbbecK6`, `OrbbecP1`, `OrbbecP2`. The plugin has **no** hard-coded Orbbec names.
- Intrinsics are valid when `fx > 0`, `fy > 0`, and `cx, cy` are finite. If a required attribute is missing or the values are invalid: publish 2D detections, set `PoseValid = 0` for all, set `Status = Warning`.
- Distortion model: OpenCV rational Brown-Conrady (`k1..k6, p1, p2`). If all coefficients are 0, undistortion is skipped. Other models (for example Kannala-Brandt) are not supported (see open item O2).

### 6.4 Array geometry check (A+)

If any `pArray->dims[i]` has `offset != 0`, `binning != 1`, or `reverse != 0`, and `IgnoreArrayGeometry = 0`:
`PoseValid = 0` for all detections, `Status = Warning`, `StatusMessage = "Array geometry modified upstream; intrinsics may not match"`.
2D detections are still published.

| PV | Type | Default |
|---|---|---|
| `IgnoreArrayGeometry` | bo | 0 |

Document this: intrinsics must describe the exact image that reaches the plugin.

### 6.5 Tag Size and Tag Config File

| PV | Type | Notes |
|---|---|---|
| `PoseEnable` | bo | default 1 |
| `TagSize` | ao | meters, global default. ≤ 0 disables the pose for tags that are not in the file. |
| `TagConfigFile` | waveform (char) | path |
| `TagConfigLoad` | bo | load or reload |
| `TagConfigStatus` | mbbi | `NotLoaded` / `OK` / `Error` |
| `TagConfigMessage` | waveform (char) | last parse result |
| `TagConfigCount` | longin | number of entries loaded |

File format (parsed with libCom yajl):

```json
{
  "tags": [
    { "id": 5, "size": 0.05, "family": "tag36h11", "name": "gripper" },
    { "id": 0, "size": 0.162 }
  ]
}
```

- Required: `id` (int ≥ 0), `size` (meters, > 0). Optional: `family` (if absent, the entry matches any family), `name`.
- Parser rules:
  - Unknown keys are errors, at the top level and in each entry. Duplicate keys are errors.
  - `family` must be one of the 8 names in `TagFamily` (6.2).
  - `id` must be a JSON integer (`1.0` is rejected). `size` can be an integer or a float.
  - JSON5 is accepted (comments, unquoted keys, trailing commas). EPICS yajl enables it by default.
  - Error messages give the entry index, for example `tags[1]: duplicate (family, id) = ("", 1)`. They go to `TagConfigMessage`.
- Lookup key: `(family, id)`. An entry with a family is used before an entry without one.
- Precedence: file entry, then `TagSize`. There is no `default` key in the file.
- The file loads synchronously in `writeInt32` on `TagConfigLoad`. It does not depend on frames. Parse into a new table without the lock, then swap it in under the lock (`std::shared_ptr<const TagTable>`). The plugin thread takes its reference at step 1.
- At startup: `TagConfigFile` is restored by autosave, and `TagConfigLoad` has `PINI = YES`, so the file loads once after `iocInit` if the path is set.
- It is never reloaded per frame.
- If loading fails, the last good table is kept, with `TagConfigStatus = Error`.
- Duplicate `(family, id)` makes the file invalid.
- **Tag Size** is the edge of the black border square, not the full printed tag. This matters for tagStandard and tagCircle families. Reference: `apriltag/tag_size_48h12.png`.

### 6.6 Sorting and truncation

- If the number of detections is ≤ `maxDetections`: sort by `(id)` ascending.
- If it is more: keep the `maxDetections` detections with the highest `decision_margin`, sort them by id, and set `Truncated = 1`.

## 7. Pose Estimation

For each detection where `PoseEnable = 1`, intrinsics are valid, the geometry check passes, and tag size > 0:

1. Copy the detection. Undistort `p[4]` and `c` with the distortion coefficients (iterative inversion of the rational model, 20 fixed-point iterations).
2. Recompute `H` from the undistorted corners with `homography_compute()` (`common/homography.h`). Reason: `estimate_pose_for_tag_homography()` starts from `det->H`, not from `det->p`.
3. Call `estimate_tag_pose_orthogonal_iteration(info, &err1, &pose1, &err2, &pose2, nIters)` (nIters = 50).
4. Choose the solution with the lower error. `PoseError = min(err)`. `PoseAmbiguity = err_best / err_other`, range [0, 1]: near 0 is clear, near 1 is ambiguous. If there is no second solution (apriltag sets `err2 = HUGE_VAL`), `PoseAmbiguity = 0`. A common client rule is to reject poses with `PoseAmbiguity > 0.2-0.3`.
5. Convert:
   - `t` to `Tx, Ty, Tz` (m).
   - `R` to a Hamilton quaternion `Qw, Qx, Qy, Qz`, normalized, with `Qw ≥ 0`.
   - `R` to RPY (deg), intrinsic Z-Y-X: `R = Rz(yaw)·Ry(pitch)·Rx(roll)`. This is for humans. Document the gimbal lock at pitch = ±90°.
6. Free all `matd_t`.

The published pixel corners and center are the **original (distorted)** values, so they match the image.

### 7.1 Frames (from `apriltag/README.md`)

- Camera optical frame: origin at the camera center, x right, y down, z out of the lens.
- Tag frame: origin at the tag center, x right, y down, z into the tag.
- Pose: `p_cam = R · p_tag + t`. It is published raw, with no re-mapping. A tag that faces the camera square-on has R ≈ I and RPY ≈ (0, 0, 0).
- Corners are counter-clockwise in the image. The corner order is the apriltag order (`p[0]..p[3]`).
- Pixel convention: OpenCV, the center of pixel (i, j) is at (i, j). apriltag uses (i + 0.5, j + 0.5), so the plugin subtracts 0.5 from all corners and centers right after detection. Published values, undistortion and pose all use the OpenCV convention, which matches calibration intrinsics.

## 8. Output: Detection Set

### 8.1 Records

All are at addr 0. Array length = `maxDetections`. Elements `[0, NumDetections)` are valid.

| Record | Type | FTVL | Content |
|---|---|---|---|
| `DetectionSetId` | longin | | `uniqueId` of the source array. Updated last (8.2). |
| `TimeStamp` | ai | | array `timeStamp` |
| `NumDetections` | longin | | |
| `NumRejected` | longin | | dropped by `MinDecisionMargin` |
| `Truncated` | bi | | |
| `Family` | stringin | | active family |
| `Id` | aai | LONG | tag id |
| `Hamming` | aai | LONG | bits corrected |
| `DecisionMargin` | aai | DOUBLE | |
| `CenterX`, `CenterY` | aai | DOUBLE | pixels |
| `Corner0X` .. `Corner3Y` | 8 × aai | DOUBLE | pixels |
| `PoseValid` | aai | LONG | 0/1 |
| `Tx`, `Ty`, `Tz` | aai | DOUBLE | meters |
| `Qw`, `Qx`, `Qy`, `Qz` | aai | DOUBLE | |
| `Roll`, `Pitch`, `Yaw` | aai | DOUBLE | degrees |
| `PoseError` | aai | DOUBLE | m² (object-space error, same units as `TagSize`) |
| `PoseAmbiguity` | aai | DOUBLE | [0, 1], see section 7 |

Elements for detections without a pose: `PoseValid = 0`, and the pose fields are `NaN`. `LONG` arrays cannot hold NaN, so clients must check `PoseValid`.

Status: `Status` (mbbi: OK/Warning/Error), `StatusMessage` (char waveform).

Processing time: use `ExecutionTime_RBV` from `NDPluginBase.template`. There is no separate record.

### 8.2 Publishing

This follows the `NDPluginStats`/`NDPluginROIStat` pattern.

- All result records are `SCAN = I/O Intr`.
- All result records have `TSE = -2`, so the record time is the source NDArray `epicsTS` (set by `beginProcessCallbacks` through `setTimeStamp`). ADCore templates do not do this. We do, so clients can match records to a frame.
- Order per frame, all in the plugin thread:
  1. `doCallbacksInt32Array` / `doCallbacksFloat64Array` for every array, length `NumDetections`.
  2. Set the scalar params except `DetectionSetId`, then `callParamCallbacks()`.
  3. Set `DetectionSetId`, then `callParamCallbacks()`.
- Clients that need a consistent set watch `DetectionSetId`, then read or match the arrays by timestamp (see 8.3).
- A frame with zero detections is still a Detection Set (`NumDetections = 0`, arrays with length 0).

### 8.3 Frame consistency (atomicity)

**Problem.** One Detection Set is spread over about 25 records. A client reads them one by one. If a new frame arrives during the read, the client can get `Id` from frame N and `Tx` from frame N+1. CA cannot deliver several records as one atomic update.

**v1 route: detectable, not guaranteed.**

- Every result record has the source frame timestamp (`TSE = -2`).
- `DetectionSetId` = source `UniqueId`, updated last.
- Client procedure: monitor `DetectionSetId`, then read the arrays. If their timestamps are not all equal, the set is mixed, so read again or discard it.
- This is the same level as ADCore plugins (`NDPluginStats`, `NDPluginROIStat`), plus the timestamp and set id so a client can see a mixed set.

**Rejected for v1.** A plugin-side handshake: a passive record chain reads a frozen snapshot, and the plugin waits for a "done" write before the next frame. It keeps the records consistent inside the IOC, but CA clients still read records one at a time, so they get no guarantee. It also adds array-read overrides, an FLNK chain, and a watchdog.

**Upgrade paths (no v1 code change needed):**

1. **Preferred: NDAttributes on the array.** Attach each Detection Set field as an NDAttribute to the passed-through NDArray. `NDPluginPva` sends the image and results as one NTNDArray. File writers (HDF5) store them with each frame. This is the areaDetector convention. Cost: attributes are scalars, so the per-tag arrays must be flattened (for example `AprilTag_0_Id`, `AprilTag_0_Tx`, ...) or packed into strings.
2. **Alternative: PVA group.** Add `info(Q:group ...)` tags to `NDAprilTag.template`. Use `+atomic: true` and put `+trigger: "*"` on `DetectionSetId`. Because `DetectionSetId` is updated last, the group reads a complete set. The IOC must load QSRV or PVXS QSRV2. This is for PVA clients only. It is not standard areaDetector practice.
3. Only if testing shows mixed sets inside the IOC, add the rejected handshake as well.

### 8.4 Template conventions

Follow ADCore conventions:

- `NDAprilTag.template` includes `NDPluginBase.template`.
- Every setting is a setpoint record plus an `_RBV` readback.
- Array `NELM` = macro `$(MAX_DETECTIONS)`. It must match the `maxDetections` configure argument.
- `NDAprilTag_settings.req` lists all setpoints for autosave, including `TagConfigFile` and the intrinsics/attribute-name PVs.

## 9. Testing

Framework: EPICS `epicsUnitTest` + `TESTPROD_HOST` + `make runtests` (TAP). Boost is not used.

### 9.1 Test image renderer

- A C++ function in `tests/` renders a tag from the family's code table, for a given `(family, id, tagSize, R, t, intrinsics, distortion, noise)`. It returns an 8-bit buffer plus the exact corners.
- `makeTestImages` (`PROD_HOST`, not built by default, or behind a flag) writes TIFF (libtiff from ADSupport) plus a sidecar JSON with the ground truth: intrinsics, tag size, id, `R`, `t`, corners.
- The generated files are committed in `tests/images/`, Mono8 and RGB1 versions.

### 9.2 Layer 1: `AprilTagProcessor` / `TagConfig` (no asyn)

1. Detection: id correct, corners within ±0.5 px (OpenCV pixel convention, see 7.1).
2. Pose: `t` error ≤ 1 mm at 1 m for a 0.1 m tag. Rotation error < 1°.
3. Distortion: with undistortion, test 2 limits pass. Without it, the error is measurably larger.
4. Tag config JSON: valid, invalid syntax, missing fields, duplicate `(family, id)`, family-specific vs generic lookup.
5. Quaternion/RPY: known rotations, `Qw ≥ 0`.
6. Grayscale conversion: RGB1/2/3 give the same result.
7. Input buffer is not modified by detection, for all `QuadDecimate`/`QuadSigma` combinations.

### 9.3 Layer 2: plugin class (ADCore `pluginTests` style)

- Create a dummy `asynNDArrayDriver` + `NDPluginAprilTag`. Call `processCallbacks()` directly with synthetic NDArrays.
- Check: format rejection, A+ geometry check, `IgnoreArrayGeometry`, attribute intrinsics source (present, missing, invalid), truncation and `Truncated`, `NumDetections = 0` publish.

### 9.4 Layer 3: dbUnitTest integration

- In-process IOC: `testdbPrepare` → `NDFileTIFFConfigure` + `NDAprilTagConfigure` → load `NDAprilTag.template` (+ NDFile templates) → `testIocInitOk`.
- Put `FileName` and `ReadFile` on the TIFF plugin. Wait on `DetectionSetId` with `testMonitorCreate`/`testMonitorWait` (timeout). Compare the records with the sidecar JSON.
- Check that all result records of one set have the same timestamp (`TSE = -2`) and that `DetectionSetId` equals the TIFF plugin `UniqueId`.
- **Rule:** one IOC lifetime per test executable. asyn ports and plugin threads are not removed by `iocShutdown()`. Do not repeat `testIocInitOk()` in the same process.
- This layer is best-effort. If shutdown with asyn/ADCore hangs, mark the affected checks `testTodo` and do not let them block.

### 9.5 Acceptance (manual, by the user)

- ADOrbbec live, printed tag36h11 of measured size, at 0.5 / 1.0 / 2.0 m.
- `Tz` within 2% of the tape measurement. Shown with an `NDPluginOverlay` box that is linked in the IOC.

## 10. Open Items (deferred by the user)

- **O1:** resolved. `Name` is not in v1 records (section 2).
- **O2:** ADOrbbec reports the distortion model (`ORBBEC_DISTORTION_MODEL` param), but not as an NDAttribute. Check which model the Orbbec color stream reports. If it is `MODIFIED_BROWN_CONRADY` or `KANNALA_BRANDT4`, v1 undistortion is wrong for that camera. Possible fix: ADOrbbec adds an `OrbbecDistortionModel` attribute, and the plugin rejects models it does not support.

## 11. Code Style

Follow the user's EPICS driver style (reference: `~/devel/ur/urRobot/urRobotApp/src`), with the changes below.

### 11.1 Format and language

- `.clang-format` at the top level: LLVM base, `IndentWidth: 4`, `ColumnLimit: 110`, `PointerAlignment: Left`, `ReferenceAlignment: Left`, `AlwaysBreakTemplateDeclarations: Yes`, `InsertBraces: true`, `AllowShortIfStatementsOnASingleLine: Never`.
- C++17 (`USR_CXXFLAGS += -std=c++17`). Use `std::unique_ptr`, `std::optional`, `enum class`, `constexpr`, `override`, and STL algorithms. Do not use raw owning pointers or C arrays, except at the apriltag C API boundary. Wrap apriltag objects (`apriltag_detector_t`, `apriltag_family_t`, `zarray_t`, `matd_t`) in `std::unique_ptr` with custom deleters.
- Files are `snake_case.cpp` / `.hpp` with `#pragma once`. Class names are `PascalCase`.
- Methods and free functions are `snake_case()`. asyn/ADCore overrides keep their base names (`writeInt32`, `processCallbacks`, ...).
- Members are `snake_case_`, with initializers in the class.
- Doc comments: a `/// @file` + `@brief` block at the top of each header, `///` on classes and methods, `///<` after members. No other comments unless the code is not obvious.
- File-scope `constexpr` for constants (`MAX_ADDR`, `ASYN_INTERFACE_MASK`, `ASYN_INTERRUPT_MASK`, defaults).
- Functions that can fail without an exception return `std::pair<std::optional<T>, std::string>` (value, error message), as in `build_quintic_trajectory`.

### 11.2 asyn parameters

- Write parameter names as `UPPER_SNAKE` string literals directly in `createParam`. Do not use `#define` name strings:
  `createParam("TAG_FAMILY", asynParamInt32, &tagFamilyIndex_);`
- Index members are `camelCaseIndex_`, declared in a `protected:` block, grouped by topic with `///` group headers and `///<` notes.
- ADCore base params (`NDPluginDriver`, `asynNDArrayDriver`) are inherited unchanged.
- Every `createParam` name must match the `@asyn(...)` link in `NDAprilTag.template`.

### 11.3 Write handlers and errors

- `if (function == xIndex_) { ... } else if ...` chains. Pass unknown functions to the base class (`NDPluginDriver::writeInt32`).
- Use early `return` with an RAII scope guard, **not** `goto skip`. The guard runs `callParamCallbacks()` on every exit path:

  ```cpp
  asynStatus NDPluginAprilTag::writeInt32(asynUser* pasynUser, epicsInt32 value) {
      const int function = pasynUser->reason;
      auto callbacks = scope_exit([this] { callParamCallbacks(); });
      ...
      if (bad) {
          asynPrint(pasynUser, ASYN_TRACE_ERROR, "%s::%s: ...\n", driverName, __func__);
          return asynError;
      }
      ...
      return asynSuccess;
  }
  ```

- `scope_exit` is a small header in `src/scope_exit.hpp` (a class template that runs a callable in its destructor). Do not use an external library for it.
- Catch exceptions at the asyn boundary (`catch (const std::exception& e)`). Do not let exceptions leave asyn or NDPluginDriver callbacks.

### 11.4 Logging

- Use `asynPrint` / `asynPrintIO` with ADCore levels. **No spdlog.**
  - `ASYN_TRACE_ERROR` for failures.
  - `ASYN_TRACE_WARNING` for Warning status conditions.
  - `ASYN_TRACEIO_DRIVER` / `ASYN_TRACE_FLOW` for per-frame detail.
- Message format: `"%s::%s: message\n", driverName, __func__`, with `static constexpr const char* driverName = "NDPluginAprilTag";`.
- `AprilTagProcessor` and `TagConfig` do not use asyn. They return errors as values (11.1) and do not log. The plugin logs them.

### 11.5 iocsh registration

As in urRobot: an `extern "C" int NDAprilTagConfigure(...)` that creates the plugin and calls `start()`, then static `iocshArg` / `iocshFuncDef` / call function, then `NDAprilTagRegister`, then `epicsExportRegistrar(NDAprilTagRegister)`.

### 11.6 Tests

- Top-level `tests/` with its own `Makefile`: `SRC_DIRS += $(TOP)/aprilTagApp/src`, `TESTPROD_HOST`, `TESTS`, `TESTSCRIPTS_HOST += $(TESTS:%=%.t)`.
- `epicsUnitTest` + `testMain.h`, `MAIN(testXxx)`, with a real `testPlan(N)` (not 0).
