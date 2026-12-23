# ADPluginAprilTag

An areaDetector plugin (`NDPluginAprilTag`) that detects AprilTag fiducials in an NDArray image stream and estimates each tag's pose in the camera frame.

## Language

### Detection

**Detection**:
One AprilTag found in one image, with family, id, center, 4 corners (pixels), decision margin, and hamming distance.
_Avoid_: hit, match, location

**Detection Set**:
All **Detections** (and their poses) from one **Detection Image**, published with one shared timestamp and set id.
_Avoid_: results, frame results

**Tag Family**:
The AprilTag code set a tag belongs to (for example tag36h11).
_Avoid_: tag type, dictionary

**Detection Image**:
The NDArray in which tags are detected; all pixel coordinates refer to this image.
_Avoid_: input image, source image

### Pose

**Tag Pose**:
Rigid transform from the tag frame to the camera optical frame, `p_cam = R * p_tag + t`.
_Avoid_: location, position (when the full 6-DoF transform is meant)

**Monocular Pose**:
A **Tag Pose** estimated from the **Detection Image** alone, using **Camera Intrinsics** and **Tag Size**.

**Depth-Assisted Pose** (deferred):
A **Tag Pose** refined or disambiguated using a **Registered Depth Image**.

**Camera Intrinsics**:
Pinhole parameters `fx, fy, cx, cy` (pixels) plus distortion coefficients of the camera that produced the **Detection Image**.
_Avoid_: calibration (too broad)

**Intrinsics Source**:
Where **Camera Intrinsics** come from for a frame: user PVs or NDAttributes on the incoming array.

**Undistorted Corners**:
**Detection** corners corrected for lens distortion, used only for pose estimation; published pixel corners stay distorted.

**Tag Size**:
Physical edge length of the tag's black border square, in meters.
_Avoid_: printed size, tag width

**Tag Config File**:
Optional JSON file listing known tags by (family, id) with **Tag Size** and optional name; overrides the global default **Tag Size**.

**Registered Depth Image** (deferred):
A depth NDArray pixel-aligned to the **Detection Image** and paired with it by uniqueId.

## Relationships

- A **Detection Image** yields exactly one **Detection Set** of zero or more **Detections**
- A **Detection** has at most one **Monocular Pose**
- A **Monocular Pose** requires **Camera Intrinsics** and a **Tag Size**
- A **Detection**'s **Tag Size** comes from the **Tag Config File** entry for its (family, id), else the global default
- A **Depth-Assisted Pose** requires a **Monocular Pose** and a **Registered Depth Image**

## Example dialogue

> **Dev:** "The camera has no depth sensor. Do we still get a **Tag Pose**?"
> **Domain expert:** "Yes, a **Monocular Pose**, as long as **Camera Intrinsics** and **Tag Size** are set. Depth only refines it."

## Flagged ambiguities

- "location" was used for both 2D pixel coordinates and 3D pose. Resolved: use **Detection** corners/center for 2D, **Tag Pose** for 3D.
