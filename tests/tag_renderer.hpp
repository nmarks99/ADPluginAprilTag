/// @file tag_renderer.hpp
/// @brief Render AprilTags into 8-bit images, for tests. Pixel coordinates use the OpenCV convention.

#pragma once
#include <array>
#include <cstdint>
#include <vector>

#include "apriltag.h"
#include "apriltag_processor.hpp"

/// 3x3 homography from ideal tag coordinates ([-1, 1] across the detection corners, y down) to pixels.
using Homography = Mat3;
using Vec3 = std::array<double, 3>;

/// Similarity transform: tag of side 2 * half_side_px pixels, rotated by angle_rad, centered at (cx, cy).
Homography similarity(double half_side_px, double angle_rad, double cx, double cy);

/// Apply H to an ideal tag point.
Point2 project(const Homography& H, double u, double v);

/// Expected detection corners, in apriltag order p[0]..p[3].
std::array<Point2, 4> expected_corners(const Homography& H);

/// Forward OpenCV rational distortion of an undistorted pixel. Independent of undistort_point().
Point2 distort_point(Point2 p, const CameraIntrinsics& intrinsics);

/// Draw tag `id` of `family` into img (width x height, stride = width) through homography H.
/// Each pixel is the mean of supersample x supersample samples. Samples outside the tag keep the old value.
void render_tag(std::vector<uint8_t>& img, int width, int height, apriltag_family_t* family, int id,
                const Homography& H, int supersample = 4);

/// Draw a tag of side tag_size (meters) at pose p_cam = R * p_tag + t, seen by a camera with these
/// intrinsics and distortion. Pixels are mapped back to the tag plane with undistort_point().
void render_tag(std::vector<uint8_t>& img, int width, int height, apriltag_family_t* family, int id,
                const CameraIntrinsics& intrinsics, const Mat3& R, const Vec3& t, double tag_size,
                int supersample = 4);
