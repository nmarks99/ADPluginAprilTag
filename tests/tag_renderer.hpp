/// @file tag_renderer.hpp
/// @brief Render AprilTags into 8-bit images through a known homography, for tests.

#pragma once
#include <array>
#include <cstdint>
#include <vector>

#include "apriltag.h"

/// 3x3 homography from ideal tag coordinates ([-1, 1] across the detection corners, y down)
/// to apriltag pixel coordinates (pixel i spans [i, i+1]).
using Homography = std::array<std::array<double, 3>, 3>;
using Point2 = std::array<double, 2>;

/// Similarity transform: tag of side 2 * half_side_px pixels, rotated by angle_rad, centered at (cx, cy).
Homography similarity(double half_side_px, double angle_rad, double cx, double cy);

/// Apply H to an ideal tag point.
Point2 project(const Homography& H, double u, double v);

/// Expected detection corners, in apriltag order p[0]..p[3].
std::array<Point2, 4> expected_corners(const Homography& H);

/// Draw tag `id` of `family` into img (width x height, stride = width).
/// Each pixel is the mean of supersample x supersample samples. Samples outside the tag keep the old value.
void render_tag(std::vector<uint8_t>& img, int width, int height, apriltag_family_t* family, int id,
                const Homography& H, int supersample = 4);
