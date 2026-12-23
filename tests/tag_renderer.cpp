#include "tag_renderer.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>

namespace {

constexpr int BBOX_MARGIN_PX = 4;

Mat3 inverse(const Mat3& m) {
    const double a = m[1][1] * m[2][2] - m[1][2] * m[2][1];
    const double b = m[1][2] * m[2][0] - m[1][0] * m[2][2];
    const double c = m[1][0] * m[2][1] - m[1][1] * m[2][0];
    const double det = m[0][0] * a + m[0][1] * b + m[0][2] * c;
    if (det == 0.0) {
        throw std::invalid_argument("singular homography");
    }
    Mat3 r;
    r[0][0] = a / det;
    r[0][1] = (m[0][2] * m[2][1] - m[0][1] * m[2][2]) / det;
    r[0][2] = (m[0][1] * m[1][2] - m[0][2] * m[1][1]) / det;
    r[1][0] = b / det;
    r[1][1] = (m[0][0] * m[2][2] - m[0][2] * m[2][0]) / det;
    r[1][2] = (m[0][2] * m[1][0] - m[0][0] * m[1][2]) / det;
    r[2][0] = c / det;
    r[2][1] = (m[0][1] * m[2][0] - m[0][0] * m[2][1]) / det;
    r[2][2] = (m[0][0] * m[1][1] - m[0][1] * m[1][0]) / det;
    return r;
}

/// Shared renderer. pixel_to_ideal maps an OpenCV pixel position to ideal tag coordinates.
/// ideal_to_pixel is only used to find the bounding box of the full tag (including the outer border).
template <typename PixelToIdeal, typename IdealToPixel>
void render(std::vector<uint8_t>& img, int width, int height, apriltag_family_t* family, int id,
            PixelToIdeal pixel_to_ideal, IdealToPixel ideal_to_pixel, int n) {
    std::unique_ptr<image_u8_t, decltype(&image_u8_destroy)> tag(apriltag_to_image(family, id),
                                                                 image_u8_destroy);
    const int total = family->total_width;
    const double border_start = (family->total_width - family->width_at_border) / 2;
    const double cells_per_unit = family->width_at_border / 2.0;
    const double extent = static_cast<double>(total) / family->width_at_border;

    double xmin = width;
    double xmax = 0;
    double ymin = height;
    double ymax = 0;
    for (double u : {-extent, extent}) {
        for (double v : {-extent, extent}) {
            const Point2 p = ideal_to_pixel(u, v);
            xmin = std::min(xmin, p[0]);
            xmax = std::max(xmax, p[0]);
            ymin = std::min(ymin, p[1]);
            ymax = std::max(ymax, p[1]);
        }
    }
    const int x0 = std::max(0, static_cast<int>(std::floor(xmin)) - BBOX_MARGIN_PX);
    const int x1 = std::min(width - 1, static_cast<int>(std::ceil(xmax)) + BBOX_MARGIN_PX);
    const int y0 = std::max(0, static_cast<int>(std::floor(ymin)) - BBOX_MARGIN_PX);
    const int y1 = std::min(height - 1, static_cast<int>(std::ceil(ymax)) + BBOX_MARGIN_PX);

    for (int py = y0; py <= y1; py++) {
        for (int px = x0; px <= x1; px++) {
            uint8_t& out = img[static_cast<size_t>(py) * width + px];
            int sum = 0;
            bool touched = false;
            for (int j = 0; j < n; j++) {
                for (int i = 0; i < n; i++) {
                    const Point2 uv = pixel_to_ideal(px - 0.5 + (i + 0.5) / n, py - 0.5 + (j + 0.5) / n);
                    const double cx = border_start + (uv[0] + 1.0) * cells_per_unit;
                    const double cy = border_start + (uv[1] + 1.0) * cells_per_unit;
                    if (cx >= 0 && cx < total && cy >= 0 && cy < total) {
                        sum += tag->buf[static_cast<int>(cy) * tag->stride + static_cast<int>(cx)];
                        touched = true;
                    } else {
                        sum += out;
                    }
                }
            }
            if (touched) {
                out = static_cast<uint8_t>((sum + n * n / 2) / (n * n));
            }
        }
    }
}

} // namespace

Point2 distort_point(Point2 p, const CameraIntrinsics& intrinsics) {
    const auto& [k1, k2, p1, p2, k3, k4, k5, k6] = intrinsics.dist;
    const double x = (p[0] - intrinsics.cx) / intrinsics.fx;
    const double y = (p[1] - intrinsics.cy) / intrinsics.fy;
    const double r2 = x * x + y * y;
    const double radial = (1 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2) /
                          (1 + k4 * r2 + k5 * r2 * r2 + k6 * r2 * r2 * r2);
    const double xd = x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x);
    const double yd = y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y;
    return {xd * intrinsics.fx + intrinsics.cx, yd * intrinsics.fy + intrinsics.cy};
}

Homography similarity(double half_side_px, double angle_rad, double cx, double cy) {
    const double c = half_side_px * std::cos(angle_rad);
    const double s = half_side_px * std::sin(angle_rad);
    return {{{c, -s, cx}, {s, c, cy}, {0.0, 0.0, 1.0}}};
}

Point2 project(const Homography& H, double u, double v) {
    const double x = H[0][0] * u + H[0][1] * v + H[0][2];
    const double y = H[1][0] * u + H[1][1] * v + H[1][2];
    const double z = H[2][0] * u + H[2][1] * v + H[2][2];
    return {x / z, y / z};
}

std::array<Point2, 4> expected_corners(const Homography& H) {
    return {project(H, -1, 1), project(H, 1, 1), project(H, 1, -1), project(H, -1, -1)};
}

void render_tag(std::vector<uint8_t>& img, int width, int height, apriltag_family_t* family, int id,
                const Homography& H, int supersample) {
    const Homography Hinv = inverse(H);
    render(
        img, width, height, family, id, [&](double x, double y) { return project(Hinv, x, y); },
        [&](double u, double v) { return project(H, u, v); }, supersample);
}

void render_tag(std::vector<uint8_t>& img, int width, int height, apriltag_family_t* family, int id,
                const CameraIntrinsics& intrinsics, const Mat3& R, const Vec3& t, double tag_size,
                int supersample) {
    // Ideal tag point (u, v) is the tag point (u, v, 0) * tag_size / 2. Its normalized image point is
    // Hn * (u, v, 1) with Hn = [r1 * s, r2 * s, t].
    const double s = tag_size / 2;
    const Mat3 Hn = {{{R[0][0] * s, R[0][1] * s, t[0]},
                      {R[1][0] * s, R[1][1] * s, t[1]},
                      {R[2][0] * s, R[2][1] * s, t[2]}}};
    const Mat3 Hn_inv = inverse(Hn);
    const CameraIntrinsics pinhole{intrinsics.fx, intrinsics.fy, intrinsics.cx, intrinsics.cy, {}};
    const bool distorted =
        std::any_of(intrinsics.dist.begin(), intrinsics.dist.end(), [](double k) { return k != 0.0; });

    auto pixel_to_ideal = [&](double x, double y) {
        const Point2 p = distorted ? undistort_point({x, y}, intrinsics) : Point2{x, y};
        return project(Hn_inv, (p[0] - pinhole.cx) / pinhole.fx, (p[1] - pinhole.cy) / pinhole.fy);
    };
    auto ideal_to_pixel = [&](double u, double v) {
        const Point2 n = project(Hn, u, v);
        const Point2 p{n[0] * pinhole.fx + pinhole.cx, n[1] * pinhole.fy + pinhole.cy};
        return distorted ? distort_point(p, intrinsics) : p;
    };
    render(img, width, height, family, id, pixel_to_ideal, ideal_to_pixel, supersample);
}
