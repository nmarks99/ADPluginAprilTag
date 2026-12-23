#include "tag_renderer.hpp"

#include <cmath>
#include <memory>
#include <stdexcept>

namespace {

Homography inverse(const Homography& m) {
    const double a = m[1][1] * m[2][2] - m[1][2] * m[2][1];
    const double b = m[1][2] * m[2][0] - m[1][0] * m[2][2];
    const double c = m[1][0] * m[2][1] - m[1][1] * m[2][0];
    const double det = m[0][0] * a + m[0][1] * b + m[0][2] * c;
    if (det == 0.0) {
        throw std::invalid_argument("singular homography");
    }
    Homography r;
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

} // namespace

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
    std::unique_ptr<image_u8_t, decltype(&image_u8_destroy)> tag(apriltag_to_image(family, id),
                                                                 image_u8_destroy);
    const Homography Hinv = inverse(H);
    const int total = family->total_width;
    const double border_start = (family->total_width - family->width_at_border) / 2;
    const double cells_per_unit = family->width_at_border / 2.0;
    const int n = supersample;

    for (int py = 0; py < height; py++) {
        for (int px = 0; px < width; px++) {
            uint8_t& out = img[static_cast<size_t>(py) * width + px];
            int sum = 0;
            bool touched = false;
            for (int j = 0; j < n; j++) {
                for (int i = 0; i < n; i++) {
                    const Point2 uv = project(Hinv, px + (i + 0.5) / n, py + (j + 0.5) / n);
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
