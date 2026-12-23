#include <algorithm>
#include <cmath>
#include <memory>
#include <optional>
#include <string_view>
#include <stdexcept>
#include <vector>

#include <epicsUnitTest.h>
#include <testMain.h>

#include "apriltag_processor.hpp"
#include "tag_config.hpp"
#include "tag_renderer.hpp"

#include "tag16h5.h"
#include "tag25h9.h"
#include "tag36h11.h"
#include "tagCircle21h7.h"
#include "tagCircle49h12.h"
#include "tagCustom48h12.h"
#include "tagStandard41h12.h"
#include "tagStandard52h13.h"

namespace {

constexpr int WIDTH = 320;
constexpr int HEIGHT = 240;
constexpr uint8_t BACKGROUND = 200;
constexpr double CORNER_TOL_PX = 0.1;
constexpr double PI = 3.14159265358979323846;

struct FamilyFuncs {
    apriltag_family_t* (*create)();
    void (*destroy)(apriltag_family_t*);
};

constexpr std::array<FamilyFuncs, TAG_FAMILIES.size()> FAMILY_FUNCS = {{
    {tag36h11_create, tag36h11_destroy},
    {tag25h9_create, tag25h9_destroy},
    {tag16h5_create, tag16h5_destroy},
    {tagCircle21h7_create, tagCircle21h7_destroy},
    {tagCircle49h12_create, tagCircle49h12_destroy},
    {tagStandard41h12_create, tagStandard41h12_destroy},
    {tagStandard52h13_create, tagStandard52h13_destroy},
    {tagCustom48h12_create, tagCustom48h12_destroy},
}};

using FamilyPtr = std::unique_ptr<apriltag_family_t, void (*)(apriltag_family_t*)>;

FamilyPtr make_family(int index) {
    return FamilyPtr(FAMILY_FUNCS[index].create(), FAMILY_FUNCS[index].destroy);
}

std::vector<uint8_t> blank_image() {
    return std::vector<uint8_t>(static_cast<size_t>(WIDTH) * HEIGHT, BACKGROUND);
}

double max_corner_error(const Detection& d, const Homography& H) {
    const auto expected = expected_corners(H);
    double err = 0.0;
    for (int k = 0; k < 4; k++) {
        err = std::max(err, std::hypot(d.corners[k][0] - expected[k][0], d.corners[k][1] - expected[k][1]));
    }
    return err;
}

void test_detect_tag36h11() {
    auto family = make_family(0);
    auto img = blank_image();
    const Homography H = similarity(50.0, 0.3, 160.0, 120.0);
    render_tag(img, WIDTH, HEIGHT, family.get(), 7, H);

    AprilTagProcessor proc;
    proc.configure(DetectorSettings{});
    testOk1(proc.family_name() == "tag36h11");
    const auto dets = proc.detect(img.data(), WIDTH, HEIGHT, WIDTH);
    testOk(dets.size() == 1, "one detection (got %zu)", dets.size());
    if (dets.size() != 1) {
        testSkip(4, "no single detection");
        return;
    }
    const Detection& d = dets[0];
    testOk(d.id == 7, "id 7 (got %d)", d.id);
    testOk(d.hamming == 0, "hamming 0 (got %d)", d.hamming);
    const double err = max_corner_error(d, H);
    testOk(err <= CORNER_TOL_PX, "corners within %.1f px (max err %.3f)", CORNER_TOL_PX, err);
    const Point2 c = project(H, 0, 0);
    testOk(std::hypot(d.cx - c[0], d.cy - c[1]) <= CORNER_TOL_PX, "center (%.2f, %.2f) vs (%.2f, %.2f)", d.cx,
           d.cy, c[0], c[1]);
}

void test_rotations() {
    auto family = make_family(0);
    AprilTagProcessor proc;
    proc.configure(DetectorSettings{});
    for (int quarter = 0; quarter < 4; quarter++) {
        auto img = blank_image();
        const Homography H = similarity(50.0, quarter * PI / 2 + 0.1, 160.0, 120.0);
        render_tag(img, WIDTH, HEIGHT, family.get(), 11, H);
        const auto dets = proc.detect(img.data(), WIDTH, HEIGHT, WIDTH);
        const double err = dets.size() == 1 ? max_corner_error(dets[0], H) : 1e9;
        testOk(dets.size() == 1 && dets[0].id == 11 && err <= CORNER_TOL_PX,
               "rotation %d deg: corner order and position (max err %.3f)", quarter * 90, err);
    }
}

void test_all_families() {
    AprilTagProcessor proc;
    for (int f = 0; f < static_cast<int>(TAG_FAMILIES.size()); f++) {
        auto family = make_family(f);
        auto img = blank_image();
        const Homography H = similarity(40.0, 0.2, 160.0, 120.0);
        render_tag(img, WIDTH, HEIGHT, family.get(), 3, H);
        DetectorSettings s;
        s.family_index = f;
        proc.configure(s);
        const auto dets = proc.detect(img.data(), WIDTH, HEIGHT, WIDTH);
        const double err = dets.size() == 1 ? max_corner_error(dets[0], H) : 1e9;
        testOk(dets.size() == 1 && dets[0].id == 3 && err <= CORNER_TOL_PX, "%s: id 3 (n=%zu, max err %.3f)",
               std::string(TAG_FAMILIES[f]).c_str(), dets.size(), err);
    }
}

void test_multiple_and_sorted() {
    auto family = make_family(0);
    auto img = blank_image();
    render_tag(img, WIDTH, HEIGHT, family.get(), 30, similarity(30.0, 0.0, 60.0, 60.0));
    render_tag(img, WIDTH, HEIGHT, family.get(), 10, similarity(30.0, 0.5, 160.0, 120.0));
    render_tag(img, WIDTH, HEIGHT, family.get(), 20, similarity(30.0, -0.5, 260.0, 180.0));

    AprilTagProcessor proc;
    proc.configure(DetectorSettings{});
    bool truncated = true;
    const auto dets = sort_and_truncate(proc.detect(img.data(), WIDTH, HEIGHT, WIDTH), 32, truncated);
    testOk(dets.size() == 3 && dets[0].id == 10 && dets[1].id == 20 && dets[2].id == 30,
           "three tags, sorted by id");
    testOk1(!truncated);
}

void test_sort_and_truncate() {
    std::vector<Detection> in(4);
    const int ids[] = {5, 1, 9, 3};
    const double margins[] = {10.0, 50.0, 40.0, 20.0};
    for (int i = 0; i < 4; i++) {
        in[i].id = ids[i];
        in[i].decision_margin = margins[i];
    }
    bool truncated = false;
    auto out = sort_and_truncate(in, 2, truncated);
    testOk(out.size() == 2 && out[0].id == 1 && out[1].id == 9, "keeps top margins, sorted by id");
    testOk1(truncated);

    out = sort_and_truncate(in, 4, truncated);
    testOk(out.size() == 4 && out[0].id == 1 && out[1].id == 3 && out[2].id == 5 && out[3].id == 9,
           "no truncation at max == size");
    testOk1(!truncated);

    out = sort_and_truncate({}, 0, truncated);
    testOk1(out.empty() && !truncated);
}

void test_rgb_to_gray() {
    constexpr int w = 5;
    constexpr int h = 3;
    std::vector<uint8_t> rgb1(3 * w * h);
    std::vector<uint8_t> rgb2(3 * w * h);
    std::vector<uint8_t> rgb3(3 * w * h);
    for (int y = 0; y < h; y++) {
        for (int x = 0; x < w; x++) {
            const uint8_t ch[3] = {static_cast<uint8_t>(40 * x + y), static_cast<uint8_t>(17 * y + 3 * x),
                                   static_cast<uint8_t>(255 - 30 * x)};
            for (int c = 0; c < 3; c++) {
                rgb1[(y * w + x) * 3 + c] = ch[c];
                rgb2[(y * 3 + c) * w + x] = ch[c];
                rgb3[(c * h + y) * w + x] = ch[c];
            }
        }
    }
    std::vector<uint8_t> g1, g2, g3;
    AprilTagProcessor::rgb_to_gray(rgb1.data(), w, h, ColorMode::RGB1, g1);
    AprilTagProcessor::rgb_to_gray(rgb2.data(), w, h, ColorMode::RGB2, g2);
    AprilTagProcessor::rgb_to_gray(rgb3.data(), w, h, ColorMode::RGB3, g3);
    testOk(g1.size() == static_cast<size_t>(w * h) && g1 == g2 && g1 == g3, "RGB1/2/3 give the same gray");

    const uint8_t px[] = {255, 255, 255, 0, 0, 0, 255, 0, 0, 0, 255, 0, 0, 0, 255};
    std::vector<uint8_t> g;
    AprilTagProcessor::rgb_to_gray(px, 5, 1, ColorMode::RGB1, g);
    testOk(g[0] == 255 && g[1] == 0 && g[2] == 76 && g[3] == 150 && g[4] == 29,
           "BT.601 values: %d %d %d %d %d", g[0], g[1], g[2], g[3], g[4]);
}

void test_input_not_modified() {
    auto family = make_family(0);
    auto img = blank_image();
    render_tag(img, WIDTH, HEIGHT, family.get(), 7, similarity(50.0, 0.3, 160.0, 120.0));

    AprilTagProcessor proc;
    for (double decimate : {1.0, 2.0}) {
        for (double sigma : {0.0, 0.8, -0.8}) {
            DetectorSettings s;
            s.quad_decimate = decimate;
            s.quad_sigma = sigma;
            proc.configure(s);
            auto work = img;
            const auto dets = proc.detect(work.data(), WIDTH, HEIGHT, WIDTH);
            testOk(work == img && dets.size() == 1, "decimate %.0f sigma %+.1f: input unchanged, n=%zu",
                   decimate, sigma, dets.size());
        }
    }
}

void test_stride() {
    auto family = make_family(0);
    auto img = blank_image();
    const Homography H = similarity(50.0, 0.3, 160.0, 120.0);
    render_tag(img, WIDTH, HEIGHT, family.get(), 7, H);

    constexpr int stride = WIDTH + 13;
    std::vector<uint8_t> padded(static_cast<size_t>(stride) * HEIGHT, 0);
    for (int y = 0; y < HEIGHT; y++) {
        std::copy_n(img.begin() + y * WIDTH, WIDTH, padded.begin() + y * stride);
    }
    AprilTagProcessor proc;
    proc.configure(DetectorSettings{});
    const auto dets = proc.detect(padded.data(), WIDTH, HEIGHT, stride);
    testOk(dets.size() == 1 && dets[0].id == 7 && max_corner_error(dets[0], H) <= CORNER_TOL_PX,
           "stride > width");
}

void test_configure() {
    AprilTagProcessor proc;
    testOk1(proc.family_name().empty());

    bool threw = false;
    try {
        DetectorSettings s;
        s.family_index = static_cast<int>(TAG_FAMILIES.size());
        proc.configure(s);
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    testOk(threw, "bad family index throws");

    auto family = make_family(0);
    auto img = blank_image();
    render_tag(img, WIDTH, HEIGHT, family.get(), 7, similarity(50.0, 0.3, 160.0, 120.0));
    DetectorSettings s;
    s.max_hamming = 99;
    s.num_threads = 0;
    proc.configure(s);
    auto dets = proc.detect(img.data(), WIDTH, HEIGHT, WIDTH);
    testOk(dets.size() == 1 && dets[0].id == 7, "max_hamming clamped, num_threads 0 -> 1");

    s.num_threads = 3;
    proc.configure(s);
    dets = proc.detect(img.data(), WIDTH, HEIGHT, WIDTH);
    testOk(dets.size() == 1 && dets[0].id == 7, "num_threads change");

    std::vector<uint8_t> tiny(4 * 4, 0);
    testOk1(proc.detect(tiny.data(), 4, 4, 4).empty());
}


constexpr int CAM_WIDTH = 1280;
constexpr int CAM_HEIGHT = 720;
constexpr double TAG_SIZE = 0.1;
constexpr double T_TOL_M = 0.001;
constexpr double R_TOL_DEG = 1.0;
constexpr double DEG = PI / 180.0;

const CameraIntrinsics PINHOLE{900.0, 900.0, 639.5, 359.5, {}};
const CameraIntrinsics DISTORTED{900.0, 900.0, 639.5, 359.5,
                                 {-0.28, 0.07, 0.0008, -0.0006, 0.0, 0.02, 0.0, 0.0}};

Mat3 multiply(const Mat3& a, const Mat3& b) {
    Mat3 r{};
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            for (int k = 0; k < 3; k++) {
                r[i][j] += a[i][k] * b[k][j];
            }
        }
    }
    return r;
}

/// R = Rz(yaw) * Ry(pitch) * Rx(roll), angles in degrees.
Mat3 rpy_to_rotation(double roll, double pitch, double yaw) {
    const double cr = std::cos(roll * DEG), sr = std::sin(roll * DEG);
    const double cp = std::cos(pitch * DEG), sp = std::sin(pitch * DEG);
    const double cy = std::cos(yaw * DEG), sy = std::sin(yaw * DEG);
    const Mat3 Rx = {{{1, 0, 0}, {0, cr, -sr}, {0, sr, cr}}};
    const Mat3 Ry = {{{cp, 0, sp}, {0, 1, 0}, {-sp, 0, cp}}};
    const Mat3 Rz = {{{cy, -sy, 0}, {sy, cy, 0}, {0, 0, 1}}};
    return multiply(Rz, multiply(Ry, Rx));
}

Mat3 quaternion_to_rotation(const std::array<double, 4>& q) {
    const auto [w, x, y, z] = q;
    return {{{1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)},
             {2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)},
             {2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)}}};
}

/// Angle in degrees of the rotation between a and b.
double rotation_error_deg(const Mat3& a, const Mat3& b) {
    double trace = 0.0;
    for (int i = 0; i < 3; i++) {
        for (int k = 0; k < 3; k++) {
            trace += a[k][i] * b[k][i];
        }
    }
    return std::acos(std::clamp((trace - 1) / 2, -1.0, 1.0)) / DEG;
}

double distance(const std::array<double, 3>& a, const Vec3& b) {
    return std::hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}

bool near(const std::array<double, 4>& a, const std::array<double, 4>& b, double tol) {
    return std::equal(a.begin(), a.end(), b.begin(),
                      [tol](double x, double y) { return std::abs(x - y) < tol; });
}

/// Pixel of tag point (x, y, 0) in meters, with optional distortion.
Point2 project_tag_point(const CameraIntrinsics& k, const Mat3& R, const Vec3& t, double x, double y) {
    const double X = R[0][0] * x + R[0][1] * y + t[0];
    const double Y = R[1][0] * x + R[1][1] * y + t[1];
    const double Z = R[2][0] * x + R[2][1] * y + t[2];
    return distort_point({k.fx * X / Z + k.cx, k.fy * Y / Z + k.cy}, k);
}

/// Detection with exact corners, no image. Corner p[i] is the tag point (u, v) * TAG_SIZE / 2 of apriltag.c.
Detection analytic_detection(const CameraIntrinsics& k, const Mat3& R, const Vec3& t) {
    constexpr std::array<Point2, 4> IDEAL = {{{-1, 1}, {1, 1}, {1, -1}, {-1, -1}}};
    Detection d;
    for (int i = 0; i < 4; i++) {
        d.corners[i] = project_tag_point(k, R, t, IDEAL[i][0] * TAG_SIZE / 2, IDEAL[i][1] * TAG_SIZE / 2);
    }
    const Point2 c = project_tag_point(k, R, t, 0, 0);
    d.cx = c[0];
    d.cy = c[1];
    return d;
}

struct PoseCheck {
    bool ok;
    double t_err;
    double r_err;
};

PoseCheck check_pose(const std::optional<Pose>& pose, const Mat3& R, const Vec3& t) {
    if (!pose) {
        return {false, 1e9, 1e9};
    }
    const double t_err = distance(pose->t, t);
    const double r_err = rotation_error_deg(quaternion_to_rotation(pose->q), R);
    return {t_err <= T_TOL_M && r_err < R_TOL_DEG, t_err, r_err};
}

void test_undistort() {
    const Point2 p = undistort_point({100.25, 600.75}, PINHOLE);
    testOk(p[0] == 100.25 && p[1] == 600.75, "zero distortion: undistort is identity");

    double max_err = 0.0;
    for (int u = 0; u <= CAM_WIDTH; u += 64) {
        for (int v = 0; v <= CAM_HEIGHT; v += 48) {
            const Point2 back = distort_point(undistort_point({double(u), double(v)}, DISTORTED), DISTORTED);
            max_err = std::max(max_err, std::hypot(back[0] - u, back[1] - v));
        }
    }
    testOk(max_err < 1e-3, "distort(undistort(p)) == p over the image (max err %.2g px)", max_err);
}

void test_quaternion_rpy() {
    const double h = std::sqrt(0.5);
    testOk1(near(rotation_to_quaternion(rpy_to_rotation(0, 0, 0)), {1, 0, 0, 0}, 1e-12));
    testOk1(near(rotation_to_quaternion(rpy_to_rotation(0, 0, 90)), {h, 0, 0, h}, 1e-12));

    const auto q = rotation_to_quaternion(rpy_to_rotation(-160, 0, 0));
    testOk(near(q, {std::cos(-80 * DEG), std::sin(-80 * DEG), 0, 0}, 1e-12) && q[0] >= 0,
           "roll -160: q = (%.4f, %.4f, %.4f, %.4f), w >= 0", q[0], q[1], q[2], q[3]);

    const Mat3 R = rpy_to_rotation(20, -15, 10);
    const auto rpy = rotation_to_rpy_deg(R);
    testOk(std::abs(rpy[0] - 20) < 1e-9 && std::abs(rpy[1] + 15) < 1e-9 && std::abs(rpy[2] - 10) < 1e-9,
           "RPY round trip: (%.6f, %.6f, %.6f)", rpy[0], rpy[1], rpy[2]);

    const Mat3 R2 = rpy_to_rotation(170, 60, -120);
    const Mat3 R2_back = quaternion_to_rotation(rotation_to_quaternion(R2));
    double max_diff = 0.0;
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            max_diff = std::max(max_diff, std::abs(R2_back[i][j] - R2[i][j]));
        }
    }
    testOk(max_diff < 1e-12, "quaternion round trip, trace < 0 branch (max diff %.2g)", max_diff);

    const auto gimbal = rotation_to_rpy_deg(rpy_to_rotation(0, 90, 30));
    testOk(std::abs(gimbal[0]) < 1e-6 && std::abs(gimbal[1] - 90) < 1e-6 && std::abs(gimbal[2] - 30) < 1e-6,
           "gimbal lock: (%.4f, %.4f, %.4f) == (0, 90, 30)", gimbal[0], gimbal[1], gimbal[2]);
}

void test_pose_analytic() {
    const Mat3 R = rpy_to_rotation(20, -15, 10);
    const Vec3 t = {0.05, -0.03, 1.0};

    const auto pose = estimate_pose(analytic_detection(PINHOLE, R, t), PINHOLE, TAG_SIZE);
    const auto c1 = check_pose(pose, R, t);
    testOk(c1.ok && c1.t_err < 1e-5 && c1.r_err < 1e-3, "exact corners: t err %.2g m, R err %.2g deg",
           c1.t_err, c1.r_err);

    const auto dpose = estimate_pose(analytic_detection(DISTORTED, R, t), DISTORTED, TAG_SIZE);
    const auto c2 = check_pose(dpose, R, t);
    testOk(c2.ok && c2.t_err < 1e-5 && c2.r_err < 1e-3,
           "exact distorted corners: t err %.2g m, R err %.2g deg", c2.t_err, c2.r_err);

    testOk(pose && pose->ambiguity >= 0 && pose->ambiguity <= 1 && pose->error >= 0,
           "error %.3g >= 0, ambiguity %.3g in [0, 1]", pose ? pose->error : -1, pose ? pose->ambiguity : -1);
}

/// Render one tag36h11 at (R, t), detect, and estimate the pose with pose_intrinsics.
std::optional<Pose> detect_and_estimate(const CameraIntrinsics& render_k, const CameraIntrinsics& pose_k,
                                        const Mat3& R, const Vec3& t) {
    auto family = make_family(0);
    std::vector<uint8_t> img(static_cast<size_t>(CAM_WIDTH) * CAM_HEIGHT, BACKGROUND);
    render_tag(img, CAM_WIDTH, CAM_HEIGHT, family.get(), 7, render_k, R, t, TAG_SIZE);
    AprilTagProcessor proc;
    proc.configure(DetectorSettings{});
    const auto dets = proc.detect(img.data(), CAM_WIDTH, CAM_HEIGHT, CAM_WIDTH);
    if (dets.size() != 1 || dets[0].id != 7) {
        return std::nullopt;
    }
    return estimate_pose(dets[0], pose_k, TAG_SIZE);
}

void test_pose_images() {
    struct Case {
        const char* name;
        std::array<double, 3> rpy;
        Vec3 t;
    };
    const Case cases[] = {
        {"square-on", {0, 0, 0}, {0.0, 0.0, 1.0}},
        {"tilted", {20, -15, 10}, {0.05, -0.03, 1.0}},
        {"off-center", {0, 30, 0}, {0.3, 0.2, 1.0}},
    };
    for (const auto& c : cases) {
        const Mat3 R = rpy_to_rotation(c.rpy[0], c.rpy[1], c.rpy[2]);
        const auto pose = detect_and_estimate(PINHOLE, PINHOLE, R, c.t);
        const auto r = check_pose(pose, R, c.t);
        testOk(r.ok, "%s: t err %.3f mm, R err %.3f deg", c.name, r.t_err * 1e3, r.r_err);
        if (std::string_view(c.name) == "square-on") {
            const bool rpy_ok = pose && std::all_of(pose->rpy_deg.begin(), pose->rpy_deg.end(),
                                                    [](double v) { return std::abs(v) < R_TOL_DEG; });
            testOk(rpy_ok, "square-on: RPY near (0, 0, 0): (%.3f, %.3f, %.3f)", pose ? pose->rpy_deg[0] : NAN,
                   pose ? pose->rpy_deg[1] : NAN, pose ? pose->rpy_deg[2] : NAN);
        }
    }
}

void test_pose_distortion() {
    const Mat3 R = rpy_to_rotation(0, 30, 0);
    const Vec3 t = {0.3, 0.2, 1.0};
    const auto with = check_pose(detect_and_estimate(DISTORTED, DISTORTED, R, t), R, t);
    testOk(with.ok, "distorted image, undistorted: t err %.3f mm, R err %.3f deg", with.t_err * 1e3,
           with.r_err);
    const auto without = check_pose(detect_and_estimate(DISTORTED, PINHOLE, R, t), R, t);
    testOk(without.t_err > 5 * T_TOL_M, "distorted image, not undistorted: t err %.3f mm > 5 mm",
           without.t_err * 1e3);
}

} // namespace

MAIN(testAprilTagProcessor) {
    testPlan(56);
    test_detect_tag36h11();
    test_rotations();
    test_all_families();
    test_multiple_and_sorted();
    test_sort_and_truncate();
    test_rgb_to_gray();
    test_input_not_modified();
    test_stride();
    test_configure();
    test_undistort();
    test_quaternion_rpy();
    test_pose_analytic();
    test_pose_images();
    test_pose_distortion();
    return testDone();
}
