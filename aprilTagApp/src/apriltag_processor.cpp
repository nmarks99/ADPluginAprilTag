#include "apriltag_processor.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

#include "apriltag.h"
#include "apriltag_pose.h"
#include "common/homography.h"
#include "tag16h5.h"
#include "tag25h9.h"
#include "tag36h11.h"
#include "tagCircle21h7.h"
#include "tagCircle49h12.h"
#include "tagCustom48h12.h"
#include "tagStandard41h12.h"
#include "tagStandard52h13.h"

#include "scope_exit.hpp"
#include "tag_config.hpp"

namespace {

/// apriltag puts pixel i over [i, i+1]; OpenCV puts its center at i.
constexpr double APRILTAG_TO_OPENCV = -0.5;
constexpr int UNDISTORT_ITERATIONS = 20;
constexpr int POSE_ITERATIONS = 50;
constexpr double RAD_TO_DEG = 57.29577951308232;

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

} // namespace

void AprilTagProcessor::DetectorDeleter::operator()(apriltag_detector* td) const {
    apriltag_detector_destroy(td);
}

void AprilTagProcessor::FamilyDeleter::operator()(apriltag_family* family) const {
    if (destroy) {
        destroy(family);
    }
}

AprilTagProcessor::AprilTagProcessor() : detector_(apriltag_detector_create()) {
    if (!detector_) {
        throw std::bad_alloc();
    }
}

void AprilTagProcessor::configure(const DetectorSettings& settings) {
    if (settings.family_index < 0 || settings.family_index >= static_cast<int>(FAMILY_FUNCS.size())) {
        throw std::invalid_argument("invalid family index " + std::to_string(settings.family_index));
    }
    apriltag_detector_t* td = detector_.get();
    const int hamming = std::clamp(settings.max_hamming, 0, MAX_HAMMING);

    if (settings.family_index != family_index_ || hamming != max_hamming_) {
        apriltag_detector_clear_families(td);
        family_.reset();
        const auto& funcs = FAMILY_FUNCS[settings.family_index];
        family_ =
            std::unique_ptr<apriltag_family, FamilyDeleter>(funcs.create(), FamilyDeleter{funcs.destroy});
        if (!family_) {
            throw std::bad_alloc();
        }
        apriltag_detector_add_family_bits(td, family_.get(), hamming);
        family_index_ = settings.family_index;
        max_hamming_ = hamming;
    }

    td->quad_decimate = static_cast<float>(settings.quad_decimate);
    td->quad_sigma = static_cast<float>(settings.quad_sigma);
    td->refine_edges = settings.refine_edges;
    td->decode_sharpening = settings.decode_sharpening;
    td->nthreads = std::max(1, settings.num_threads);
}

std::vector<Detection> AprilTagProcessor::detect(const uint8_t* gray, int width, int height, int stride) {
    apriltag_detector_t* td = detector_.get();

    // apriltag writes to its input only when it blurs/sharpens without decimating (apriltag.c:1075-1106).
    uint8_t* buf = nullptr;
    if (td->quad_decimate <= 1.0f && td->quad_sigma != 0.0f && height > 0) {
        copy_buf_.assign(gray, gray + static_cast<size_t>(stride) * (height - 1) + width);
        buf = copy_buf_.data();
    } else {
        buf = const_cast<uint8_t*>(gray);
    }

    image_u8_t im{width, height, stride, buf};
    std::unique_ptr<zarray_t, decltype(&apriltag_detections_destroy)> raw(apriltag_detector_detect(td, &im),
                                                                          apriltag_detections_destroy);

    std::vector<Detection> detections;
    if (!raw) {
        return detections;
    }
    const int count = zarray_size(raw.get());
    detections.reserve(count);
    for (int i = 0; i < count; i++) {
        apriltag_detection_t* det = nullptr;
        zarray_get(raw.get(), i, &det);
        Detection d;
        d.id = det->id;
        d.hamming = det->hamming;
        d.decision_margin = det->decision_margin;
        d.cx = det->c[0] + APRILTAG_TO_OPENCV;
        d.cy = det->c[1] + APRILTAG_TO_OPENCV;
        for (int k = 0; k < 4; k++) {
            d.corners[k] = {det->p[k][0] + APRILTAG_TO_OPENCV, det->p[k][1] + APRILTAG_TO_OPENCV};
        }
        detections.push_back(d);
    }
    return detections;
}

std::string_view AprilTagProcessor::family_name() const {
    return family_index_ < 0 ? std::string_view() : TAG_FAMILIES[family_index_];
}

void AprilTagProcessor::rgb_to_gray(const uint8_t* src, int width, int height, ColorMode mode,
                                    std::vector<uint8_t>& dst) {
    const size_t w = width;
    const size_t h = height;
    dst.resize(w * h);

    size_t pixel_step = 1;
    size_t channel_step = w;
    size_t row_step = 3 * w;
    if (mode == ColorMode::RGB1) {
        pixel_step = 3;
        channel_step = 1;
    } else if (mode == ColorMode::RGB3) {
        channel_step = w * h;
        row_step = w;
    }

    for (size_t y = 0; y < h; y++) {
        for (size_t x = 0; x < w; x++) {
            const uint8_t* p = src + y * row_step + x * pixel_step;
            const uint32_t r = p[0];
            const uint32_t g = p[channel_step];
            const uint32_t b = p[2 * channel_step];
            dst[y * w + x] = static_cast<uint8_t>((19595 * r + 38470 * g + 7471 * b + 32768) >> 16);
        }
    }
}

std::vector<Detection> sort_and_truncate(std::vector<Detection> detections, size_t max, bool& truncated) {
    truncated = detections.size() > max;
    if (truncated) {
        std::partial_sort(
            detections.begin(), detections.begin() + max, detections.end(),
            [](const Detection& a, const Detection& b) { return a.decision_margin > b.decision_margin; });
        detections.resize(max);
    }
    std::stable_sort(detections.begin(), detections.end(),
                     [](const Detection& a, const Detection& b) { return a.id < b.id; });
    return detections;
}

Point2 undistort_point(Point2 p, const CameraIntrinsics& intrinsics) {
    const auto& [k1, k2, p1, p2, k3, k4, k5, k6] = intrinsics.dist;
    const double x0 = (p[0] - intrinsics.cx) / intrinsics.fx;
    const double y0 = (p[1] - intrinsics.cy) / intrinsics.fy;
    double x = x0;
    double y = y0;
    for (int i = 0; i < UNDISTORT_ITERATIONS; i++) {
        const double r2 = x * x + y * y;
        const double icdist = (1 + ((k6 * r2 + k5) * r2 + k4) * r2) / (1 + ((k3 * r2 + k2) * r2 + k1) * r2);
        const double dx = 2 * p1 * x * y + p2 * (r2 + 2 * x * x);
        const double dy = p1 * (r2 + 2 * y * y) + 2 * p2 * x * y;
        x = (x0 - dx) * icdist;
        y = (y0 - dy) * icdist;
    }
    return {x * intrinsics.fx + intrinsics.cx, y * intrinsics.fy + intrinsics.cy};
}

std::optional<Pose> estimate_pose(const Detection& detection, const CameraIntrinsics& intrinsics,
                                  double tag_size) {
    const bool distorted =
        std::any_of(intrinsics.dist.begin(), intrinsics.dist.end(), [](double k) { return k != 0.0; });
    auto undistort = [&](Point2 p) { return distorted ? undistort_point(p, intrinsics) : p; };

    // Ideal tag coordinates of p[0]..p[3], as in apriltag.c.
    constexpr std::array<Point2, 4> IDEAL = {{{-1, 1}, {1, 1}, {1, -1}, {-1, -1}}};

    apriltag_detection_t det{};
    std::unique_ptr<zarray_t, decltype(&zarray_destroy)> corr(zarray_create(sizeof(float[4])),
                                                              zarray_destroy);
    for (int i = 0; i < 4; i++) {
        const Point2 p = undistort(detection.corners[i]);
        det.p[i][0] = p[0];
        det.p[i][1] = p[1];
        const float c[4] = {static_cast<float>(IDEAL[i][0]), static_cast<float>(IDEAL[i][1]),
                            static_cast<float>(p[0]), static_cast<float>(p[1])};
        zarray_add(corr.get(), c);
    }
    const Point2 c = undistort({detection.cx, detection.cy});
    det.c[0] = c[0];
    det.c[1] = c[1];

    std::unique_ptr<matd_t, decltype(&matd_destroy)> H(
        homography_compute(corr.get(), HOMOGRAPHY_COMPUTE_FLAG_SVD), matd_destroy);
    det.H = H.get();

    apriltag_detection_info_t info{};
    info.det = &det;
    info.tagsize = tag_size;
    info.fx = intrinsics.fx;
    info.fy = intrinsics.fy;
    info.cx = intrinsics.cx;
    info.cy = intrinsics.cy;
    double err1 = 0.0;
    double err2 = 0.0;
    apriltag_pose_t pose1{};
    apriltag_pose_t pose2{};
    estimate_tag_pose_orthogonal_iteration(&info, &err1, &pose1, &err2, &pose2, POSE_ITERATIONS);
    auto free_poses = scope_exit([&] {
        matd_destroy(pose1.R);
        matd_destroy(pose1.t);
        matd_destroy(pose2.R);
        matd_destroy(pose2.t);
    });

    const bool second_best = pose2.R && err2 < err1;
    const apriltag_pose_t& best = second_best ? pose2 : pose1;

    Pose pose;
    Mat3 R;
    for (int i = 0; i < 3; i++) {
        pose.t[i] = MATD_EL(best.t, i, 0);
        for (int j = 0; j < 3; j++) {
            R[i][j] = MATD_EL(best.R, i, j);
        }
    }
    pose.q = rotation_to_quaternion(R);
    pose.rpy_deg = rotation_to_rpy_deg(R);
    pose.error = std::min(err1, err2);
    const double worst = std::max(err1, err2);
    pose.ambiguity = (err2 == HUGE_VAL || worst <= 0.0) ? 0.0 : pose.error / worst;

    auto finite = [](const auto& a) {
        return std::all_of(a.begin(), a.end(), [](double v) { return std::isfinite(v); });
    };
    if (!finite(pose.t) || !finite(pose.q) || !finite(pose.rpy_deg) || !std::isfinite(pose.error)) {
        return std::nullopt;
    }
    return pose;
}

std::array<double, 4> rotation_to_quaternion(const Mat3& R) {
    std::array<double, 4> q;
    const double trace = R[0][0] + R[1][1] + R[2][2];
    if (trace > 0) {
        const double s = 2 * std::sqrt(1 + trace);
        q = {s / 4, (R[2][1] - R[1][2]) / s, (R[0][2] - R[2][0]) / s, (R[1][0] - R[0][1]) / s};
    } else if (R[0][0] > R[1][1] && R[0][0] > R[2][2]) {
        const double s = 2 * std::sqrt(1 + R[0][0] - R[1][1] - R[2][2]);
        q = {(R[2][1] - R[1][2]) / s, s / 4, (R[0][1] + R[1][0]) / s, (R[0][2] + R[2][0]) / s};
    } else if (R[1][1] > R[2][2]) {
        const double s = 2 * std::sqrt(1 + R[1][1] - R[0][0] - R[2][2]);
        q = {(R[0][2] - R[2][0]) / s, (R[0][1] + R[1][0]) / s, s / 4, (R[1][2] + R[2][1]) / s};
    } else {
        const double s = 2 * std::sqrt(1 + R[2][2] - R[0][0] - R[1][1]);
        q = {(R[1][0] - R[0][1]) / s, (R[0][2] + R[2][0]) / s, (R[1][2] + R[2][1]) / s, s / 4};
    }
    const double norm = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    const double sign = q[0] < 0 ? -1.0 : 1.0;
    for (double& v : q) {
        v *= sign / norm;
    }
    return q;
}

std::array<double, 3> rotation_to_rpy_deg(const Mat3& R) {
    constexpr double GIMBAL_EPS = 1e-9;
    const double pitch = std::asin(std::clamp(-R[2][0], -1.0, 1.0));
    double roll = 0.0;
    double yaw = 0.0;
    if (std::abs(R[2][0]) < 1.0 - GIMBAL_EPS) {
        roll = std::atan2(R[2][1], R[2][2]);
        yaw = std::atan2(R[1][0], R[0][0]);
    } else {
        yaw = std::atan2(-R[0][1], R[1][1]);
    }
    return {roll * RAD_TO_DEG, pitch * RAD_TO_DEG, yaw * RAD_TO_DEG};
}
