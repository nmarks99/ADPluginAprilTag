/// @file apriltag_processor.hpp
/// @brief EPICS-free AprilTag core: detector lifetime, detection, grayscale conversion, sorting, pose.
///
/// Pixel coordinates use the OpenCV convention: the center of pixel (i, j) is at (i, j).

#pragma once
#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <string_view>
#include <vector>

struct apriltag_detector;
struct apriltag_family;

using Point2 = std::array<double, 2>;
using Mat3 = std::array<std::array<double, 3>, 3>;

/// Highest MaxHamming accepted by the vendored apriltag (apriltag.c quick_decode_init).
inline constexpr int MAX_HAMMING = 3;

/// Detector settings. family_index is an index into TAG_FAMILIES (tag_config.hpp).
struct DetectorSettings {
    int family_index = 0;
    int max_hamming = 1;
    double quad_decimate = 2.0;
    double quad_sigma = 0.0;
    bool refine_edges = true;
    double decode_sharpening = 0.25;
    int num_threads = 1;
};

/// One detected tag, in OpenCV pixel coordinates.
struct Detection {
    int id = 0;
    int hamming = 0;
    double decision_margin = 0.0;
    double cx = 0.0;
    double cy = 0.0;
    std::array<Point2, 4> corners{}; ///< apriltag order p[0]..p[3]
};

/// Pinhole intrinsics in pixels, plus OpenCV rational distortion.
struct CameraIntrinsics {
    double fx = 0.0;
    double fy = 0.0;
    double cx = 0.0;
    double cy = 0.0;
    std::array<double, 8> dist{}; ///< OpenCV order: k1 k2 p1 p2 k3 k4 k5 k6
};

/// Tag pose in the camera optical frame: p_cam = R * p_tag + t.
struct Pose {
    std::array<double, 3> t{};       ///< meters (tag_size units)
    std::array<double, 4> q{};       ///< Hamilton quaternion w x y z, w >= 0
    std::array<double, 3> rpy_deg{}; ///< roll pitch yaw, R = Rz(yaw) * Ry(pitch) * Rx(roll)
    double error = 0.0;              ///< object-space error, tag_size units squared
    double ambiguity = 0.0;          ///< err_best / err_other in [0, 1], 0 if there is no second solution
};

/// NDArray color layouts accepted by rgb_to_gray. Values are not tied to ADCore NDColorMode_t.
enum class ColorMode { RGB1, RGB2, RGB3 };

/// Owns the apriltag detector and the active tag family. Not thread safe: use from one thread.
class AprilTagProcessor {
  public:
    AprilTagProcessor();

    /// Apply settings. Rebuilds the family only if family_index or max_hamming changed.
    /// max_hamming is clamped to [0, MAX_HAMMING]. Throws std::invalid_argument for a bad family_index.
    void configure(const DetectorSettings& settings);

    /// Detect tags in an 8-bit grayscale image. The input buffer is never modified.
    std::vector<Detection> detect(const uint8_t* gray, int width, int height, int stride);

    /// Name of the active family, or empty before the first configure().
    std::string_view family_name() const;

    /// Convert 8-bit RGB to grayscale with BT.601 weights. dst is resized to width * height.
    static void rgb_to_gray(const uint8_t* src, int width, int height, ColorMode mode,
                            std::vector<uint8_t>& dst);

  private:
    struct DetectorDeleter {
        void operator()(apriltag_detector* td) const;
    };
    struct FamilyDeleter {
        void (*destroy)(apriltag_family*);
        void operator()(apriltag_family* family) const;
    };

    /// Declared before detector_ so the detector (which releases family decode tables) is destroyed first.
    std::unique_ptr<apriltag_family, FamilyDeleter> family_;
    std::unique_ptr<apriltag_detector, DetectorDeleter> detector_;
    int family_index_ = -1;
    int max_hamming_ = -1;
    std::vector<uint8_t> copy_buf_; ///< input copy when apriltag would blur the input in place
};

/// Keep at most max detections (highest decision_margin first), then sort by id ascending.
/// truncated is set to true if detections were dropped.
std::vector<Detection> sort_and_truncate(std::vector<Detection> detections, size_t max, bool& truncated);

/// Remove lens distortion from a pixel. Returns the undistorted pixel (same intrinsics, zero distortion).
/// Iterative inversion of the rational model, as in OpenCV undistortPoints.
Point2 undistort_point(Point2 p, const CameraIntrinsics& intrinsics);

/// Monocular pose from the detection corners. tag_size is the side between the detection corners.
/// The caller checks that intrinsics and tag_size are valid. Returns nullopt if the result is not finite.
std::optional<Pose> estimate_pose(const Detection& detection, const CameraIntrinsics& intrinsics,
                                  double tag_size);

/// Normalized Hamilton quaternion (w x y z) with w >= 0.
std::array<double, 4> rotation_to_quaternion(const Mat3& R);

/// Roll, pitch, yaw in degrees, R = Rz(yaw) * Ry(pitch) * Rx(roll). At pitch = +-90 deg, roll is set to 0.
std::array<double, 3> rotation_to_rpy_deg(const Mat3& R);
