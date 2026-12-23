#include "apriltag_processor.hpp"

#include <algorithm>
#include <stdexcept>
#include <string>

#include "apriltag.h"
#include "tag16h5.h"
#include "tag25h9.h"
#include "tag36h11.h"
#include "tagCircle21h7.h"
#include "tagCircle49h12.h"
#include "tagCustom48h12.h"
#include "tagStandard41h12.h"
#include "tagStandard52h13.h"

#include "tag_config.hpp"

namespace {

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
        family_ = std::unique_ptr<apriltag_family, FamilyDeleter>(funcs.create(), FamilyDeleter{funcs.destroy});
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
        d.cx = det->c[0];
        d.cy = det->c[1];
        for (int k = 0; k < 4; k++) {
            d.corners[k] = {det->p[k][0], det->p[k][1]};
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
