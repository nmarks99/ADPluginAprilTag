#include <algorithm>
#include <cmath>
#include <memory>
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

} // namespace

MAIN(testAprilTagProcessor) {
    testPlan(39);
    test_detect_tag36h11();
    test_rotations();
    test_all_families();
    test_multiple_and_sorted();
    test_sort_and_truncate();
    test_rgb_to_gray();
    test_input_not_modified();
    test_stride();
    test_configure();
    return testDone();
}
