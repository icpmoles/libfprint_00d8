// SIGFM algorithm for libfprint

// Copyright (C) 2022 Matthieu CHARETTE <matthieu.charette@gmail.com>
// Copyright (c) 2022 Natasha England-Elbro <natasha@natashaee.me>
// Copyright (c) 2022 Timur Mangliev <tigrmango@gmail.com>
// Copyright (c) 2026 Chavdar Kolev <cho.kolev@gmail.com>
//
// SPDX-License-Identifier: LGPL-2.1-or-later
//

#include "sigfm.h"
#include "img-info.hpp"

#include <opencv2/core.hpp>
#include <opencv2/features2d.hpp>

#include <algorithm>
#include <climits>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <numeric>
#include <set>
#include <tuple>
#include <vector>

namespace {
constexpr auto distance_match = 0.75;
constexpr auto length_match = 0.05;
constexpr auto angle_match = 0.05;
constexpr auto min_match = 5;

// Upper bounds that keep extraction, storage and the O(n^4) score cheap
constexpr int max_keypoints = 512;
constexpr std::size_t max_matches = 64;
constexpr int descriptor_size = 128; // SIFT

struct match {
    cv::Point2i p1;
    cv::Point2i p2;
    match(cv::Point2i ip1, cv::Point2i ip2) : p1{ip1}, p2{ip2} {}
    match() : p1{cv::Point2i(0, 0)}, p2{cv::Point2i(0, 0)} {}
    bool operator==(const match& right) const
    {
        return std::tie(p1.x, p1.y, p2.x, p2.y) ==
               std::tie(right.p1.x, right.p1.y, right.p2.x, right.p2.y);
    }
    bool operator<(const match& right) const
    {
        return std::tie(p1.y, p1.x, p2.y, p2.x) <
               std::tie(right.p1.y, right.p1.x, right.p2.y, right.p2.x);
    }
};
struct angle {
    double cos;
    double sin;
    match corr_matches[2];
    angle(double cos_, double sin_, match m1, match m2)
        : cos{cos_}, sin{sin_}, corr_matches{m1, m2}
    {
    }
};

// Storage format, little endian regardless of the host:
//   "SGF1" | u32 count | count x (f32 x, f32 y) | count x 128 x u8 descriptor
// Only the keypoint positions and the descriptors are used for matching.
// OpenCV stores SIFT descriptors as floats, but their values are integers
// in 0-255, so the bytes keep them exactly.
constexpr char magic[4] = {'S', 'G', 'F', '1'};
constexpr std::size_t record_size = 2 * 4 + descriptor_size;
// Keypoints lie on the image; this keeps them well inside cv::Point2i
constexpr float max_coordinate = 65535.0f;

void put_u32(std::vector<unsigned char>& out, std::uint32_t v)
{
    for (int i = 0; i < 4; i++)
        out.push_back(static_cast<unsigned char>(v >> (8 * i)));
}

void put_f32(std::vector<unsigned char>& out, float f)
{
    std::uint32_t v;
    static_assert(sizeof v == sizeof f, "float must be 32 bit");
    std::memcpy(&v, &f, sizeof v);
    put_u32(out, v);
}

std::uint32_t get_u32(const unsigned char* p)
{
    return static_cast<std::uint32_t>(p[0]) |
           static_cast<std::uint32_t>(p[1]) << 8 |
           static_cast<std::uint32_t>(p[2]) << 16 |
           static_cast<std::uint32_t>(p[3]) << 24;
}

float get_f32(const unsigned char* p)
{
    std::uint32_t v = get_u32(p);
    float f;
    std::memcpy(&f, &v, sizeof f);
    return f;
}
} // namespace

SigfmImgInfo* sigfm_copy_info(SigfmImgInfo* info)
{
    try {
        return new SigfmImgInfo{info->keypoints, info->descriptors.clone()};
    }
    catch (...) {
        return nullptr;
    }
}

int sigfm_keypoints_count(SigfmImgInfo* info)
{
    return static_cast<int>(info->keypoints.size());
}

unsigned char* sigfm_serialize_binary(SigfmImgInfo* info, int* outlen)
{
    try {
        const std::size_t count = info->keypoints.size();
        if (count > max_keypoints ||
            info->descriptors.rows != static_cast<int>(count) ||
            info->descriptors.cols != descriptor_size ||
            info->descriptors.type() != CV_32F)
            return nullptr;

        std::vector<unsigned char> out;
        out.reserve(8 + count * record_size);
        out.insert(out.end(), magic, magic + sizeof magic);
        put_u32(out, static_cast<std::uint32_t>(count));
        for (const auto& kp : info->keypoints) {
            put_f32(out, kp.pt.x);
            put_f32(out, kp.pt.y);
        }
        for (int r = 0; r < info->descriptors.rows; r++) {
            const float* row = info->descriptors.ptr<float>(r);
            for (int c = 0; c < descriptor_size; c++) {
                const float v = row[c];
                if (!(v >= 0.0f && v <= 255.0f) || v != std::nearbyint(v))
                    return nullptr;
                out.push_back(static_cast<unsigned char>(v));
            }
        }

        auto* raw = static_cast<unsigned char*>(std::malloc(out.size()));
        if (!raw)
            return nullptr;
        std::memcpy(raw, out.data(), out.size());
        *outlen = static_cast<int>(out.size());
        return raw;
    }
    catch (...) {
        return nullptr;
    }
}

SigfmImgInfo* sigfm_deserialize_binary(const unsigned char* bytes, int len)
{
    try {
        if (len < 8 || std::memcmp(bytes, magic, sizeof magic) != 0)
            return nullptr;

        const std::uint32_t count = get_u32(bytes + 4);
        if (count == 0 || count > max_keypoints)
            return nullptr;
        // The whole blob must be exactly what the count announces
        const std::size_t expected = 8 + std::size_t{count} * record_size;
        if (static_cast<std::size_t>(len) != expected)
            return nullptr;

        auto info = std::make_unique<SigfmImgInfo>();
        const unsigned char* p = bytes + 8;
        info->keypoints.reserve(count);
        for (std::uint32_t i = 0; i < count; i++, p += 8) {
            const float x = get_f32(p);
            const float y = get_f32(p + 4);
            if (!(x >= 0.0f && x <= max_coordinate && y >= 0.0f &&
                  y <= max_coordinate))
                return nullptr;
            info->keypoints.emplace_back(x, y, 1.0f);
        }

        info->descriptors.create(static_cast<int>(count), descriptor_size, CV_32F);
        for (std::uint32_t r = 0; r < count; r++) {
            float* row = info->descriptors.ptr<float>(static_cast<int>(r));
            for (int c = 0; c < descriptor_size; c++, p++)
                row[c] = *p;
        }
        return info.release();
    }
    catch (...) {
        return nullptr;
    }
}

SigfmImgInfo* sigfm_extract(const SigfmPix* pix, int width, int height)
{
    try {
        cv::Mat img;
        img.create(height, width, CV_8UC1);
        std::memcpy(img.data, pix, static_cast<std::size_t>(width) * height);
        std::vector<cv::KeyPoint> pts;

        cv::Mat descs;
        cv::SIFT::create(max_keypoints)->detectAndCompute(img, cv::noArray(), pts, descs);

        if (descs.empty()) {
            pts.clear();
            descs = cv::Mat(0, descriptor_size, CV_32F);
        }
        else if (pts.size() > static_cast<std::size_t>(max_keypoints)) {
            // SIFT keeps the keypoints that tie at its limit, so it can
            // return a few more; keep the strongest ones
            std::vector<int> order(pts.size());
            std::iota(order.begin(), order.end(), 0);
            std::stable_sort(order.begin(), order.end(), [&pts](int a, int b) {
                return pts[a].response > pts[b].response;
            });
            std::vector<cv::KeyPoint> kept;
            cv::Mat kept_descs(max_keypoints, descs.cols, descs.type());
            kept.reserve(max_keypoints);
            for (int i = 0; i < max_keypoints; i++) {
                kept.push_back(pts[order[i]]);
                descs.row(order[i]).copyTo(kept_descs.row(i));
            }
            pts.swap(kept);
            descs = kept_descs;
        }

        return new SigfmImgInfo{pts, descs};
    }
    catch (...) {
        return nullptr;
    }
}

int sigfm_match_score(SigfmImgInfo* frame, SigfmImgInfo* enrolled)
{
    try {
        if (frame->keypoints.size() < 2 || enrolled->keypoints.size() < 2)
            return 0;

        std::vector<std::vector<cv::DMatch>> points;
        auto bfm = cv::BFMatcher::create();
        bfm->knnMatch(frame->descriptors, enrolled->descriptors, points, 2);

        // Ratio test, keeping the best match first
        std::vector<cv::DMatch> good;
        for (const auto& pts : points) {
            if (pts.size() < 2) {
                continue;
            }
            const cv::DMatch& match_1 = pts.at(0);
            if (match_1.distance < distance_match * pts.at(1).distance)
                good.push_back(match_1);
        }
        if (good.size() < min_match) {
            return 0;
        }
        std::sort(good.begin(), good.end(),
                  [](const cv::DMatch& a, const cv::DMatch& b) {
                      return a.distance < b.distance;
                  });

        std::set<match> matches_unique;
        for (const auto& m : good) {
            matches_unique.emplace(frame->keypoints.at(m.queryIdx).pt,
                                   enrolled->keypoints.at(m.trainIdx).pt);
            if (matches_unique.size() >= max_matches)
                break;
        }
        std::vector<match> matches{matches_unique.begin(),
                                   matches_unique.end()};

        std::vector<angle> angles;
        for (std::size_t j = 0; j < matches.size(); j++) {
            match match_1 = matches[j];
            for (std::size_t k = j + 1; k < matches.size(); k++) {
                match match_2 = matches[k];

                int vec_1[2] = {match_1.p1.x - match_2.p1.x,
                                match_1.p1.y - match_2.p1.y};
                int vec_2[2] = {match_1.p2.x - match_2.p2.x,
                                match_1.p2.y - match_2.p2.y};

                double length_1 = std::sqrt(std::pow(vec_1[0], 2) + std::pow(vec_1[1], 2));
                double length_2 = std::sqrt(std::pow(vec_2[0], 2) + std::pow(vec_2[1], 2));

                if (length_1 == 0 || length_2 == 0)
                    continue;

                if (1 - std::min(length_1, length_2) /
                            std::max(length_1, length_2) <=
                    length_match) {

                    double product = length_1 * length_2;
                    angles.emplace_back(angle(
                        M_PI / 2 +
                            std::asin(std::clamp((vec_1[0] * vec_2[0] + vec_1[1] * vec_2[1]) /
                                                 product, -1.0, 1.0)),
                        std::acos(std::clamp((vec_1[0] * vec_2[1] - vec_1[1] * vec_2[0]) /
                                             product, -1.0, 1.0)),
                        match_1, match_2));
                }
            }
        }

        if (angles.size() < min_match) {
            return 0;
        }

        std::int64_t count = 0;
        for (std::size_t j = 0; j < angles.size(); j++) {
            angle angle_1 = angles[j];
            for (std::size_t k = j + 1; k < angles.size(); k++) {
                angle angle_2 = angles[k];

                if (1 - std::min(angle_1.sin, angle_2.sin) /
                                std::max(angle_1.sin, angle_2.sin) <=
                        angle_match &&
                    1 - std::min(angle_1.cos, angle_2.cos) /
                                std::max(angle_1.cos, angle_2.cos) <=
                        angle_match) {

                    count += 1;
                }
            }
        }
        return static_cast<int>(std::min<std::int64_t>(count, INT_MAX));
    }
    catch (...) {
        return -1;
    }
}

void sigfm_free_info(SigfmImgInfo* info) { delete info; }
