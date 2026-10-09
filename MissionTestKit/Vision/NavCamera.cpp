// ======================================================================
// \title  NavCamera.cpp
// \brief  Downward navigation camera with feature-tracking visual odometry
// ======================================================================

#include "MissionTestKit/Vision/NavCamera.hpp"

#include <Fw/Types/Assert.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>

namespace MissionTestKit {

// Out-of-class definitions (C++14) for constants that may be bound to references
constexpr U32 NavCamera::SIZE;
constexpr F32 NavCamera::FOV;
constexpr U32 NavCamera::GRID;
constexpr U32 NavCamera::MAX_FEATURES;
constexpr I32 NavCamera::HALF_PATCH;
constexpr I32 NavCamera::SEARCH;
constexpr F64 NavCamera::TARGET_STDDEV;
constexpr F64 NavCamera::MAX_GAIN;

namespace {
constexpr I32 N = static_cast<I32>(NavCamera::SIZE);
constexpr F64 PI = 3.14159265358979;

F64 wrapAngle(F64 angle) {
    // Whole turns removed at once, no loop: bounded for any input (an infinite angle gives NaN)
    angle = std::remainder(angle, 2.0 * PI);
    return (angle <= -PI) ? angle + 2.0 * PI : angle;
}

//! Forward and left distance [m] of the ground seen at a pixel position, for a given pixel size
void metric(F32 row, F32 col, F64 pix, F64& forward, F64& left) {
    forward = (0.5 * static_cast<F64>(N) - static_cast<F64>(row) - 0.5) * pix;
    left = (0.5 * static_cast<F64>(N) - static_cast<F64>(col) - 0.5) * pix;
}
}  // namespace

NavCamera ::NavCamera()
    : m_hasPrevious(false),
      m_featureCount(0),
      m_trackedCount(0),
      m_gain(1.0f),
      m_scaleHeight(0.0f),
      m_scaleKnown(false),
      m_output(),
      m_rng(1) {
    std::memset(this->m_image, 0, sizeof(this->m_image));
    std::memset(this->m_previous, 0, sizeof(this->m_previous));
    std::memset(this->m_features, 0, sizeof(this->m_features));
    std::memset(this->m_tracked, 0, sizeof(this->m_tracked));
    this->m_shift[0] = 0.0f;
    this->m_shift[1] = 0.0f;
}

void NavCamera ::reset(F32 x, F32 y, F32 yaw, U32 seed) {
    this->m_hasPrevious = false;
    this->m_scaleKnown = false;
    this->m_featureCount = 0;
    this->m_trackedCount = 0;
    this->m_shift[0] = 0.0f;
    this->m_shift[1] = 0.0f;
    this->m_output = Output();
    this->m_output.x = x;
    this->m_output.y = y;
    this->m_output.yaw = yaw;
    this->m_rng = (seed == 0) ? 0x2545F491u : seed;
}

void NavCamera ::invalidate() {
    this->m_hasPrevious = false;
    this->m_scaleKnown = false;
    this->m_featureCount = 0;
    this->m_trackedCount = 0;
    this->m_output.valid = false;
    this->m_output.tracked = 0;
}

const U8* NavCamera ::getImage() const {
    return this->m_image;
}

const F32* NavCamera ::getTracked(U32& count) const {
    count = this->m_trackedCount;
    return &this->m_tracked[0][0];
}

const NavCamera::Output& NavCamera ::getOutput() const {
    return this->m_output;
}

F32 NavCamera ::gaussian() {
    // xorshift32 + Box-Muller
    U32 values[2];
    for (U32 i = 0; i < 2; i++) {
        this->m_rng ^= this->m_rng << 13;
        this->m_rng ^= this->m_rng >> 17;
        this->m_rng ^= this->m_rng << 5;
        values[i] = this->m_rng;
    }
    const F32 u1 = (static_cast<F32>(values[0] >> 8) + 1.0f) / 16777216.0f;
    const F32 u2 = static_cast<F32>(values[1] >> 8) / 16777216.0f;
    return std::sqrt(-2.0f * std::log(u1)) * std::cos(6.2831853f * u2);
}

// ----------------------------------------------------------------------
// Image formation
// ----------------------------------------------------------------------

void NavCamera ::render(const Terrain& terrain, const Scene& scene) {
    const F64 height = std::max(static_cast<F64>(scene.height), 0.05);
    const F64 pix = 2.0 * std::tan(0.5 * static_cast<F64>(FOV)) * height / static_cast<F64>(SIZE);
    const F64 cy = std::cos(static_cast<F64>(scene.yaw));
    const F64 sy = std::sin(static_cast<F64>(scene.yaw));
    const F64 sx = static_cast<F64>(scene.sunDirection[0]);
    const F64 sn = static_cast<F64>(scene.sunDirection[1]);
    const F64 sz = static_cast<F64>(scene.sunDirection[2]);
    // Direct sunlight fades at sunset, the sky light a little later; at night only the sensor noise is left
    const F64 direct = (sz > 0.0) ? 0.75 * std::min(1.0, sz * 4.0) : 0.0;
    const F64 ambient = 0.01 + 0.24 * std::min(1.0, std::max(0.0, (sz + 0.1) * 5.0));
    const F64 mean = 0.35;
    const F64 contrast = static_cast<F64>(scene.contrast);

    // Terrain heights at the pixel centers, with one more row (forward) and column (left)
    constexpr I32 M = N + 1;
    for (I32 r = -1; r < N; r++) {
        for (I32 c = -1; c < N; c++) {
            F64 forward = 0.0;
            F64 left = 0.0;
            metric(static_cast<F32>(r), static_cast<F32>(c), pix, forward, left);
            this->m_heights[(r + 1) * M + (c + 1)] = static_cast<F32>(
                terrain.height(scene.x + cy * forward - sy * left, scene.y + sy * forward + cy * left));
        }
    }

    for (I32 r = 0; r < N; r++) {
        for (I32 c = 0; c < N; c++) {
            F64 forward = 0.0;
            F64 left = 0.0;
            metric(static_cast<F32>(r), static_cast<F32>(c), pix, forward, left);
            const F64 wx = scene.x + cy * forward - sy * left;
            const F64 wy = scene.y + sy * forward + cy * left;
            // Relief shading: normal from the height gradient (towards the next pixel forward and left)
            const F64 h0 = static_cast<F64>(this->m_heights[(r + 1) * M + (c + 1)]);
            const F64 dForward = (static_cast<F64>(this->m_heights[r * M + (c + 1)]) - h0) / pix;
            const F64 dLeft = (static_cast<F64>(this->m_heights[(r + 1) * M + c]) - h0) / pix;
            const F64 gx = cy * dForward - sy * dLeft;
            const F64 gy = sy * dForward + cy * dLeft;
            const F64 norm = std::sqrt(gx * gx + gy * gy + 1.0);
            const F64 light = std::max(0.0, (-gx * sx - gy * sn + sz) / norm);
            const F64 brightness = terrain.albedo(wx, wy, pix) * (ambient + direct * light);
            // Dust and haze wash out the contrast, then the sensor adds its noise
            const F64 value =
                (mean * (ambient + direct) + (brightness - mean * (ambient + direct)) * contrast) * 255.0 +
                static_cast<F64>(scene.noise * this->gaussian());
            this->m_raw[r * N + c] = static_cast<F32>(value);
        }
    }

    // Automatic gain: stretch the picture to a standard contrast. The sensor noise is amplified
    // with the signal, so a dark or hazy scene gives a grainy picture with few usable features.
    F64 sum = 0.0;
    F64 sq = 0.0;
    for (U32 k = 0; k < SIZE * SIZE; k++) {
        sum += static_cast<F64>(this->m_raw[k]);
        sq += static_cast<F64>(this->m_raw[k]) * static_cast<F64>(this->m_raw[k]);
    }
    const F64 avg = sum / static_cast<F64>(SIZE * SIZE);
    const F64 stddev = std::sqrt(std::max(sq / static_cast<F64>(SIZE * SIZE) - avg * avg, 1.0e-6));
    const F64 gain = std::min(std::max(TARGET_STDDEV / stddev, 1.0), MAX_GAIN);
    this->m_gain = static_cast<F32>(gain);
    for (U32 k = 0; k < SIZE * SIZE; k++) {
        const F64 value = 128.0 + (static_cast<F64>(this->m_raw[k]) - avg) * gain;
        this->m_image[k] = static_cast<U8>(std::min(255.0, std::max(0.0, value)));
    }
}

// ----------------------------------------------------------------------
// Features
// ----------------------------------------------------------------------

F32 NavCamera ::cornerness(const U8* image, I32 row, I32 col) const {
    F64 sxx = 0.0;
    F64 syy = 0.0;
    F64 sxy = 0.0;
    for (I32 r = row - HALF_PATCH; r <= row + HALF_PATCH; r++) {
        for (I32 c = col - HALF_PATCH; c <= col + HALF_PATCH; c++) {
            const F64 ix = 0.5 * (static_cast<F64>(image[r * N + c + 1]) - static_cast<F64>(image[r * N + c - 1]));
            const F64 iy = 0.5 * (static_cast<F64>(image[(r + 1) * N + c]) - static_cast<F64>(image[(r - 1) * N + c]));
            sxx += ix * ix;
            syy += iy * iy;
            sxy += ix * iy;
        }
    }
    // Smallest eigenvalue of [[sxx, sxy], [sxy, syy]], per pixel of the window
    const F64 area = static_cast<F64>((2 * HALF_PATCH + 1) * (2 * HALF_PATCH + 1));
    const F64 lambda = 0.5 * (sxx + syy - std::sqrt((sxx - syy) * (sxx - syy) + 4.0 * sxy * sxy));
    return static_cast<F32>(lambda / area);
}

void NavCamera ::detect(F32 threshold) {
    this->m_featureCount = 0;
    const I32 margin = HALF_PATCH + 2;
    const I32 span = N - 2 * margin;
    for (U32 gi = 0; gi < GRID; gi++) {
        for (U32 gj = 0; gj < GRID; gj++) {
            const I32 r0 = margin + span * static_cast<I32>(gi) / static_cast<I32>(GRID);
            const I32 r1 = margin + span * static_cast<I32>(gi + 1) / static_cast<I32>(GRID);
            const I32 c0 = margin + span * static_cast<I32>(gj) / static_cast<I32>(GRID);
            const I32 c1 = margin + span * static_cast<I32>(gj + 1) / static_cast<I32>(GRID);
            F32 best = threshold;
            I32 bestR = -1;
            I32 bestC = -1;
            for (I32 r = r0; r < r1; r += 2) {
                for (I32 c = c0; c < c1; c += 2) {
                    const F32 score = this->cornerness(this->m_image, r, c);
                    if (score > best) {
                        best = score;
                        bestR = r;
                        bestC = c;
                    }
                }
            }
            if (bestR >= 0) {
                // One feature per grid cell at most
                FW_ASSERT(this->m_featureCount < MAX_FEATURES, static_cast<FwAssertArgType>(this->m_featureCount));
                this->m_features[this->m_featureCount][0] = static_cast<F32>(bestR);
                this->m_features[this->m_featureCount][1] = static_cast<F32>(bestC);
                this->m_featureCount++;
            }
        }
    }
}

F32 NavCamera ::patchDistance(I32 r0, I32 c0, I32 r1, I32 c1) const {
    F32 sum = 0.0f;
    for (I32 dr = -HALF_PATCH; dr <= HALF_PATCH; dr++) {
        for (I32 dc = -HALF_PATCH; dc <= HALF_PATCH; dc++) {
            const F32 d = static_cast<F32>(this->m_previous[(r0 + dr) * N + c0 + dc]) -
                          static_cast<F32>(this->m_image[(r1 + dr) * N + c1 + dc]);
            sum += d * d;
        }
    }
    return sum / static_cast<F32>((2 * HALF_PATCH + 1) * (2 * HALF_PATCH + 1));
}

bool NavCamera ::track(F32 row, F32 col, F32 predRow, F32 predCol, F32 maxDistance, F32& outRow, F32& outCol) const {
    const I32 r0 = static_cast<I32>(std::lround(row));
    const I32 c0 = static_cast<I32>(std::lround(col));
    const I32 pr = static_cast<I32>(std::lround(predRow));
    const I32 pc = static_cast<I32>(std::lround(predCol));
    constexpr I32 W = 2 * SEARCH + 1;
    F32 scores[W][W];
    F32 best = 1.0e30f;
    I32 bi = -1;
    I32 bj = -1;
    F32 total = 0.0f;
    U32 count = 0;
    for (I32 i = 0; i < W; i++) {
        for (I32 j = 0; j < W; j++) {
            const I32 r = pr - SEARCH + i;
            const I32 c = pc - SEARCH + j;
            if ((r < HALF_PATCH) || (c < HALF_PATCH) || (r >= N - HALF_PATCH) || (c >= N - HALF_PATCH)) {
                scores[i][j] = 1.0e30f;
                continue;
            }
            scores[i][j] = this->patchDistance(r0, c0, r, c);
            total += scores[i][j];
            count++;
            if (scores[i][j] < best) {
                best = scores[i][j];
                bi = i;
                bj = j;
            }
        }
    }
    // No match, a match that does not stand out of the surroundings (no texture, noise, repeated
    // pattern), or the best match at the edge of the search window (motion too fast)
    const F32 mean = (count > 0) ? total / static_cast<F32>(count) : 0.0f;
    if ((bi <= 0) || (bj <= 0) || (bi >= W - 1) || (bj >= W - 1) || (best > maxDistance * mean)) {
        return false;
    }
    if ((scores[bi - 1][bj] >= 1.0e29f) || (scores[bi + 1][bj] >= 1.0e29f) || (scores[bi][bj - 1] >= 1.0e29f) ||
        (scores[bi][bj + 1] >= 1.0e29f)) {
        return false;
    }
    // Sub-pixel refinement: parabola through the best score and its neighbors
    const F32 denR = scores[bi - 1][bj] - 2.0f * best + scores[bi + 1][bj];
    const F32 denC = scores[bi][bj - 1] - 2.0f * best + scores[bi][bj + 1];
    const F32 subR = (denR > 1.0e-6f) ? 0.5f * (scores[bi - 1][bj] - scores[bi + 1][bj]) / denR : 0.0f;
    const F32 subC = (denC > 1.0e-6f) ? 0.5f * (scores[bi][bj - 1] - scores[bi][bj + 1]) / denC : 0.0f;
    outRow = static_cast<F32>(pr - SEARCH + bi) + std::min(std::max(subR, -0.5f), 0.5f);
    outCol = static_cast<F32>(pc - SEARCH + bj) + std::min(std::max(subC, -0.5f), 0.5f);
    return true;
}

// ----------------------------------------------------------------------
// Visual odometry
// ----------------------------------------------------------------------

NavCamera::Output NavCamera ::update(const Terrain& terrain,
                                     const Scene& scene,
                                     F32 range,
                                     bool rangeValid,
                                     F32 dt,
                                     U32 minFeatures,
                                     F32 featureThreshold) {
    this->render(terrain, scene);

    U32 tracked = 0;
    F64 motion[3] = {0.0, 0.0, 0.0};  // forward, left [m], rotation [rad]
    F32 shift[2] = {0.0f, 0.0f};
    // Height that scales the image motion to meters: the rangefinder distance or, without it, the last
    // distance carried on by the zoom of the pictures (the ground grows in the picture as the camera comes
    // down). Lost with the tracking of the features.
    const bool measured = rangeValid && (range > 0.05f);
    if (measured) {
        this->m_scaleHeight = range;
        this->m_scaleKnown = true;
    }
    const F32 height = this->m_scaleHeight;
    F64 zoom = 1.0;
    if (this->m_hasPrevious && (this->m_featureCount > 0) && this->m_scaleKnown) {
        // 1. Track the features of the previous image
        F32 prev[MAX_FEATURES][2];
        F32 curr[MAX_FEATURES][2];
        U32 pairs = 0;
        // The best match must be clearly better than the average of the search window
        const F32 maxDistance = 0.3f;
        for (U32 k = 0; k < this->m_featureCount; k++) {
            const F32 row = this->m_features[k][0];
            const F32 col = this->m_features[k][1];
            F32 outRow = 0.0f;
            F32 outCol = 0.0f;
            if (this->track(row, col, row + this->m_shift[0], col + this->m_shift[1], maxDistance, outRow, outCol)) {
                FW_ASSERT(pairs < MAX_FEATURES, static_cast<FwAssertArgType>(pairs));
                prev[pairs][0] = row;
                prev[pairs][1] = col;
                curr[pairs][0] = outRow;
                curr[pairs][1] = outCol;
                pairs++;
            }
        }
        // 2. Least-squares fit of the image motion (similarity: rotation, zoom, translation), twice:
        //    the second time without the outliers. Climbing or descending zooms the picture: the zoom
        //    is estimated with the rest, so that it is not mistaken for a motion or a rotation.
        //    The translation is converted to meters with the height of the current picture.
        const F64 pix = 2.0 * std::tan(0.5 * static_cast<F64>(FOV)) * static_cast<F64>(height) / static_cast<F64>(SIZE);
        bool inlier[MAX_FEATURES];
        for (U32 k = 0; k < pairs; k++) {
            inlier[k] = true;
        }
        for (U32 pass = 0; (pass < 2) && (pairs >= 3); pass++) {
            // Centroids of the feature positions (forward, left [px] from the image center)
            F64 n = 0.0, mf0 = 0.0, ml0 = 0.0, mf1 = 0.0, ml1 = 0.0;
            for (U32 k = 0; k < pairs; k++) {
                if (inlier[k]) {
                    F64 f0 = 0.0, l0 = 0.0, f1 = 0.0, l1 = 0.0;
                    metric(prev[k][0], prev[k][1], 1.0, f0, l0);
                    metric(curr[k][0], curr[k][1], 1.0, f1, l1);
                    n += 1.0;
                    mf0 += f0;
                    ml0 += l0;
                    mf1 += f1;
                    ml1 += l1;
                }
            }
            if (n < 3.0) {
                break;
            }
            mf0 /= n;
            ml0 /= n;
            mf1 /= n;
            ml1 /= n;
            // [f1, l1] = [[a, -b], [b, a]] [f0, l0] + [tf, tl]: a = s cos(phi), b = s sin(phi)
            F64 numA = 0.0, numB = 0.0, den = 0.0;
            for (U32 k = 0; k < pairs; k++) {
                if (inlier[k]) {
                    F64 f0 = 0.0, l0 = 0.0, f1 = 0.0, l1 = 0.0;
                    metric(prev[k][0], prev[k][1], 1.0, f0, l0);
                    metric(curr[k][0], curr[k][1], 1.0, f1, l1);
                    f0 -= mf0;
                    l0 -= ml0;
                    f1 -= mf1;
                    l1 -= ml1;
                    numA += f0 * f1 + l0 * l1;
                    numB += f0 * l1 - l0 * f1;
                    den += f0 * f0 + l0 * l0;
                }
            }
            if (den < 1.0e-9) {
                break;
            }
            const F64 a = numA / den;
            const F64 b = numB / den;
            const F64 tf = mf1 - (a * mf0 - b * ml0);
            const F64 tl = ml1 - (b * mf0 + a * ml0);
            // The ground moves backwards in the picture when the camera moves forward, and rotates
            // the other way when the camera turns
            motion[0] = -tf * pix;
            motion[1] = -tl * pix;
            motion[2] = -std::atan2(b, a);
            zoom = std::sqrt(a * a + b * b);
            // Residuals: discard the features that do not move with the others
            tracked = 0;
            shift[0] = 0.0f;
            shift[1] = 0.0f;
            for (U32 k = 0; k < pairs; k++) {
                F64 f0 = 0.0, l0 = 0.0, f1 = 0.0, l1 = 0.0;
                metric(prev[k][0], prev[k][1], 1.0, f0, l0);
                metric(curr[k][0], curr[k][1], 1.0, f1, l1);
                const F64 rf = (a * f0 - b * l0 + tf) - f1;
                const F64 rl = (b * f0 + a * l0 + tl) - l1;
                inlier[k] = std::sqrt(rf * rf + rl * rl) < 1.5;
                if (inlier[k]) {
                    this->m_tracked[tracked][0] = curr[k][0];
                    this->m_tracked[tracked][1] = curr[k][1];
                    shift[0] += curr[k][0] - prev[k][0];
                    shift[1] += curr[k][1] - prev[k][1];
                    tracked++;
                }
            }
        }
    }
    this->m_trackedCount = tracked;

    // 3. Integrate the motion into the pose
    Output& out = this->m_output;
    // At least 3 features are needed for a motion fit, whatever the minimum set by the operators
    out.valid = (tracked >= std::max(minFeatures, 3U)) && (dt > 0.0f);
    out.tracked = tracked;
    if (out.valid) {
        const F64 heading = static_cast<F64>(out.yaw) + 0.5 * motion[2];
        const F64 dx = std::cos(heading) * motion[0] - std::sin(heading) * motion[1];
        const F64 dy = std::sin(heading) * motion[0] + std::cos(heading) * motion[1];
        out.x = static_cast<F32>(static_cast<F64>(out.x) + dx);
        out.y = static_cast<F32>(static_cast<F64>(out.y) + dy);
        out.yaw = static_cast<F32>(wrapAngle(static_cast<F64>(out.yaw) + motion[2]));
        out.vx = static_cast<F32>(dx / static_cast<F64>(dt));
        out.vy = static_cast<F32>(dy / static_cast<F64>(dt));
        this->m_shift[0] = shift[0] / static_cast<F32>(tracked);
        this->m_shift[1] = shift[1] / static_cast<F32>(tracked);
    }
    if (not measured) {
        if (out.valid && (zoom > 0.5) && (zoom < 2.0)) {
            this->m_scaleHeight = std::max(static_cast<F32>(static_cast<F64>(height) / zoom), 0.05f);
        } else {
            this->m_scaleKnown = false;
        }
    }

    // 4. Features of this image are tracked in the next one
    std::memcpy(this->m_previous, this->m_image, sizeof(this->m_image));
    // Features must stand out of the (amplified) sensor noise
    const F32 noise = scene.noise * this->m_gain;
    this->detect(featureThreshold + 3.0f * noise * noise);
    this->m_hasPrevious = true;
    out.detected = this->m_featureCount;
    return out;
}

}  // namespace MissionTestKit
