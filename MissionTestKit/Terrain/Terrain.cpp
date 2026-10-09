// ======================================================================
// \title  Terrain.cpp
// \brief  Deterministic procedural Mars terrain generated from a seed
// ======================================================================

#include "MissionTestKit/Terrain/Terrain.hpp"

#include <Fw/Types/Assert.hpp>
#include <algorithm>
#include <cmath>

namespace MissionTestKit {

namespace {
// Hills: amplitude [m] and wavelength [m] of each noise octave
constexpr U32 OCTAVES = 3;
constexpr F64 AMPLITUDE[OCTAVES] = {4.0, 2.0, 0.8};
constexpr F64 WAVELENGTH[OCTAVES] = {50.0, 22.0, 9.0};
constexpr U32 OCTAVE_SALT = 0x9E3779B9u;

F64 smoothstep(F64 edge0, F64 edge1, F64 x) {
    F64 t = (x - edge0) / (edge1 - edge0);
    t = (t < 0.0) ? 0.0 : ((t > 1.0) ? 1.0 : t);
    return t * t * (3.0 - 2.0 * t);
}
}  // namespace

// Out-of-class definitions (C++14) for constants that may be bound to references
constexpr U32 Terrain::MAX_GENERATED_ROCKS;
constexpr U32 Terrain::MAX_PLACED_ROCKS;
constexpr U32 Terrain::MAX_ROCKS;
constexpr I32 Terrain::ROCKS_FROM_SEED;
constexpr F64 Terrain::ROCK_FIELD;
constexpr F64 Terrain::PAD_RADIUS;
constexpr F64 Terrain::PAD_BLEND;
constexpr F64 Terrain::ROCK_EXCLUSION;

constexpr F64 Terrain::DEFAULT_SAND;

Terrain ::Terrain(U32 seed)
    : m_seed(0),
      m_rng(1),
      m_rocks(),
      m_rockCount(0),
      m_sand(DEFAULT_SAND),
      m_rockSetting(ROCKS_FROM_SEED),
      m_rockSize(1.0),
      m_placed(),
      m_placedCount(0) {
    this->generate(seed);
}

void Terrain ::setRocks(I32 count, F64 size) {
    this->m_rockSetting = (count < 0) ? ROCKS_FROM_SEED : std::min(count, static_cast<I32>(MAX_GENERATED_ROCKS));
    this->m_rockSize = std::min(std::max(size, 0.2), 3.0);
}

bool Terrain ::placeRock(F64 x, F64 y, F64 radius, F64 height) {
    if (this->m_placedCount >= MAX_PLACED_ROCKS) {
        return false;
    }
    FW_ASSERT(this->m_rockCount < MAX_ROCKS, static_cast<FwAssertArgType>(this->m_rockCount));
    const Rock rock = {x, y, radius, height};
    this->m_placed[this->m_placedCount++] = rock;
    this->m_rocks[this->m_rockCount++] = rock;
    return true;
}

void Terrain ::clearPlacedRocks() {
    // The placed rocks are the last ones of m_rocks
    FW_ASSERT(this->m_rockCount >= this->m_placedCount, static_cast<FwAssertArgType>(this->m_rockCount));
    this->m_rockCount -= this->m_placedCount;
    this->m_placedCount = 0;
}

U32 Terrain ::getPlacedRockCount() const {
    return this->m_placedCount;
}

void Terrain ::setSand(F64 sand) {
    this->m_sand = std::min(std::max(sand, 0.0), 1.0);
}

F64 Terrain ::getSand() const {
    return this->m_sand;
}

U32 Terrain ::hash(I32 ix, I32 iy, U32 seed) {
    U32 h = seed;
    h ^= static_cast<U32>(ix) * 0x8DA6B343u;
    h ^= static_cast<U32>(iy) * 0xD8163841u;
    h = (h ^ (h >> 16)) * 0x85EBCA6Bu;
    h = (h ^ (h >> 13)) * 0xC2B2AE35u;
    h ^= h >> 16;
    return h;
}

F64 Terrain ::nextRandom() {
    // xorshift32
    this->m_rng ^= this->m_rng << 13;
    this->m_rng ^= this->m_rng >> 17;
    this->m_rng ^= this->m_rng << 5;
    return static_cast<F64>(this->m_rng) / 4294967296.0;
}

void Terrain ::generate(U32 seed) {
    this->m_seed = seed;
    this->m_rng = (seed * 0x9E3779B9u) ^ 0xA5A5A5A5u;
    if (this->m_rng == 0) {
        this->m_rng = 1;
    }
    // The draw of the default count is always made, so that the rocks are the same for every count
    const U32 fromSeed = 10 + static_cast<U32>(this->nextRandom() * 7.0);
    const U32 wanted = (this->m_rockSetting < 0) ? fromSeed : static_cast<U32>(this->m_rockSetting);
    this->m_rockCount = 0;
    for (U32 i = 0; (i < wanted) && (this->m_rockCount < MAX_GENERATED_ROCKS); i++) {
        for (U32 attempt = 0; attempt < 50; attempt++) {
            const F64 x = -ROCK_FIELD + 2.0 * ROCK_FIELD * this->nextRandom();
            const F64 y = -ROCK_FIELD + 2.0 * ROCK_FIELD * this->nextRandom();
            if (std::sqrt(x * x + y * y) < ROCK_EXCLUSION) {
                continue;
            }
            Rock& rock = this->m_rocks[this->m_rockCount++];
            rock.x = x;
            rock.y = y;
            // Larger rocks never reach the landing pad (with size 1 the limit is never hit)
            const F64 padClearance = std::sqrt(x * x + y * y) - PAD_RADIUS - 1.0;
            rock.radius = std::min((1.5 + 2.0 * this->nextRandom()) * this->m_rockSize, padClearance);
            rock.height = (1.5 + 3.0 * this->nextRandom()) * this->m_rockSize;
            break;
        }
    }
    // The rocks placed by the operator stay
    for (U32 i = 0; i < this->m_placedCount; i++) {
        this->m_rocks[this->m_rockCount++] = this->m_placed[i];
    }
}

U32 Terrain ::getSeed() const {
    return this->m_seed;
}

U32 Terrain ::getRockCount() const {
    return this->m_rockCount;
}

const Terrain::Rock& Terrain ::getRock(U32 index) const {
    FW_ASSERT(index < this->m_rockCount, static_cast<FwAssertArgType>(index));
    return this->m_rocks[index];
}

F64 Terrain ::valueNoise(F64 u, F64 v, U32 octave) const {
    const F64 fu = std::floor(u);
    const F64 fv = std::floor(v);
    const I32 ix = static_cast<I32>(fu);
    const I32 iy = static_cast<I32>(fv);
    const F64 tu = u - fu;
    const F64 tv = v - fv;
    const F64 su = tu * tu * (3.0 - 2.0 * tu);
    const F64 sv = tv * tv * (3.0 - 2.0 * tv);
    const U32 salt = this->m_seed + octave * OCTAVE_SALT;
    const F64 a = static_cast<F64>(hash(ix, iy, salt)) / 4294967296.0;
    const F64 b = static_cast<F64>(hash(ix + 1, iy, salt)) / 4294967296.0;
    const F64 c = static_cast<F64>(hash(ix, iy + 1, salt)) / 4294967296.0;
    const F64 d = static_cast<F64>(hash(ix + 1, iy + 1, salt)) / 4294967296.0;
    const F64 top = a + (b - a) * su;
    const F64 bottom = c + (d - c) * su;
    return top + (bottom - top) * sv;
}

F64 Terrain ::ground(F64 x, F64 y) const {
    F64 h = 0.0;
    for (U32 octave = 0; octave < OCTAVES; octave++) {
        const F64 n = this->valueNoise(x / WAVELENGTH[octave], y / WAVELENGTH[octave], octave);
        h += AMPLITUDE[octave] * (2.0 * n - 1.0);
    }
    // Flatten smoothly towards the landing pad at the origin
    const F64 distance = std::sqrt(x * x + y * y);
    return h * smoothstep(PAD_RADIUS, PAD_BLEND, distance);
}

F64 Terrain ::height(F64 x, F64 y) const {
    F64 h = this->ground(x, y);
    for (U32 i = 0; i < this->m_rockCount; i++) {
        const Rock& rock = this->m_rocks[i];
        const F64 dx = x - rock.x;
        const F64 dy = y - rock.y;
        const F64 d = std::sqrt(dx * dx + dy * dy);
        if (d < rock.radius) {
            const F64 r = d / rock.radius;
            h += rock.height * (1.0 - r * r);
        }
    }
    return h;
}

F64 Terrain ::sandThreshold(F64 sand) {
    // Value of the sand field below which a share "sand" of the ground lies (distribution of the field
    // measured over 40 seeds, in steps of 5%; the ends are moved out so that 0 gives no sand and 1 all sand)
    static const F64 QUANTILES[21] = {-0.06,  0.1551, 0.2200, 0.2713, 0.3143, 0.3519, 0.3868,
                                      0.4210, 0.4525, 0.4833, 0.5132, 0.5426, 0.5725, 0.6034,
                                      0.6373, 0.6723, 0.7100, 0.7520, 0.7994, 0.8608, 1.06};
    const F64 u = std::min(std::max(sand, 0.0), 1.0) * 20.0;
    const U32 k = std::min(static_cast<U32>(u), 19U);
    return QUANTILES[k] + (QUANTILES[k + 1] - QUANTILES[k]) * (u - static_cast<F64>(k));
}

F64 Terrain ::roughness(F64 x, F64 y) const {
    // Large patches of rough ground and of smooth sand (about 40 m across). The amount of sand is the share
    // of the ground covered: it moves the edge of the patches (sand where the field is below the threshold)
    const F64 field = this->valueNoise(x / 40.0, y / 40.0, 7);
    const F64 edge = sandThreshold(this->m_sand) - 0.05;
    F64 rough = 0.35 + 0.65 * field;
    rough *= smoothstep(edge, edge + 0.1, field);  // cores of the sand patches have no detail at all
    // The landing pad area has been chosen for its visual features
    const F64 distance = std::sqrt(x * x + y * y);
    const F64 pad = 1.0 - smoothstep(12.0, 20.0, distance);
    return rough + (std::max(rough, 0.8) - rough) * pad;
}

F64 Terrain ::grains(F64 x, F64 y, F64 cell, U32 salt, F64 probability, F64 footprint) const {
    const F64 visible = detail(2.0 * cell, footprint);
    if ((visible <= 0.0) || (probability <= 0.0)) {
        return 1.0;
    }
    const I32 cx = static_cast<I32>(std::floor(x / cell));
    const I32 cy = static_cast<I32>(std::floor(y / cell));
    const U32 h = hash(cx, cy, this->m_seed ^ salt);
    if (static_cast<F64>(h & 0xFFFu) / 4096.0 >= probability) {
        return 1.0;
    }
    const F64 gx = (static_cast<F64>(cx) + 0.25 + 0.5 * static_cast<F64>((h >> 12) & 0xFFu) / 256.0) * cell;
    const F64 gy = (static_cast<F64>(cy) + 0.25 + 0.5 * static_cast<F64>((h >> 20) & 0xFFu) / 256.0) * cell;
    const F64 radius = cell * (0.2 + 0.2 * static_cast<F64>((h >> 28) & 0xFu) / 16.0);
    const F64 d2 = (x - gx) * (x - gx) + (y - gy) * (y - gy);
    if (d2 >= radius * radius) {
        return 1.0;
    }
    // Dark grains and light grains
    const F64 shade = ((h >> 8) & 1u) ? 0.45 : 1.45;
    return 1.0 + visible * (shade - 1.0);
}

F64 Terrain ::detail(F64 wavelength, F64 footprint) {
    // A camera pixel averages what is smaller than itself: details below 2 pixels fade out
    if (footprint <= 0.0) {
        return 1.0;
    }
    const F64 pixels = wavelength / footprint;
    return std::min(std::max((pixels - 2.0) / 2.0, 0.0), 1.0);
}

F64 Terrain ::albedo(F64 x, F64 y, F64 footprint) const {
    for (U32 i = 0; i < this->m_rockCount; i++) {
        const Rock& rock = this->m_rocks[i];
        const F64 dx = x - rock.x;
        const F64 dy = y - rock.y;
        if (dx * dx + dy * dy < rock.radius * rock.radius) {
            // Dark vesicular basalt
            return 0.32 + detail(0.15, footprint) * 0.16 * (this->valueNoise(x / 0.15, y / 0.15, 12) - 0.5) +
                   detail(0.6, footprint) * 0.08 * (this->valueNoise(x / 0.6, y / 0.6, 13) - 0.5);
        }
    }
    const F64 rough = this->roughness(x, y);
    // Gentle large-scale shading everywhere, texture (from gravel to stones) only where the ground is rough
    static const F64 WAVELENGTH[5] = {0.03, 0.12, 0.35, 1.1, 3.0};
    static const F64 AMPLITUDE[5] = {0.26, 0.18, 0.20, 0.18, 0.12};
    F64 a = 0.55 + 0.04 * (this->valueNoise(x / 6.0, y / 6.0, 10) - 0.5);
    for (U32 k = 0; k < 5; k++) {
        const F64 weight = detail(WAVELENGTH[k], footprint);
        if (weight > 0.0) {
            a += rough * weight * AMPLITUDE[k] * (this->valueNoise(x / WAVELENGTH[k], y / WAVELENGTH[k], 15 + k) - 0.5);
        }
    }
    // Grains of gravel (sharp-edged spots: what a feature tracker locks on from up close)
    a *= this->grains(x, y, 0.02, 0x2F6B1D3Bu, 0.55 * rough, footprint);
    a *= this->grains(x, y, 0.06, 0x7A31C5E9u, 0.45 * rough, footprint);
    // Pebbles: at most one per 0.5 m cell, more where the ground is rough. A pebble smaller than a pixel
    // only darkens that pixel a little.
    const I32 cx = static_cast<I32>(std::floor(x / 0.5));
    const I32 cy = static_cast<I32>(std::floor(y / 0.5));
    const U32 h = hash(cx, cy, this->m_seed ^ 0x51ED270Bu);
    if (static_cast<F64>(h & 0xFFFFu) / 65536.0 < 0.45 * rough) {
        const F64 px = (static_cast<F64>(cx) + 0.2 + 0.6 * static_cast<F64>((h >> 16) & 0xFFu) / 256.0) * 0.5;
        const F64 py = (static_cast<F64>(cy) + 0.2 + 0.6 * static_cast<F64>((h >> 24) & 0xFFu) / 256.0) * 0.5;
        const F64 pr = 0.03 + 0.09 * static_cast<F64>((h >> 8) & 0xFFu) / 256.0;
        const F64 seen = std::max(pr, 0.5 * footprint);
        const F64 coverage = std::min(1.0, (pr * pr) / (seen * seen));
        const F64 d2 = (x - px) * (x - px) + (y - py) * (y - py);
        if (d2 < seen * seen) {
            a *= 1.0 - 0.55 * coverage;
        } else if ((d2 < 2.0 * seen * seen) && (coverage >= 1.0)) {
            a *= 1.08;  // light rim (the pebble catches the light)
        }
    }
    return a;
}
F64 Terrain ::slopeDeg(F64 x, F64 y) const {
    const F64 e = 0.05;
    const F64 gx = (this->height(x + e, y) - this->height(x - e, y)) / (2.0 * e);
    const F64 gy = (this->height(x, y + e) - this->height(x, y - e)) / (2.0 * e);
    return std::atan(std::sqrt(gx * gx + gy * gy)) * 180.0 / M_PI;
}

}  // namespace MissionTestKit
