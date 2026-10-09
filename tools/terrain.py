"""terrain.py: Python twin of MissionTestKit/Terrain/Terrain.cpp

Generates the same procedural Mars terrain as the flight simulator for a given
seed. Used by the integration tests (to know where hills and rocks are) and by
the dashboard (to draw the 3D scene). Any change here must be mirrored in the
C++ implementation; test_terrain_matches_simulator verifies they agree.
"""
import math

MASK = 0xFFFFFFFF
OCTAVES = ((4.0, 50.0), (2.0, 22.0), (0.8, 9.0))  # (amplitude m, wavelength m)
OCTAVE_SALT = 0x9E3779B9
MAX_GENERATED_ROCKS = 40
MAX_PLACED_ROCKS = 16
ROCKS_FROM_SEED = -1
ROCK_FIELD = 90.0
PAD_RADIUS = 4.0
PAD_BLEND = 10.0
ROCK_EXCLUSION = 12.0
DEFAULT_SAND = 0.03
# Value of the sand field below which a share of the ground lies, in steps of 5% (same table as Terrain.cpp)
SAND_QUANTILES = [-0.06, 0.1551, 0.2200, 0.2713, 0.3143, 0.3519, 0.3868, 0.4210, 0.4525, 0.4833, 0.5132,
                  0.5426, 0.5725, 0.6034, 0.6373, 0.6723, 0.7100, 0.7520, 0.7994, 0.8608, 1.06]


def sand_threshold(sand):
    u = min(max(sand, 0.0), 1.0) * 20.0
    k = min(int(u), 19)
    return SAND_QUANTILES[k] + (SAND_QUANTILES[k + 1] - SAND_QUANTILES[k]) * (u - k)


def _hash(ix, iy, seed):
    h = seed & MASK
    h ^= ((ix & MASK) * 0x8DA6B343) & MASK
    h ^= ((iy & MASK) * 0xD8163841) & MASK
    h = ((h ^ (h >> 16)) * 0x85EBCA6B) & MASK
    h = ((h ^ (h >> 13)) * 0xC2B2AE35) & MASK
    h ^= h >> 16
    return h


def _smoothstep(edge0, edge1, x):
    t = (x - edge0) / (edge1 - edge0)
    t = 0.0 if t < 0.0 else (1.0 if t > 1.0 else t)
    return t * t * (3.0 - 2.0 * t)


class Terrain:
    """Procedural terrain: smooth hills, flat pad at the origin, dome rocks"""

    def __init__(self, seed=1, sand=DEFAULT_SAND, rocks=ROCKS_FROM_SEED, rock_size=1.0, placed=()):
        """seed: terrain seed; sand: share of the ground covered by smooth sand [0..1] (0 none, 0.03 default,
        1 all); rocks: number of generated rocks (-1: from the seed, 10 to 16); rock_size: factor on
        their radius and height; placed: rocks placed by the operator, (x, y, radius, height) each"""
        self.seed = seed & MASK
        self.sand = min(max(float(sand), 0.0), 1.0)
        rocks = ROCKS_FROM_SEED if rocks < 0 else min(int(rocks), MAX_GENERATED_ROCKS)
        rock_size = min(max(float(rock_size), 0.2), 3.0)
        self._rng = ((self.seed * 0x9E3779B9) & MASK) ^ 0xA5A5A5A5
        if self._rng == 0:
            self._rng = 1
        self.rocks = []
        # The draw of the default count is always made, so that the rocks are the same for every count
        from_seed = 10 + int(self._next_random() * 7.0)
        wanted = from_seed if rocks < 0 else rocks
        for _ in range(wanted):
            if len(self.rocks) >= MAX_GENERATED_ROCKS:
                break
            for _attempt in range(50):
                x = -ROCK_FIELD + 2.0 * ROCK_FIELD * self._next_random()
                y = -ROCK_FIELD + 2.0 * ROCK_FIELD * self._next_random()
                if math.sqrt(x * x + y * y) < ROCK_EXCLUSION:
                    continue
                # Larger rocks never reach the landing pad (with size 1 the limit is never hit)
                pad_clearance = math.sqrt(x * x + y * y) - PAD_RADIUS - 1.0
                radius = min((1.5 + 2.0 * self._next_random()) * rock_size, pad_clearance)
                height = (1.5 + 3.0 * self._next_random()) * rock_size
                self.rocks.append({"x": x, "y": y, "radius": radius, "height": height})
                break
        for x, y, radius, height in list(placed)[:MAX_PLACED_ROCKS]:
            self.rocks.append({"x": float(x), "y": float(y), "radius": float(radius), "height": float(height)})

    def _next_random(self):
        s = self._rng
        s ^= (s << 13) & MASK
        s ^= s >> 17
        s ^= (s << 5) & MASK
        self._rng = s
        return s / 4294967296.0

    def _value_noise(self, u, v, octave):
        fu = math.floor(u)
        fv = math.floor(v)
        ix, iy = int(fu), int(fv)
        tu, tv = u - fu, v - fv
        su = tu * tu * (3.0 - 2.0 * tu)
        sv = tv * tv * (3.0 - 2.0 * tv)
        salt = (self.seed + octave * OCTAVE_SALT) & MASK
        a = _hash(ix, iy, salt) / 4294967296.0
        b = _hash(ix + 1, iy, salt) / 4294967296.0
        c = _hash(ix, iy + 1, salt) / 4294967296.0
        d = _hash(ix + 1, iy + 1, salt) / 4294967296.0
        top = a + (b - a) * su
        bottom = c + (d - c) * su
        return top + (bottom - top) * sv

    def ground(self, x, y):
        """Hills without rocks [m]"""
        h = 0.0
        for octave, (amplitude, wavelength) in enumerate(OCTAVES):
            n = self._value_noise(x / wavelength, y / wavelength, octave)
            h += amplitude * (2.0 * n - 1.0)
        return h * _smoothstep(PAD_RADIUS, PAD_BLEND, math.sqrt(x * x + y * y))

    def height(self, x, y):
        """Terrain height including rocks [m]"""
        h = self.ground(x, y)
        for rock in self.rocks:
            dx, dy = x - rock["x"], y - rock["y"]
            d = math.sqrt(dx * dx + dy * dy)
            if d < rock["radius"]:
                r = d / rock["radius"]
                h += rock["height"] * (1.0 - r * r)
        return h

    def roughness(self, x, y):
        """Visual texture of the ground: 0 on smooth sand (no features for the navigation camera), up to 1"""
        field = self._value_noise(x / 40.0, y / 40.0, 7)
        edge = sand_threshold(self.sand) - 0.05
        rough = (0.35 + 0.65 * field) * _smoothstep(edge, edge + 0.1, field)
        pad = 1.0 - _smoothstep(12.0, 20.0, math.sqrt(x * x + y * y))
        return rough + (max(rough, 0.8) - rough) * pad

    def slope_deg(self, x, y):
        e = 0.05
        gx = (self.height(x + e, y) - self.height(x - e, y)) / (2.0 * e)
        gy = (self.height(x, y + e) - self.height(x, y - e)) / (2.0 * e)
        return math.degrees(math.atan(math.sqrt(gx * gx + gy * gy)))

    def grid(self, half_size=100.0, step=2.5):
        """Height map for display: list of rows from -half_size to +half_size"""
        n = int(round(2 * half_size / step)) + 1
        coords = [-half_size + i * step for i in range(n)]
        return coords, [[round(self.ground(x, y), 3) for x in coords] for y in coords]
