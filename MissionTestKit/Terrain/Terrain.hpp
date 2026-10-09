// ======================================================================
// \title  Terrain.hpp
// \brief  Deterministic procedural Mars terrain generated from a seed
//
// The same algorithm is implemented in Python (terrain/terrain.py) for the
// ground tools; both must produce identical heights for the same seed.
// ======================================================================

#ifndef MissionTestKit_Terrain_HPP
#define MissionTestKit_Terrain_HPP

#include <Fw/FPrimeBasicTypes.hpp>

namespace MissionTestKit {

class Terrain {
  public:
    //! Maximum number of rocks generated from the seed
    static constexpr U32 MAX_GENERATED_ROCKS = 40;
    //! Maximum number of rocks placed by the operator
    static constexpr U32 MAX_PLACED_ROCKS = 16;
    //! Maximum number of rocks on the map
    static constexpr U32 MAX_ROCKS = MAX_GENERATED_ROCKS + MAX_PLACED_ROCKS;
    //! Rock count setting: as many rocks as the seed says (10 to 16)
    static constexpr I32 ROCKS_FROM_SEED = -1;
    //! Rocks are placed in [-ROCK_FIELD, ROCK_FIELD] on both axes [m]
    static constexpr F64 ROCK_FIELD = 90.0;
    //! Radius of the flat landing pad around the origin [m]
    static constexpr F64 PAD_RADIUS = 4.0;
    //! Distance at which the terrain is back to full relief [m]
    static constexpr F64 PAD_BLEND = 10.0;
    //! No rock closer than this to the origin [m]
    static constexpr F64 ROCK_EXCLUSION = 12.0;

    //! A dome-shaped rock sitting on the ground
    struct Rock {
        F64 x;       //!< Center X [m]
        F64 y;       //!< Center Y [m]
        F64 radius;  //!< Base radius [m]
        F64 height;  //!< Height above the surrounding ground [m]
    };

    //! Construct the terrain for a seed
    explicit Terrain(U32 seed = 1);

    //! Default share of smooth sand
    static constexpr F64 DEFAULT_SAND = 0.03;

    //! Regenerate the terrain for a new seed
    void generate(U32 seed);

    //! Share of the ground covered by smooth sand [0..1]: 0 none, 0.03 default, 1 all
    void setSand(F64 sand);

    //! Value of the sand field below which a share "sand" of the ground lies
    static F64 sandThreshold(F64 sand);

    //! Amount of smooth sand [0..1]
    F64 getSand() const;

    //! Generated rocks for the next generate(): count (ROCKS_FROM_SEED or 0..MAX_GENERATED_ROCKS) and size
    //! factor on radius and height (1 = as drawn from the seed). The first rocks are the same for every count.
    void setRocks(I32 count, F64 size);

    //! Place a rock (kept when the terrain is generated again); false if MAX_PLACED_ROCKS are placed
    bool placeRock(F64 x, F64 y, F64 radius, F64 height);

    //! Remove the placed rocks
    void clearPlacedRocks();

    //! Number of rocks placed by the operator (the last ones of getRock())
    U32 getPlacedRockCount() const;

    //! Seed of the current terrain
    U32 getSeed() const;

    //! Terrain height including rocks [m], 0 at the landing pad
    F64 height(F64 x, F64 y) const;

    //! Local slope of the terrain [deg]
    F64 slopeDeg(F64 x, F64 y) const;

    //! Surface texture for the navigation camera [0..1]: rough ground with gravel, pebbles and
    //! stones, smooth sand patches with almost no detail (featureless), dark basalt rocks.
    //! footprint: ground size of a camera pixel [m] (details smaller than 2 pixels fade out)
    F64 albedo(F64 x, F64 y, F64 footprint = 0.0) const;

    //! Visibility [0..1] of a detail of a given wavelength for a pixel footprint
    static F64 detail(F64 wavelength, F64 footprint);

    //! Amount of visual detail of the surface [0..1] (0: featureless sand)
    F64 roughness(F64 x, F64 y) const;

    //! Number of rocks
    U32 getRockCount() const;

    //! Rock by index
    const Rock& getRock(U32 index) const;

    //! Integer hash shared with the Python implementation
    static U32 hash(I32 ix, I32 iy, U32 seed);

  private:
    //! Albedo factor of a layer of grains of a given cell size (1 outside the grains)
    F64 grains(F64 x, F64 y, F64 cell, U32 salt, F64 probability, F64 footprint) const;

    //! Smooth hills without rocks
    F64 ground(F64 x, F64 y) const;

    //! Value noise in [0, 1] for one octave
    F64 valueNoise(F64 u, F64 v, U32 octave) const;

    //! Next value of the rock placement generator in [0, 1)
    F64 nextRandom();

    U32 m_seed;
    U32 m_rng;
    Rock m_rocks[MAX_ROCKS];
    U32 m_rockCount;  //!< Generated + placed rocks in m_rocks
    F64 m_sand;
    I32 m_rockSetting;
    F64 m_rockSize;
    Rock m_placed[MAX_PLACED_ROCKS];
    U32 m_placedCount;
};

}  // namespace MissionTestKit

#endif
