// ======================================================================
// \title  HeliSimTester.cpp
// \brief  cpp file for HeliSim component test harness implementation class
// ======================================================================

#include "HeliSimTester.hpp"

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <string>
#include <vector>

// Update a parameter through the PRM_SET command, as the ground would do
#define SET_PARAM(NAME, VALUE)                                   \
    do {                                                         \
        this->paramSet_##NAME(VALUE, Fw::ParamValid::VALID);     \
        this->paramSend_##NAME(TEST_INSTANCE_ID, this->m_seq++); \
    } while (0)

namespace MissionTestKit {

namespace {
constexpr F32 DEG = 3.14159265f / 180.0f;

// Reference heights computed by tools/terrain.py (Python twin of Terrain.cpp)
struct GoldenPoint {
    U32 seed;
    F64 x;
    F64 y;
    F64 height;
};
const GoldenPoint GOLDEN[] = {
    {1, 25.0, -40.0, 0.0344824435417439},    {1, -63.5, 12.25, 2.538586320571941},
    {1, 88.0, 77.0, -2.1638005380630174},    {1, 7.0, 7.0, -1.2293466009150664},
    {42, 25.0, -40.0, 2.241978910945012},    {42, -63.5, 12.25, 1.3005653923012603},
    {42, 88.0, 77.0, 1.8428026303516138},    {42, 7.0, 7.0, -4.348670030444227},
    {2026, 25.0, -40.0, 0.2293682106693654}, {2026, -63.5, 12.25, 3.5540815677472786},
    {2026, 88.0, 77.0, -1.6463778329262426}, {2026, 7.0, 7.0, 3.9621903532065486},
};

//! Index of the tallest rock of a terrain
U32 tallestRock(const Terrain& terrain) {
    U32 best = 0;
    for (U32 i = 1; i < terrain.getRockCount(); i++) {
        if (terrain.getRock(i).height > terrain.getRock(best).height) {
            best = i;
        }
    }
    return best;
}

//! Mean and standard deviation of a set of samples
void statistics(const std::vector<F32>& values, F32& mean, F32& stddev) {
    F64 sum = 0.0;
    for (F32 v : values) {
        sum += static_cast<F64>(v);
    }
    mean = static_cast<F32>(sum / static_cast<F64>(values.size()));
    F64 sq = 0.0;
    for (F32 v : values) {
        sq += static_cast<F64>((v - mean) * (v - mean));
    }
    stddev = static_cast<F32>(std::sqrt(sq / static_cast<F64>(values.size())));
}
}  // namespace

// ----------------------------------------------------------------------
// Construction and destruction
// ----------------------------------------------------------------------

HeliSimTester ::HeliSimTester()
    : HeliSimGTestBase("HeliSimTester", HeliSimTester::MAX_HISTORY_SIZE), component("HeliSim"), m_seq(1000) {
    this->initComponents();
    this->connectPorts();
    // Calm air and balanced rotors for repeatable physics; every other parameter keeps its default (TERRAIN_SEED = 1)
    this->paramSet_WIND_SPEED(0.0f, Fw::ParamValid::VALID);
    this->paramSet_TURBULENCE(0.0f, Fw::ParamValid::VALID);
    this->paramSet_YAW_IMBALANCE(0.0f, Fw::ParamValid::VALID);
    this->component.loadParameters();
}

HeliSimTester ::~HeliSimTester() {}

// ----------------------------------------------------------------------
// Helper functions
// ----------------------------------------------------------------------

MissionTestKit::HeliState HeliSimTester ::fly(F32 thrust, F32 duration, F32 torqueRoll, F32 torquePitch, F32 torqueYaw) {
    MissionTestKit::HeliState state;
    const U32 steps = static_cast<U32>(duration / STEP + 0.5f);
    for (U32 i = 0; i < steps; i++) {
        state = this->invoke_to_step(0, thrust, torqueRoll, torquePitch, torqueYaw, STEP, MissionTestKit::FswStatus());
    }
    return state;
}

MissionTestKit::HeliState HeliSimTester ::flyAttitude(F32 thrust, F32 roll, F32 pitch, F32 duration) {
    MissionTestKit::HeliState state = this->fly(thrust, STEP);
    const U32 steps = static_cast<U32>(duration / STEP + 0.5f);
    for (U32 i = 1; i < steps; i++) {
        const HeliSim::Truth truth = this->component.getTruth();
        const F32 tr = INERTIA_XY * (16.0f * (roll - truth.roll) - 7.2f * state.get_gyroX());
        const F32 tp = INERTIA_XY * (16.0f * (pitch - truth.pitch) - 7.2f * state.get_gyroY());
        const F32 ty = -0.045f * 4.0f * (truth.yaw + state.get_gyroZ());
        state = this->invoke_to_step(0, thrust, tr, tp, ty, STEP, MissionTestKit::FswStatus());
    }
    return state;
}

MissionTestKit::HeliState HeliSimTester ::climbTo(F32 altitude, F32 thrust) {
    MissionTestKit::HeliState state = this->fly(thrust, STEP);
    for (U32 i = 0; (i < 2000) && (this->component.getTruth().z < altitude); i++) {
        state = this->fly(thrust, STEP);
    }
    return state;
}

// ----------------------------------------------------------------------
// Tests: terrain
// ----------------------------------------------------------------------

void HeliSimTester ::testTerrainGoldenValues() {
    for (const GoldenPoint& point : GOLDEN) {
        const Terrain terrain(point.seed);
        EXPECT_NEAR(terrain.height(point.x, point.y), point.height, 1.0e-9)
            << "seed " << point.seed << " at (" << point.x << ", " << point.y << ")";
    }
    const Terrain terrain(1);
    ASSERT_EQ(terrain.getRockCount(), 12U);
    EXPECT_NEAR(terrain.getRock(0).x, -88.47224580589682, 1.0e-9);
    EXPECT_NEAR(terrain.getRock(0).y, -53.39381867554039, 1.0e-9);
    EXPECT_NEAR(terrain.getRock(0).radius, 3.1603776905685663, 1.0e-9);
    EXPECT_NEAR(terrain.getRock(0).height, 3.4928351738490164, 1.0e-9);
}

void HeliSimTester ::testTerrainProperties() {
    const Terrain a(7);
    const Terrain b(7);
    const Terrain c(8);
    U32 differences = 0;
    for (F64 x = -90.0; x <= 90.0; x += 15.0) {
        for (F64 y = -90.0; y <= 90.0; y += 15.0) {
            ASSERT_DOUBLE_EQ(a.height(x, y), b.height(x, y));
            ASSERT_DOUBLE_EQ(a.albedo(x, y), b.albedo(x, y));
            differences += (std::fabs(a.height(x, y) - c.height(x, y)) > 1.0e-6) ? 1 : 0;
        }
    }
    EXPECT_GT(differences, 100U) << "Different seeds should give different terrains";

    // Flat landing pad around the origin, with visual features for the camera
    for (F64 x = -4.0; x <= 4.0; x += 0.5) {
        for (F64 y = -4.0; y <= 4.0; y += 0.5) {
            if (std::sqrt(x * x + y * y) <= Terrain::PAD_RADIUS) {
                EXPECT_NEAR(a.height(x, y), 0.0, 1.0e-12) << "at (" << x << ", " << y << ")";
                EXPECT_GE(a.roughness(x, y), 0.8);
            }
        }
    }
    EXPECT_LT(a.slopeDeg(0.0, 0.0), 0.01);

    // Rocks inside the field and away from the pad
    ASSERT_GE(a.getRockCount(), 10U);
    ASSERT_LE(a.getRockCount(), Terrain::MAX_ROCKS);
    for (U32 i = 0; i < a.getRockCount(); i++) {
        const Terrain::Rock& rock = a.getRock(i);
        EXPECT_GE(std::sqrt(rock.x * rock.x + rock.y * rock.y), Terrain::ROCK_EXCLUSION);
        EXPECT_LE(std::fabs(rock.x), Terrain::ROCK_FIELD);
        EXPECT_LE(std::fabs(rock.y), Terrain::ROCK_FIELD);
    }

    // Rough ground and smooth sand both exist; details smaller than 2 pixels fade out
    const Terrain one(1);
    U32 smooth = 0;
    U32 rough = 0;
    for (F64 x = -95.0; x <= 95.0; x += 5.0) {
        for (F64 y = -95.0; y <= 95.0; y += 5.0) {
            smooth += (one.roughness(x, y) < 0.1) ? 1 : 0;
            rough += (one.roughness(x, y) > 0.6) ? 1 : 0;
        }
    }
    EXPECT_GT(smooth, 0U);
    EXPECT_GT(rough, smooth);
    EXPECT_DOUBLE_EQ(Terrain::detail(0.03, 0.0), 1.0);
    EXPECT_DOUBLE_EQ(Terrain::detail(0.03, 0.02), 0.0);
    EXPECT_DOUBLE_EQ(Terrain::detail(0.12, 0.02), 1.0);
}

void HeliSimTester ::testSeedParameter() {
    ASSERT_EVENTS_TerrainGenerated(0, 1, 12);
    this->clearHistory();

    this->paramSet_TERRAIN_SEED(42, Fw::ParamValid::VALID);
    this->paramSend_TERRAIN_SEED(TEST_INSTANCE_ID, 5);
    ASSERT_CMD_RESPONSE(0, HeliSimComponentBase::OPCODE_TERRAIN_SEED_SET, 5, Fw::CmdResponse::OK);
    // Applied by the next simulation step
    this->fly(0.0f, STEP);
    ASSERT_EVENTS_TerrainGenerated_SIZE(1);
    ASSERT_EVENTS_TerrainGenerated(0, 42, 15);
    ASSERT_EQ(last(this->tlmHistory_TerrainSeed), 42U);
    ASSERT_EQ(this->component.getTerrain().getSeed(), 42U);

    // The vehicle rests on the new terrain wherever it is moved
    this->sendCmd_SIM_SET_POSITION(TEST_INSTANCE_ID, 6, 25.0f, -40.0f);
    ASSERT_CMD_RESPONSE(1, HeliSimComponentBase::OPCODE_SIM_SET_POSITION, 6, Fw::CmdResponse::OK);
    this->fly(0.0f, STEP);
    ASSERT_NEAR(last(this->tlmHistory_Altitude), Terrain(42).height(25.0, -40.0), 1.0e-4);
    ASSERT_NEAR(last(this->tlmHistory_Agl), 0.0f, 1.0e-4);
}

void HeliSimTester ::testRocks() {
    // Number and size of the generated rocks: the first rocks stay where they are
    Terrain base(1);
    Terrain more(1);
    more.setRocks(30, 2.0);
    more.generate(1);
    ASSERT_EQ(more.getRockCount(), 30U);
    for (U32 i = 0; i < base.getRockCount(); i++) {
        EXPECT_DOUBLE_EQ(more.getRock(i).x, base.getRock(i).x);
        EXPECT_DOUBLE_EQ(more.getRock(i).height, 2.0 * base.getRock(i).height);
        // Never on the landing pad, whatever the size
        const F64 distance = std::sqrt(more.getRock(i).x * more.getRock(i).x + more.getRock(i).y * more.getRock(i).y);
        EXPECT_LE(more.getRock(i).radius, distance - Terrain::PAD_RADIUS - 1.0 + 1.0e-12);
    }
    Terrain none(1);
    none.setRocks(0, 1.0);
    none.generate(1);
    EXPECT_EQ(none.getRockCount(), 0U);

    // Placed rocks: on the terrain, kept by a new terrain, removed on command
    this->sendCmd_SIM_PLACE_ROCK(TEST_INSTANCE_ID, 1, 20.0f, 10.0f, 2.0f, 3.0f);
    ASSERT_CMD_RESPONSE(0, HeliSimComponentBase::OPCODE_SIM_PLACE_ROCK, 1, Fw::CmdResponse::OK);
    ASSERT_EVENTS_RockPlaced_SIZE(1);
    ASSERT_EQ(last(this->tlmHistory_PlacedRocks), 1U);
    const Terrain& terrain = this->component.getTerrain();
    ASSERT_EQ(terrain.getPlacedRockCount(), 1U);
    EXPECT_NEAR(terrain.height(20.0, 10.0) - Terrain(1).height(20.0, 10.0), 3.0, 1.0e-9);
    this->paramSet_TERRAIN_SEED(42, Fw::ParamValid::VALID);
    this->paramSend_TERRAIN_SEED(TEST_INSTANCE_ID, 2);
    this->fly(0.0f, STEP);
    EXPECT_EQ(terrain.getPlacedRockCount(), 1U);
    EXPECT_NEAR(terrain.height(20.0, 10.0) - Terrain(42).height(20.0, 10.0), 3.0, 1.0e-9);

    // Refused: under the vehicle, too large, outside the map
    this->clearHistory();
    this->sendCmd_SIM_PLACE_ROCK(TEST_INSTANCE_ID, 3, 0.5f, 0.0f, 2.0f, 1.0f);
    this->sendCmd_SIM_PLACE_ROCK(TEST_INSTANCE_ID, 4, 30.0f, 0.0f, 20.0f, 1.0f);
    this->sendCmd_SIM_PLACE_ROCK(TEST_INSTANCE_ID, 5, 300.0f, 0.0f, 2.0f, 1.0f);
    ASSERT_CMD_RESPONSE(0, HeliSimComponentBase::OPCODE_SIM_PLACE_ROCK, 3, Fw::CmdResponse::VALIDATION_ERROR);
    ASSERT_CMD_RESPONSE(1, HeliSimComponentBase::OPCODE_SIM_PLACE_ROCK, 4, Fw::CmdResponse::VALIDATION_ERROR);
    ASSERT_CMD_RESPONSE(2, HeliSimComponentBase::OPCODE_SIM_PLACE_ROCK, 5, Fw::CmdResponse::VALIDATION_ERROR);
    EXPECT_EQ(terrain.getPlacedRockCount(), 1U);

    this->sendCmd_SIM_CLEAR_ROCKS(TEST_INSTANCE_ID, 6);
    ASSERT_CMD_RESPONSE(3, HeliSimComponentBase::OPCODE_SIM_CLEAR_ROCKS, 6, Fw::CmdResponse::OK);
    ASSERT_EVENTS_RocksCleared(0, 1U);
    EXPECT_EQ(terrain.getPlacedRockCount(), 0U);
    EXPECT_EQ(terrain.getRockCount(), Terrain(42).getRockCount());
}

// ----------------------------------------------------------------------
// Tests: atmosphere and rotors
// ----------------------------------------------------------------------

void HeliSimTester ::testAtmosphere() {
    // Noon at Jezero: 220 K + 30 K * sin(45 deg) = 241.2 K, rho = p / (R T)
    HeliSim::Air air = this->component.air();
    ASSERT_NEAR(air.solarHour, 12.0f, 1.0e-4f);
    ASSERT_NEAR(air.temperature, 241.21f, 0.05f);
    ASSERT_NEAR(air.density, 720.0f / (HeliSim::GAS_CONSTANT_CO2 * 241.21f), 1.0e-5f);
    // About 1.3% of the air density at sea level on Earth
    ASSERT_GT(air.density, 0.012f);
    ASSERT_LT(air.density, 0.020f);

    // The clock runs with the simulation (a Mars hour is 3699 s)
    this->fly(0.0f, 10.0f);
    ASSERT_NEAR(last(this->tlmHistory_SolarTime), 12.0f + 10.0f / 3698.97f, 1.0e-4f);
    ASSERT_NEAR(last(this->tlmHistory_AirTemperature), air.temperature - 273.15f, 0.05f);

    // Hottest in the afternoon, coldest before dawn: the air is thinner when hot
    SET_PARAM(START_SOLAR_HOUR, 15.0f);
    const HeliSim::Air afternoon = this->component.air();
    SET_PARAM(START_SOLAR_HOUR, 3.0f);
    const HeliSim::Air night = this->component.air();
    ASSERT_NEAR(afternoon.temperature, 250.0f, 0.1f);
    ASSERT_NEAR(night.temperature, 190.0f, 0.1f);
    ASSERT_LT(afternoon.density, air.density);
    ASSERT_GT(night.density, air.density);
}

void HeliSimTester ::testRotorModel() {
    const HeliSim::Air air = this->component.air();
    // Rotor speed giving the hover thrust
    const F32 perOmega2 = this->component.rotorThrust(1.0f, air.density);
    const F32 hoverOmega = std::sqrt(HOVER_THRUST / perOmega2);
    const F32 hoverRpm = hoverOmega * 60.0f / (2.0f * 3.14159265f);
    ASSERT_GT(hoverRpm, 2200.0f) << "Ingenuity hovers at 2400-2600 rpm";
    ASSERT_LT(hoverRpm, 2700.0f);
    // Thin air: little thrust margin at the maximum rotor speed
    const F32 maxThrust = this->component.rotorThrust(2800.0f * 2.0f * 3.14159265f / 60.0f, air.density);
    ASSERT_GT(maxThrust / HOVER_THRUST, 1.15f);
    ASSERT_LT(maxThrust / HOVER_THRUST, 1.55f);
    // Hover power of a few hundred watts, dominated by the blade profile drag
    const F32 power = this->component.rotorPower(HOVER_THRUST, hoverOmega, air.density);
    ASSERT_GT(power, 320.0f);
    ASSERT_LT(power, 470.0f);

    // In flight the simulator spins the rotors at that speed and reports the margin
    this->climbTo(4.0f, 1.1f * HOVER_THRUST);
    this->fly(HOVER_THRUST, 2.0f);
    const F32 ge = last(this->tlmHistory_GroundEffect);
    ASSERT_NEAR(ge, 1.0f, 0.005f);
    ASSERT_NEAR(last(this->tlmHistory_Thrust), HOVER_THRUST * ge, 0.01f);
    ASSERT_NEAR(last(this->tlmHistory_RotorSpeed), hoverRpm, 2.0f);
    ASSERT_NEAR(last(this->tlmHistory_Power), power, 2.0f);
    ASSERT_NEAR(last(this->tlmHistory_MaxThrust), maxThrust, 0.01f);

    // Hot afternoon air: less margin
    SET_PARAM(START_SOLAR_HOUR, 15.0f);
    this->fly(HOVER_THRUST, STEP);
    ASSERT_LT(last(this->tlmHistory_MaxThrust), maxThrust);
    // A command above the maximum gives the maximum
    this->fly(3.0f * HOVER_THRUST, 1.0f);
    ASSERT_NEAR(last(this->tlmHistory_Thrust), last(this->tlmHistory_MaxThrust) * last(this->tlmHistory_GroundEffect),
                0.02f);
}

void HeliSimTester ::testOtherWorlds() {
    // Earth at sea level: dense air, but gravity 2.6 times stronger
    SET_PARAM(GRAVITY, 9.81f);
    SET_PARAM(GAS_CONSTANT, 287.05f);
    SET_PARAM(SURFACE_PRESSURE, 101325.0f);
    SET_PARAM(TEMP_MEAN, 288.0f);
    SET_PARAM(TEMP_AMPLITUDE, 0.0f);
    const HeliSim::Air air = this->component.air();
    ASSERT_NEAR(air.density, 1.2256f, 0.001f);
    const F32 earthWeight = MASS * 9.81f;
    // The Mars hover thrust cannot lift the vehicle on Earth, the Earth one can
    MissionTestKit::HeliState state = this->fly(1.2f * HOVER_THRUST, 2.0f);
    ASSERT_TRUE(state.get_onGround());
    state = this->fly(1.2f * earthWeight, 2.0f);
    ASSERT_FALSE(state.get_onGround());
    ASSERT_FLOAT_EQ(last(this->tlmHistory_Gravity), 9.81f);
    // In the dense air the rotors turn much slower than on Mars (about 2400 rpm)
    this->fly(earthWeight, 1.0f);
    ASSERT_LT(last(this->tlmHistory_RotorSpeed), 1200.0f);

    // The Moon: no atmosphere, the rotors spin at full speed for nothing
    SET_PARAM(GRAVITY, 1.62f);
    SET_PARAM(SURFACE_PRESSURE, 0.0f);
    this->sendCmd_SIM_RESET(TEST_INSTANCE_ID, 1);
    state = this->fly(10.0f * MASS * 1.62f, 3.0f);
    ASSERT_TRUE(state.get_onGround());
    ASSERT_EVENTS_Liftoff_SIZE(1);
    ASSERT_FLOAT_EQ(last(this->tlmHistory_Thrust), 0.0f);
    ASSERT_FLOAT_EQ(last(this->tlmHistory_AirDensity), 0.0f);
    ASSERT_NEAR(last(this->tlmHistory_RotorSpeed), 2800.0f, 1.0f);
    // Only the avionics draw power, no NaN from the rotor model
    ASSERT_FLOAT_EQ(last(this->tlmHistory_Power), 20.0f);
}

void HeliSimTester ::testMotorLag() {
    // Pure rotor response: no ground effect on the pad
    SET_PARAM(GROUND_EFFECT, 0.0f);
    const F32 command = 1.2f * HOVER_THRUST;
    // One rotor time constant after the command: speed at about 63%, thrust (speed squared) at about 40%
    this->invoke_to_step(0, command, 0.0f, 0.0f, 0.0f, 0.05f, MissionTestKit::FswStatus());
    const F32 early = last(this->tlmHistory_Thrust);
    ASSERT_GT(early, 0.3f * command);
    ASSERT_LT(early, 0.5f * command);
    // Settled after ten time constants
    this->fly(command, 0.5f);
    ASSERT_NEAR(last(this->tlmHistory_Thrust), command, 0.01f * command);
    // Spin-down is not instantaneous either
    this->invoke_to_step(0, 0.0f, 0.0f, 0.0f, 0.0f, 0.05f, MissionTestKit::FswStatus());
    ASSERT_GT(last(this->tlmHistory_Thrust), 0.05f * command);
}

void HeliSimTester ::testGroundEffect() {
    // Cheeseman-Bennett with the rotors 0.63 m above the ground: about +6% on the pad, nothing at 10 m
    ASSERT_NEAR(this->component.groundEffect(0.0f), 1.061f, 0.005f);
    ASSERT_NEAR(this->component.groundEffect(0.5f), 1.019f, 0.005f);
    ASSERT_LT(this->component.groundEffect(10.0f), 1.001f);

    // 97% of the hover thrust: it lifts off thanks to the ground effect and floats close to the ground
    MissionTestKit::HeliState state = this->fly(0.97f * HOVER_THRUST, 5.0f);
    ASSERT_FALSE(state.get_onGround());
    ASSERT_GT(last(this->tlmHistory_Agl), 0.02f);
    ASSERT_LT(last(this->tlmHistory_Agl), 1.0f);
    ASSERT_GT(last(this->tlmHistory_GroundEffect), 1.01f);

    // Without ground effect the same thrust does not lift the vehicle
    this->sendCmd_SIM_RESET(TEST_INSTANCE_ID, 1);
    SET_PARAM(GROUND_EFFECT, 0.0f);
    state = this->fly(0.97f * HOVER_THRUST, 5.0f);
    ASSERT_TRUE(state.get_onGround());
}

void HeliSimTester ::testCoaxialRotors() {
    Fw::ParamValid valid;
    const HeliSim::Air air = this->component.air();
    const F32 omega = 250.0f;
    // The lower rotor in the wake of the upper one: 15% less thrust for the lower rotor, 7.5% for the pair
    const F32 coaxial = this->component.rotorThrust(omega, air.density);
    SET_PARAM(COAXIAL_LOSS, 0.0f);
    const F32 isolated = this->component.rotorThrust(omega, air.density);
    ASSERT_NEAR(coaxial / isolated, 0.925f, 1.0e-4f);
    // ...and 16% more induced power
    const F32 withInterference = this->component.rotorPower(HOVER_THRUST, omega, air.density);
    SET_PARAM(COAXIAL_POWER_FACTOR, 1.0f);
    const F32 without = this->component.rotorPower(HOVER_THRUST, omega, air.density);
    ASSERT_GT(withInterference - without, 5.0f);
    ASSERT_LT(withInterference - without, 30.0f);
    (void)valid;

    // The imperfect torque balance of the two rotors makes the vehicle spin without a yaw command
    SET_PARAM(YAW_IMBALANCE, 0.003f);
    this->climbTo(3.0f, 1.1f * HOVER_THRUST);
    // About 0.5 rad/s^2 of yaw acceleration (0.003 x 7.4 N / 0.045 kg m^2): spinning fast after the climb
    const MissionTestKit::HeliState state = this->fly(HOVER_THRUST, 0.5f);
    ASSERT_GT(state.get_gyroZ(), 0.5f);
}

void HeliSimTester ::testFlapping() {
    // A wind towards east rises around a vehicle hovering in calm air: with the flapping moment the
    // air flowing through the rotors tilts the vehicle downwind; without it the vehicle stays level
    // (the wind changes almost at once here: the flapping is tested, not the change of the wind)
    SET_PARAM(WIND_CHANGE_TIME, 0.02f);
    SET_PARAM(FLAP_MOMENT_ARM, 0.0f);
    this->climbTo(5.0f, 1.1f * HOVER_THRUST);
    this->fly(HOVER_THRUST, 1.0f);
    SET_PARAM(WIND_SPEED, 4.0f);
    SET_PARAM(WIND_DIRECTION, 90.0f);
    this->fly(HOVER_THRUST, 0.3f);
    ASSERT_NEAR(last(this->tlmHistory_Pitch), 0.0f, 0.1f);

    SET_PARAM(WIND_SPEED, 0.0f);
    this->sendCmd_SIM_RESET(TEST_INSTANCE_ID, 1);
    SET_PARAM(FLAP_MOMENT_ARM, 0.3f);
    this->climbTo(5.0f, 1.1f * HOVER_THRUST);
    this->fly(HOVER_THRUST, 1.0f);
    SET_PARAM(WIND_SPEED, 4.0f);
    const MissionTestKit::HeliState state = this->fly(HOVER_THRUST, 0.3f);
    ASSERT_GT(last(this->tlmHistory_Pitch), 2.0f);
    ASSERT_GT(state.get_gyroY(), 0.0f);
}

void HeliSimTester ::testBatteryDrain() {
    // The rotors alone: no solar charging here (see testMartianDay)
    SET_PARAM(SOLAR_PANEL_AREA, 0.0f);
    // 90% of the hover thrust on the pad (not enough to lift off, even with the ground effect): 10 s
    F64 energy = 0.0;
    const U32 steps = static_cast<U32>(10.0f / STEP + 0.5f);
    for (U32 i = 0; i < steps; i++) {
        this->fly(0.9f * HOVER_THRUST, STEP);
        energy += static_cast<F64>(last(this->tlmHistory_Power) * STEP);
    }
    ASSERT_EVENTS_Liftoff_SIZE(0);
    const F32 used = 100.0f - last(this->tlmHistory_Battery);
    const F32 expected = static_cast<F32>(energy / (35.0 * 3600.0) * 100.0);
    ASSERT_NEAR(used, expected, 0.02f * expected);
    // About 0.25 %/s, like Ingenuity's ~90 s flights using a third of the battery
    ASSERT_GT(used, 2.0f);
    ASSERT_LT(used, 3.5f);

    // Rotors stopped: no drain (the heaters are off by day)
    this->fly(0.0f, 1.0f);
    const F32 level = last(this->tlmHistory_Battery);
    this->fly(0.0f, 10.0f);
    ASSERT_NEAR(last(this->tlmHistory_Battery), level, 1.0e-4f);
}

void HeliSimTester ::testBatteryDepleted() {
    this->sendCmd_SIM_SET_BATTERY(TEST_INSTANCE_ID, 1, 0.1f);
    ASSERT_CMD_RESPONSE(0, HeliSimComponentBase::OPCODE_SIM_SET_BATTERY, 1, Fw::CmdResponse::OK);
    MissionTestKit::HeliState state = this->fly(2.0f * HOVER_THRUST, 2.0f);
    ASSERT_FLOAT_EQ(state.get_battery(), 0.0f);
    ASSERT_EVENTS_BatteryDepleted_SIZE(1);
    // Rotors stopped
    ASSERT_LT(last(this->tlmHistory_Thrust), 0.01f);
}

// ----------------------------------------------------------------------
// Tests: vertical physics
// ----------------------------------------------------------------------

void HeliSimTester ::testRestsOnGround() {
    // Thrust below hover (ground effect included): the ground holds the vehicle, torques do nothing
    MissionTestKit::HeliState state = this->fly(0.9f * HOVER_THRUST, 5.0f, 0.1f, 0.1f, 0.1f);
    ASSERT_TRUE(state.get_onGround());
    ASSERT_FLOAT_EQ(last(this->tlmHistory_Altitude), 0.0f);
    ASSERT_FLOAT_EQ(last(this->tlmHistory_VerticalSpeed), 0.0f);
    ASSERT_FLOAT_EQ(last(this->tlmHistory_PosX), 0.0f);
    ASSERT_FLOAT_EQ(last(this->tlmHistory_Roll), 0.0f);
    ASSERT_EVENTS_Liftoff_SIZE(0);
}

void HeliSimTester ::testLiftoff() {
    MissionTestKit::HeliState state = this->fly(1.2f * HOVER_THRUST, 2.0f);
    ASSERT_FALSE(state.get_onGround());
    ASSERT_GT(last(this->tlmHistory_Altitude), 0.5f);
    ASSERT_GT(last(this->tlmHistory_VerticalSpeed), 0.0f);
    ASSERT_EVENTS_Liftoff_SIZE(1);
    // Over the flat pad the rangefinder reads the altitude (noise and 20 ms latency)
    ASSERT_TRUE(state.get_rangeValid());
    ASSERT_NEAR(state.get_range(), last(this->tlmHistory_Altitude), 0.1f);
}

void HeliSimTester ::testFreeFallCrash() {
    this->climbTo(10.0f);
    // Rotors off: the vehicle falls under Mars gravity
    MissionTestKit::HeliState state = this->fly(0.0f, 10.0f);
    ASSERT_TRUE(state.get_onGround());
    ASSERT_TRUE(state.get_crashed());
    ASSERT_EVENTS_Crash_SIZE(1);
    ASSERT_EQ(this->eventHistory_Crash->at(0).reason, CrashReason::HARD_LANDING);
    ASSERT_GT(this->eventHistory_Crash->at(0).value, 2.0f);
    ASSERT_EVENTS_Touchdown_SIZE(0);

    // A destroyed vehicle does not fly anymore
    state = this->fly(2.0f * HOVER_THRUST, 2.0f);
    ASSERT_TRUE(state.get_onGround());
    ASSERT_FLOAT_EQ(last(this->tlmHistory_Altitude), 0.0f);
}

void HeliSimTester ::testGentleTouchdown() {
    this->climbTo(2.0f, 1.1f * HOVER_THRUST);
    // Below hover: slow descent limited by the rotor inflow damping, cushioned by the ground effect
    MissionTestKit::HeliState state = this->fly(0.92f * HOVER_THRUST, 40.0f);
    ASSERT_TRUE(state.get_onGround());
    ASSERT_FALSE(state.get_crashed());
    ASSERT_EVENTS_Touchdown_SIZE(1);
    ASSERT_EVENTS_Crash_SIZE(0);
    ASSERT_LT(this->eventHistory_Touchdown->at(0).speed, 2.0f);
}

// ----------------------------------------------------------------------
// Tests: attitude and horizontal physics
// ----------------------------------------------------------------------

void HeliSimTester ::testAttitudeDynamics() {
    this->climbTo(5.0f, 1.1f * HOVER_THRUST);
    this->fly(HOVER_THRUST, 1.0f);
    ASSERT_NEAR(last(this->tlmHistory_Roll), 0.0f, 1.0e-3f);

    // Constant roll torque: angular acceleration T / I = 0.571 rad/s^2 (after the 40 ms servo lag)
    MissionTestKit::HeliState state = this->fly(HOVER_THRUST, 0.5f, 0.02f, 0.0f, 0.0f);
    const F32 roll = last(this->tlmHistory_Roll) * DEG;
    ASSERT_GT(roll, 0.5f * 0.571f * 0.40f * 0.40f);
    ASSERT_LT(roll, 0.5f * 0.571f * 0.50f * 0.50f);
    // The gyro sees the roll rate (plus its bias of a few mrad/s)
    ASSERT_NEAR(state.get_gyroX(), 0.571f * 0.46f, 0.05f);
    ASSERT_NEAR(last(this->tlmHistory_Pitch), 0.0f, 0.05f);
    // Positive roll tilts the thrust towards the right (-y): the vehicle starts moving south
    this->fly(HOVER_THRUST, 1.0f);
    ASSERT_LT(last(this->tlmHistory_PosY), -0.01f);

    // A huge torque command is limited by the control authority (0.4 N m at hover)
    this->sendCmd_SIM_RESET(TEST_INSTANCE_ID, 1);
    this->climbTo(5.0f, 1.1f * HOVER_THRUST);
    this->fly(HOVER_THRUST, 1.0f);
    state = this->fly(HOVER_THRUST, 0.1f, 0.0f, 5.0f, 0.0f);
    ASSERT_GT(state.get_gyroY(), 0.3f);
    ASSERT_LT(state.get_gyroY(), 0.4f / INERTIA_XY * 0.1f);
}

void HeliSimTester ::testHorizontalFlight() {
    // Pure translation physics: no flapping moment
    SET_PARAM(FLAP_MOMENT_ARM, 0.0f);
    // Gentle climb, then the inflow damping almost stops the vertical motion
    this->climbTo(5.0f, 1.05f * HOVER_THRUST);
    this->fly(HOVER_THRUST, 10.0f);
    // Hold 10 deg of pitch with the tilt-compensated hover thrust: a = g tan(10 deg) = 0.66 m/s^2
    const F32 pitch = 10.0f * DEG;
    MissionTestKit::HeliState state = this->flyAttitude(HOVER_THRUST / std::cos(pitch), 0.0f, pitch, 3.0f);
    const HeliSim::Truth truth = this->component.getTruth();
    ASSERT_NEAR(last(this->tlmHistory_Pitch), 10.0f, 0.5f);
    ASSERT_GT(truth.vx, 1.2f);
    ASSERT_LT(truth.vx, 2.1f);
    ASSERT_NEAR(truth.vy, 0.0f, 0.15f);
    ASSERT_NEAR(last(this->tlmHistory_GroundSpeed), truth.vx, 0.1f);
    // Vertical component of the thrust still balances the weight
    ASSERT_NEAR(last(this->tlmHistory_VerticalSpeed), 0.0f, 0.4f);
    // The rangefinder measures the slant range along the tilted body axis
    ASSERT_NEAR(state.get_range() * std::cos(truth.pitch), last(this->tlmHistory_Agl), 0.1f);
    ASSERT_GT(state.get_range(), last(this->tlmHistory_Agl));
    // The accelerometers feel the thrust along the body axis
    ASSERT_NEAR(state.get_accelZ(), HOVER_THRUST / std::cos(pitch) / MASS, 0.15f);
}

void HeliSimTester ::testWind() {
    // Pure drag physics: no flapping moment. Steady 5 m/s wind towards east, no turbulence
    SET_PARAM(FLAP_MOMENT_ARM, 0.0f);
    SET_PARAM(WIND_SPEED, 5.0f);
    SET_PARAM(WIND_DIRECTION, 90.0f);
    this->climbTo(5.0f, 1.1f * HOVER_THRUST);
    this->fly(HOVER_THRUST, 10.0f);
    const HeliSim::Truth truth = this->component.getTruth();
    ASSERT_NEAR(last(this->tlmHistory_WindSpeed), 5.0f, 1.0e-3f);
    ASSERT_NEAR(last(this->tlmHistory_WindDirection), 90.0f, 0.1f);
    // In the thin air the rotor drag slowly drags the vehicle downwind
    ASSERT_GT(truth.vx, 1.0f);
    ASSERT_LT(truth.vx, 5.0f);
    ASSERT_NEAR(truth.vy, 0.0f, 0.3f);
    ASSERT_GT(last(this->tlmHistory_PosX), 3.0f);

    // A change of the wind setting is followed gradually (WIND_CHANGE_TIME 3 s), not as a step
    SET_PARAM(WIND_SPEED, 0.0f);
    this->fly(HOVER_THRUST, 0.5f);
    ASSERT_GT(last(this->tlmHistory_WindSpeed), 4.0f);
    this->fly(HOVER_THRUST, 2.5f);
    ASSERT_NEAR(last(this->tlmHistory_WindSpeed), 5.0f * std::exp(-1.0f), 0.3f);
    this->fly(HOVER_THRUST, 15.0f);
    ASSERT_LT(last(this->tlmHistory_WindSpeed), 0.05f);

    // Turbulence alone: random gusts with the configured strength (Rayleigh mean 0.63 m/s for 0.5 m/s)
    SET_PARAM(WIND_SPEED, 0.0f);
    SET_PARAM(TURBULENCE, 0.5f);
    this->sendCmd_SIM_RESET(TEST_INSTANCE_ID, 1);
    this->clearHistory();
    this->fly(0.0f, 60.0f);
    std::vector<F32> speeds;
    for (U32 i = 0; i < this->tlmHistory_WindSpeed->size(); i++) {
        speeds.push_back(this->tlmHistory_WindSpeed->at(i).arg);
    }
    F32 mean = 0.0f;
    F32 stddev = 0.0f;
    statistics(speeds, mean, stddev);
    ASSERT_GT(mean, 0.4f);
    ASSERT_LT(mean, 0.85f);
    ASSERT_GT(stddev, 0.1f);
}

void HeliSimTester ::testWindGust() {
    this->climbTo(5.0f, 1.1f * HOVER_THRUST);
    this->fly(HOVER_THRUST, 10.0f);
    this->sendCmd_SIM_WIND_GUST(TEST_INSTANCE_ID, 2, -3.0f, 1.0f);
    ASSERT_CMD_RESPONSE(0, HeliSimComponentBase::OPCODE_SIM_WIND_GUST, 2, Fw::CmdResponse::OK);
    ASSERT_EVENTS_GustStarted(0, -3.0f, 1.0f);
    this->fly(HOVER_THRUST, 0.5f);
    ASSERT_LT(last(this->tlmHistory_VerticalSpeed), -0.5f);
    ASSERT_FLOAT_EQ(last(this->tlmHistory_Gust), -3.0f);
    // After the gust the air is calm again
    this->fly(HOVER_THRUST, 1.0f);
    ASSERT_FLOAT_EQ(last(this->tlmHistory_Gust), 0.0f);
}

// ----------------------------------------------------------------------
// Tests: terrain contact
// ----------------------------------------------------------------------

void HeliSimTester ::testObstacleCollision() {
    SET_PARAM(FLAP_MOMENT_ARM, 0.0f);
    const Terrain& terrain = this->component.getTerrain();
    const Terrain::Rock& rock = terrain.getRock(tallestRock(terrain));

    // Gentle climb from the pad: the vehicle settles about 2 m above the ground
    this->climbTo(0.3f, 1.05f * HOVER_THRUST);
    this->fly(HOVER_THRUST, 15.0f);
    // Move in front of the rock, lower than its top
    const F32 startX = static_cast<F32>(rock.x - rock.radius - 4.0);
    const F32 startY = static_cast<F32>(rock.y);
    this->sendCmd_SIM_SET_POSITION(TEST_INSTANCE_ID, 1, startX, startY);
    ASSERT_CMD_RESPONSE(1, HeliSimComponentBase::OPCODE_SIM_SET_POSITION, 1, Fw::CmdResponse::OK);
    this->fly(HOVER_THRUST, STEP);
    ASSERT_LT(static_cast<F64>(last(this->tlmHistory_Altitude)), terrain.height(rock.x, rock.y))
        << "Must fly below the rock top";

    // Tilt towards east and fly into the rock
    const F32 pitch = 15.0f * DEG;
    MissionTestKit::HeliState state = this->flyAttitude(HOVER_THRUST / std::cos(pitch), 0.0f, pitch, 10.0f);
    ASSERT_TRUE(state.get_crashed());
    ASSERT_EVENTS_Crash_SIZE(1);
    ASSERT_EQ(this->eventHistory_Crash->at(0).reason, CrashReason::OBSTACLE_COLLISION);
    ASSERT_LT(std::fabs(static_cast<F64>(last(this->tlmHistory_PosX)) - rock.x), rock.radius)
        << "Crash must happen at the rock";
}

void HeliSimTester ::testTipOver() {
    const Terrain& terrain = this->component.getTerrain();
    const Terrain::Rock& rock = terrain.getRock(tallestRock(terrain));

    // Flat ground near the pad: safe
    this->sendCmd_SIM_SET_POSITION(TEST_INSTANCE_ID, 1, 2.0f, 1.0f);
    ASSERT_CMD_RESPONSE(0, HeliSimComponentBase::OPCODE_SIM_SET_POSITION, 1, Fw::CmdResponse::OK);
    ASSERT_EVENTS_Crash_SIZE(0);

    // On the flank of a rock the slope is far beyond 15 deg
    const F32 flankX = static_cast<F32>(rock.x + 0.7 * rock.radius);
    const F32 flankY = static_cast<F32>(rock.y);
    ASSERT_GT(terrain.slopeDeg(flankX, flankY), 15.0);
    this->sendCmd_SIM_SET_POSITION(TEST_INSTANCE_ID, 2, flankX, flankY);
    ASSERT_EVENTS_Crash_SIZE(1);
    ASSERT_EQ(this->eventHistory_Crash->at(0).reason, CrashReason::TIP_OVER);
    const MissionTestKit::HeliState state = this->fly(2.0f * HOVER_THRUST, 1.0f);
    ASSERT_TRUE(state.get_crashed());
    ASSERT_TRUE(state.get_onGround());
}

// ----------------------------------------------------------------------
// Tests: sensors
// ----------------------------------------------------------------------

void HeliSimTester ::testSensorDelay() {
    // Default latency: 20 ms
    MissionTestKit::HeliState state = this->fly(0.0f, 1.0f);
    ASSERT_NEAR(last(this->tlmHistory_SimTime) - state.get_sampleTime(), 0.02, 1.0e-4);

    SET_PARAM(SENSOR_DELAY, 0.1f);
    state = this->fly(0.0f, 1.0f);
    ASSERT_NEAR(last(this->tlmHistory_SimTime) - state.get_sampleTime(), 0.1, 1.0e-4);

    // A climbing vehicle: the rangefinder reads the height of 100 ms ago
    this->climbTo(3.0f, 1.2f * HOVER_THRUST);
    state = this->fly(1.2f * HOVER_THRUST, STEP);
    const F32 now = last(this->tlmHistory_Agl);
    const F32 before = this->tlmHistory_Agl->at(static_cast<U32>(this->tlmHistory_Agl->size() - 6)).arg;
    ASSERT_NEAR(state.get_range(), before, 0.08f);
    ASSERT_LT(state.get_range(), now);
}

void HeliSimTester ::testVehicleSensors() {
    // Default vehicle: air data sensors and a sun sensor (on the ground, at noon)
    MissionTestKit::HeliState state = this->fly(0.0f, 1.0f);
    ASSERT_TRUE(state.get_airDensityValid());
    ASSERT_NEAR(state.get_airDensity(), last(this->tlmHistory_AirDensity), 0.05f * last(this->tlmHistory_AirDensity));
    ASSERT_TRUE(state.get_sunHeadingValid());
    // Ingenuity had neither
    SET_PARAM(AIR_DATA_SENSOR, 0);
    SET_PARAM(SUN_SENSOR, 0);
    state = this->fly(0.0f, 1.0f);
    ASSERT_FALSE(state.get_airDensityValid());
    ASSERT_EQ(state.get_airDensity(), 0.0f);
    ASSERT_FALSE(state.get_sunHeadingValid());
}

void HeliSimTester ::testQuadcopter() {
    // The Mars drone of config/vehicles.json: four rotors on arms, attitude by differential thrust
    SET_PARAM(ROTOR_COUNT, 4);
    SET_PARAM(MASS, 3.0f);
    SET_PARAM(INERTIA_XY, 0.5f);
    SET_PARAM(INERTIA_Z, 0.95f);
    SET_PARAM(ROTOR_RADIUS, 0.55f);
    SET_PARAM(MAX_ROTOR_RPM, 3200.0f);
    SET_PARAM(MOTOR_TIME_CONSTANT, 0.08f);
    SET_PARAM(YAW_IMBALANCE, 0.0f);
    const F32 hover = 3.0f * HeliSim::MARS_GRAVITY;
    this->climbTo(4.0f, 1.2f * hover);
    // In the air the rotors give the commanded thrust (out of ground effect), at the speed of the model
    this->fly(hover, 1.0f);
    ASSERT_NEAR(last(this->tlmHistory_Thrust), hover, 0.03f * hover);
    const F32 density = last(this->tlmHistory_AirDensity);
    const F32 area = 4.0f * 3.14159265f * 0.55f * 0.55f;
    const F32 hoverRpm = std::sqrt(hover / (0.0085f * density * area)) / 0.55f * 60.0f / (2.0f * 3.14159265f);
    ASSERT_NEAR(last(this->tlmHistory_RotorSpeed), hoverRpm, 0.03f * hoverRpm);
    // A roll torque speeds up the left rotor and slows down the right one: the vehicle rolls, the thrust stays
    const F32 roll0 = last(this->tlmHistory_Roll);
    this->fly(hover, 0.4f, 0.6f, 0.0f, 0.0f);
    ASSERT_GT(last(this->tlmHistory_Roll) - roll0, 2.0f);
    ASSERT_NEAR(last(this->tlmHistory_Thrust), hover, 0.05f * hover);
    this->fly(hover, 0.4f, -0.6f, 0.0f, 0.0f);
    // A yaw torque: one pair faster, the other slower (reaction torques)
    const F32 yaw0 = last(this->tlmHistory_Yaw);
    this->fly(hover, 1.0f, 0.0f, 0.0f, 0.1f);
    ASSERT_GT(last(this->tlmHistory_Yaw) - yaw0, 0.5f);
    // A torque beyond what the rotors can give: they saturate, no rotor beyond its speed limit
    this->fly(hover, 0.1f, 0.0f, 50.0f, 0.0f);
    ASSERT_LE(last(this->tlmHistory_RotorSpeed), 3200.0f);
}

void HeliSimTester ::testColorCamera() {
    // The flight software asks for pictures with a counter in its status: one picture each time it grows
    MissionTestKit::FswStatus status;
    this->invoke_to_step(0, 0.0f, 0.0f, 0.0f, 0.0f, STEP, status);
    ASSERT_EVENTS_PhotoTaken_SIZE(0);
    status.set_photos(1);
    this->invoke_to_step(0, 0.0f, 0.0f, 0.0f, 0.0f, STEP, status);
    this->invoke_to_step(0, 0.0f, 0.0f, 0.0f, 0.0f, STEP, status);
    ASSERT_EVENTS_PhotoTaken_SIZE(1);
    ASSERT_EQ(this->eventHistory_PhotoTaken->at(0).count, 1U);
    ASSERT_NEAR(this->eventHistory_PhotoTaken->at(0).agl, 0.0f, 0.05f);
    status.set_photos(3);
    this->invoke_to_step(0, 0.0f, 0.0f, 0.0f, 0.0f, STEP, status);
    ASSERT_EVENTS_PhotoTaken_SIZE(3);
    // The flight software started again: its counter restarts, no picture
    status.set_photos(0);
    this->invoke_to_step(0, 0.0f, 0.0f, 0.0f, 0.0f, STEP, status);
    status.set_photos(1);
    this->invoke_to_step(0, 0.0f, 0.0f, 0.0f, 0.0f, STEP, status);
    ASSERT_EVENTS_PhotoTaken_SIZE(4);
}

void HeliSimTester ::testMartianDay() {
    // Noon on the pad: the panel charges, the heaters are off
    this->fly(0.0f, 1.0f);
    const F32 noonSolar = last(this->tlmHistory_SolarPower);
    ASSERT_GT(noonSolar, 3.0f);
    ASSERT_LT(noonSolar, 12.0f);
    ASSERT_EQ(last(this->tlmHistory_HeaterPower), 0.0f);
    // A whole day from half a battery: the Sun gives more than the heaters take at night
    this->sendCmd_SIM_SET_BATTERY(TEST_INSTANCE_ID, this->m_seq++, 50.0f);
    this->sendCmd_SIM_WAIT(TEST_INSTANCE_ID, this->m_seq++, 24.0f);
    ASSERT_EVENTS_WaitDone_SIZE(1);
    const auto& day = this->eventHistory_WaitDone->at(0);
    ASSERT_NEAR(day.solarHour, 12.0f, 0.1f);
    ASSERT_GT(day.battery, 50.0f);
    ASSERT_GT(day.minTemp, -20.0f) << "The heaters kept the electronics warm";
    ASSERT_EVENTS_ElectronicsFrozen_SIZE(0);
    // Twelve hours later it is midnight: no sunlight
    this->sendCmd_SIM_WAIT(TEST_INSTANCE_ID, this->m_seq++, 12.0f);
    this->fly(0.0f, 0.1f);
    ASSERT_EQ(last(this->tlmHistory_SolarPower), 0.0f);
    // In the air no waiting
    this->climbTo(3.0f, 1.3f * HOVER_THRUST);
    this->sendCmd_SIM_WAIT(TEST_INSTANCE_ID, this->m_seq++, 1.0f);
    ASSERT_EVENTS_WaitRefused_SIZE(1);
}

void HeliSimTester ::testNightWithoutEnergy() {
    // An empty battery at dusk: no heaters at night, the electronics freeze, the vehicle is lost
    SET_PARAM(START_SOLAR_HOUR, 18.0f);
    this->sendCmd_SIM_RESET(TEST_INSTANCE_ID, this->m_seq++);
    this->fly(0.0f, 0.5f);
    this->sendCmd_SIM_SET_BATTERY(TEST_INSTANCE_ID, this->m_seq++, 0.0f);
    this->sendCmd_SIM_WAIT(TEST_INSTANCE_ID, this->m_seq++, 14.0f);
    ASSERT_EVENTS_ElectronicsFrozen_SIZE(1);
    ASSERT_EVENTS_Crash_SIZE(1);
    ASSERT_EQ(this->eventHistory_Crash->at(0).reason, CrashReason::FROZEN);
    const MissionTestKit::HeliState state = this->fly(0.0f, 0.1f);
    ASSERT_TRUE(state.get_crashed());
}

void HeliSimTester ::testSensorNoise() {
    SET_PARAM(SENSOR_DELAY, 0.0f);
    this->climbTo(5.0f, 1.1f * HOVER_THRUST);
    this->fly(HOVER_THRUST, 5.0f);
    std::vector<F32> rangeErrors;
    for (U32 i = 0; i < 500; i++) {
        const MissionTestKit::HeliState state = this->fly(HOVER_THRUST, STEP);
        rangeErrors.push_back(state.get_range() - last(this->tlmHistory_Agl));
    }
    F32 mean = 0.0f;
    F32 stddev = 0.0f;
    // Rangefinder: 2 cm, +20% per unit of dust opacity (0.5 by default)
    statistics(rangeErrors, mean, stddev);
    ASSERT_NEAR(mean, 0.0f, 0.006f);
    ASSERT_NEAR(stddev, 0.022f, 0.005f);
}

void HeliSimTester ::testImu() {
    // On the pad: the accelerometers read the gravity, the gyros read their biases
    std::vector<F32> ax, ay, az, gx;
    for (U32 i = 0; i < 100; i++) {
        const MissionTestKit::HeliState state = this->fly(0.0f, STEP);
        ax.push_back(state.get_accelX());
        ay.push_back(state.get_accelY());
        az.push_back(state.get_accelZ());
        gx.push_back(state.get_gyroX());
    }
    F32 mean = 0.0f;
    F32 stddev = 0.0f;
    statistics(az, mean, stddev);
    ASSERT_NEAR(mean, HeliSim::MARS_GRAVITY, 0.12f);
    ASSERT_NEAR(stddev, 0.02f, 0.006f);
    statistics(ax, mean, stddev);
    ASSERT_NEAR(mean, 0.0f, 0.12f);
    statistics(gx, mean, stddev);
    ASSERT_NEAR(stddev, 0.002f, 0.0006f);
    // The mean gyro reading is the bias reported by the simulator (a few tenths of deg/s at most)
    ASSERT_NEAR(mean / DEG, last(this->tlmHistory_GyroBiasX), 0.03f);
    ASSERT_LT(std::fabs(last(this->tlmHistory_GyroBiasX)), 0.7f);

    // The bias moves with the temperature: about 0.1 deg/s between 03:00 (-83 degC) and 15:00 (-23 degC)
    SET_PARAM(START_SOLAR_HOUR, 3.0f);
    this->fly(0.0f, STEP);
    const F32 cold = last(this->tlmHistory_GyroBiasX);
    const F32 coldImu = last(this->tlmHistory_ImuTemperature);
    SET_PARAM(START_SOLAR_HOUR, 15.0f);
    this->fly(0.0f, STEP);
    const F32 hot = last(this->tlmHistory_GyroBiasX);
    ASSERT_NEAR(last(this->tlmHistory_ImuTemperature) - coldImu, 60.0f, 0.5f);
    ASSERT_NEAR(hot - cold, 0.103f, 0.01f);

    // Another power on (another noise seed): other biases
    SET_PARAM(NOISE_SEED, 99);
    this->sendCmd_SIM_RESET(TEST_INSTANCE_ID, 1);
    this->fly(0.0f, STEP);
    ASSERT_GT(std::fabs(last(this->tlmHistory_GyroBiasX) - hot), 1.0e-3f);

    // In flight the accelerometers read every force but gravity: thrust minus the damping of the
    // rotor inflow while the vehicle still drifts up after the climb
    this->climbTo(4.0f, 1.1f * HOVER_THRUST);
    const MissionTestKit::HeliState state = this->fly(HOVER_THRUST, 2.0f);
    ASSERT_NEAR(state.get_accelZ(), HOVER_THRUST / MASS, 0.3f);
    ASSERT_LT(state.get_accelZ(), HOVER_THRUST / MASS + 0.1f);
}

void HeliSimTester ::testNavcamOdometry() {
    SET_PARAM(FLAP_MOMENT_ARM, 0.0f);
    // On the pad the camera already tracks the ground features
    MissionTestKit::HeliState state = this->fly(0.0f, 0.5f);
    ASSERT_TRUE(state.get_navValid());
    ASSERT_GE(state.get_navFeatures(), 6U);

    // Hover at 5 m over the pad
    this->climbTo(5.0f, 1.1f * HOVER_THRUST);
    state = this->fly(HOVER_THRUST, 3.0f);
    ASSERT_TRUE(state.get_navValid());
    const HeliSim::Truth start = this->component.getTruth();
    const F32 x0 = state.get_x();
    const F32 y0 = state.get_y();

    // Fly east for 3 s: the odometry follows the true motion within a few percent
    const F32 pitch = 8.0f * DEG;
    state = this->flyAttitude(HOVER_THRUST / std::cos(pitch), 0.0f, pitch, 3.0f);
    const HeliSim::Truth end = this->component.getTruth();
    const F32 trueMotion = end.x - start.x;
    ASSERT_GT(trueMotion, 1.0f);
    ASSERT_TRUE(state.get_navValid());
    ASSERT_NEAR(state.get_x() - x0, trueMotion, 0.15f * trueMotion + 0.1f);
    ASSERT_NEAR(state.get_y() - y0, end.y - start.y, 0.3f);
    ASSERT_NEAR(state.get_vx(), end.vx, 0.35f);
    ASSERT_NEAR(state.get_navYaw(), end.yaw, 2.0f * DEG);
    ASSERT_GT(this->component.getNavCamera().getOutput().detected, 6U);
}

void HeliSimTester ::testNavcamWithoutRangefinder() {
    SET_PARAM(FLAP_MOMENT_ARM, 0.0f);
    this->climbTo(6.0f, 1.1f * HOVER_THRUST);
    MissionTestKit::HeliState state = this->fly(HOVER_THRUST, 2.0f);
    ASSERT_TRUE(state.get_navValid());

    // Rangefinder lost: the odometry goes on, scaled by the last distance carried on by the zoom of the
    // pictures while the vehicle comes down
    this->sendCmd_SIM_SENSOR_FAULT(TEST_INSTANCE_ID, 1, SensorId::RANGEFINDER, SensorFault::DROPOUT);
    state = this->fly(0.85f * HOVER_THRUST, 3.0f);
    ASSERT_FALSE(state.get_rangeValid());
    ASSERT_TRUE(state.get_navValid());
    const HeliSim::Truth start = this->component.getTruth();
    ASSERT_LT(start.vz, -0.2f) << "The vehicle should come down";
    const F32 x0 = state.get_x();
    const F32 pitch = 8.0f * DEG;
    state = this->flyAttitude(HOVER_THRUST / std::cos(pitch), 0.0f, pitch, 3.0f);
    const HeliSim::Truth end = this->component.getTruth();
    const F32 trueMotion = end.x - start.x;
    ASSERT_GT(trueMotion, 1.0f);
    ASSERT_TRUE(state.get_navValid());
    ASSERT_NEAR(state.get_x() - x0, trueMotion, 0.25f * trueMotion + 0.1f);

    // The tracking lost (camera off): no scale any more, the odometry stays invalid without the rangefinder
    this->sendCmd_SIM_SENSOR_FAULT(TEST_INSTANCE_ID, 2, SensorId::NAVCAM, SensorFault::DROPOUT);
    this->fly(HOVER_THRUST, 0.5f);
    this->sendCmd_SIM_SENSOR_FAULT(TEST_INSTANCE_ID, 3, SensorId::NAVCAM, SensorFault::NOMINAL);
    state = this->fly(HOVER_THRUST, 1.0f);
    ASSERT_FALSE(state.get_navValid());
}

void HeliSimTester ::testFeaturelessGround() {
    // Find a flat spot of smooth sand on a map with 30% of sand
    SET_PARAM(TERRAIN_SAND, 0.3f);
    this->fly(0.0f, 0.1f);  // the new terrain is generated by the next step
    const Terrain& terrain = this->component.getTerrain();
    F32 sx = 0.0f;
    F32 sy = 0.0f;
    bool found = false;
    for (F64 x = -80.0; (x <= 80.0) && (not found); x += 2.0) {
        for (F64 y = -80.0; (y <= 80.0) && (not found); y += 2.0) {
            bool uniform = true;
            for (F64 dx = -6.0; dx <= 6.0; dx += 3.0) {
                for (F64 dy = -6.0; dy <= 6.0; dy += 3.0) {
                    uniform = uniform && (terrain.roughness(x + dx, y + dy) < 0.03);
                }
            }
            if (uniform && (terrain.slopeDeg(x, y) < 5.0)) {
                sx = static_cast<F32>(x);
                sy = static_cast<F32>(y);
                found = true;
            }
        }
    }
    ASSERT_TRUE(found) << "The map should contain some smooth sand";

    // Hovering 5 m above the sand, the camera sees almost nothing to track
    this->sendCmd_SIM_SET_POSITION(TEST_INSTANCE_ID, 1, sx, sy);
    this->climbTo(static_cast<F32>(terrain.height(sx, sy)) + 5.0f, 1.1f * HOVER_THRUST);
    const MissionTestKit::HeliState state = this->fly(HOVER_THRUST, 2.0f);
    ASSERT_FALSE(state.get_navValid());
    ASSERT_LT(state.get_navFeatures(), 6U);
    ASSERT_GT(this->eventHistory_NavcamVisibility->size(), 0U);
}

void HeliSimTester ::testSensorFaults() {
    this->climbTo(5.0f, 1.1f * HOVER_THRUST);
    this->fly(HOVER_THRUST, 1.0f);
    this->clearHistory();

    // Rangefinder dropout
    this->sendCmd_SIM_SENSOR_FAULT(TEST_INSTANCE_ID, 1, SensorId::RANGEFINDER, SensorFault::DROPOUT);
    ASSERT_CMD_RESPONSE(0, HeliSimComponentBase::OPCODE_SIM_SENSOR_FAULT, 1, Fw::CmdResponse::OK);
    ASSERT_EVENTS_SensorFaultInjected(0, SensorId::RANGEFINDER, SensorFault::DROPOUT);
    MissionTestKit::HeliState state = this->fly(HOVER_THRUST, 0.2f);
    ASSERT_FALSE(state.get_rangeValid());
    ASSERT_FALSE(last(this->tlmHistory_RangeValid));
    ASSERT_EQ(last(this->tlmHistory_RangefinderFault), SensorFault::DROPOUT);

    // Rangefinder noisy: valid but ten times noisier
    this->sendCmd_SIM_SENSOR_FAULT(TEST_INSTANCE_ID, 2, SensorId::RANGEFINDER, SensorFault::NOISY);
    std::vector<F32> errors;
    for (U32 i = 0; i < 300; i++) {
        state = this->fly(HOVER_THRUST, STEP);
        ASSERT_TRUE(state.get_rangeValid());
        errors.push_back(state.get_range() - last(this->tlmHistory_Agl));
    }
    F32 mean = 0.0f;
    F32 stddev = 0.0f;
    statistics(errors, mean, stddev);
    ASSERT_GT(stddev, 0.15f);

    // Navigation camera dropout: the last solution is repeated and flagged invalid
    this->sendCmd_SIM_SENSOR_FAULT(TEST_INSTANCE_ID, 3, SensorId::NAVCAM, SensorFault::DROPOUT);
    const MissionTestKit::HeliState first = this->fly(HOVER_THRUST, 0.2f, 0.0f, 0.01f, 0.0f);
    state = this->fly(HOVER_THRUST, 1.0f, 0.0f, 0.01f, 0.0f);
    ASSERT_FALSE(state.get_navValid());
    ASSERT_FLOAT_EQ(state.get_x(), first.get_x());
    ASSERT_EQ(last(this->tlmHistory_NavcamFault), SensorFault::DROPOUT);

    // Both back to nominal
    this->sendCmd_SIM_SENSOR_FAULT(TEST_INSTANCE_ID, 4, SensorId::RANGEFINDER, SensorFault::NOMINAL);
    this->sendCmd_SIM_SENSOR_FAULT(TEST_INSTANCE_ID, 5, SensorId::NAVCAM, SensorFault::NOMINAL);
    state = this->fly(HOVER_THRUST, 0.5f);
    ASSERT_TRUE(state.get_rangeValid());
    ASSERT_TRUE(state.get_navValid());
    ASSERT_EVENTS_SensorFaultInjected_SIZE(5);
}

void HeliSimTester ::testDustAndBrownout() {
    // On the pad with the rotors stopped the camera sees the ground
    MissionTestKit::HeliState state = this->fly(0.0f, 0.5f);
    ASSERT_TRUE(state.get_navValid());

    // Rotors spinning on the ground raise dust: brownout
    this->clearHistory();
    state = this->fly(0.9f * HOVER_THRUST, 1.0f);
    ASSERT_TRUE(state.get_onGround());
    ASSERT_FALSE(state.get_navValid());
    ASSERT_GT(this->eventHistory_NavcamVisibility->size(), 0U);
    ASSERT_FALSE(this->eventHistory_NavcamVisibility->at(0).visible);

    // Above the brownout height the ground is visible again
    this->climbTo(4.0f, 1.1f * HOVER_THRUST);
    state = this->fly(HOVER_THRUST, 1.0f);
    ASSERT_TRUE(state.get_navValid());

    // A dust storm washes out the ground features; the rangefinder still works
    SET_PARAM(DUST_OPACITY, 4.0f);
    state = this->fly(HOVER_THRUST, 1.0f);
    ASSERT_FALSE(state.get_navValid());
    ASSERT_TRUE(state.get_rangeValid());
    ASSERT_FLOAT_EQ(last(this->tlmHistory_DustOpacity), 4.0f);
    const auto& lastEvent =
        this->eventHistory_NavcamVisibility->at(static_cast<U32>(this->eventHistory_NavcamVisibility->size() - 1));
    ASSERT_FALSE(lastEvent.visible);
    ASSERT_FLOAT_EQ(lastEvent.opacity, 4.0f);
}

// ----------------------------------------------------------------------
// Tests: simulation control
// ----------------------------------------------------------------------

void HeliSimTester ::testInvalidCommands() {
    this->sendCmd_SIM_SET_BATTERY(TEST_INSTANCE_ID, 1, 150.0f);
    ASSERT_CMD_RESPONSE(0, HeliSimComponentBase::OPCODE_SIM_SET_BATTERY, 1, Fw::CmdResponse::VALIDATION_ERROR);
    this->sendCmd_SIM_SET_BATTERY(TEST_INSTANCE_ID, 2, -1.0f);
    ASSERT_CMD_RESPONSE(1, HeliSimComponentBase::OPCODE_SIM_SET_BATTERY, 2, Fw::CmdResponse::VALIDATION_ERROR);
    this->sendCmd_SIM_WIND_GUST(TEST_INSTANCE_ID, 3, 1.0f, 0.0f);
    ASSERT_CMD_RESPONSE(2, HeliSimComponentBase::OPCODE_SIM_WIND_GUST, 3, Fw::CmdResponse::VALIDATION_ERROR);
    this->sendCmd_SIM_SET_POSITION(TEST_INSTANCE_ID, 4, 150.0f, 0.0f);
    ASSERT_CMD_RESPONSE(3, HeliSimComponentBase::OPCODE_SIM_SET_POSITION, 4, Fw::CmdResponse::VALIDATION_ERROR);
    ASSERT_EVENTS_SimInvalidArgument_SIZE(4);
    // State untouched
    this->fly(0.0f, STEP);
    ASSERT_FLOAT_EQ(last(this->tlmHistory_Battery), 100.0f);
    ASSERT_FLOAT_EQ(last(this->tlmHistory_PosX), 0.0f);
}

void HeliSimTester ::testPauseResume() {
    this->climbTo(3.0f, 1.1f * HOVER_THRUST);
    const MissionTestKit::HeliState before = this->fly(HOVER_THRUST, 0.5f);
    const F64 time = last(this->tlmHistory_SimTime);
    const F32 battery = last(this->tlmHistory_Battery);

    this->sendCmd_SIM_PAUSE(TEST_INSTANCE_ID, 1);
    ASSERT_CMD_RESPONSE(0, HeliSimComponentBase::OPCODE_SIM_PAUSE, 1, Fw::CmdResponse::OK);
    ASSERT_EVENTS_SimPaused_SIZE(1);
    // Whatever is commanded, nothing moves and the same sample is returned
    const MissionTestKit::HeliState frozen = this->fly(3.0f * HOVER_THRUST, 2.0f, 0.3f, 0.3f, 0.3f);
    ASSERT_EQ(frozen.get_sampleTime(), before.get_sampleTime());
    ASSERT_FLOAT_EQ(frozen.get_range(), before.get_range());
    ASSERT_FLOAT_EQ(frozen.get_gyroX(), before.get_gyroX());
    ASSERT_EQ(last(this->tlmHistory_SimTime), time);
    ASSERT_FLOAT_EQ(last(this->tlmHistory_Battery), battery);
    ASSERT_TRUE(last(this->tlmHistory_Paused));

    this->sendCmd_SIM_RESUME(TEST_INSTANCE_ID, 2);
    ASSERT_CMD_RESPONSE(1, HeliSimComponentBase::OPCODE_SIM_RESUME, 2, Fw::CmdResponse::OK);
    ASSERT_EVENTS_SimResumed_SIZE(1);
    const MissionTestKit::HeliState after = this->fly(HOVER_THRUST, 0.5f);
    ASSERT_NEAR(after.get_sampleTime(), before.get_sampleTime() + 0.5, 1.0e-3);
    ASSERT_FALSE(last(this->tlmHistory_Paused));
    ASSERT_LT(last(this->tlmHistory_Battery), battery);
}

void HeliSimTester ::testReset() {
    this->climbTo(10.0f);
    this->fly(HOVER_THRUST, 2.0f, 0.02f, 0.02f, 0.0f);
    this->fly(0.0f, 10.0f);
    this->sendCmd_SIM_SENSOR_FAULT(TEST_INSTANCE_ID, 1, SensorId::NAVCAM, SensorFault::DROPOUT);
    this->sendCmd_SIM_PAUSE(TEST_INSTANCE_ID, 2);
    this->sendCmd_SIM_RESET(TEST_INSTANCE_ID, 3);
    ASSERT_CMD_RESPONSE(2, HeliSimComponentBase::OPCODE_SIM_RESET, 3, Fw::CmdResponse::OK);
    ASSERT_EVENTS_SimReset_SIZE(1);
    MissionTestKit::HeliState state = this->fly(0.0f, 0.3f);
    ASSERT_TRUE(state.get_onGround());
    ASSERT_FALSE(state.get_crashed());
    ASSERT_TRUE(state.get_navValid());
    ASSERT_FLOAT_EQ(state.get_battery(), 100.0f);
    ASSERT_FLOAT_EQ(last(this->tlmHistory_PosX), 0.0f);
    ASSERT_FLOAT_EQ(last(this->tlmHistory_PosY), 0.0f);
    ASSERT_FLOAT_EQ(last(this->tlmHistory_Roll), 0.0f);
    ASSERT_FALSE(last(this->tlmHistory_Paused));
    ASSERT_NEAR(last(this->tlmHistory_SimTime), 0.3, 1.0e-3);
}

// ----------------------------------------------------------------------
// Tests: flight recorder
// ----------------------------------------------------------------------

void HeliSimTester ::testFlightRecording() {
    // Idle on the pad: nothing to record, no file
    this->fly(0.0f, 2.0f);
    ASSERT_STREQ(this->component.getRecordingPath(), "");

    // Two seconds of flight, then a gust
    this->fly(1.2f * HOVER_THRUST, 2.0f);
    const std::string path = this->component.getRecordingPath();
    ASSERT_NE(path.find("/tmp/heli-ut-recordings/"), std::string::npos);
    ASSERT_NE(path.find("-seed1-"), std::string::npos);
    this->sendCmd_SIM_WIND_GUST(TEST_INSTANCE_ID, 1, -1.0f, 0.5f);
    this->fly(HOVER_THRUST, 1.0f);

    std::ifstream file(path);
    std::string line;
    ASSERT_TRUE(std::getline(file, line));
    ASSERT_EQ(line.rfind("{\"meta\":{\"version\":4,", 0), 0U) << line;
    ASSERT_NE(line.find("\"fields\":[\"t\",\"fsw\",\"x\""), std::string::npos);
    ASSERT_NE(line.find("\"eBiasZ\",\"solarPower\",\"heater\",\"elecTemp\"]"), std::string::npos);
    U32 frames = 0;
    U32 pictures = 0;
    bool liftoff = false;
    bool gust = false;
    std::string lastFrame;
    while (std::getline(file, line)) {
        if (line[0] == '[') {
            frames++;
            lastFrame = line;
        } else {
            liftoff = liftoff || (line.find("{\"event\":\"Liftoff\"") == 0);
            gust = gust || (line.find("{\"event\":\"GustStarted\"") == 0);
            pictures += (line.find("{\"navcam\":\"") == 0) ? 1 : 0;
        }
    }
    // 3 s of activity at 20 Hz, with the simulator events and a camera picture per second
    ASSERT_NEAR(frames, 60U, 2U);
    ASSERT_TRUE(liftoff);
    ASSERT_TRUE(gust);
    ASSERT_NEAR(pictures, 3U, 1U);
    // The last frame carries the current simulation time
    const F64 t = std::strtod(lastFrame.c_str() + 1, nullptr);
    ASSERT_NEAR(t, last(this->tlmHistory_SimTime), 0.051);

    // A reset closes the recording, the next flight opens a new one
    this->sendCmd_SIM_RESET(TEST_INSTANCE_ID, 2);
    ASSERT_STREQ(this->component.getRecordingPath(), "");
    this->fly(1.2f * HOVER_THRUST, 0.5f);
    ASSERT_STRNE(this->component.getRecordingPath(), path.c_str());
}

}  // namespace MissionTestKit
