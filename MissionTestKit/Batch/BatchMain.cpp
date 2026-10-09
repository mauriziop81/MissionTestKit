// ======================================================================
// \title  BatchMain.cpp
// \brief  Monte Carlo campaign runner for the Mars helicopter
//
// Runs many complete missions of the real flight software (MissionTestKit::FlightCtrl)
// against the simulated world (MissionTestKit::HeliSim), without the GDS and faster than
// real time. Each run draws its own terrain, wind, dust, time of day, sensor
// errors, mission and (optionally) faults from the campaign seed, so that any
// run can be reproduced exactly. Each run writes its flight recording (the
// same black box format replayed by the dashboard) and one line of results.
//
// Usage:
//   FlightTestKitBatch --out DIR [--runs N] [--first K] [--seed S] [--world NAME]
//                 [--faults 0|1] [--images 0|1] [--quiet]
//                 [--worlds config/worlds.json] [--campaign config/campaign.json]
//                 [--fsw NAME=VALUE]... [--sim NAME=VALUE]... [--wind-change T,SPEED,DIR]
//                 [--vehicle NAME] [--vehicles config/vehicles.json]
//
// The worlds, the vehicles and the way scenarios are drawn are read from the configuration files
// (default: the config directory of the sources). Without --vehicle the components fly with their
// default parameters (Ingenuity with air data and sun sensors).
//
// The components are connected at run time: the runner is built in the unit
// test build (FW_DIRECT_PORT_CALLS = 0), e.g. 'ninja FlightTestKitBatch' in the
// build-fprime-automatic-native-ut directory.
// ======================================================================

#include <Fw/FPrimeBasicTypes.hpp>

#if FW_DIRECT_PORT_CALLS

#include <cstdio>

int main() {
    std::fprintf(stderr, "FlightTestKitBatch needs run-time port connections: build it in the unit test build\n");
    return 1;
}

#else

#include <Fw/Cmd/CmdArgBuffer.hpp>
#include <Fw/Cmd/CmdPortAc.hpp>
#include <Fw/Cmd/CmdRegPortAc.hpp>
#include <Fw/Cmd/CmdResponsePortAc.hpp>
#include <Fw/Log/LogTextPortAc.hpp>
#include <Fw/Log/TextLogString.hpp>
#include <Fw/Prm/PrmGetPortAc.hpp>
#include <Fw/Prm/PrmSetPortAc.hpp>
#include <Fw/Time/TimePortAc.hpp>
#include <Os/Os.hpp>
#include <MissionTestKit/Ports/HeliStepPortAc.hpp>
#include <Svc/Sched/SchedPortAc.hpp>

#include "MissionTestKit/FlightCtrl/FlightCtrl.hpp"
#include "MissionTestKit/HeliSim/HeliSim.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <vector>

namespace {

constexpr F32 PI = 3.14159265358979f;
constexpr F32 RAD_TO_DEG = 180.0f / PI;
constexpr FwSizeType QUEUE_DEPTH = 20;

// ----------------------------------------------------------------------
// Reproducible random numbers
// ----------------------------------------------------------------------

class Random {
  public:
    explicit Random(U64 seed) : m_state(seed) {}
    U64 next() {
        // splitmix64
        U64 z = (this->m_state += 0x9E3779B97F4A7C15ull);
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
        return z ^ (z >> 31);
    }
    F64 uniform(F64 low, F64 high) {
        return low + (high - low) * static_cast<F64>(this->next() >> 11) / 9007199254740992.0;
    }
    bool chance(F64 probability) { return this->uniform(0.0, 1.0) < probability; }

  private:
    U64 m_state;
};

// ----------------------------------------------------------------------
// Configuration files (config/worlds.json, config/campaign.json): a small JSON reader
// (objects, arrays, numbers, strings, booleans, null) for this ground tool
// ----------------------------------------------------------------------

struct Json {
    enum Type { NUL, BOOL, NUMBER, STRING, ARRAY, OBJECT } type = NUL;
    F64 number = 0.0;
    std::string text;
    std::vector<Json> items;
    std::map<std::string, Json> members;

    bool has(const std::string& key) const { return (this->type == OBJECT) && (this->members.count(key) > 0); }
    const Json& operator[](const std::string& key) const {
        static const Json missing;
        const auto found = this->members.find(key);
        return (found == this->members.end()) ? missing : found->second;
    }
    F64 num(F64 fallback) const { return (this->type == NUMBER) ? this->number : fallback; }
    //! [min, max] range drawn uniformly
    F64 draw(class Random& rng) const;
};

class JsonReader {
  public:
    explicit JsonReader(const std::string& text) : m_text(text), m_pos(0) {}
    bool parse(Json& out) {
        const bool ok = this->value(out);
        this->space();
        return ok && (this->m_pos == this->m_text.size());
    }

  private:
    void space() {
        while ((this->m_pos < this->m_text.size()) &&
               std::isspace(static_cast<unsigned char>(this->m_text[this->m_pos]))) {
            this->m_pos++;
        }
    }
    bool literal(const char* word) {
        const size_t length = std::strlen(word);
        if (this->m_text.compare(this->m_pos, length, word) != 0) {
            return false;
        }
        this->m_pos += length;
        return true;
    }
    bool string(std::string& out) {
        if (this->m_text[this->m_pos] != '"') {
            return false;
        }
        this->m_pos++;
        while ((this->m_pos < this->m_text.size()) && (this->m_text[this->m_pos] != '"')) {
            if ((this->m_text[this->m_pos] == '\\') && (this->m_pos + 1 < this->m_text.size())) {
                this->m_pos++;
            }
            out += this->m_text[this->m_pos++];
        }
        return this->m_pos++ < this->m_text.size();
    }
    bool value(Json& out) {
        this->space();
        if (this->m_pos >= this->m_text.size()) {
            return false;
        }
        const char c = this->m_text[this->m_pos];
        if (c == '{') {
            out.type = Json::OBJECT;
            this->m_pos++;
            this->space();
            if (this->literal("}")) {
                return true;
            }
            while (true) {
                std::string key;
                this->space();
                if (not this->string(key)) {
                    return false;
                }
                this->space();
                if (not this->literal(":")) {
                    return false;
                }
                if (not this->value(out.members[key])) {
                    return false;
                }
                this->space();
                if (this->literal("}")) {
                    return true;
                }
                if (not this->literal(",")) {
                    return false;
                }
            }
        }
        if (c == '[') {
            out.type = Json::ARRAY;
            this->m_pos++;
            this->space();
            if (this->literal("]")) {
                return true;
            }
            while (true) {
                out.items.emplace_back();
                if (not this->value(out.items.back())) {
                    return false;
                }
                this->space();
                if (this->literal("]")) {
                    return true;
                }
                if (not this->literal(",")) {
                    return false;
                }
            }
        }
        if (c == '"') {
            out.type = Json::STRING;
            return this->string(out.text);
        }
        if (this->literal("true") || this->literal("false")) {
            out.type = Json::BOOL;
            out.number = (this->m_text[this->m_pos - 1] == 'e') && (this->m_text[this->m_pos - 2] == 'u') ? 1.0 : 0.0;
            return true;
        }
        if (this->literal("null")) {
            return true;
        }
        char* end = nullptr;
        out.number = std::strtod(this->m_text.c_str() + this->m_pos, &end);
        if (end == this->m_text.c_str() + this->m_pos) {
            return false;
        }
        out.type = Json::NUMBER;
        this->m_pos = static_cast<size_t>(end - this->m_text.c_str());
        return true;
    }

    const std::string& m_text;
    size_t m_pos;
};

bool loadJson(const std::string& path, Json& out) {
    std::FILE* file = std::fopen(path.c_str(), "rb");
    if (file == nullptr) {
        std::fprintf(stderr, "cannot read %s\n", path.c_str());
        return false;
    }
    std::string text;
    char chunk[4096];
    size_t n = 0;
    while ((n = std::fread(chunk, 1, sizeof(chunk), file)) > 0) {
        text.append(chunk, n);
    }
    std::fclose(file);
    if (not JsonReader(text).parse(out) || (out.type != Json::OBJECT)) {
        std::fprintf(stderr, "invalid JSON in %s\n", path.c_str());
        return false;
    }
    return true;
}

F64 Json::draw(Random& rng) const {
    if ((this->type != ARRAY) || (this->items.size() != 2)) {
        return rng.uniform(0.0, 0.0);
    }
    return rng.uniform(this->items[0].num(0.0), this->items[1].num(0.0));
}

// ----------------------------------------------------------------------
// Scenario of one run
// ----------------------------------------------------------------------

struct Scenario {
    U32 terrainSeed;
    U32 noiseSeed;
    F32 windSpeed;
    F32 windDirection;
    F32 turbulence;
    F32 dust;
    F32 solarHour;
    F32 altitude;  //!< Cruise height [m]
    F32 waypoint[2];
    std::string fault;  //!< "", "rangefinder", "navcam", "gust", "battery"
    F32 faultDelay;     //!< Seconds after the start of the cruise
    F32 gust;           //!< Gust acceleration [m/s^2]
    F32 gustDuration;   //!< [s]
    F32 batteryLevel;   //!< Battery set by the battery fault [%]
    // World (config/worlds.json): parameter name -> value
    std::map<std::string, F32> simWorld;
    std::map<std::string, F32> fswWorld;
};

//! Scenario of a run, drawn from the campaign seed (the draws keep a fixed order: same seed, same runs)
Scenario makeScenario(U64 campaignSeed,
                      U32 run,
                      const Json& world,
                      const Json& worldScale,
                      const Json& campaign,
                      bool faults) {
    const Json& sc = campaign["scenario"];
    const Json& fc = campaign["faults"];
    Random rng(campaignSeed * 1000003ull + run);
    Scenario s;
    s.terrainSeed = static_cast<U32>(1 + rng.next() % 100000);
    s.noiseSeed = static_cast<U32>(1 + rng.next() % 100000);
    s.windSpeed = static_cast<F32>(sc["windSpeed"].draw(rng));
    s.windDirection = static_cast<F32>(sc["windDirection"].draw(rng));
    s.turbulence = static_cast<F32>(sc["turbulence"].draw(rng));
    s.dust = rng.chance(sc["dustStormProbability"].num(0.0)) ? static_cast<F32>(sc["dustStorm"].draw(rng))
                                                             : static_cast<F32>(sc["dust"].draw(rng));
    s.solarHour = static_cast<F32>(sc["solarHour"].draw(rng));
    s.altitude = static_cast<F32>(sc["altitude"].draw(rng));
    const F64 distance = sc["waypointDistance"].draw(rng);
    const F64 angle = rng.uniform(0.0, 2.0 * 3.14159265358979);
    s.waypoint[0] = static_cast<F32>(distance * std::cos(angle));
    s.waypoint[1] = static_cast<F32>(distance * std::sin(angle));
    s.fault = "";
    s.faultDelay = static_cast<F32>(fc["faultDelay"].draw(rng));
    s.gust = static_cast<F32>(fc["gustAcceleration"].draw(rng));
    s.gustDuration = static_cast<F32>(fc["gustDuration"].draw(rng));
    s.batteryLevel = static_cast<F32>(fc["batteryLevel"].num(22.0));
    if (faults) {
        // Cumulative probabilities, in a fixed order
        const F64 pick = rng.uniform(0.0, 1.0);
        F64 bound = 0.0;
        for (const char* fault : {"rangefinder", "navcam", "gust", "battery"}) {
            bound += fc[fault].num(0.0);
            if (pick < bound) {
                s.fault = fault;
                break;
            }
        }
    }
    // World: its parameters, the drawn environment scaled for it
    for (const auto& p : world["sim"].members) {
        s.simWorld[p.first] = static_cast<F32>(p.second.num(0.0));
    }
    for (const auto& p : world["fsw"].members) {
        s.fswWorld[p.first] = static_cast<F32>(p.second.num(0.0));
    }
    s.windSpeed *= static_cast<F32>(worldScale["windSpeed"].num(1.0));
    s.turbulence *= static_cast<F32>(worldScale["turbulence"].num(1.0));
    s.dust *= static_cast<F32>(worldScale["dust"].num(1.0));
    return s;
}

// ----------------------------------------------------------------------
// Ground segment: connects every port the components need and plays the operator
// ----------------------------------------------------------------------

class Ground final : public Fw::PassiveComponentBase {
  public:
    static constexpr FwIndexType SIM = 0;
    static constexpr FwIndexType FSW = 1;

    Ground() : Fw::PassiveComponentBase("ground"), m_sim(nullptr), m_seq(1), m_rejected(0) {}

    void setup(MissionTestKit::HeliSim& sim, MissionTestKit::FlightCtrl& fsw) {
        this->m_sim = &sim;
        for (FwIndexType i = 0; i < 2; i++) {
            this->m_regIn[i].init();
            this->m_regIn[i].addCallComp(this, regIn);
            this->m_regIn[i].setPortNum(i);
            this->m_respIn[i].init();
            this->m_respIn[i].addCallComp(this, respIn);
            this->m_respIn[i].setPortNum(i);
            this->m_textIn[i].init();
            this->m_textIn[i].addCallComp(this, textIn);
            this->m_textIn[i].setPortNum(i);
            this->m_timeIn[i].init();
            this->m_timeIn[i].addCallComp(this, timeIn);
            this->m_timeIn[i].setPortNum(i);
            this->m_prmGetIn[i].init();
            this->m_prmGetIn[i].addCallComp(this, prmGetIn);
            this->m_prmGetIn[i].setPortNum(i);
            this->m_prmSetIn[i].init();
            this->m_prmSetIn[i].addCallComp(this, prmSetIn);
            this->m_prmSetIn[i].setPortNum(i);
            this->m_cmdOut[i].init();
        }
        this->m_stepIn.init();
        this->m_stepIn.addCallComp(this, stepIn);
        this->m_stepOut.init();
        this->m_schedOut.init();

        sim.set_cmdRegOut_OutputPort(0, &this->m_regIn[SIM]);
        sim.set_cmdResponseOut_OutputPort(0, &this->m_respIn[SIM]);
        sim.set_logTextOut_OutputPort(0, &this->m_textIn[SIM]);
        sim.set_timeCaller_OutputPort(0, &this->m_timeIn[SIM]);
        sim.set_prmGetOut_OutputPort(0, &this->m_prmGetIn[SIM]);
        sim.set_prmSetOut_OutputPort(0, &this->m_prmSetIn[SIM]);
        fsw.set_cmdRegOut_OutputPort(0, &this->m_regIn[FSW]);
        fsw.set_cmdResponseOut_OutputPort(0, &this->m_respIn[FSW]);
        fsw.set_logTextOut_OutputPort(0, &this->m_textIn[FSW]);
        fsw.set_timeCaller_OutputPort(0, &this->m_timeIn[FSW]);
        fsw.set_prmGetOut_OutputPort(0, &this->m_prmGetIn[FSW]);
        fsw.set_prmSetOut_OutputPort(0, &this->m_prmSetIn[FSW]);
        // The flight software drives the simulator through the ground segment, which watches every step
        fsw.set_stepOut_OutputPort(0, &this->m_stepIn);
        this->m_stepOut.addCallPort(sim.get_step_InputPort(0));
        this->m_cmdOut[SIM].addCallPort(sim.get_cmdIn_InputPort(0));
        this->m_cmdOut[FSW].addCallPort(fsw.get_cmdIn_InputPort(0));
        this->m_schedOut.addCallPort(fsw.get_schedIn_InputPort(0));
    }

    //! Parameter value served to a component when it loads its parameters
    void setParam(FwIndexType component, FwPrmIdType id, F32 value) { this->m_params[component][id] = value; }
    void setParamU32(FwIndexType component, FwPrmIdType id, U32 value) { this->m_paramsU32[component][id] = value; }
    void setParamU8(FwIndexType component, FwPrmIdType id, U8 value) { this->m_paramsU8[component][id] = value; }

    //! Send a command with arguments already serialized
    void command(FwIndexType component, FwOpcodeType opcode, Fw::CmdArgBuffer& args) {
        this->m_cmdOut[component].invoke(opcode, this->m_seq++, args);
    }

    //! One scheduler tick (1 s of flight)
    void tick() { this->m_schedOut.invoke(0); }

    // Observed during the run
    struct Watch {
        MissionTestKit::FswStatus status;
        MissionTestKit::HeliState measured;
        bool airborneOnce = false;
        F32 airborneTime = 0.0f;
        F32 maxTilt = 0.0f;
        F32 maxAttitudeError = 0.0f;
        F32 maxPositionError = 0.0f;
        F32 maxHeightError = 0.0f;
        F32 minCruiseAgl = 1.0e9f;
        F32 maxAgl = 0.0f;
        F32 navLostTime = 0.0f;
        F32 maxBiasError = 0.0f;
        U32 minFeatures = 1000000;
        bool cruising = false;
    } watch;
    std::vector<std::string> warnings;
    std::vector<std::string> events;

  private:
    static void regIn(Fw::PassiveComponentBase*, FwIndexType, FwOpcodeType) {}

    static void respIn(Fw::PassiveComponentBase* comp,
                       FwIndexType,
                       FwOpcodeType,
                       U32,
                       const Fw::CmdResponse& response) {
        if (response != Fw::CmdResponse::OK) {
            static_cast<Ground*>(comp)->m_rejected++;
        }
    }

    static void textIn(Fw::PassiveComponentBase* comp,
                       FwIndexType,
                       FwEventIdType,
                       Fw::Time&,
                       const Fw::LogSeverity& severity,
                       Fw::TextLogString& text) {
        Ground* ground = static_cast<Ground*>(comp);
        if ((severity == Fw::LogSeverity::WARNING_HI) || (severity == Fw::LogSeverity::WARNING_LO)) {
            ground->warnings.emplace_back(text.toChar());
        }
        if (severity != Fw::LogSeverity::ACTIVITY_LO) {
            ground->events.emplace_back(text.toChar());
        }
    }

    static void timeIn(Fw::PassiveComponentBase* comp, FwIndexType, Fw::Time& time) {
        // The flight software clock follows the simulation time (deterministic runs)
        const F64 t = static_cast<Ground*>(comp)->m_sim->getTruth().time;
        const U32 seconds = static_cast<U32>(t);
        time.set(seconds, static_cast<U32>((t - static_cast<F64>(seconds)) * 1.0e6));
    }

    static Fw::ParamValid prmGetIn(Fw::PassiveComponentBase* comp,
                                   FwIndexType portNum,
                                   FwPrmIdType id,
                                   Fw::ParamBuffer& val) {
        Ground* ground = static_cast<Ground*>(comp);
        val.resetSer();
        const auto f = ground->m_params[portNum].find(id);
        if (f != ground->m_params[portNum].end()) {
            val.serializeFrom(f->second);
            return Fw::ParamValid::VALID;
        }
        const auto u = ground->m_paramsU32[portNum].find(id);
        if (u != ground->m_paramsU32[portNum].end()) {
            val.serializeFrom(u->second);
            return Fw::ParamValid::VALID;
        }
        const auto b = ground->m_paramsU8[portNum].find(id);
        if (b != ground->m_paramsU8[portNum].end()) {
            val.serializeFrom(b->second);
            return Fw::ParamValid::VALID;
        }
        return Fw::ParamValid::INVALID;
    }

    static void prmSetIn(Fw::PassiveComponentBase*, FwIndexType, FwPrmIdType, Fw::ParamBuffer&) {}

    static MissionTestKit::HeliState stepIn(Fw::PassiveComponentBase* comp,
                                 FwIndexType,
                                 F32 thrust,
                                 F32 torqueRoll,
                                 F32 torquePitch,
                                 F32 torqueYaw,
                                 F32 dt,
                                 const MissionTestKit::FswStatus& status) {
        Ground* ground = static_cast<Ground*>(comp);
        const MissionTestKit::HeliState state = ground->m_stepOut.invoke(thrust, torqueRoll, torquePitch, torqueYaw, dt, status);
        ground->observe(status, state, dt);
        return state;
    }

    void observe(const MissionTestKit::FswStatus& status, const MissionTestKit::HeliState& state, F32 dt) {
        Watch& w = this->watch;
        w.status = status;
        w.measured = state;
        const MissionTestKit::HeliSim::Truth t = this->m_sim->getTruth();
        if (t.onGround) {
            return;
        }
        w.airborneOnce = true;
        w.airborneTime += dt;
        const F32 tilt = std::acos(std::min(std::cos(t.roll) * std::cos(t.pitch), 1.0f)) * RAD_TO_DEG;
        w.maxTilt = std::max(w.maxTilt, tilt);
        w.maxAgl = std::max(w.maxAgl, t.agl);
        if (t.agl > 1.5f) {
            // Errors of the navigation filter, once clear of the brownout zone
            const F32 attitude =
                std::max(std::fabs(status.get_roll() - t.roll), std::fabs(status.get_pitch() - t.pitch)) * RAD_TO_DEG;
            w.maxAttitudeError = std::max(w.maxAttitudeError, attitude);
            w.maxPositionError = std::max(w.maxPositionError, std::hypot(status.get_x() - t.x, status.get_y() - t.y));
            w.maxHeightError = std::max(w.maxHeightError, std::fabs(status.get_agl() - t.agl));
            if (not state.get_navValid()) {
                w.navLostTime += dt;
            }
            w.minFeatures = std::min(w.minFeatures, state.get_navFeatures());
        }
        if (status.get_mode() == MissionTestKit::FlightMode::CRUISING) {
            w.cruising = true;
            w.minCruiseAgl = std::min(w.minCruiseAgl, t.agl);
        }
    }

    MissionTestKit::HeliSim* m_sim;
    U32 m_seq;
    U32 m_rejected;
    std::map<FwPrmIdType, F32> m_params[2];
    std::map<FwPrmIdType, U32> m_paramsU32[2];
    std::map<FwPrmIdType, U8> m_paramsU8[2];
    Fw::InputCmdRegPort m_regIn[2];
    Fw::InputCmdResponsePort m_respIn[2];
    Fw::InputLogTextPort m_textIn[2];
    Fw::InputTimePort m_timeIn[2];
    Fw::InputPrmGetPort m_prmGetIn[2];
    Fw::InputPrmSetPort m_prmSetIn[2];
    Fw::OutputCmdPort m_cmdOut[2];
    MissionTestKit::InputHeliStepPort m_stepIn;
    MissionTestKit::OutputHeliStepPort m_stepOut;
    Svc::OutputSchedPort m_schedOut;
};

// ----------------------------------------------------------------------
// Command opcodes and parameter identifiers (protected in the generated bases)
// ----------------------------------------------------------------------

struct Sim : public MissionTestKit::HeliSimComponentBase {
    using HeliSimComponentBase::OPCODE_SIM_SENSOR_FAULT;
    using HeliSimComponentBase::OPCODE_SIM_SET_BATTERY;
    using HeliSimComponentBase::OPCODE_SIM_WIND_GUST;
    using HeliSimComponentBase::OPCODE_WIND_DIRECTION_SET;
    using HeliSimComponentBase::OPCODE_WIND_SPEED_SET;
    using HeliSimComponentBase::PARAMID_DAY_LENGTH;
    using HeliSimComponentBase::PARAMID_DUST_OPACITY;
    using HeliSimComponentBase::PARAMID_GAS_CONSTANT;
    using HeliSimComponentBase::PARAMID_GRAVITY;
    using HeliSimComponentBase::PARAMID_NOISE_SEED;
    using HeliSimComponentBase::PARAMID_START_SOLAR_HOUR;
    using HeliSimComponentBase::PARAMID_SURFACE_PRESSURE;
    using HeliSimComponentBase::PARAMID_TEMP_AMPLITUDE;
    using HeliSimComponentBase::PARAMID_TEMP_MEAN;
    using HeliSimComponentBase::PARAMID_TERRAIN_SEED;
    using HeliSimComponentBase::PARAMID_TURBULENCE;
    using HeliSimComponentBase::PARAMID_WIND_CHANGE_TIME;
    using HeliSimComponentBase::PARAMID_WIND_DIRECTION;
    using HeliSimComponentBase::PARAMID_WIND_SPEED;
    // The vehicle (--vehicle)
    using HeliSimComponentBase::PARAMID_AIR_DATA_SENSOR;
    using HeliSimComponentBase::PARAMID_BATTERY_CAPACITY;
    using HeliSimComponentBase::PARAMID_BODY_DRAG_AREA;
    using HeliSimComponentBase::PARAMID_COAXIAL_POWER_FACTOR;
    using HeliSimComponentBase::PARAMID_CONTROL_TORQUE_ARM;
    using HeliSimComponentBase::PARAMID_FLAP_MOMENT_ARM;
    using HeliSimComponentBase::PARAMID_INERTIA_XY;
    using HeliSimComponentBase::PARAMID_INERTIA_Z;
    using HeliSimComponentBase::PARAMID_MASS;
    using HeliSimComponentBase::PARAMID_MAX_ROTOR_RPM;
    using HeliSimComponentBase::PARAMID_MOTOR_TIME_CONSTANT;
    using HeliSimComponentBase::PARAMID_ROTOR_ARM;
    using HeliSimComponentBase::PARAMID_ROTOR_COUNT;
    using HeliSimComponentBase::PARAMID_ROTOR_DRAG_COEFF;
    using HeliSimComponentBase::PARAMID_ROTOR_HEIGHT;
    using HeliSimComponentBase::PARAMID_ROTOR_RADIUS;
    using HeliSimComponentBase::PARAMID_ROTOR_TORQUE_COEFF;
    using HeliSimComponentBase::PARAMID_SUN_SENSOR;
    using HeliSimComponentBase::PARAMID_YAW_IMBALANCE;
};

struct Fsw : public MissionTestKit::FlightCtrlComponentBase {
    using FlightCtrlComponentBase::OPCODE_GOTO_POSITION;
    using FlightCtrlComponentBase::OPCODE_RETURN_HOME;
    using FlightCtrlComponentBase::OPCODE_TAKEOFF;
    using FlightCtrlComponentBase::PARAMID_ATT_GAIN;
    using FlightCtrlComponentBase::PARAMID_BLIND_DESCENT_RATE;
    using FlightCtrlComponentBase::PARAMID_BLIND_DESCENT_SPEED;
    using FlightCtrlComponentBase::PARAMID_BLIND_LANDING_SPEED;
    using FlightCtrlComponentBase::PARAMID_FLAP_MOMENT_ARM;
    using FlightCtrlComponentBase::PARAMID_FLARE_ALTITUDE;
    using FlightCtrlComponentBase::PARAMID_GRAVITY;
    using FlightCtrlComponentBase::PARAMID_HSPEED_TOLERANCE;
    using FlightCtrlComponentBase::PARAMID_HVEL_GAIN;
    using FlightCtrlComponentBase::PARAMID_HVEL_INT_GAIN;
    using FlightCtrlComponentBase::PARAMID_MAX_INTEGRAL_SHARE;
    using FlightCtrlComponentBase::PARAMID_MAX_TILT;
    using FlightCtrlComponentBase::PARAMID_NAV_SEARCH_CLIMB;
    using FlightCtrlComponentBase::PARAMID_NAV_SEARCH_PERIOD;
    using FlightCtrlComponentBase::PARAMID_NAV_SEARCH_RADIUS;
    using FlightCtrlComponentBase::PARAMID_NAV_SEARCH_TIME;
    using FlightCtrlComponentBase::PARAMID_POS_GAIN;
    using FlightCtrlComponentBase::PARAMID_POSITION_TOLERANCE;
    using FlightCtrlComponentBase::PARAMID_RATE_GAIN;
    // The vehicle (--vehicle)
    using FlightCtrlComponentBase::PARAMID_AUTO_ADAPT;
    using FlightCtrlComponentBase::PARAMID_CONTROL_TORQUE_ARM;
    using FlightCtrlComponentBase::PARAMID_MAX_ROTOR_RPM;
    using FlightCtrlComponentBase::PARAMID_ROTOR_COUNT;
    using FlightCtrlComponentBase::PARAMID_ROTOR_DRAG_COEFF;
    using FlightCtrlComponentBase::PARAMID_ROTOR_RADIUS;
    using FlightCtrlComponentBase::PARAMID_VEHICLE_INERTIA_XY;
    using FlightCtrlComponentBase::PARAMID_VEHICLE_INERTIA_Z;
    using FlightCtrlComponentBase::PARAMID_VEHICLE_MASS;
};

//! World parameters that config/worlds.json may set, by F Prime parameter name. WIND_SPEED, TURBULENCE
//! and DUST_OPACITY are drawn for each run (config/campaign.json) and are not taken from the world.
const std::map<std::string, FwPrmIdType>& simWorldParams() {
    static const std::map<std::string, FwPrmIdType> params = {
        {"GRAVITY", Sim::PARAMID_GRAVITY},
        {"GAS_CONSTANT", Sim::PARAMID_GAS_CONSTANT},
        {"SURFACE_PRESSURE", Sim::PARAMID_SURFACE_PRESSURE},
        {"TEMP_MEAN", Sim::PARAMID_TEMP_MEAN},
        {"TEMP_AMPLITUDE", Sim::PARAMID_TEMP_AMPLITUDE},
        {"DAY_LENGTH", Sim::PARAMID_DAY_LENGTH},
        {"WIND_CHANGE_TIME", Sim::PARAMID_WIND_CHANGE_TIME},
    };
    return params;
}
const std::map<std::string, FwPrmIdType>& fswWorldParams() {
    static const std::map<std::string, FwPrmIdType> params = {
        {"GRAVITY", Fsw::PARAMID_GRAVITY},
        {"MAX_TILT", Fsw::PARAMID_MAX_TILT},
        {"ATT_GAIN", Fsw::PARAMID_ATT_GAIN},
        {"RATE_GAIN", Fsw::PARAMID_RATE_GAIN},
        {"NAV_SEARCH_TIME", Fsw::PARAMID_NAV_SEARCH_TIME},
        {"NAV_SEARCH_CLIMB", Fsw::PARAMID_NAV_SEARCH_CLIMB},
        {"BLIND_LANDING_SPEED", Fsw::PARAMID_BLIND_LANDING_SPEED},
        {"BLIND_DESCENT_RATE", Fsw::PARAMID_BLIND_DESCENT_RATE},
        {"BLIND_DESCENT_SPEED", Fsw::PARAMID_BLIND_DESCENT_SPEED},
        {"FLARE_ALTITUDE", Fsw::PARAMID_FLARE_ALTITUDE},
        {"POSITION_TOLERANCE", Fsw::PARAMID_POSITION_TOLERANCE},
        {"HSPEED_TOLERANCE", Fsw::PARAMID_HSPEED_TOLERANCE},
        {"NAV_SEARCH_RADIUS", Fsw::PARAMID_NAV_SEARCH_RADIUS},
        {"NAV_SEARCH_PERIOD", Fsw::PARAMID_NAV_SEARCH_PERIOD},
        {"MAX_INTEGRAL_SHARE", Fsw::PARAMID_MAX_INTEGRAL_SHARE},
        {"FLAP_MOMENT_ARM", Fsw::PARAMID_FLAP_MOMENT_ARM},
        {"HVEL_GAIN", Fsw::PARAMID_HVEL_GAIN},
        {"HVEL_INT_GAIN", Fsw::PARAMID_HVEL_INT_GAIN},
        {"POS_GAIN", Fsw::PARAMID_POS_GAIN},
    };
    return params;
}
//! Parameters a vehicle of config/vehicles.json may set (--vehicle): F32 and U8 ones, simulator and flight software
const std::map<std::string, FwPrmIdType>& simVehicleParams() {
    static const std::map<std::string, FwPrmIdType> params = {
        {"MASS", Sim::PARAMID_MASS},
        {"INERTIA_XY", Sim::PARAMID_INERTIA_XY},
        {"INERTIA_Z", Sim::PARAMID_INERTIA_Z},
        {"ROTOR_RADIUS", Sim::PARAMID_ROTOR_RADIUS},
        {"MAX_ROTOR_RPM", Sim::PARAMID_MAX_ROTOR_RPM},
        {"MOTOR_TIME_CONSTANT", Sim::PARAMID_MOTOR_TIME_CONSTANT},
        {"CONTROL_TORQUE_ARM", Sim::PARAMID_CONTROL_TORQUE_ARM},
        {"ROTOR_DRAG_COEFF", Sim::PARAMID_ROTOR_DRAG_COEFF},
        {"FLAP_MOMENT_ARM", Sim::PARAMID_FLAP_MOMENT_ARM},
        {"COAXIAL_POWER_FACTOR", Sim::PARAMID_COAXIAL_POWER_FACTOR},
        {"YAW_IMBALANCE", Sim::PARAMID_YAW_IMBALANCE},
        {"ROTOR_HEIGHT", Sim::PARAMID_ROTOR_HEIGHT},
        {"BODY_DRAG_AREA", Sim::PARAMID_BODY_DRAG_AREA},
        {"BATTERY_CAPACITY", Sim::PARAMID_BATTERY_CAPACITY},
        {"ROTOR_ARM", Sim::PARAMID_ROTOR_ARM},
        {"ROTOR_TORQUE_COEFF", Sim::PARAMID_ROTOR_TORQUE_COEFF},
    };
    return params;
}
const std::map<std::string, FwPrmIdType>& simVehicleParamsU8() {
    static const std::map<std::string, FwPrmIdType> params = {
        {"ROTOR_COUNT", Sim::PARAMID_ROTOR_COUNT},
        {"AIR_DATA_SENSOR", Sim::PARAMID_AIR_DATA_SENSOR},
        {"SUN_SENSOR", Sim::PARAMID_SUN_SENSOR},
    };
    return params;
}
const std::map<std::string, FwPrmIdType>& fswVehicleParams() {
    static const std::map<std::string, FwPrmIdType> params = {
        {"VEHICLE_MASS", Fsw::PARAMID_VEHICLE_MASS},           {"VEHICLE_INERTIA_XY", Fsw::PARAMID_VEHICLE_INERTIA_XY},
        {"VEHICLE_INERTIA_Z", Fsw::PARAMID_VEHICLE_INERTIA_Z}, {"ROTOR_RADIUS", Fsw::PARAMID_ROTOR_RADIUS},
        {"MAX_ROTOR_RPM", Fsw::PARAMID_MAX_ROTOR_RPM},         {"ROTOR_DRAG_COEFF", Fsw::PARAMID_ROTOR_DRAG_COEFF},
        {"FLAP_MOMENT_ARM", Fsw::PARAMID_FLAP_MOMENT_ARM},     {"CONTROL_TORQUE_ARM", Fsw::PARAMID_CONTROL_TORQUE_ARM},
    };
    return params;
}
const std::map<std::string, FwPrmIdType>& fswVehicleParamsU8() {
    static const std::map<std::string, FwPrmIdType> params = {
        {"ROTOR_COUNT", Fsw::PARAMID_ROTOR_COUNT},
        {"AUTO_ADAPT", Fsw::PARAMID_AUTO_ADAPT},
    };
    return params;
}
//! The vehicle flown in every run (--vehicle), from config/vehicles.json; empty: the defaults of the components
Json vehicleConfig;

//! Check that a vehicle can be flown and only names parameters the runner knows
bool checkVehicle(const std::string& name, const Json& vehicle) {
    if ((vehicle["available"].type == Json::BOOL) && (vehicle["available"].number == 0.0)) {
        std::fprintf(stderr, "vehicle %s: not available yet\n", name.c_str());
        return false;
    }
    bool ok = true;
    for (const auto& p : vehicle["sim"].members) {
        if ((simVehicleParams().count(p.first) == 0) && (simVehicleParamsU8().count(p.first) == 0)) {
            std::fprintf(stderr, "vehicle %s: unknown simulator parameter %s\n", name.c_str(), p.first.c_str());
            ok = false;
        }
    }
    for (const auto& p : vehicle["fsw"].members) {
        if ((fswVehicleParams().count(p.first) == 0) && (fswVehicleParamsU8().count(p.first) == 0)) {
            std::fprintf(stderr, "vehicle %s: unknown flight software parameter %s\n", name.c_str(), p.first.c_str());
            ok = false;
        }
    }
    return ok;
}

//! Environment drawn for each run: ignored when found in the world
bool drawnParam(const std::string& name) {
    return (name == "WIND_SPEED") || (name == "TURBULENCE") || (name == "DUST_OPACITY");
}

//! Check that a world only names parameters the runner knows
bool checkWorld(const std::string& name, const Json& world) {
    bool ok = world.has("sim") && world.has("fsw");
    for (const auto& p : world["sim"].members) {
        if ((simWorldParams().count(p.first) == 0) && (not drawnParam(p.first))) {
            std::fprintf(stderr, "world %s: unknown simulator parameter %s\n", name.c_str(), p.first.c_str());
            ok = false;
        }
    }
    for (const auto& p : world["fsw"].members) {
        if (fswWorldParams().count(p.first) == 0) {
            std::fprintf(stderr, "world %s: unknown flight software parameter %s\n", name.c_str(), p.first.c_str());
            ok = false;
        }
    }
    return ok;
}

// ----------------------------------------------------------------------
// One run
// ----------------------------------------------------------------------

std::string jsonEscape(const std::string& text) {
    std::string out;
    for (char c : text) {
        if ((c == '"') || (c == '\\')) {
            out += '\\';
            out += c;
        } else if (static_cast<unsigned char>(c) < 0x20) {
            out += ' ';
        } else {
            out += c;
        }
    }
    return out;
}

//! Flight software and simulator parameters set from the command line for the whole campaign
std::map<std::string, F32> fswOverrides;
std::map<std::string, F32> simOverrides;
//! Experiment: change of the wind setting during the outbound cruise (--wind-change T,SPEED,DIR)
struct WindChange {
    bool active = false;
    F32 delay = 0.0f;      //!< After the start of the outbound cruise [s]
    F32 speed = 0.0f;      //!< New WIND_SPEED [m/s]
    F32 direction = 0.0f;  //!< New WIND_DIRECTION [deg]
} windChange;

std::string runOnce(U32 run,
                    const Scenario& s,
                    const Json& mission,
                    const std::string& outDir,
                    bool images,
                    bool quiet) {
    char name[64];
    std::snprintf(name, sizeof(name), "run-%05u.jsonl", static_cast<unsigned int>(run));
    setenv(MissionTestKit::HeliSim::RECORD_DIR_ENV, outDir.c_str(), 1);
    setenv(MissionTestKit::HeliSim::RECORD_NAME_ENV, name, 1);
    (void)images;  // applied once for the whole campaign (RECORD_IMAGES_ENV)

    MissionTestKit::HeliSim sim("heliSim");
    MissionTestKit::FlightCtrl fsw("flightCtrl");
    Ground ground;
    sim.init(0);
    fsw.init(QUEUE_DEPTH, 0);
    ground.setup(sim, fsw);

    // Parameters of this run
    const FwPrmIdType sb = sim.getIdBase();
    const FwPrmIdType fb = fsw.getIdBase();
    ground.setParamU32(Ground::SIM, sb + Sim::PARAMID_TERRAIN_SEED, s.terrainSeed);
    ground.setParamU32(Ground::SIM, sb + Sim::PARAMID_NOISE_SEED, s.noiseSeed);
    ground.setParam(Ground::SIM, sb + Sim::PARAMID_WIND_SPEED, s.windSpeed);
    ground.setParam(Ground::SIM, sb + Sim::PARAMID_WIND_DIRECTION, s.windDirection);
    ground.setParam(Ground::SIM, sb + Sim::PARAMID_TURBULENCE, s.turbulence);
    ground.setParam(Ground::SIM, sb + Sim::PARAMID_DUST_OPACITY, s.dust);
    ground.setParam(Ground::SIM, sb + Sim::PARAMID_START_SOLAR_HOUR, s.solarHour);
    for (const auto& p : s.simWorld) {
        const auto id = simWorldParams().find(p.first);
        if (id != simWorldParams().end()) {
            ground.setParam(Ground::SIM, sb + id->second, p.second);
        }
    }
    for (const auto& p : s.fswWorld) {
        const auto id = fswWorldParams().find(p.first);
        if (id != fswWorldParams().end()) {
            ground.setParam(Ground::FSW, fb + id->second, p.second);
        }
    }
    // Experiments: flight software parameters from the command line (--fsw NAME=VALUE)
    for (const auto& p : fswOverrides) {
        ground.setParam(Ground::FSW, fb + fswWorldParams().at(p.first), p.second);
    }
    for (const auto& p : simOverrides) {
        ground.setParam(Ground::SIM, sb + simWorldParams().at(p.first), p.second);
    }
    // The vehicle (--vehicle): its rotors, mass, sensors and the model of it in the flight software
    for (const auto& p : vehicleConfig["sim"].members) {
        const F64 v = p.second.num(0.0);
        if (simVehicleParams().count(p.first) > 0) {
            ground.setParam(Ground::SIM, sb + simVehicleParams().at(p.first), static_cast<F32>(v));
        } else {
            ground.setParamU8(Ground::SIM, sb + simVehicleParamsU8().at(p.first), static_cast<U8>(v));
        }
    }
    for (const auto& p : vehicleConfig["fsw"].members) {
        const F64 v = p.second.num(0.0);
        if (fswVehicleParams().count(p.first) > 0) {
            ground.setParam(Ground::FSW, fb + fswVehicleParams().at(p.first), static_cast<F32>(v));
        } else {
            ground.setParamU8(Ground::FSW, fb + fswVehicleParamsU8().at(p.first), static_cast<U8>(v));
        }
    }
    sim.regCommands();
    fsw.regCommands();
    sim.loadParameters();
    fsw.loadParameters();

    // Mission: calibrate on the pad, take off, fly to the waypoint, come back and land at home
    enum Phase { PAD, CLIMB, OUTBOUND, INBOUND, DONE } phase = PAD;
    const U32 maxTicks = static_cast<U32>(mission["maxTicks"].num(300.0));
    const U32 takeoffTick = static_cast<U32>(mission["takeoffTick"].num(5.0));
    U32 tick = 0;
    U32 settled = 0;
    F32 cruiseStart = -1.0f;
    bool faultSent = false;
    bool windChanged = false;
    bool sawCruise = false;
    for (tick = 0; tick < maxTicks; tick++) {
        const MissionTestKit::FlightMode::T mode = ground.watch.status.get_mode();
        const MissionTestKit::HeliSim::Truth truth = sim.getTruth();
        Fw::CmdArgBuffer args;
        if ((phase == PAD) && (tick == takeoffTick)) {
            args.serializeFrom(s.altitude);
            ground.command(Ground::FSW, fsw.getIdBase() + Fsw::OPCODE_TAKEOFF, args);
            phase = CLIMB;
        } else if ((phase == CLIMB) && (mode == MissionTestKit::FlightMode::HOVERING)) {
            args.serializeFrom(s.waypoint[0]);
            args.serializeFrom(s.waypoint[1]);
            ground.command(Ground::FSW, fsw.getIdBase() + Fsw::OPCODE_GOTO_POSITION, args);
            phase = OUTBOUND;
            cruiseStart = static_cast<F32>(truth.time);
        } else if (phase == OUTBOUND) {
            sawCruise = sawCruise || (mode == MissionTestKit::FlightMode::CRUISING);
            if (sawCruise && (mode == MissionTestKit::FlightMode::HOVERING)) {
                ground.command(Ground::FSW, fsw.getIdBase() + Fsw::OPCODE_RETURN_HOME, args);
                phase = INBOUND;
            }
        }
        // Fault injection during the outbound cruise
        if ((not faultSent) && (not s.fault.empty()) && (cruiseStart >= 0.0f) &&
            (static_cast<F32>(truth.time) > cruiseStart + s.faultDelay)) {
            faultSent = true;
            Fw::CmdArgBuffer fault;
            if (s.fault == "rangefinder" || s.fault == "navcam") {
                fault.serializeFrom(
                    MissionTestKit::SensorId((s.fault == "rangefinder") ? MissionTestKit::SensorId::RANGEFINDER : MissionTestKit::SensorId::NAVCAM));
                fault.serializeFrom(MissionTestKit::SensorFault(MissionTestKit::SensorFault::DROPOUT));
                ground.command(Ground::SIM, sim.getIdBase() + Sim::OPCODE_SIM_SENSOR_FAULT, fault);
            } else if (s.fault == "gust") {
                fault.serializeFrom(s.gust);
                fault.serializeFrom(s.gustDuration);
                ground.command(Ground::SIM, sim.getIdBase() + Sim::OPCODE_SIM_WIND_GUST, fault);
            } else if (s.fault == "battery") {
                fault.serializeFrom(s.batteryLevel);
                ground.command(Ground::SIM, sim.getIdBase() + Sim::OPCODE_SIM_SET_BATTERY, fault);
            }
        }
        // Experiment: the wind setting changes during the outbound cruise
        if (windChange.active && (not windChanged) && (cruiseStart >= 0.0f) &&
            (static_cast<F32>(truth.time) > cruiseStart + windChange.delay)) {
            windChanged = true;
            Fw::CmdArgBuffer speed;
            speed.serializeFrom(windChange.speed);
            ground.command(Ground::SIM, sim.getIdBase() + Sim::OPCODE_WIND_SPEED_SET, speed);
            Fw::CmdArgBuffer direction;
            direction.serializeFrom(windChange.direction);
            ground.command(Ground::SIM, sim.getIdBase() + Sim::OPCODE_WIND_DIRECTION_SET, direction);
        }
        ground.tick();
        // End of the mission: crash, or back on the ground after a flight, or takeoff given up
        const MissionTestKit::HeliSim::Truth after = sim.getTruth();
        const MissionTestKit::FlightMode::T now = ground.watch.status.get_mode();
        const bool ended =
            after.crashed || (ground.watch.airborneOnce && after.onGround && (now == MissionTestKit::FlightMode::LANDED)) ||
            ((phase != PAD) && (not ground.watch.airborneOnce) && (now == MissionTestKit::FlightMode::LANDED) && (tick > 8));
        settled = ended ? settled + 1 : 0;
        if (settled >= 2) {
            phase = DONE;
            break;
        }
    }
    sim.closeRecording();
    fsw.deinit();

    // Outcome
    const MissionTestKit::HeliSim::Truth end = sim.getTruth();
    const Ground::Watch& w = ground.watch;
    bool emergency = false;
    std::string reason;
    for (const std::string& text : ground.warnings) {
        if ((text.find("EMERGENCY") != std::string::npos) || (text.find("aborted") != std::string::npos) ||
            (text.find("CRASH") != std::string::npos) || (text.find("refused") != std::string::npos)) {
            emergency = emergency || (text.find("EMERGENCY") != std::string::npos);
            if (reason.empty()) {
                reason = text;
            }
        }
    }
    const F32 landingError = std::hypot(end.x, end.y);
    const char* outcome = end.crashed                                                            ? "CRASH"
                          : (not w.airborneOnce)                                                 ? "NO_TAKEOFF"
                          : (not end.onGround)                                                   ? "TIMEOUT"
                          : emergency                                                            ? "EMERGENCY_LANDING"
                          : (landingError > static_cast<F32>(mission["homeTolerance"].num(2.0))) ? "LANDED_OFF_TARGET"
                                                                                                 : "SUCCESS";

    char line[4096];
    std::snprintf(
        line, sizeof(line),
        "{\"run\":%u,\"recording\":\"%s\",\"outcome\":\"%s\",\"reason\":\"%s\","
        "\"scenario\":{\"terrainSeed\":%u,\"noiseSeed\":%u,\"windSpeed\":%.2f,\"windDirection\":%.0f,\"turbulence\":%."
        "2f,"
        "\"dust\":%.2f,\"solarHour\":%.2f,\"altitude\":%.2f,\"waypoint\":[%.2f,%.2f],\"fault\":\"%s\",\"faultDelay\":%."
        "1f,"
        "\"gust\":%.2f,\"gravity\":%.3f},"
        "\"metrics\":{\"flightTime\":%.1f,\"maxAgl\":%.2f,\"minCruiseAgl\":%.2f,\"maxTilt\":%.2f,"
        "\"maxAttitudeError\":%.3f,\"maxPositionError\":%.3f,\"maxHeightError\":%.3f,\"navLostTime\":%.1f,"
        "\"minFeatures\":%u,\"landingError\":%.2f,\"battery\":%.1f,\"simTime\":%.1f}}",
        static_cast<unsigned int>(run), name, outcome, jsonEscape(reason).c_str(),
        static_cast<unsigned int>(s.terrainSeed), static_cast<unsigned int>(s.noiseSeed), static_cast<F64>(s.windSpeed),
        static_cast<F64>(s.windDirection), static_cast<F64>(s.turbulence), static_cast<F64>(s.dust),
        static_cast<F64>(s.solarHour), static_cast<F64>(s.altitude), static_cast<F64>(s.waypoint[0]),
        static_cast<F64>(s.waypoint[1]), s.fault.c_str(), static_cast<F64>(s.faultDelay), static_cast<F64>(s.gust),
        static_cast<F64>(s.simWorld.count("GRAVITY") ? s.simWorld.at("GRAVITY") : 0.0f),
        static_cast<F64>(w.airborneTime), static_cast<F64>(w.maxAgl),
        static_cast<F64>((w.minCruiseAgl > 1.0e8f) ? 0.0f : w.minCruiseAgl), static_cast<F64>(w.maxTilt),
        static_cast<F64>(w.maxAttitudeError), static_cast<F64>(w.maxPositionError), static_cast<F64>(w.maxHeightError),
        static_cast<F64>(w.navLostTime), static_cast<unsigned int>((w.minFeatures > 100000) ? 0 : w.minFeatures),
        static_cast<F64>(landingError), static_cast<F64>(end.battery), end.time);
    if (not quiet) {
        std::printf("RUN %u %s %s\n", static_cast<unsigned int>(run), outcome, reason.c_str());
        std::fflush(stdout);
    }
    return line;
}

//! Camera against the dust: for each height, local time and ground texture, the largest dust opacity at which the
//! visual odometry still has a valid solution (camera moving at 1 m/s, 2 s of pictures)
int dustProbe(F32 threshold) {
    MissionTestKit::Terrain terrain(1);
    // Spots of the default terrain with rough, medium and poor texture
    const F32 spots[][2] = {{0.0f, 0.0f}, {30.0f, -20.0f}, {-45.0f, 35.0f}, {60.0f, 60.0f}, {-70.0f, -60.0f}};
    const F32 heights[] = {3.0f, 5.0f, 8.0f, 12.0f};
    const F32 hours[] = {9.0f, 12.0f, 16.0f};
    for (const auto& spot : spots) {
        for (F32 hour : hours) {
            std::printf("spot (%4.0f, %4.0f) roughness %.2f  %4.1f h:", static_cast<F64>(spot[0]),
                        static_cast<F64>(spot[1]), terrain.roughness(spot[0], spot[1]), static_cast<F64>(hour));
            for (F32 h : heights) {
                F32 maxTau = -1.0f;
                for (F32 tau = 0.0f; tau <= 6.01f; tau += 0.25f) {
                    MissionTestKit::NavCamera cam;
                    cam.reset(spot[0], spot[1], 0.0f, 7);
                    MissionTestKit::NavCamera::Scene scene;
                    scene.y = static_cast<F64>(spot[1]);
                    scene.height = h;
                    scene.yaw = 0.0f;
                    MissionTestKit::HeliSim::sunDirection(hour, scene.sunDirection);
                    scene.contrast = std::exp(-0.6f * tau);
                    scene.noise = 2.0f;
                    U32 valid = 0;
                    for (U32 k = 0; k < 20; k++) {
                        scene.x = static_cast<F64>(spot[0] + 0.1f * static_cast<F32>(k));
                        valid += cam.update(terrain, scene, h, true, 0.1f, 6, threshold).valid ? 1U : 0U;
                    }
                    if (valid >= 15) {
                        maxTau = tau;
                    }
                }
                std::printf("  h %4.1f: tau <= %4.2f", static_cast<F64>(h), static_cast<F64>(maxTau));
            }
            std::printf("\n");
        }
    }
    return 0;
}

//! Camera diagnostics: pictures and feature counts at several heights over several spots
int navcamProbe(const std::string& outDir, F32 threshold) {
    MissionTestKit::Terrain terrain(1);
    // Hard cases at 5 m over the pad: dust storm, night, noisy camera
    const F32 cases[][3] = {{4.0f, 12.0f, 2.0f}, {0.5f, 22.0f, 2.0f}, {0.5f, 12.0f, 12.0f}};
    const char* caseNames[] = {"dust storm (tau 4)", "night (22:00)", "noisy camera (x6)"};
    for (U32 c = 0; c < 3; c++) {
        MissionTestKit::NavCamera cam;
        cam.reset(0.0f, 0.0f, 0.0f, 7);
        MissionTestKit::NavCamera::Scene scene;
        scene.y = 0.0;
        scene.height = 5.0f;
        scene.yaw = 0.0f;
        MissionTestKit::HeliSim::sunDirection(cases[c][1], scene.sunDirection);
        scene.contrast = std::exp(-0.6f * cases[c][0]);
        scene.noise = cases[c][2];
        MissionTestKit::NavCamera::Output out = cam.getOutput();
        for (U32 k = 0; k < 6; k++) {
            scene.x = 0.1 * static_cast<F64>(k);
            out = cam.update(terrain, scene, 5.0f, true, 0.1f, 6, threshold);
        }
        std::printf("%-20s detected %2u tracked %2u valid %d\n", caseNames[c], static_cast<unsigned int>(out.detected),
                    static_cast<unsigned int>(out.tracked), out.valid ? 1 : 0);
    }
    const F32 heights[] = {0.235f, 0.6f, 1.5f, 3.0f, 5.0f, 10.0f, 20.0f};
    const F32 spots[][2] = {{0.0f, 0.0f}, {30.0f, -20.0f}, {-45.0f, 35.0f}, {60.0f, 60.0f}};
    for (const auto& spot : spots) {
        std::printf("spot (%.0f, %.0f) roughness %.2f\n", static_cast<F64>(spot[0]), static_cast<F64>(spot[1]),
                    terrain.roughness(spot[0], spot[1]));
        for (F32 h : heights) {
            MissionTestKit::NavCamera cam;
            cam.reset(spot[0], spot[1], 0.0f, 7);
            MissionTestKit::NavCamera::Scene scene;
            scene.y = static_cast<F64>(spot[1]);
            scene.height = h;
            scene.yaw = 0.0f;
            MissionTestKit::HeliSim::sunDirection(12.0f, scene.sunDirection);
            scene.contrast = std::exp(-0.6f * 0.5f);
            scene.noise = 2.0f;
            MissionTestKit::NavCamera::Output out = cam.getOutput();
            const F32 speed = 1.0f;  // m/s forward (east)
            for (U32 k = 0; k < 6; k++) {
                scene.x = static_cast<F64>(spot[0] + speed * 0.1f * static_cast<F32>(k));
                out = cam.update(terrain, scene, h, true, 0.1f, 6, threshold);
            }
            std::printf("  h %5.2f: detected %2u tracked %2u valid %d  x %.3f (true %.3f) vx %.2f\n",
                        static_cast<F64>(h), static_cast<unsigned int>(out.detected),
                        static_cast<unsigned int>(out.tracked), out.valid ? 1 : 0, static_cast<F64>(out.x),
                        static_cast<F64>(spot[0] + speed * 0.5f), static_cast<F64>(out.vx));
            char name[128];
            std::snprintf(name, sizeof(name), "/navcam_%d_%d_h%04.1f.pgm", static_cast<int>(spot[0]),
                          static_cast<int>(spot[1]), static_cast<F64>(h));
            std::FILE* f = std::fopen((outDir + name).c_str(), "wb");
            if (f != nullptr) {
                std::fprintf(f, "P5 %u %u 255\n", MissionTestKit::NavCamera::SIZE, MissionTestKit::NavCamera::SIZE);
                std::fwrite(cam.getImage(), 1, MissionTestKit::NavCamera::SIZE * MissionTestKit::NavCamera::SIZE, f);
                std::fclose(f);
            }
        }
    }
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    std::string outDir;
    U32 runs = 10;
    U32 first = 1;
    U64 seed = 1;
    std::string world = "mars";
    bool faults = true;
    bool images = true;
    bool quiet = false;
    // Configuration files: next to the sources by default (set at build time), or given on the command line
    std::string worldsPath = std::string(FLIGHTTESTKIT_CONFIG_DIR) + "/worlds.json";
    std::string campaignPath = std::string(FLIGHTTESTKIT_CONFIG_DIR) + "/campaign.json";
    std::string vehiclesPath = std::string(FLIGHTTESTKIT_CONFIG_DIR) + "/vehicles.json";
    std::string vehicle;
    for (int i = 1; i < argc; i++) {
        const std::string arg = argv[i];
        const char* value = (i + 1 < argc) ? argv[i + 1] : "";
        if (arg == "--worlds") {
            worldsPath = value;
            i++;
        } else if (arg == "--campaign") {
            campaignPath = value;
            i++;
        } else if (arg == "--vehicles") {
            vehiclesPath = value;
            i++;
        } else if (arg == "--vehicle") {
            vehicle = value;
            i++;
        } else if (arg == "--fsw") {
            // NAME=VALUE: a flight software parameter for the whole campaign (experiments)
            const std::string setting = value;
            const size_t equal = setting.find('=');
            const std::string name = setting.substr(0, equal);
            if ((equal == std::string::npos) || (fswWorldParams().count(name) == 0)) {
                std::fprintf(stderr, "--fsw %s: expected NAME=VALUE with a known flight software parameter\n", value);
                return 2;
            }
            fswOverrides[name] = static_cast<F32>(std::strtod(setting.c_str() + equal + 1, nullptr));
            i++;
        } else if (arg == "--sim") {
            // NAME=VALUE: a simulator world parameter for the whole campaign (experiments)
            const std::string setting = value;
            const size_t equal = setting.find('=');
            const std::string name = setting.substr(0, equal);
            if ((equal == std::string::npos) || (simWorldParams().count(name) == 0)) {
                std::fprintf(stderr, "--sim %s: expected NAME=VALUE with a known simulator world parameter\n", value);
                return 2;
            }
            simOverrides[name] = static_cast<F32>(std::strtod(setting.c_str() + equal + 1, nullptr));
            i++;
        } else if (arg == "--wind-change") {
            // T,SPEED,DIR: new wind setting T seconds after the start of the outbound cruise
            float t = 0.0f, speed = 0.0f, dir = 0.0f;
            if (std::sscanf(value, "%f,%f,%f", &t, &speed, &dir) != 3) {
                std::fprintf(stderr, "--wind-change %s: expected T,SPEED,DIR\n", value);
                return 2;
            }
            windChange.active = true;
            windChange.delay = t;
            windChange.speed = speed;
            windChange.direction = dir;
            i++;
        } else if (arg == "--out") {
            outDir = value;
            i++;
        } else if (arg == "--runs") {
            runs = static_cast<U32>(std::strtoul(value, nullptr, 10));
            i++;
        } else if (arg == "--first") {
            first = static_cast<U32>(std::strtoul(value, nullptr, 10));
            i++;
        } else if (arg == "--seed") {
            seed = std::strtoull(value, nullptr, 10);
            i++;
        } else if (arg == "--world") {
            world = value;
            i++;
        } else if (arg == "--faults") {
            faults = std::strcmp(value, "0") != 0;
            i++;
        } else if (arg == "--images") {
            images = std::strcmp(value, "0") != 0;
            i++;
        } else if (arg == "--quiet") {
            quiet = true;
        } else if (arg == "--dust-probe") {
            return dustProbe(static_cast<F32>(std::strtod(value, nullptr)));
        } else if (arg == "--navcam-probe") {
            return navcamProbe(value, static_cast<F32>(std::strtod((i + 2 < argc) ? argv[i + 2] : "12", nullptr)));
        }
    }
    if (outDir.empty()) {
        std::fprintf(
            stderr,
            "usage: %s --out DIR [--runs N] [--first K] [--seed S] [--world NAME] [--faults 0|1] [--images 0|1]\n"
            "          [--worlds worlds.json] [--campaign campaign.json] [--fsw NAME=VALUE]... [--sim NAME=VALUE]...\n"
            "          [--vehicle NAME] [--vehicles vehicles.json] [--wind-change T,SPEED,DIR] [--quiet]\n",
            argv[0]);
        return 2;
    }
    Json worlds;
    Json campaign;
    if (not loadJson(worldsPath, worlds) || not loadJson(campaignPath, campaign)) {
        return 1;
    }
    if (not worlds.has(world)) {
        std::fprintf(stderr, "unknown world '%s' in %s\n", world.c_str(), worldsPath.c_str());
        return 2;
    }
    if (not checkWorld(world, worlds[world])) {
        return 2;
    }
    if (not vehicle.empty()) {
        Json vehicles;
        if (not loadJson(vehiclesPath, vehicles)) {
            return 1;
        }
        if (not vehicles.has(vehicle)) {
            std::fprintf(stderr, "unknown vehicle '%s' in %s\n", vehicle.c_str(), vehiclesPath.c_str());
            return 2;
        }
        if (not checkVehicle(vehicle, vehicles[vehicle])) {
            return 2;
        }
        vehicleConfig = vehicles[vehicle];
    }
    // Camera pictures in the recordings (about 12 kB per second of flight)
    setenv(MissionTestKit::HeliSim::RECORD_IMAGES_ENV, images ? "1" : "0", 1);
    Os::init();
    char summaryName[64];
    std::snprintf(summaryName, sizeof(summaryName), "/summary-%05u.jsonl", static_cast<unsigned int>(first));
    std::FILE* summary = std::fopen((outDir + summaryName).c_str(), "w");
    if (summary == nullptr) {
        std::fprintf(stderr, "cannot write in %s\n", outDir.c_str());
        return 1;
    }
    for (U32 run = first; run < first + runs; run++) {
        const Scenario scenario =
            makeScenario(seed, run, worlds[world], campaign["worldScale"][world], campaign, faults);
        const std::string line = runOnce(run, scenario, campaign["mission"], outDir, images, quiet);
        std::fprintf(summary, "%s\n", line.c_str());
        std::fflush(summary);
    }
    std::fclose(summary);
    return 0;
}

#endif  // FW_DIRECT_PORT_CALLS
