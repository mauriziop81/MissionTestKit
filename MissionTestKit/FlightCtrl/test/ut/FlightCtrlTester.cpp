// ======================================================================
// \title  FlightCtrlTester.cpp
// \brief  cpp file for FlightCtrl component test harness implementation class
// ======================================================================

#include "FlightCtrlTester.hpp"

#include <algorithm>
#include <cmath>

namespace MissionTestKit {

namespace {
constexpr F32 G = FlightCtrl::MARS_GRAVITY;
//! Air density of Jezero crater (720 Pa, CO2, 220 K) [kg/m^3]
constexpr F32 MARS_AIR_DENSITY = 0.0173f;
//! Blade flapping of the simulator (defaults of ROTOR_DRAG_COEFF, FLAP_MOMENT_ARM) and the rotor tip speed
//! at the hover thrust in that air (C_T 0.0085, coaxial loss 0.15, two rotors of 0.605 m) [m/s]
constexpr F32 FLAP_COEFF = 1.0f;
constexpr F32 FLAP_ARM = 0.3f;
constexpr F32 HOVER_TIP_SPEED = 146.3f;
}  // namespace

// ----------------------------------------------------------------------
// Construction and destruction
// ----------------------------------------------------------------------

FlightCtrlTester ::FlightCtrlTester()
    : FlightCtrlGTestBase("FlightCtrlTester", FlightCtrlTester::MAX_HISTORY_SIZE),
      component("FlightCtrl"),
      m_time(0.0),
      m_x(0.0f),
      m_y(0.0f),
      m_z(0.0f),
      m_vx(0.0f),
      m_vy(0.0f),
      m_vz(0.0f),
      m_roll(0.0f),
      m_pitch(0.0f),
      m_yaw(0.0f),
      m_p(0.0f),
      m_q(0.0f),
      m_r(0.0f),
      m_battery(100.0f),
      m_onGround(true),
      m_crashed(false),
      m_paused(false),
      m_rangeValid(true),
      m_navValid(true),
      m_sunValid(false),
      m_airData(true),
      m_sandX(1.0e9f),
      m_disturbX(0.0f),
      m_hill(false),
      m_thrustScale(1.0f),
      m_navSeq(0),
      m_steps(0),
      m_status(),
      m_maxAltitude(0.0f),
      m_minAgl(1.0e9f),
      m_maxTilt(0.0f),
      m_maxHeadingError(0.0f),
      m_touchdownSpeed(0.0f),
      m_lastThrust(0.0f) {
    for (U32 i = 0; i < 3; i++) {
        this->m_gyroBias[i] = 0.0f;
    }
    this->initComponents();
    this->connectPorts();
    // No parameter set by the tester: the component uses its defaults
    this->component.loadParameters();
}

FlightCtrlTester ::~FlightCtrlTester() {
    // Release the message queue of the queued component
    this->component.deinit();
}

// ----------------------------------------------------------------------
// Handlers for typed from ports
// ----------------------------------------------------------------------

F32 FlightCtrlTester ::groundAt(F32 x) const {
    if (not this->m_hill) {
        return 0.0f;
    }
    return 4.0f * std::min(std::max((x - 10.0f) / 10.0f, 0.0f), 1.0f);
}

MissionTestKit::HeliState FlightCtrlTester ::from_stepOut_handler(FwIndexType portNum,
                                                       F32 thrust,
                                                       F32 torqueRoll,
                                                       F32 torquePitch,
                                                       F32 torqueYaw,
                                                       F32 dt,
                                                       const MissionTestKit::FswStatus& status) {
    this->m_status = status;
    if (this->m_paused) {
        // Frozen world: the very same sample again
        return this->m_lastState;
    }
    this->m_time += static_cast<F64>(dt);
    this->m_lastThrust = thrust;
    thrust *= this->m_thrustScale;
    // Specific force measured by the accelerometers, in the body frame
    F32 force[3] = {0.0f, 0.0f, G};
    F32 flapForward = 0.0f;
    F32 flapLeft = 0.0f;
    if (not this->m_crashed) {
        if (this->m_onGround && (thrust <= MASS * G)) {
            this->m_vx = 0.0f;
            this->m_vy = 0.0f;
            this->m_vz = 0.0f;
            this->m_roll = 0.0f;
            this->m_pitch = 0.0f;
            this->m_p = 0.0f;
            this->m_q = 0.0f;
            this->m_r = 0.0f;
        } else {
            this->m_onGround = false;
            // Rigid body with the blade flapping of the simulator: moving through the air (calm air here) gives
            // an H-force k T v / (Omega R) against the motion at the rotor hubs, FLAP_ARM above the center of mass
            const F32 cy0 = std::cos(this->m_yaw), sy0 = std::sin(this->m_yaw);
            const F32 vForward = cy0 * this->m_vx + sy0 * this->m_vy;
            const F32 vLeft = -sy0 * this->m_vx + cy0 * this->m_vy;
            const F32 flapK = FLAP_COEFF * thrust / HOVER_TIP_SPEED;
            this->m_p += (torqueRoll + FLAP_ARM * flapK * vLeft) / INERTIA_XY * dt;
            this->m_q += (torquePitch - FLAP_ARM * flapK * vForward) / INERTIA_XY * dt;
            // (an aerodynamic force: the accelerometers measure it, see force[] below)
            flapForward = -flapK * vForward / MASS;
            flapLeft = -flapK * vLeft / MASS;
            this->m_vx -= flapK * this->m_vx / MASS * dt;
            this->m_vy -= flapK * this->m_vy / MASS * dt;
            this->m_r += torqueYaw / INERTIA_Z * dt;
            {
                const F32 cr0 = std::cos(this->m_roll), sr0 = std::sin(this->m_roll);
                const F32 cp0 = std::cos(this->m_pitch), sp0 = std::sin(this->m_pitch);
                this->m_roll += (this->m_p + (this->m_q * sr0 + this->m_r * cr0) * sp0 / cp0) * dt;
                this->m_pitch += (this->m_q * cr0 - this->m_r * sr0) * dt;
                this->m_yaw += (this->m_q * sr0 + this->m_r * cr0) / cp0 * dt;
            }
            const F32 cr = std::cos(this->m_roll), sr = std::sin(this->m_roll);
            const F32 cp = std::cos(this->m_pitch), sp = std::sin(this->m_pitch);
            const F32 cy = std::cos(this->m_yaw), sy = std::sin(this->m_yaw);
            const F32 accel = thrust / MASS;
            this->m_vx += (accel * (cy * sp * cr + sy * sr) + this->m_disturbX) * dt;
            this->m_vy += accel * (sy * sp * cr - cy * sr) * dt;
            // Vertical damping of the rotor inflow (about 0.2 1/s in the thin Mars air)
            const F32 damping = -INFLOW_DAMPING * this->m_vz;
            this->m_vz += (accel * cp * cr + damping - G) * dt;
            this->m_x += this->m_vx * dt;
            this->m_y += this->m_vy * dt;
            this->m_z += this->m_vz * dt;
            // Thrust along the body up axis plus the disturbance (first row of R = east axis in the body frame)
            // and the rotor H-force of the blade flapping (in the heading frame, small tilt)
            force[0] = this->m_disturbX * cy * cp + flapForward;
            force[1] = this->m_disturbX * (cy * sp * sr - sy * cr) + flapLeft;
            force[2] = accel + this->m_disturbX * (cy * sp * cr + sy * sr) + damping * cp * cr;
            this->m_maxTilt = std::max(this->m_maxTilt, std::acos(std::min(cr * cp, 1.0f)));
            this->m_maxHeadingError = std::max(this->m_maxHeadingError, std::fabs(this->m_yaw));
            const F32 ground = this->groundAt(this->m_x);
            if (this->m_z <= ground) {
                this->m_touchdownSpeed = -this->m_vz;
                this->m_z = ground;
                this->m_vx = 0.0f;
                this->m_vy = 0.0f;
                this->m_vz = 0.0f;
                this->m_roll = 0.0f;
                this->m_pitch = 0.0f;
                this->m_p = 0.0f;
                this->m_q = 0.0f;
                this->m_r = 0.0f;
                this->m_onGround = true;
                force[0] = 0.0f;
                force[1] = 0.0f;
                force[2] = G;
            } else {
                this->m_minAgl = std::min(this->m_minAgl, this->m_z - ground);
            }
        }
    }
    this->m_maxAltitude = std::max(this->m_maxAltitude, this->m_z);

    // Ideal sensors, unless degraded by the test: IMU every step, visual odometry every 5 steps (10 Hz)
    const F32 agl = this->m_z - this->groundAt(this->m_x);
    MissionTestKit::HeliState state = this->m_lastState;
    state.set_sampleTime(this->m_time);
    state.set_gyroX(this->m_p + this->m_gyroBias[0]);
    state.set_gyroY(this->m_q + this->m_gyroBias[1]);
    state.set_gyroZ(this->m_r + this->m_gyroBias[2]);
    state.set_accelX(force[0]);
    state.set_accelY(force[1]);
    state.set_accelZ(force[2]);
    state.set_imuTemperature(20.0f);
    state.set_airDensityValid(this->m_airData);
    state.set_airDensity(this->m_airData ? MARS_AIR_DENSITY : 0.0f);
    // Rangefinder 0.235 m above the landing gear (default RANGEFINDER_HEIGHT), along the body axis
    state.set_range(this->m_rangeValid ? (agl + 0.235f) / (std::cos(this->m_roll) * std::cos(this->m_pitch)) - 0.235f
                                       : 0.0f);
    state.set_rangeValid(this->m_rangeValid);
    if ((this->m_steps++ % 5) == 0) {
        // (no features over the sand field east of m_sandX)
        const bool navValid = this->m_navValid && (this->m_x < this->m_sandX);
        state.set_navSeq(++this->m_navSeq);
        state.set_navValid(navValid);
        state.set_navFeatures(navValid ? 30 : 0);
        if (navValid) {
            state.set_x(this->m_x);
            state.set_y(this->m_y);
            state.set_vx(this->m_vx);
            state.set_vy(this->m_vy);
            state.set_navYaw(this->m_yaw);
        }
    }
    state.set_sunHeadingValid(this->m_sunValid && this->m_onGround);
    state.set_sunHeading(this->m_yaw);
    state.set_battery(this->m_battery);
    state.set_onGround(this->m_onGround);
    state.set_crashed(this->m_crashed);
    this->m_lastState = state;
    return state;
}
// ----------------------------------------------------------------------
// Helper functions
// ----------------------------------------------------------------------

void FlightCtrlTester ::runTicks(U32 ticks) {
    for (U32 i = 0; i < ticks; i++) {
        this->invoke_to_schedIn(0, 0);
    }
}

U32 FlightCtrlTester ::runUntilHovering(U32 maxTicks) {
    const FwSizeType initial = this->eventHistory_AltitudeReached->size();
    U32 ticks = 0;
    while ((ticks < maxTicks) && (this->eventHistory_AltitudeReached->size() == initial)) {
        this->invoke_to_schedIn(0, 0);
        ticks++;
    }
    return ticks;
}

U32 FlightCtrlTester ::runUntilWaypoint(U32 maxTicks) {
    const FwSizeType initial = this->eventHistory_WaypointReached->size();
    U32 ticks = 0;
    while ((ticks < maxTicks) && (this->eventHistory_WaypointReached->size() == initial)) {
        this->invoke_to_schedIn(0, 0);
        ticks++;
    }
    return ticks;
}

U32 FlightCtrlTester ::runUntilLanded(U32 maxTicks) {
    const FwSizeType initial = this->eventHistory_Landed->size();
    U32 ticks = 0;
    while ((ticks < maxTicks) && (this->eventHistory_Landed->size() == initial)) {
        this->invoke_to_schedIn(0, 0);
        ticks++;
    }
    return ticks;
}

void FlightCtrlTester ::takeoff(F32 altitude, U32 cmdSeq) {
    this->sendCmd_TAKEOFF(TEST_INSTANCE_ID, cmdSeq, altitude);
    this->runTicks(1);
}

void FlightCtrlTester ::takeoffAndHover(F32 altitude) {
    this->takeoff(altitude, 100);
    ASSERT_CMD_RESPONSE(0, FlightCtrlComponentBase::OPCODE_TAKEOFF, 100, Fw::CmdResponse::OK);
    ASSERT_LT(this->runUntilHovering(60), 60U) << "Target height never reached";
    this->clearHistory();
}

FlightMode::T FlightCtrlTester ::lastMode() const {
    const FwSizeType size = this->tlmHistory_Mode->size();
    if (size == 0) {
        ADD_FAILURE() << "No Mode telemetry received";
        return FlightMode::LANDED;
    }
    return this->tlmHistory_Mode->at(static_cast<U32>(size - 1)).arg.e;
}

// ----------------------------------------------------------------------
// Tests: vertical flight
// ----------------------------------------------------------------------

void FlightCtrlTester ::testTakeoffAndHover() {
    this->takeoff(3.0f, 1);
    ASSERT_CMD_RESPONSE_SIZE(1);
    ASSERT_CMD_RESPONSE(0, FlightCtrlComponentBase::OPCODE_TAKEOFF, 1, Fw::CmdResponse::OK);
    ASSERT_EVENTS_TakeoffStarted_SIZE(1);
    ASSERT_EVENTS_TakeoffStarted(0, 3.0f);

    // Climb (max 1.5 m/s) and capture the target within 15 s
    const U32 ticks = this->runUntilHovering(15);
    ASSERT_LT(ticks, 15U) << "Target height not reached in time";
    ASSERT_EQ(this->lastMode(), FlightMode::HOVERING);
    ASSERT_NEAR(this->m_z, 3.0f, ALTITUDE_TOLERANCE);
    // Overshoot below 10%
    ASSERT_LT(this->m_maxAltitude, 3.3f);

    // Hover is stable, position and attitude held above the pad
    this->runTicks(10);
    ASSERT_NEAR(this->m_z, 3.0f, ALTITUDE_TOLERANCE);
    ASSERT_NEAR(this->m_x, 0.0f, 0.05f);
    ASSERT_NEAR(this->m_y, 0.0f, 0.05f);
    ASSERT_LT(std::fabs(this->m_roll) + std::fabs(this->m_pitch), 0.01f);
    ASSERT_EQ(this->lastMode(), FlightMode::HOVERING);
}

void FlightCtrlTester ::testGotoAltitude() {
    this->takeoffAndHover(3.0f);

    this->sendCmd_GOTO_ALTITUDE(TEST_INSTANCE_ID, 2, 8.0f);
    this->runTicks(1);
    ASSERT_CMD_RESPONSE(0, FlightCtrlComponentBase::OPCODE_GOTO_ALTITUDE, 2, Fw::CmdResponse::OK);
    ASSERT_EVENTS_NewTargetAltitude(0, 8.0f);
    ASSERT_EQ(this->lastMode(), FlightMode::CLIMBING);
    ASSERT_LT(this->runUntilHovering(30), 30U);
    ASSERT_NEAR(this->m_z, 8.0f, ALTITUDE_TOLERANCE);

    this->clearHistory();
    this->sendCmd_GOTO_ALTITUDE(TEST_INSTANCE_ID, 3, 2.0f);
    this->runTicks(1);
    ASSERT_CMD_RESPONSE(0, FlightCtrlComponentBase::OPCODE_GOTO_ALTITUDE, 3, Fw::CmdResponse::OK);
    ASSERT_EQ(this->lastMode(), FlightMode::DESCENDING);
    ASSERT_LT(this->runUntilHovering(30), 30U);
    ASSERT_NEAR(this->m_z, 2.0f, ALTITUDE_TOLERANCE);
}

void FlightCtrlTester ::testGentleLanding() {
    this->takeoffAndHover(5.0f);

    this->sendCmd_LAND(TEST_INSTANCE_ID, 4);
    this->runTicks(1);
    ASSERT_CMD_RESPONSE(0, FlightCtrlComponentBase::OPCODE_LAND, 4, Fw::CmdResponse::OK);
    ASSERT_EVENTS_LandingStarted_SIZE(1);
    ASSERT_EQ(this->lastMode(), FlightMode::LANDING);

    ASSERT_LT(this->runUntilLanded(30), 30U) << "Vehicle never landed";
    ASSERT_TRUE(this->m_onGround);
    // Final approach speed respected (LANDING_SPEED default 0.5 m/s)
    ASSERT_LE(this->m_touchdownSpeed, 0.55f);
    ASSERT_EVENTS_Landed_SIZE(1);
    ASSERT_NEAR(this->eventHistory_Landed->at(0).maxAltitude, 5.0f, 0.3f);

    this->runTicks(1);
    ASSERT_EQ(this->lastMode(), FlightMode::LANDED);
    ASSERT_TLM_FlightCount(static_cast<U32>(this->tlmHistory_FlightCount->size() - 1), 1);
    // Rotors idle on the ground
    ASSERT_FLOAT_EQ(this->m_lastThrust, 0.0f);
}

// ----------------------------------------------------------------------
// Tests: horizontal flight and attitude
// ----------------------------------------------------------------------

void FlightCtrlTester ::testGotoPosition() {
    this->takeoffAndHover(5.0f);

    this->sendCmd_GOTO_POSITION(TEST_INSTANCE_ID, 1, 20.0f, -10.0f);
    this->runTicks(1);
    ASSERT_CMD_RESPONSE(0, FlightCtrlComponentBase::OPCODE_GOTO_POSITION, 1, Fw::CmdResponse::OK);
    ASSERT_EVENTS_WaypointAccepted_SIZE(1);
    ASSERT_NEAR(this->eventHistory_WaypointAccepted->at(0).distance, 22.36f, 0.1f);
    ASSERT_EQ(this->lastMode(), FlightMode::CRUISING);

    // 22.4 m at 2 m/s: about 11 s plus acceleration and braking
    this->m_minAgl = 1.0e9f;
    ASSERT_LT(this->runUntilWaypoint(30), 30U) << "Waypoint never reached";
    ASSERT_EVENTS_WaypointReached(0, 20.0f, -10.0f);
    ASSERT_NEAR(this->m_x, 20.0f, POSITION_TOLERANCE);
    ASSERT_NEAR(this->m_y, -10.0f, POSITION_TOLERANCE);
    // Height kept during the cruise
    ASSERT_GT(this->m_minAgl, 4.5f);
    ASSERT_EQ(this->lastMode(), FlightMode::HOVERING);

    // Position hold at the waypoint
    this->runTicks(10);
    ASSERT_NEAR(this->m_x, 20.0f, POSITION_TOLERANCE);
    ASSERT_NEAR(this->m_y, -10.0f, POSITION_TOLERANCE);
}

void FlightCtrlTester ::testAttitudeControl() {
    this->takeoffAndHover(5.0f);
    this->m_maxTilt = 0.0f;

    // Waypoint to the east: the vehicle must pitch nose down (positive pitch tilts the thrust to +x)
    this->sendCmd_GOTO_POSITION(TEST_INSTANCE_ID, 1, 20.0f, 0.0f);
    this->runTicks(2);
    F32 maxPitch = 0.0f;
    F32 maxRoll = 0.0f;
    for (U32 i = 0; i < this->tlmHistory_Pitch->size(); i++) {
        maxPitch = std::max(maxPitch, this->tlmHistory_Pitch->at(i).arg);
        maxRoll = std::max(maxRoll, std::fabs(this->tlmHistory_Roll->at(i).arg));
    }
    ASSERT_GT(maxPitch, 5.0f) << "No tilt towards the waypoint";
    ASSERT_LT(maxRoll, 1.0f) << "No sideways tilt expected";

    ASSERT_LT(this->runUntilWaypoint(30), 30U);
    // Tilt limit respected, heading held
    ASSERT_LE(this->m_maxTilt, MAX_TILT + 0.03f);
    ASSERT_LT(this->m_maxHeadingError, 0.01f);
    // Attitude command tracked once settled at the waypoint
    this->runTicks(10);
    ASSERT_NEAR(last(this->tlmHistory_Pitch), last(this->tlmHistory_PitchCmd), 0.5f);
    ASSERT_NEAR(last(this->tlmHistory_Roll), last(this->tlmHistory_RollCmd), 0.5f);
}

void FlightCtrlTester ::testWindCompensation() {
    // A steady push towards east, like a strong wind
    this->m_disturbX = 0.4f;
    this->takeoffAndHover(5.0f);
    this->runTicks(30);
    // The integral term removes the drift and holds the position
    ASSERT_NEAR(this->m_x, 0.0f, 0.1f);
    ASSERT_NEAR(last(this->tlmHistory_WindCompensation), 0.4f, 0.05f);
    // The vehicle leans into the wind: thrust tilted towards west
    ASSERT_LT(last(this->tlmHistory_Pitch), -4.0f);
}

void FlightCtrlTester ::testTerrainFollowing() {
    this->m_hill = true;
    this->takeoffAndHover(5.0f);

    this->sendCmd_GOTO_POSITION(TEST_INSTANCE_ID, 1, 30.0f, 0.0f);
    this->m_minAgl = 1.0e9f;
    ASSERT_LT(this->runUntilWaypoint(40), 40U);
    // The vehicle climbed over the 4 m hill keeping its height above the terrain
    ASSERT_NEAR(this->m_z, 9.0f, 0.3f);
    ASSERT_GT(this->m_minAgl, 3.0f) << "Too close to the hill";
    ASSERT_FALSE(this->m_onGround);
}

void FlightCtrlTester ::testReturnHome() {
    this->takeoffAndHover(5.0f);
    this->sendCmd_GOTO_POSITION(TEST_INSTANCE_ID, 1, 15.0f, 15.0f);
    ASSERT_LT(this->runUntilWaypoint(30), 30U);

    this->clearHistory();
    this->sendCmd_RETURN_HOME(TEST_INSTANCE_ID, 2);
    this->runTicks(1);
    ASSERT_CMD_RESPONSE(0, FlightCtrlComponentBase::OPCODE_RETURN_HOME, 2, Fw::CmdResponse::OK);
    ASSERT_EVENTS_ReturningHome(0, 0.0f, 0.0f);
    ASSERT_EQ(this->lastMode(), FlightMode::CRUISING);

    // Flies back and lands automatically on the pad
    ASSERT_LT(this->runUntilLanded(60), 60U) << "Never landed at home";
    ASSERT_EVENTS_LandingStarted_SIZE(1);
    ASSERT_NEAR(this->m_x, 0.0f, POSITION_TOLERANCE);
    ASSERT_NEAR(this->m_y, 0.0f, POSITION_TOLERANCE);
    ASSERT_LE(this->m_touchdownSpeed, 0.55f);
    // About 2 x 21.2 m flown
    ASSERT_NEAR(this->eventHistory_Landed->at(0).distance, 42.4f, 3.0f);
}

// ----------------------------------------------------------------------
// Tests: safety
// ----------------------------------------------------------------------

void FlightCtrlTester ::testAltitudeLimit() {
    this->takeoff(30.0f, 1);
    ASSERT_CMD_RESPONSE(0, FlightCtrlComponentBase::OPCODE_TAKEOFF, 1, Fw::CmdResponse::VALIDATION_ERROR);
    ASSERT_EVENTS_AltitudeOutOfRange(0, 30.0f, 24.0f);

    this->takeoff(0.0f, 2);
    ASSERT_CMD_RESPONSE(1, FlightCtrlComponentBase::OPCODE_TAKEOFF, 2, Fw::CmdResponse::VALIDATION_ERROR);
    this->takeoff(-1.0f, 3);
    ASSERT_CMD_RESPONSE(2, FlightCtrlComponentBase::OPCODE_TAKEOFF, 3, Fw::CmdResponse::VALIDATION_ERROR);
    ASSERT_EVENTS_AltitudeOutOfRange_SIZE(3);

    // The vehicle never left the ground
    this->runTicks(5);
    ASSERT_EQ(this->lastMode(), FlightMode::LANDED);
    ASSERT_FLOAT_EQ(this->m_maxAltitude, 0.0f);
    ASSERT_FLOAT_EQ(this->m_lastThrust, 0.0f);
}

void FlightCtrlTester ::testMaxAltitudeParameter() {
    // Ground operators lower the height limit with PRM_SET
    this->paramSet_MAX_ALTITUDE(5.0f, Fw::ParamValid::VALID);
    this->paramSend_MAX_ALTITUDE(TEST_INSTANCE_ID, 10);
    this->runTicks(1);
    ASSERT_CMD_RESPONSE(0, FlightCtrlComponentBase::OPCODE_MAX_ALTITUDE_SET, 10, Fw::CmdResponse::OK);

    this->takeoff(10.0f, 11);
    ASSERT_CMD_RESPONSE(1, FlightCtrlComponentBase::OPCODE_TAKEOFF, 11, Fw::CmdResponse::VALIDATION_ERROR);
    ASSERT_EVENTS_AltitudeOutOfRange(0, 10.0f, 5.0f);

    this->takeoff(4.0f, 12);
    ASSERT_CMD_RESPONSE(2, FlightCtrlComponentBase::OPCODE_TAKEOFF, 12, Fw::CmdResponse::OK);

    // GOTO_ALTITUDE obeys the new limit too
    ASSERT_LT(this->runUntilHovering(30), 30U);
    this->sendCmd_GOTO_ALTITUDE(TEST_INSTANCE_ID, 13, 6.0f);
    this->runTicks(1);
    ASSERT_CMD_RESPONSE(3, FlightCtrlComponentBase::OPCODE_GOTO_ALTITUDE, 13, Fw::CmdResponse::VALIDATION_ERROR);
    ASSERT_NEAR(this->m_z, 4.0f, ALTITUDE_TOLERANCE);
}

void FlightCtrlTester ::testGeofence() {
    this->takeoffAndHover(5.0f);
    this->sendCmd_GOTO_POSITION(TEST_INSTANCE_ID, 1, 120.0f, 0.0f);
    this->sendCmd_GOTO_POSITION(TEST_INSTANCE_ID, 2, 0.0f, -95.0f);
    this->runTicks(1);
    ASSERT_CMD_RESPONSE(0, FlightCtrlComponentBase::OPCODE_GOTO_POSITION, 1, Fw::CmdResponse::VALIDATION_ERROR);
    ASSERT_CMD_RESPONSE(1, FlightCtrlComponentBase::OPCODE_GOTO_POSITION, 2, Fw::CmdResponse::VALIDATION_ERROR);
    ASSERT_EVENTS_GeofenceViolation_SIZE(2);
    ASSERT_EVENTS_GeofenceViolation(0, 120.0f, 0.0f, 90.0f);
    // Still hovering above the pad
    this->runTicks(3);
    ASSERT_EQ(this->lastMode(), FlightMode::HOVERING);
    ASSERT_NEAR(this->m_x, 0.0f, 0.05f);
}

void FlightCtrlTester ::testCruiseTooLow() {
    this->takeoffAndHover(2.0f);
    this->sendCmd_GOTO_POSITION(TEST_INSTANCE_ID, 1, 10.0f, 0.0f);
    this->sendCmd_RETURN_HOME(TEST_INSTANCE_ID, 2);
    this->runTicks(1);
    ASSERT_CMD_RESPONSE(0, FlightCtrlComponentBase::OPCODE_GOTO_POSITION, 1, Fw::CmdResponse::EXECUTION_ERROR);
    ASSERT_CMD_RESPONSE(1, FlightCtrlComponentBase::OPCODE_RETURN_HOME, 2, Fw::CmdResponse::EXECUTION_ERROR);
    ASSERT_EVENTS_CruiseAltitudeTooLow(0, 2.0f, 3.0f);

    // After climbing to 4 m the same waypoint is accepted
    this->clearHistory();
    this->sendCmd_GOTO_ALTITUDE(TEST_INSTANCE_ID, 3, 4.0f);
    ASSERT_LT(this->runUntilHovering(30), 30U);
    this->sendCmd_GOTO_POSITION(TEST_INSTANCE_ID, 4, 10.0f, 0.0f);
    this->runTicks(1);
    ASSERT_CMD_RESPONSE(1, FlightCtrlComponentBase::OPCODE_GOTO_POSITION, 4, Fw::CmdResponse::OK);
}

void FlightCtrlTester ::testCommandsRefusedOnGround() {
    this->sendCmd_LAND(TEST_INSTANCE_ID, 1);
    this->sendCmd_GOTO_ALTITUDE(TEST_INSTANCE_ID, 2, 5.0f);
    this->sendCmd_GOTO_POSITION(TEST_INSTANCE_ID, 3, 5.0f, 5.0f);
    this->sendCmd_RETURN_HOME(TEST_INSTANCE_ID, 4);
    this->runTicks(1);
    ASSERT_CMD_RESPONSE_SIZE(4);
    ASSERT_CMD_RESPONSE(0, FlightCtrlComponentBase::OPCODE_LAND, 1, Fw::CmdResponse::EXECUTION_ERROR);
    ASSERT_CMD_RESPONSE(1, FlightCtrlComponentBase::OPCODE_GOTO_ALTITUDE, 2, Fw::CmdResponse::EXECUTION_ERROR);
    ASSERT_CMD_RESPONSE(2, FlightCtrlComponentBase::OPCODE_GOTO_POSITION, 3, Fw::CmdResponse::EXECUTION_ERROR);
    ASSERT_CMD_RESPONSE(3, FlightCtrlComponentBase::OPCODE_RETURN_HOME, 4, Fw::CmdResponse::EXECUTION_ERROR);
    ASSERT_EVENTS_CommandRefused_SIZE(4);
    ASSERT_EVENTS_CommandRefused(0, FlightMode::LANDED);
    ASSERT_EQ(this->lastMode(), FlightMode::LANDED);
}

void FlightCtrlTester ::testTakeoffRefusedLowBattery() {
    this->m_battery = 20.0f;
    // One tick so that the flight software measures the battery
    this->runTicks(1);
    this->takeoff(3.0f, 1);
    ASSERT_CMD_RESPONSE(0, FlightCtrlComponentBase::OPCODE_TAKEOFF, 1, Fw::CmdResponse::EXECUTION_ERROR);
    ASSERT_EVENTS_TakeoffRefusedBattery(0, 20.0f, 25.0f);
    this->runTicks(3);
    ASSERT_EQ(this->lastMode(), FlightMode::LANDED);
    ASSERT_FLOAT_EQ(this->m_maxAltitude, 0.0f);
}

void FlightCtrlTester ::testTakeoffRefusedSensor() {
    this->m_rangeValid = false;
    this->runTicks(1);
    this->takeoff(3.0f, 1);
    ASSERT_CMD_RESPONSE(0, FlightCtrlComponentBase::OPCODE_TAKEOFF, 1, Fw::CmdResponse::EXECUTION_ERROR);
    ASSERT_EVENTS_TakeoffRefusedSensor(0, SensorId::RANGEFINDER);

    this->m_rangeValid = true;
    this->m_navValid = false;
    this->runTicks(1);
    this->takeoff(3.0f, 2);
    ASSERT_CMD_RESPONSE(1, FlightCtrlComponentBase::OPCODE_TAKEOFF, 2, Fw::CmdResponse::EXECUTION_ERROR);
    ASSERT_EVENTS_TakeoffRefusedSensor(1, SensorId::NAVCAM);
    ASSERT_FLOAT_EQ(this->m_maxAltitude, 0.0f);

    this->m_navValid = true;
    this->runTicks(1);
    this->takeoff(3.0f, 3);
    ASSERT_CMD_RESPONSE(2, FlightCtrlComponentBase::OPCODE_TAKEOFF, 3, Fw::CmdResponse::OK);
}

void FlightCtrlTester ::testEmergencyLanding() {
    this->takeoffAndHover(6.0f);
    this->sendCmd_GOTO_POSITION(TEST_INSTANCE_ID, 1, 40.0f, 0.0f);
    this->runTicks(5);
    ASSERT_EQ(this->lastMode(), FlightMode::CRUISING);

    // Battery drops below the 25% reserve during the cruise
    this->m_battery = 20.0f;
    this->runTicks(1);
    ASSERT_EVENTS_EmergencyLanding_SIZE(1);
    ASSERT_EQ(this->lastMode(), FlightMode::EMERGENCY_LANDING);
    const F32 stopX = this->m_x;

    // Operators cannot override the emergency landing
    this->clearHistory();
    this->sendCmd_GOTO_ALTITUDE(TEST_INSTANCE_ID, 2, 15.0f);
    this->sendCmd_LAND(TEST_INSTANCE_ID, 3);
    this->sendCmd_RETURN_HOME(TEST_INSTANCE_ID, 4);
    this->runTicks(1);
    ASSERT_CMD_RESPONSE(0, FlightCtrlComponentBase::OPCODE_GOTO_ALTITUDE, 2, Fw::CmdResponse::EXECUTION_ERROR);
    ASSERT_CMD_RESPONSE(1, FlightCtrlComponentBase::OPCODE_LAND, 3, Fw::CmdResponse::EXECUTION_ERROR);
    ASSERT_CMD_RESPONSE(2, FlightCtrlComponentBase::OPCODE_RETURN_HOME, 4, Fw::CmdResponse::EXECUTION_ERROR);
    ASSERT_EVENTS_CommandRefused(0, FlightMode::EMERGENCY_LANDING);

    // Lands on the spot (it stops within a couple of meters) instead of continuing
    ASSERT_LT(this->runUntilLanded(30), 30U) << "Emergency landing never completed";
    ASSERT_LE(this->m_touchdownSpeed, 0.55f);
    ASSERT_NEAR(this->m_x, stopX, 3.0f);
    ASSERT_LT(this->m_x, 30.0f);
    this->runTicks(1);
    ASSERT_EQ(this->lastMode(), FlightMode::LANDED);
}

void FlightCtrlTester ::testCrashDetection() {
    this->takeoff(3.0f, 1);
    this->runTicks(2);

    // The vehicle reports a destructive impact
    this->m_crashed = true;
    this->m_onGround = true;
    this->m_z = 0.0f;
    this->m_vz = 0.0f;
    this->runTicks(1);
    ASSERT_EVENTS_VehicleLost_SIZE(1);
    ASSERT_EQ(this->lastMode(), FlightMode::CRASHED);
    ASSERT_FLOAT_EQ(this->m_lastThrust, 0.0f);

    this->clearHistory();
    this->takeoff(3.0f, 2);
    ASSERT_CMD_RESPONSE(0, FlightCtrlComponentBase::OPCODE_TAKEOFF, 2, Fw::CmdResponse::EXECUTION_ERROR);
    ASSERT_EVENTS_CommandRefused(0, FlightMode::CRASHED);

    // Simulation reset: vehicle available again
    this->m_crashed = false;
    this->runTicks(1);
    ASSERT_EVENTS_VehicleRecovered_SIZE(1);
    ASSERT_EQ(this->lastMode(), FlightMode::LANDED);
    this->takeoff(3.0f, 3);
    ASSERT_CMD_RESPONSE(1, FlightCtrlComponentBase::OPCODE_TAKEOFF, 3, Fw::CmdResponse::OK);
}

// ----------------------------------------------------------------------
// Tests: sensors and simulation control
// ----------------------------------------------------------------------

void FlightCtrlTester ::testRangefinderLost() {
    this->takeoffAndHover(6.0f);

    this->m_rangeValid = false;
    this->runTicks(1);
    ASSERT_EVENTS_SensorLost_SIZE(1);
    ASSERT_EVENTS_SensorLost(0, SensorId::RANGEFINDER);
    ASSERT_EVENTS_SensorEmergencyLanding(0, SensorId::RANGEFINDER);
    ASSERT_EQ(this->lastMode(), FlightMode::EMERGENCY_LANDING);
    ASSERT_FALSE(last(this->tlmHistory_RangeValid));

    // Height unknown: fixed thrust below the hover thrust, the descent cannot stall. The thrust gives
    // BLIND_DESCENT_SPEED (0.9 m/s) in the Mars air: about 95% of the hover thrust
    this->runTicks(2);
    const F32 ratio = last(this->tlmHistory_BlindThrustRatio);
    ASSERT_NEAR(ratio, 0.953f, 0.005f);
    ASSERT_NEAR(this->m_lastThrust, ratio * MASS * G / (std::cos(this->m_roll) * std::cos(this->m_pitch)), 1.0e-3f)
        << "Open-loop blind descent";
    ASSERT_LT(this->runUntilLanded(30), 30U) << "Never landed without the rangefinder";
    ASSERT_LE(this->m_touchdownSpeed, 1.2f);
    ASSERT_GT(this->m_touchdownSpeed, 0.3f);
    ASSERT_FALSE(this->m_crashed);
}

void FlightCtrlTester ::testNavcamLost() {
    // Dust raised by the rotors blinds the camera during the final approach: tolerated
    this->takeoffAndHover(5.0f);
    this->sendCmd_LAND(TEST_INSTANCE_ID, 1);
    for (U32 i = 0; (i < 30) && (this->m_z > 1.8f); i++) {
        this->runTicks(1);
    }
    ASSERT_LT(this->m_z, 1.8f);
    this->m_navValid = false;
    ASSERT_LT(this->runUntilLanded(20), 20U);
    ASSERT_EVENTS_SensorLost_SIZE(0);
    ASSERT_LE(this->m_touchdownSpeed, 0.55f);

    // Camera lost at 5 m: a gap of a few seconds is bridged by the navigation filter...
    this->m_navValid = true;
    this->runTicks(1);
    this->clearHistory();
    this->takeoffAndHover(5.0f);
    this->m_navValid = false;
    this->runTicks(1);
    ASSERT_EVENTS_SensorLost_SIZE(0);
    ASSERT_EQ(this->lastMode(), FlightMode::HOVERING);
    // ...beyond NAV_TIMEOUT (3 s) the camera is lost: the vehicle goes a little lower (the camera resolves
    // smaller details) and flies a figure-eight to find ground features again
    this->runTicks(3);
    ASSERT_EVENTS_SensorLost(0, SensorId::NAVCAM);
    ASSERT_EVENTS_NavSearchStarted_SIZE(1);
    ASSERT_NEAR(this->eventHistory_NavSearchStarted->at(0).altitude, 3.5f, 0.01f);
    ASSERT_EQ(this->lastMode(), FlightMode::HOVERING);
    ASSERT_EVENTS_SensorEmergencyLanding_SIZE(0);
    this->runTicks(6);
    ASSERT_LT(this->m_z, 4.3f) << "Lower during the search";
    ASSERT_GT(this->m_z, 2.9f) << "Never below the minimum cruise height";
    // No ground features within NAV_SEARCH_TIME (8 s): it lands
    this->runTicks(3);
    ASSERT_EVENTS_NavSearchFailed_SIZE(1);
    ASSERT_EVENTS_SensorEmergencyLanding(0, SensorId::NAVCAM);
    ASSERT_EQ(this->lastMode(), FlightMode::EMERGENCY_LANDING);

    // The camera comes back during the descent: reported, the landing goes on
    this->m_navValid = true;
    this->runTicks(1);
    ASSERT_EVENTS_SensorRecovered(0, SensorId::NAVCAM);
    ASSERT_LT(this->runUntilLanded(30), 30U);
    ASSERT_FALSE(this->m_crashed);
}

void FlightCtrlTester ::testRangeTiltCorrection() {
    this->takeoffAndHover(5.0f);
    // Strong acceleration towards the waypoint: the vehicle tilts by more than 20 deg
    this->sendCmd_GOTO_POSITION(TEST_INSTANCE_ID, 1, 30.0f, 0.0f);
    this->runTicks(1);
    ASSERT_GT(std::fabs(last(this->tlmHistory_Pitch)), 10.0f);
    // The slant range is longer than the height, the estimate is not
    ASSERT_NEAR(last(this->tlmHistory_MeasuredAgl), this->m_z, 0.1f);
    ASSERT_NEAR(this->m_z, 5.0f, 0.3f);
}

void FlightCtrlTester ::testPausedWorld() {
    this->takeoffAndHover(5.0f);
    this->runTicks(2);
    const F32 flightTime = last(this->tlmHistory_FlightTime);

    // Frozen world: same sample over and over
    this->m_paused = true;
    this->runTicks(5);
    ASSERT_FLOAT_EQ(last(this->tlmHistory_FlightTime), flightTime) << "Time must not run while paused";
    ASSERT_EQ(this->lastMode(), FlightMode::HOVERING);
    ASSERT_NEAR(this->m_z, 5.0f, ALTITUDE_TOLERANCE);

    // Commands are still accepted; the vehicle reacts once the world resumes
    this->sendCmd_LAND(TEST_INSTANCE_ID, 1);
    this->runTicks(1);
    ASSERT_CMD_RESPONSE(0, FlightCtrlComponentBase::OPCODE_LAND, 1, Fw::CmdResponse::OK);
    ASSERT_EQ(this->lastMode(), FlightMode::LANDING);
    ASSERT_NEAR(this->m_z, 5.0f, ALTITUDE_TOLERANCE);

    this->m_paused = false;
    ASSERT_LT(this->runUntilLanded(30), 30U);
    ASSERT_GT(last(this->tlmHistory_FlightTime), flightTime + 5.0f);
}

void FlightCtrlTester ::testTakeoffAborted() {
    // Like on the Moon: the rotors spin but produce no thrust
    this->m_thrustScale = 0.0f;
    this->takeoff(3.0f, 1);
    ASSERT_CMD_RESPONSE(0, FlightCtrlComponentBase::OPCODE_TAKEOFF, 1, Fw::CmdResponse::OK);
    // Just after the power-on the rotors stay idle during the IMU calibration (4.5 s), then the
    // takeoff timeout (8 s) starts
    this->runTicks(3);
    ASSERT_EQ(this->lastMode(), FlightMode::CLIMBING);
    ASSERT_FLOAT_EQ(this->m_lastThrust, 0.0f) << "Rotors idle during the IMU calibration";
    this->runTicks(5);
    ASSERT_EQ(this->lastMode(), FlightMode::CLIMBING) << "Still trying within the timeout";
    ASSERT_GT(this->m_lastThrust, 0.0f);
    this->runTicks(6);
    ASSERT_EVENTS_TakeoffAborted_SIZE(1);
    ASSERT_GT(this->eventHistory_TakeoffAborted->at(0).elapsed, 8.0f);
    ASSERT_EQ(this->lastMode(), FlightMode::LANDED);
    ASSERT_FLOAT_EQ(this->m_lastThrust, 0.0f) << "Rotors stopped";
    ASSERT_EVENTS_Landed_SIZE(0);
    ASSERT_FLOAT_EQ(this->m_maxAltitude, 0.0f);
}

void FlightCtrlTester ::testWorldResetInFlight() {
    this->takeoffAndHover(5.0f);
    this->sendCmd_GOTO_POSITION(TEST_INSTANCE_ID, 1, 20.0f, 0.0f);
    this->runTicks(3);
    ASSERT_EQ(this->lastMode(), FlightMode::CRUISING);

    // SIM_RESET: the vehicle is back on the pad and its clock restarts
    this->m_time = 0.0;
    this->m_x = 0.0f;
    this->m_y = 0.0f;
    this->m_z = this->groundAt(0.0f);
    this->m_vx = 0.0f;
    this->m_vy = 0.0f;
    this->m_vz = 0.0f;
    this->m_roll = 0.0f;
    this->m_pitch = 0.0f;
    this->m_yaw = 0.0f;
    this->m_p = 0.0f;
    this->m_q = 0.0f;
    this->m_r = 0.0f;
    this->m_onGround = true;
    this->clearHistory();
    this->runTicks(2);
    ASSERT_EQ(this->lastMode(), FlightMode::LANDED);
    ASSERT_FLOAT_EQ(this->m_lastThrust, 0.0f) << "Rotors idle after the reset";
    ASSERT_TRUE(this->m_onGround);
    ASSERT_EVENTS_Landed_SIZE(0);

    // A new flight starts from the pad, with home at the pad
    this->takeoff(3.0f, 2);
    ASSERT_LT(this->runUntilHovering(30), 30U);
    ASSERT_NEAR(this->m_x, 0.0f, 0.5f);
    ASSERT_NEAR(this->m_status.get_x(), 0.0f, 0.5f);
}

void FlightCtrlTester ::testCommandsDuringCalibration() {
    // Just after the power-on the rotors wait for the IMU calibration
    this->takeoff(5.0f, 1);
    ASSERT_EQ(this->lastMode(), FlightMode::CLIMBING);
    ASSERT_TRUE(this->m_onGround);

    // No cruise before the liftoff
    this->sendCmd_GOTO_POSITION(TEST_INSTANCE_ID, 2, 10.0f, 0.0f);
    this->runTicks(1);
    ASSERT_CMD_RESPONSE(1, FlightCtrlComponentBase::OPCODE_GOTO_POSITION, 2, Fw::CmdResponse::EXECUTION_ERROR);
    ASSERT_EQ(this->lastMode(), FlightMode::CLIMBING);
    ASSERT_TRUE(this->m_onGround);

    // LAND on the pad cancels the takeoff: no flight is counted
    this->sendCmd_LAND(TEST_INSTANCE_ID, 3);
    this->runTicks(1);
    ASSERT_CMD_RESPONSE(2, FlightCtrlComponentBase::OPCODE_LAND, 3, Fw::CmdResponse::OK);
    ASSERT_EQ(this->lastMode(), FlightMode::LANDED);
    ASSERT_EVENTS_Landed_SIZE(0);
    ASSERT_FLOAT_EQ(this->m_lastThrust, 0.0f);
    ASSERT_FLOAT_EQ(this->m_maxAltitude, 0.0f);
}

// ----------------------------------------------------------------------
// Tests: navigation filter
// ----------------------------------------------------------------------

void FlightCtrlTester ::testGyroCalibration() {
    // Biased gyros (0.57, -0.46, 0.29 deg/s): calibrated while the vehicle rests on the pad
    this->m_gyroBias[0] = 0.010f;
    this->m_gyroBias[1] = -0.008f;
    this->m_gyroBias[2] = 0.005f;
    this->runTicks(8);
    ASSERT_NEAR(last(this->tlmHistory_GyroBiasX), 0.573f, 0.03f);
    ASSERT_NEAR(last(this->tlmHistory_GyroBiasY), -0.458f, 0.03f);
    ASSERT_NEAR(last(this->tlmHistory_GyroBiasZ), 0.286f, 0.03f);

    // The vehicle then hovers level and in place
    this->takeoffAndHover(5.0f);
    this->runTicks(10);
    ASSERT_LT(std::fabs(this->m_roll) / 0.01745f, 0.5f);
    ASSERT_LT(std::fabs(this->m_pitch) / 0.01745f, 0.5f);
    ASSERT_NEAR(this->m_x, 0.0f, 0.15f);
    ASSERT_NEAR(this->m_y, 0.0f, 0.15f);
}

void FlightCtrlTester ::testSunHeading() {
    // The vehicle rests on the pad turned by 20 deg: without a heading reference the filter does not
    // know it (it starts at 0, the camera only measures the changes)
    this->m_yaw = 0.349f;
    this->runTicks(3);
    ASSERT_NEAR(last(this->tlmHistory_Heading), 0.0f, 1.0f);
    // In daylight the sun sensor gives the heading: aligned before the takeoff
    this->m_sunValid = true;
    this->runTicks(6);
    ASSERT_NEAR(last(this->tlmHistory_Heading), 20.0f, 1.0f);
    // ...so that a flight to the east goes east
    this->takeoffAndHover(5.0f);
    this->sendCmd_GOTO_POSITION(TEST_INSTANCE_ID, 1, 10.0f, 0.0f);
    for (U32 i = 0; (i < 40) && (this->eventHistory_WaypointReached->size() == 0); i++) {
        this->runTicks(1);
    }
    ASSERT_EVENTS_WaypointReached_SIZE(1);
    ASSERT_NEAR(this->m_x, 10.0f, 0.5f);
    ASSERT_NEAR(this->m_y, 0.0f, 0.5f);
}

void FlightCtrlTester ::testHeadingFromGround() {
    // No sun sensor (Ingenuity): the vehicle rests turned by 20 deg, the ground team gives the heading
    this->m_yaw = 0.349f;
    this->runTicks(3);
    ASSERT_NEAR(last(this->tlmHistory_Heading), 0.0f, 1.0f);
    this->sendCmd_SET_HEADING(TEST_INSTANCE_ID, 1, 20.0f);
    this->runTicks(2);
    ASSERT_CMD_RESPONSE(0, FlightCtrlComponentBase::OPCODE_SET_HEADING, 1, Fw::CmdResponse::OK);
    ASSERT_EVENTS_HeadingSet(0, 20.0f);
    ASSERT_NEAR(last(this->tlmHistory_Heading), 20.0f, 1.0f);
    // ...so that a flight to the east goes east
    this->clearHistory();
    this->takeoffAndHover(5.0f);
    this->sendCmd_GOTO_POSITION(TEST_INSTANCE_ID, 2, 10.0f, 0.0f);
    for (U32 i = 0; (i < 40) && (this->eventHistory_WaypointReached->size() == 0); i++) {
        this->runTicks(1);
    }
    ASSERT_EVENTS_WaypointReached_SIZE(1);
    ASSERT_NEAR(this->m_y, 0.0f, 0.5f);
    // Not in flight
    this->clearHistory();
    this->sendCmd_SET_HEADING(TEST_INSTANCE_ID, 3, 0.0f);
    this->runTicks(1);
    ASSERT_CMD_RESPONSE(0, FlightCtrlComponentBase::OPCODE_SET_HEADING, 3, Fw::CmdResponse::EXECUTION_ERROR);
    ASSERT_EVENTS_CommandRefused_SIZE(1);
}

void FlightCtrlTester ::testGroundValues() {
    // Ingenuity: no air data sensors, values loaded from the ground. The team loaded a wrong gravity
    this->m_airData = false;
    this->paramSet_AUTO_ADAPT(0, Fw::ParamValid::VALID);
    this->paramSend_AUTO_ADAPT(TEST_INSTANCE_ID, 10);
    this->paramSet_GRAVITY(3.4f, Fw::ParamValid::VALID);
    this->paramSend_GRAVITY(TEST_INSTANCE_ID, 11);
    this->paramSet_AIR_DENSITY(0.015f, Fw::ParamValid::VALID);
    this->paramSend_AIR_DENSITY(TEST_INSTANCE_ID, 12);
    this->runTicks(3);
    // The performance model uses the loaded values, the measured gravity is only reported
    ASSERT_NEAR(last(this->tlmHistory_AirDensity), 0.015f, 1.0e-4f);
    ASSERT_NEAR(last(this->tlmHistory_MeasuredGravity), G, 0.02f);
    this->clearHistory();
    this->sendCmd_TAKEOFF(TEST_INSTANCE_ID, 13, 5.0f);
    this->runTicks(1);
    ASSERT_EVENTS_ParameterMismatch_SIZE(1);
    const auto& mismatch = this->eventHistory_ParameterMismatch->at(0);
    ASSERT_STREQ(mismatch.quantity.toChar(), "gravity");
    ASSERT_NEAR(mismatch.measured, G, 0.02f);
    ASSERT_NEAR(mismatch.loaded, 3.4f, 1.0e-4f);
    // (the loaded gravity is off by 9%: the thrust is computed too low, but the height loop and the
    // rangefinder still bring the vehicle close to its height, a little lower)
    this->runTicks(20);
    ASSERT_NEAR(this->m_z, 5.0f, 0.6f);
    ASSERT_FALSE(this->m_crashed);
    // With AUTO_ADAPT 1 and air data sensors the measured values are used, no warning
    this->m_airData = true;
    this->paramSet_AUTO_ADAPT(1, Fw::ParamValid::VALID);
    this->paramSend_AUTO_ADAPT(TEST_INSTANCE_ID, 14);
    this->runTicks(2);
    ASSERT_NEAR(last(this->tlmHistory_AirDensity), MARS_AIR_DENSITY, 5.0e-4f);
}

void FlightCtrlTester ::testQuadcopterModel() {
    // The model of the Mars drone: four rotors of 0.55 m side by side (no coaxial loss), 3 kg
    this->paramSet_ROTOR_COUNT(4, Fw::ParamValid::VALID);
    this->paramSend_ROTOR_COUNT(TEST_INSTANCE_ID, 10);
    this->paramSet_ROTOR_RADIUS(0.55f, Fw::ParamValid::VALID);
    this->paramSend_ROTOR_RADIUS(TEST_INSTANCE_ID, 11);
    this->paramSet_VEHICLE_MASS(3.0f, Fw::ParamValid::VALID);
    this->paramSend_VEHICLE_MASS(TEST_INSTANCE_ID, 12);
    this->paramSet_MAX_ROTOR_RPM(3200.0f, Fw::ParamValid::VALID);
    this->paramSend_MAX_ROTOR_RPM(TEST_INSTANCE_ID, 13);
    this->runTicks(3);
    const F32 area = 4.0f * 3.14159265f * 0.55f * 0.55f;
    const F32 tip = std::sqrt(3.0f * G / (0.0085f * MARS_AIR_DENSITY * area));
    ASSERT_NEAR(last(this->tlmHistory_HoverRpm), tip / 0.55f * 60.0f / (2.0f * 3.14159265f), 30.0f);
    const F32 maxTip = 3200.0f * 2.0f * 3.14159265f / 60.0f * 0.55f;
    ASSERT_NEAR(last(this->tlmHistory_ThrustMargin), (maxTip / tip) * (maxTip / tip), 0.03f);
}

void FlightCtrlTester ::testNavReturnFromSand() {
    this->paramSet_NAV_LOST_ACTION(1, Fw::ParamValid::VALID);
    this->paramSend_NAV_LOST_ACTION(TEST_INSTANCE_ID, 10);
    // A sand field starts 12 m east of the pad
    this->m_sandX = 12.0f;
    this->sendCmd_ROUTE_ADD(TEST_INSTANCE_ID, 11, 25.0f, 0.0f, 5.0f);
    this->runTicks(1);
    this->clearHistory();
    this->takeoffAndHover(5.0f);
    this->sendCmd_ROUTE_START(TEST_INSTANCE_ID, 12);
    for (U32 i = 0; (i < 40) && (this->eventHistory_NavReturnStarted->size() == 0); i++) {
        this->runTicks(1);
    }
    ASSERT_EVENTS_NavReturnStarted_SIZE(1);
    ASSERT_EVENTS_RouteAbandoned_SIZE(1);
    ASSERT_GT(this->m_x, 12.0f);
    ASSERT_TRUE(last(this->tlmHistory_NavReturning));
    // Back over textured ground: the vehicle stops there, hovering, waiting for a command
    for (U32 i = 0; (i < 40) && (this->eventHistory_NavReturnSucceeded->size() == 0); i++) {
        this->runTicks(1);
    }
    ASSERT_EVENTS_NavReturnSucceeded_SIZE(1);
    ASSERT_EQ(this->lastMode(), FlightMode::HOVERING);
    ASSERT_FALSE(last(this->tlmHistory_NavReturning));
    this->runTicks(5);
    ASSERT_LT(this->m_x, 12.0f) << "Hovering out of the sand field";
    ASSERT_GT(this->m_x, 8.0f);
    ASSERT_NEAR(this->m_z, 5.0f, 0.4f);
    ASSERT_EQ(this->lastMode(), FlightMode::HOVERING);
    ASSERT_EVENTS_NavSearchStarted_SIZE(0);
    ASSERT_EVENTS_SensorEmergencyLanding_SIZE(0);
}

void FlightCtrlTester ::testNavReturnThenSearch() {
    this->paramSet_NAV_LOST_ACTION(1, Fw::ParamValid::VALID);
    this->paramSend_NAV_LOST_ACTION(TEST_INSTANCE_ID, 10);
    this->m_sandX = 12.0f;
    this->runTicks(1);
    this->clearHistory();
    this->takeoffAndHover(5.0f);
    this->clearHistory();
    this->sendCmd_GOTO_POSITION(TEST_INSTANCE_ID, 12, 25.0f, 0.0f);
    for (U32 i = 0; (i < 40) && (this->eventHistory_NavReturnStarted->size() == 0); i++) {
        this->runTicks(1);
    }
    ASSERT_EVENTS_NavReturnStarted_SIZE(1);
    // The camera fails altogether: back at the point there is nothing to see either
    this->m_navValid = false;
    for (U32 i = 0; (i < 40) && (this->eventHistory_NavReturnFailed->size() == 0); i++) {
        this->runTicks(1);
    }
    ASSERT_EVENTS_NavReturnFailed_SIZE(1);
    ASSERT_EVENTS_NavSearchStarted_SIZE(1);
    ASSERT_LT(this->m_x, 11.5f) << "Flown back on the dead reckoning, beyond the edge of the sand";
    // ...then the usual end: no features, emergency landing
    ASSERT_LT(this->runUntilLanded(40), 40U);
    ASSERT_EVENTS_NavSearchFailed_SIZE(1);
    ASSERT_FALSE(this->m_crashed);
}

void FlightCtrlTester ::testLowBatteryReturnHome() {
    this->paramSet_LOW_BATTERY_ACTION(1, Fw::ParamValid::VALID);
    this->paramSend_LOW_BATTERY_ACTION(TEST_INSTANCE_ID, 10);
    this->runTicks(1);
    this->clearHistory();
    this->takeoffAndHover(5.0f);
    this->sendCmd_GOTO_POSITION(TEST_INSTANCE_ID, 1, 30.0f, 0.0f);
    this->runTicks(10);
    ASSERT_EQ(this->lastMode(), FlightMode::CRUISING);
    // Below the 25% reserve (above the 12% critical level): home, then a normal landing there
    this->m_battery = 20.0f;
    this->runTicks(1);
    ASSERT_EVENTS_LowBatteryReturnHome_SIZE(1);
    ASSERT_GT(this->eventHistory_LowBatteryReturnHome->at(0).distance, 5.0f);
    ASSERT_EVENTS_EmergencyLanding_SIZE(0);
    ASSERT_EQ(this->lastMode(), FlightMode::CRUISING);
    ASSERT_LT(this->runUntilLanded(90), 90U) << "Never landed at home";
    ASSERT_EVENTS_EmergencyLanding_SIZE(0);
    ASSERT_LT(std::hypot(this->m_x, this->m_y), 1.0f) << "Landed at home";
    ASSERT_LE(this->m_touchdownSpeed, 0.55f);
    ASSERT_FALSE(this->m_crashed);
}

void FlightCtrlTester ::testLowBatteryCritical() {
    this->paramSet_LOW_BATTERY_ACTION(1, Fw::ParamValid::VALID);
    this->paramSend_LOW_BATTERY_ACTION(TEST_INSTANCE_ID, 10);
    this->runTicks(1);
    this->clearHistory();
    this->takeoffAndHover(5.0f);
    this->sendCmd_GOTO_POSITION(TEST_INSTANCE_ID, 1, 30.0f, 0.0f);
    this->runTicks(10);
    // On the way home the battery falls below the critical level: it lands where it is
    this->m_battery = 20.0f;
    this->runTicks(2);
    ASSERT_EVENTS_LowBatteryReturnHome_SIZE(1);
    this->m_battery = 10.0f;
    this->runTicks(1);
    ASSERT_EVENTS_EmergencyLanding_SIZE(1);
    ASSERT_EQ(this->lastMode(), FlightMode::EMERGENCY_LANDING);
    ASSERT_LT(this->runUntilLanded(30), 30U);
    ASSERT_GT(this->m_x, 5.0f) << "Landed on the way, not at home";

    // The other rule (LOW_BATTERY_ACTION 0, the default): it lands at once, below the reserve
    this->paramSet_LOW_BATTERY_ACTION(0, Fw::ParamValid::VALID);
    this->paramSend_LOW_BATTERY_ACTION(TEST_INSTANCE_ID, 11);
    this->m_battery = 100.0f;
    this->runTicks(1);
    this->clearHistory();
    this->takeoffAndHover(5.0f);
    this->m_battery = 20.0f;
    this->runTicks(1);
    ASSERT_EVENTS_LowBatteryReturnHome_SIZE(0);
    ASSERT_EVENTS_EmergencyLanding_SIZE(1);
}

void FlightCtrlTester ::testNavLostLandAtOnce() {
    this->paramSet_NAV_LOST_ACTION(2, Fw::ParamValid::VALID);
    this->paramSend_NAV_LOST_ACTION(TEST_INSTANCE_ID, 10);
    this->runTicks(1);
    this->clearHistory();
    this->takeoffAndHover(5.0f);
    // Camera lost beyond NAV_TIMEOUT: no search, an emergency landing where it is
    this->m_navValid = false;
    this->runTicks(4);
    ASSERT_EVENTS_SensorLost(0, SensorId::NAVCAM);
    ASSERT_EVENTS_NavSearchStarted_SIZE(0);
    ASSERT_EVENTS_NavReturnStarted_SIZE(0);
    ASSERT_EVENTS_SensorEmergencyLanding(0, SensorId::NAVCAM);
    ASSERT_LT(this->runUntilLanded(30), 30U);
    ASSERT_FALSE(this->m_crashed);
}

void FlightCtrlTester ::testGyroBiasInFlight() {
    this->takeoffAndHover(5.0f);
    // A pitch gyro bias of 0.57 deg/s appears in flight (temperature change): without a correction
    // the estimated pitch would drift by 17 deg in 30 s
    this->m_gyroBias[1] = 0.010f;
    this->runTicks(40);
    // The visual odometry sees the vehicle accelerate: the tilt is corrected at once, the bias slowly
    // (the filter trusts the calibration made on the ground and does not chase the odometry noise)
    ASSERT_GT(last(this->tlmHistory_GyroBiasY), 0.15f);
    this->runTicks(80);
    ASSERT_NEAR(last(this->tlmHistory_GyroBiasY), 0.573f, 0.15f);
    // ...the vehicle stays level and in place
    ASSERT_LT(std::fabs(this->m_pitch) / 0.01745f, 1.5f);
    ASSERT_NEAR(this->m_x, 0.0f, 0.6f);
    ASSERT_NEAR(this->m_z, 5.0f, 0.3f);
    ASSERT_EQ(this->lastMode(), FlightMode::HOVERING);
}

void FlightCtrlTester ::testRoute() {
    // A route planned on the ground, flown after the takeoff, each leg at its own height
    this->sendCmd_ROUTE_ADD(TEST_INSTANCE_ID, 1, 10.0f, 0.0f, 4.0f);
    this->sendCmd_ROUTE_ADD(TEST_INSTANCE_ID, 2, 10.0f, 10.0f, 7.0f);
    this->sendCmd_ROUTE_ADD(TEST_INSTANCE_ID, 3, 0.0f, 10.0f, 5.0f);
    this->runTicks(1);
    ASSERT_EVENTS_RoutePointAdded_SIZE(3);
    ASSERT_EQ(last(this->tlmHistory_RouteLength), 3U);
    this->clearHistory();
    this->takeoffAndHover(5.0f);

    this->sendCmd_ROUTE_START(TEST_INSTANCE_ID, 4);
    this->runTicks(1);
    ASSERT_EVENTS_RouteStarted(0, 3U);
    ASSERT_EVENTS_RouteLegStarted_SIZE(1);
    ASSERT_EQ(this->lastMode(), FlightMode::CRUISING);
    // Second leg: on the way to (10, 10) at 7 m
    F32 firstLegHeight = this->m_z;
    for (U32 i = 0; (i < 60) && (this->eventHistory_RouteLegStarted->size() < 2); i++) {
        firstLegHeight = this->m_z;
        this->runTicks(1);
    }
    ASSERT_EVENTS_RouteLegStarted(1, 2U, 10.0f, 10.0f, 7.0f);
    ASSERT_NEAR(this->m_x, 10.0f, 0.5f);
    ASSERT_NEAR(firstLegHeight, 4.0f, 0.3f) << "First leg flown at 4 m";
    // End of the route: hovering at the last point, at its height
    for (U32 i = 0; (i < 90) && (this->eventHistory_RouteCompleted->size() == 0); i++) {
        this->runTicks(1);
    }
    ASSERT_EVENTS_RouteCompleted(0, 3U);
    ASSERT_EQ(this->lastMode(), FlightMode::HOVERING);
    ASSERT_NEAR(this->m_x, 0.0f, 0.5f);
    ASSERT_NEAR(this->m_y, 10.0f, 0.5f);
    this->runTicks(3);
    ASSERT_NEAR(this->m_z, 5.0f, 0.3f);
    ASSERT_EQ(last(this->tlmHistory_RouteIndex), 0U);
    ASSERT_EVENTS_RouteAbandoned_SIZE(0);
}

void FlightCtrlTester ::testRouteActions() {
    // Refused without a point, and out of range
    this->sendCmd_ROUTE_POINT_ACTION(TEST_INSTANCE_ID, 1, MissionTestKit::RouteAction::HOLD, 3.0f);
    this->runTicks(1);
    ASSERT_EVENTS_RouteActionRefused_SIZE(1);
    // A route planned with an action at every point: hold 3 s, a full turn, a picture, land
    this->sendCmd_ROUTE_ADD(TEST_INSTANCE_ID, 2, 8.0f, 0.0f, 5.0f);
    this->sendCmd_ROUTE_POINT_ACTION(TEST_INSTANCE_ID, 3, MissionTestKit::RouteAction::HOLD, 0.0f);  // (refused: 0 s)
    this->sendCmd_ROUTE_POINT_ACTION(TEST_INSTANCE_ID, 4, MissionTestKit::RouteAction::HOLD, 3.0f);
    this->sendCmd_ROUTE_ADD(TEST_INSTANCE_ID, 5, 8.0f, 8.0f, 5.0f);
    this->sendCmd_ROUTE_POINT_ACTION(TEST_INSTANCE_ID, 6, MissionTestKit::RouteAction::LOOK_AROUND, 0.0f);
    this->sendCmd_ROUTE_ADD(TEST_INSTANCE_ID, 7, 0.0f, 8.0f, 5.0f);
    this->sendCmd_ROUTE_POINT_ACTION(TEST_INSTANCE_ID, 8, MissionTestKit::RouteAction::PHOTO, 0.0f);
    this->sendCmd_ROUTE_ADD(TEST_INSTANCE_ID, 9, 0.0f, 0.0f, 5.0f);
    this->sendCmd_ROUTE_POINT_ACTION(TEST_INSTANCE_ID, 10, MissionTestKit::RouteAction::LAND, 0.0f);
    this->runTicks(1);
    ASSERT_EVENTS_RouteActionRefused_SIZE(2);
    ASSERT_EVENTS_RouteActionSet_SIZE(4);
    this->clearHistory();
    this->takeoffAndHover(5.0f);
    this->sendCmd_ROUTE_START(TEST_INSTANCE_ID, 11);

    // Point 1: hovers there 3 s
    for (U32 i = 0; (i < 40) && (this->eventHistory_RouteActionStarted->size() == 0); i++) {
        this->runTicks(1);
    }
    ASSERT_EVENTS_RouteActionStarted(0, 1U, MissionTestKit::RouteAction::HOLD);
    ASSERT_EQ(last(this->tlmHistory_RouteActionNow), MissionTestKit::RouteAction::HOLD);
    this->runTicks(2);
    ASSERT_NEAR(this->m_x, 8.0f, 0.5f);
    ASSERT_NEAR(this->m_y, 0.0f, 0.5f);
    ASSERT_EVENTS_RouteActionDone_SIZE(0);
    this->runTicks(2);
    ASSERT_EVENTS_RouteActionDone(0, 1U, MissionTestKit::RouteAction::HOLD);

    // Point 2: a full turn in place (30 deg/s: 12 s)
    for (U32 i = 0; (i < 40) && (this->eventHistory_RouteActionStarted->size() < 2); i++) {
        this->runTicks(1);
    }
    ASSERT_EVENTS_RouteActionStarted(1, 2U, MissionTestKit::RouteAction::LOOK_AROUND);
    const F32 yaw0 = this->m_yaw;
    F32 turned = 0.0f;
    for (U32 i = 0; (i < 30) && (this->eventHistory_RouteActionDone->size() < 2); i++) {
        this->runTicks(1);
        turned = std::max(turned, this->m_yaw - yaw0);
        ASSERT_NEAR(this->m_x, 8.0f, 0.6f) << "Turning in place";
    }
    ASSERT_EVENTS_RouteActionDone(1, 2U, MissionTestKit::RouteAction::LOOK_AROUND);
    ASSERT_GT(turned, 6.0f) << "A full turn";

    // Point 3: a picture, taken while hovering steady
    for (U32 i = 0; (i < 40) && (this->eventHistory_PhotoRequested->size() == 0); i++) {
        this->runTicks(1);
    }
    ASSERT_EVENTS_PhotoRequested(0, 1U);
    ASSERT_EQ(this->m_status.get_photos(), 1U) << "The trigger reaches the camera";
    ASSERT_NEAR(this->m_x, 0.0f, 0.5f);
    ASSERT_NEAR(this->m_y, 8.0f, 0.5f);

    // Point 4: the route ends with a landing there
    ASSERT_LT(this->runUntilLanded(60), 60U);
    ASSERT_EVENTS_RouteCompleted_SIZE(1);
    ASSERT_NEAR(this->m_x, 0.0f, 0.6f);
    ASSERT_NEAR(this->m_y, 0.0f, 0.6f);
    ASSERT_FALSE(this->m_crashed);
    // A picture on request, on the ground too
    this->sendCmd_TAKE_PHOTO(TEST_INSTANCE_ID, 12);
    this->runTicks(1);
    ASSERT_EQ(last(this->tlmHistory_PhotoCount), 2U);
}

void FlightCtrlTester ::testLandWhileCruising() {
    // LAND at cruise speed: the vehicle stops ahead (it does not fly back), then comes down
    this->takeoffAndHover(5.0f);
    this->sendCmd_GOTO_POSITION(TEST_INSTANCE_ID, 1, 40.0f, 0.0f);
    this->runTicks(8);
    ASSERT_GT(this->m_vx, 1.5f) << "Cruising";
    const F32 x0 = this->m_x;
    this->sendCmd_LAND(TEST_INSTANCE_ID, 2);
    F32 farthest = x0;
    F32 heightWhileMoving = this->m_z;
    for (U32 i = 0; (i < 40) && (this->eventHistory_Landed->size() == 0); i++) {
        this->runTicks(1);
        farthest = std::max(farthest, this->m_x);
        if (std::fabs(this->m_vx) > 0.5f) {
            heightWhileMoving = std::min(heightWhileMoving, this->m_z);
        }
    }
    ASSERT_EVENTS_Landed_SIZE(1);
    ASSERT_GT(heightWhileMoving, 4.0f) << "No descent while braking";
    ASSERT_GT(this->m_x, x0) << "Stopped ahead of where the command found it";
    ASSERT_GT(this->m_x, farthest - 0.5f) << "Not flown back";
    ASSERT_LE(this->m_touchdownSpeed, 0.6f);
    ASSERT_FALSE(this->m_crashed);
}

void FlightCtrlTester ::testRouteValidation() {
    // Points outside the geofence or below the minimum cruise height are refused
    this->sendCmd_ROUTE_ADD(TEST_INSTANCE_ID, 1, 120.0f, 0.0f, 5.0f);
    this->sendCmd_ROUTE_ADD(TEST_INSTANCE_ID, 2, 10.0f, 0.0f, 2.0f);
    this->runTicks(1);
    ASSERT_EVENTS_GeofenceViolation_SIZE(1);
    ASSERT_EVENTS_CruiseAltitudeTooLow_SIZE(1);
    ASSERT_EVENTS_RoutePointAdded_SIZE(0);
    // Not on the ground, not with an empty route
    this->sendCmd_ROUTE_START(TEST_INSTANCE_ID, 3);
    this->runTicks(1);
    ASSERT_CMD_RESPONSE(2, FlightCtrlComponentBase::OPCODE_ROUTE_START, 3, Fw::CmdResponse::EXECUTION_ERROR);
    this->clearHistory();
    this->takeoffAndHover(5.0f);
    this->sendCmd_ROUTE_START(TEST_INSTANCE_ID, 4);
    this->runTicks(1);
    ASSERT_EVENTS_RouteEmpty_SIZE(1);
    // At most MAX_ROUTE_POINTS points
    for (U32 i = 0; i < FlightCtrl::MAX_ROUTE_POINTS + 1; i++) {
        this->sendCmd_ROUTE_ADD(TEST_INSTANCE_ID, 10 + i, static_cast<F32>(i), 5.0f, 5.0f);
        this->runTicks(1);
    }
    ASSERT_EVENTS_RoutePointAdded_SIZE(FlightCtrl::MAX_ROUTE_POINTS);
    ASSERT_EVENTS_RouteFull_SIZE(1);
    // Clearing a route in progress: the vehicle stops where it is
    this->sendCmd_ROUTE_START(TEST_INSTANCE_ID, 40);
    this->runTicks(2);
    ASSERT_EQ(this->lastMode(), FlightMode::CRUISING);
    this->sendCmd_ROUTE_CLEAR(TEST_INSTANCE_ID, 41);
    this->runTicks(1);
    ASSERT_EVENTS_RouteAbandoned_SIZE(1);
    ASSERT_EVENTS_RouteCleared_SIZE(1);
    ASSERT_EQ(this->lastMode(), FlightMode::HOVERING);
    ASSERT_EQ(last(this->tlmHistory_RouteLength), 0U);
}

void FlightCtrlTester ::testNavSearchRecovery() {
    // Camera lost on the way to the second point of a route, found again during the search
    this->sendCmd_ROUTE_ADD(TEST_INSTANCE_ID, 1, 15.0f, 0.0f, 5.0f);
    this->sendCmd_ROUTE_ADD(TEST_INSTANCE_ID, 2, 15.0f, 15.0f, 5.0f);
    this->runTicks(1);
    this->clearHistory();
    this->takeoffAndHover(5.0f);
    this->sendCmd_ROUTE_START(TEST_INSTANCE_ID, 3);
    for (U32 i = 0; (i < 60) && (this->eventHistory_RouteLegStarted->size() < 2); i++) {
        this->runTicks(1);
    }
    this->runTicks(2);
    this->m_navValid = false;
    this->runTicks(6);
    ASSERT_EVENTS_NavSearchStarted_SIZE(1);
    ASSERT_TRUE(last(this->tlmHistory_NavSearching));
    // Commands needing the position are refused without the camera
    this->sendCmd_GOTO_POSITION(TEST_INSTANCE_ID, 4, 0.0f, 0.0f);
    this->runTicks(1);
    ASSERT_EVENTS_CommandRefused_SIZE(1);
    // Features found again: after NAV_STABLE_TIME (2 s) of steady tracking the route resumes and completes
    this->m_navValid = true;
    this->runTicks(1);
    ASSERT_EVENTS_NavSearchSucceeded_SIZE(0);
    this->runTicks(2);
    ASSERT_EVENTS_NavSearchSucceeded_SIZE(1);
    ASSERT_EQ(this->lastMode(), FlightMode::CRUISING);
    for (U32 i = 0; (i < 60) && (this->eventHistory_RouteCompleted->size() == 0); i++) {
        this->runTicks(1);
    }
    ASSERT_EVENTS_RouteCompleted_SIZE(1);
    ASSERT_NEAR(this->m_x, 15.0f, 0.6f);
    ASSERT_NEAR(this->m_y, 15.0f, 0.6f);
    this->runTicks(4);
    ASSERT_NEAR(this->m_z, 5.0f, 0.4f) << "Back at the height of the route after the search";
    ASSERT_EVENTS_SensorEmergencyLanding_SIZE(0);
}

void FlightCtrlTester ::testNavSearchFlicker() {
    // Over poor texture the camera comes and goes: single good seconds do not end the search,
    // and its time limit holds
    this->takeoffAndHover(5.0f);
    this->m_navValid = false;
    this->runTicks(6);
    ASSERT_EVENTS_NavSearchStarted_SIZE(1);
    for (U32 i = 0; i < 8; i++) {
        this->m_navValid = ((i % 2) == 0);
        this->runTicks(1);
    }
    ASSERT_EVENTS_NavSearchSucceeded_SIZE(0);
    ASSERT_EVENTS_NavSearchFailed_SIZE(1);
    ASSERT_EVENTS_SensorEmergencyLanding(0, SensorId::NAVCAM);
    ASSERT_EQ(this->lastMode(), FlightMode::EMERGENCY_LANDING);
}

void FlightCtrlTester ::testNavSearchBudget() {
    // The camera found again and soon lost again: the new search goes on with the time left
    // (NAV_SEARCH_TIME is not given again within SEARCH_BUDGET_RESET)
    this->takeoffAndHover(5.0f);
    this->m_navValid = false;
    this->runTicks(6);
    this->m_navValid = true;
    this->runTicks(3);
    ASSERT_EVENTS_NavSearchSucceeded_SIZE(1);
    this->m_navValid = false;
    this->runTicks(4);
    ASSERT_EVENTS_NavSearchStarted_SIZE(2);
    ASSERT_EVENTS_NavSearchFailed_SIZE(0);
    // About 3 s of search were left (a new search would last 8 s)
    this->runTicks(3);
    ASSERT_EVENTS_NavSearchFailed_SIZE(1);
    ASSERT_EQ(this->lastMode(), FlightMode::EMERGENCY_LANDING);
}

void FlightCtrlTester ::testDeadReckoning() {
    // No search for ground features: the vehicle lands at once when the camera is lost
    this->paramSet_NAV_SEARCH_TIME(0.0f, Fw::ParamValid::VALID);
    this->paramSend_NAV_SEARCH_TIME(TEST_INSTANCE_ID, 10);
    this->runTicks(1);
    this->clearHistory();
    this->takeoffAndHover(6.0f);
    // Camera lost: the filter keeps going on the IMU alone, the vehicle lands where it is
    this->m_navValid = false;
    ASSERT_LT(this->runUntilLanded(40), 40U);
    ASSERT_EVENTS_NavSearchStarted_SIZE(0);
    ASSERT_EVENTS_SensorLost(0, SensorId::NAVCAM);
    ASSERT_LE(this->m_touchdownSpeed, 0.55f);
    ASSERT_LT(std::hypot(this->m_x, this->m_y), 1.0f) << "Ideal IMU: small drift while landing blind";
    ASSERT_FALSE(this->m_crashed);
}

}  // namespace MissionTestKit
