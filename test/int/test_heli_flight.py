"""test_heli_flight.py:

Software-in-the-loop integration tests for the simulated Mars helicopter.

The real flight software (MtkDeployment.flightCtrl) runs inside the MtkDeployment deployment and
drives the simulated world (MtkDeployment.heliSim) over a procedural terrain generated
from a seed. Every test commands the vehicle from the ground system exactly
like an operator would, then verifies the outcome through events and
telemetry. The Python twin of the terrain generator (tools/terrain.py) tells
the tests where hills and rocks are, like a mission terrain map.
"""
import json
import math
import os
import subprocess
import sys
from pathlib import Path

import pytest

from fprime_gds.common.testing_fw import predicates

ROOT = Path(__file__).resolve().parents[2]
# The F Prime project that deploys this library (config/env.sh): MissionTestKitProject inside the repository
PROJECT = Path(os.environ.get("FTK_PROJECT", ROOT / "MissionTestKitProject"))
sys.path.insert(0, str(ROOT / "tools"))
from terrain import Terrain  # noqa: E402

CTRL = "MtkDeployment.flightCtrl"
SIM = "MtkDeployment.heliSim"
CMD_ERROR = "CdhCore.cmdDisp.OpCodeError"

# Worlds: config/worlds.json, shared with the dashboard and the Monte Carlo runner
WORLDS = {name: world for name, world in json.loads((ROOT / "config" / "worlds.json").read_text(encoding="utf-8")).items()
          if not name.startswith("_")}
# Pilot profiles: config/pilots.json, the tests fly with the standard one
PILOTS = json.loads((ROOT / "config" / "pilots.json").read_text(encoding="utf-8"))
# Vehicles: config/vehicles.json, the tests fly Ingenuity as it was (no air data, no sun sensor)
VEHICLES = json.loads((ROOT / "config" / "vehicles.json").read_text(encoding="utf-8"))
TEST_VEHICLE = "ingenuity"

DEFAULT_SEED = 1
# Flight software settings of every test unless the test changes them (standard pilot, Mars)
DEFAULT_PARAMS = {
    "MAX_ALTITUDE": 24.0,
    **PILOTS["standard"]["fsw"],
    **WORLDS["mars"]["fsw"],
    **VEHICLES[TEST_VEHICLE]["fsw"],
}
# Environment of every test unless the test changes it: Mars (Jezero), at noon, wind towards 60°
SIM_DEFAULTS = {
    **WORLDS["mars"]["sim"],
    **VEHICLES[TEST_VEHICLE]["sim"],
    "WIND_DIRECTION": 60.0,
    "START_SOLAR_HOUR": 12.0,
    "TERRAIN_SAND": 0.03,  # the routes of the tests avoid the sand and the rocks of the default terrain
    "TERRAIN_ROCKS": -1,
    "TERRAIN_ROCK_SIZE": 1.0,
}


def event_args(event):
    """Values of the arguments of an event"""
    return [arg.val for arg in event.get_args()]


def latest(api, channel, timeout=5):
    """Latest value of a telemetry channel"""
    return api.await_telemetry(channel, timeout=timeout).get_val()


def samples(api, channel):
    """Values of a channel received since the histories were last cleared"""
    return [
        item.get_val()
        for item in api.get_telemetry_test_history().retrieve()
        if item.template.get_full_name() == channel
    ]


def wait_landed(api, timeout=90):
    """Wait for the end of the current flight"""
    return api.assert_event(f"{CTRL}.Landed", start=0, timeout=timeout)


def set_seed(api, seed):
    """Select the terrain and put the vehicle back on the pad"""
    api.send_and_assert_command(f"{SIM}.TERRAIN_SEED_PRM_SET", [seed])
    api.send_and_assert_command(f"{SIM}.SIM_RESET")
    api.assert_event(f"{SIM}.TerrainGenerated", [seed, None], start=0, timeout=5)
    api.assert_telemetry(f"{CTRL}.Mode", "LANDED", timeout=5)


@pytest.fixture
def vehicle(fprime_test_api):
    """Vehicle on the pad of the default terrain, full battery, default parameters"""
    api = fprime_test_api
    # A previous test may have left the world frozen or a sensor faulty
    api.send_and_assert_command(f"{SIM}.SIM_RESUME")
    api.send_and_assert_command(f"{SIM}.SIM_SENSOR_FAULT", ["RANGEFINDER", "NOMINAL"])
    api.send_and_assert_command(f"{SIM}.SIM_SENSOR_FAULT", ["NAVCAM", "NOMINAL"])
    # Rocks placed by hand from the dashboard are not on the "mission map" of the tests
    api.send_and_assert_command(f"{SIM}.SIM_CLEAR_ROCKS")
    mode = latest(api, f"{CTRL}.Mode")
    if mode in ("CLIMBING", "HOVERING", "DESCENDING", "CRUISING"):
        api.send_and_assert_command(f"{CTRL}.LAND")
        mode = "LANDING"
    if mode in ("LANDING", "EMERGENCY_LANDING"):
        api.clear_histories()
        wait_landed(api)
    for name, value in DEFAULT_PARAMS.items():
        api.send_and_assert_command(f"{CTRL}.{name}_PRM_SET", [value])
    for name, value in SIM_DEFAULTS.items():
        api.send_and_assert_command(f"{SIM}.{name}_PRM_SET", [value])
    api.clear_histories()
    set_seed(api, DEFAULT_SEED)
    api.clear_histories()
    yield api
    api.clear_histories()


def use_vehicle(api, key):
    """Fly another vehicle of config/vehicles.json (its simulator and flight software parameters), on the pad"""
    for name, value in VEHICLES[key]["sim"].items():
        api.send_and_assert_command(f"{SIM}.{name}_PRM_SET", [value])
    for name, value in VEHICLES[key]["fsw"].items():
        api.send_and_assert_command(f"{CTRL}.{name}_PRM_SET", [value])
    api.send_and_assert_command(f"{SIM}.SIM_RESET")
    api.assert_telemetry(f"{CTRL}.Mode", "LANDED", timeout=5)
    api.clear_histories()


def takeoff_and_hover(api, altitude, timeout=30):
    """Take off and wait until the vehicle hovers at the target height"""
    api.send_and_assert_command(f"{CTRL}.TAKEOFF", [altitude])
    return api.assert_event(f"{CTRL}.AltitudeReached", start=0, timeout=timeout)


def fly_to(api, x, y, timeout=60):
    """Fly to a waypoint and wait for the arrival"""
    api.send_and_assert_command(f"{CTRL}.GOTO_POSITION", [x, y])
    return api.assert_event(f"{CTRL}.WaypointReached", start=0, timeout=timeout)


def textured(terrain, path):
    """The navigation camera finds features along the whole path (no smooth sand, like Ingenuity's route planning)"""
    return min(terrain.roughness(x, y) for x, y in path) > 0.4


def find_obstacle_course():
    """Smallest seed with a tall rock 15-35 m from the pad and a clear, textured path to it"""
    for seed in range(1, 500):
        terrain = Terrain(seed)
        for rock in sorted(terrain.rocks, key=lambda r: math.hypot(r["x"], r["y"])):
            distance = math.hypot(rock["x"], rock["y"])
            if rock["height"] < 3.0 or not 15.0 <= distance <= 35.0:
                continue
            others = [r for r in terrain.rocks if r is not rock]
            ux, uy = rock["x"] / distance, rock["y"] / distance
            path = [(ux * d, uy * d) for d in range(0, int(distance) + 12)]
            clear = all(math.hypot(px - r["x"], py - r["y"]) > r["radius"] + 3.0 for r in others for px, py in path)
            if clear and textured(terrain, path):
                return seed, terrain, rock, (ux, uy)
    raise AssertionError("No suitable obstacle course found")


# ----------------------------------------------------------------------
# Vertical flight
# ----------------------------------------------------------------------


def test_first_flight(vehicle):
    """Replica of Ingenuity flight 1: climb to 3 m, hover, land"""
    api = vehicle
    count_before = latest(api, f"{CTRL}.FlightCount")

    api.send_and_assert_command(f"{CTRL}.TAKEOFF", [3.0])
    # (just after the power-on the rotors wait for the end of the IMU calibration, up to 4.5 s)
    api.assert_event(f"{SIM}.Liftoff", start=0, timeout=10)
    reached = api.assert_event(f"{CTRL}.AltitudeReached", start=0, timeout=15)
    assert abs(event_args(reached)[0] - 3.0) < 0.2

    # Hover: the true height stays within 20 cm of the target for 5 samples
    hover = api.await_telemetry_count(5, f"{SIM}.Agl", timeout=10)
    for sample in hover:
        assert abs(sample.get_val() - 3.0) < 0.2, f"Hover drifted to {sample.get_val()} m"
    api.assert_telemetry(f"{CTRL}.Mode", "HOVERING", start="NOW", timeout=3)

    api.send_and_assert_command(f"{CTRL}.LAND")
    landed = wait_landed(api, timeout=30)
    flight_time, max_altitude, _distance = event_args(landed)
    assert max_altitude < 3.3, f"Overshoot: reached {max_altitude} m"
    assert flight_time > 5.0

    touchdown = api.assert_event(f"{SIM}.Touchdown", start=0, timeout=1)
    assert event_args(touchdown)[0] < 1.0, "Touchdown too fast"
    api.assert_event_count(0, f"{SIM}.Crash", start=0)
    api.assert_telemetry(f"{CTRL}.FlightCount", count_before + 1, timeout=5)


def test_altitude_limit_parameter(vehicle):
    """Operators lower MAX_ALTITUDE: higher targets are rejected"""
    api = vehicle
    api.send_and_assert_command(f"{CTRL}.MAX_ALTITUDE_PRM_SET", [5.0])

    api.send_command(f"{CTRL}.TAKEOFF", [10.0])
    rejected = api.assert_event(f"{CTRL}.AltitudeOutOfRange", start=0, timeout=5)
    assert event_args(rejected) == pytest.approx([10.0, 5.0])
    api.assert_event(CMD_ERROR, start=0, timeout=5)

    # Vehicle never left the ground
    api.assert_event_count(0, f"{SIM}.Liftoff", start=0)
    api.assert_telemetry(f"{CTRL}.Mode", "LANDED", timeout=5)


# ----------------------------------------------------------------------
# Terrain
# ----------------------------------------------------------------------


def test_terrain_matches_simulator(vehicle):
    """Same seed, same terrain: the simulator (C++) agrees with the ground model (Python)"""
    api = vehicle
    for seed in (DEFAULT_SEED, 42):
        terrain = Terrain(seed)
        api.clear_histories()
        set_seed(api, seed)
        generated = api.assert_event(f"{SIM}.TerrainGenerated", start=0, timeout=5)
        assert event_args(generated) == [seed, len(terrain.rocks)]
        # Gentle spots only, so that the vehicle does not tip over when placed there
        spots = [(x, y) for x in (-60.0, -20.0, 30.0, 70.0) for y in (-50.0, 40.0) if terrain.slope_deg(x, y) < 10.0]
        assert len(spots) >= 3
        for x, y in spots[:3]:
            api.send_and_assert_command(f"{SIM}.SIM_SET_POSITION", [x, y])
            expected = terrain.height(x, y)
            api.assert_telemetry(
                f"{SIM}.TerrainHeight", predicates.within_range(expected - 1e-3, expected + 1e-3), start="NOW", timeout=5
            )
        api.send_and_assert_command(f"{SIM}.SIM_RESET")


def test_cruise_follows_terrain(vehicle):
    """A 50 m flight over the hills keeps the height above the terrain"""
    api = vehicle
    terrain = Terrain(DEFAULT_SEED)
    target = (30.0, 40.0)
    route = [(target[0] * k / 40, target[1] * k / 40) for k in range(41)]
    relief = [terrain.height(x, y) for x, y in route]
    assert max(relief) - min(relief) > 1.0, "The route should cross some relief"
    assert textured(terrain, route), "The route should avoid the smooth sand"

    takeoff_and_hover(api, 5.0)
    api.clear_histories()
    fly_to(api, *target, timeout=60)

    heights = samples(api, f"{SIM}.Agl")
    assert len(heights) > 20
    assert min(heights) > 3.0, f"Too close to the terrain: {min(heights):.2f} m"
    assert max(heights) < 7.0
    assert abs(latest(api, f"{CTRL}.PositionX") - target[0]) < 0.5
    assert abs(latest(api, f"{CTRL}.PositionY") - target[1]) < 0.5
    api.assert_event_count(0, f"{SIM}.Crash", start=0)

    api.send_and_assert_command(f"{CTRL}.RETURN_HOME")
    wait_landed(api, timeout=90)


def test_overfly_rock(vehicle):
    """Flying over a tall rock: the rangefinder sees it and the vehicle climbs over it"""
    api = vehicle
    seed, terrain, rock, (ux, uy) = find_obstacle_course()
    set_seed(api, seed)
    api.clear_histories()

    takeoff_and_hover(api, 5.0)
    distance = math.hypot(rock["x"], rock["y"]) + 10.0
    api.clear_histories()
    fly_to(api, ux * distance, uy * distance, timeout=60)

    altitudes = samples(api, f"{SIM}.Altitude")
    rock_top = terrain.height(rock["x"], rock["y"])
    assert max(altitudes) > rock_top + 1.0, f"Never climbed over the rock top at {rock_top:.2f} m"
    assert min(samples(api, f"{SIM}.Agl")) > 1.0
    api.assert_event_count(0, f"{SIM}.Crash", start=0)

    api.send_and_assert_command(f"{CTRL}.RETURN_HOME")
    wait_landed(api, timeout=90)


def test_landing_on_rock_tips_over(vehicle):
    """Landing on the flank of a rock: the vehicle tips over and the loss is detected"""
    api = vehicle
    seed, terrain, rock, (ux, uy) = find_obstacle_course()
    set_seed(api, seed)
    flank = (rock["x"] - 0.6 * rock["radius"] * ux, rock["y"] - 0.6 * rock["radius"] * uy)
    assert terrain.slope_deg(*flank) > 15.0

    takeoff_and_hover(api, 5.0)
    fly_to(api, *flank, timeout=60)
    api.clear_histories()
    api.send_and_assert_command(f"{CTRL}.LAND")

    crash = api.assert_event(f"{SIM}.Crash", start=0, timeout=30)
    reason, slope, limit = event_args(crash)
    assert reason == "TIP_OVER"
    assert slope > limit
    api.assert_event(f"{CTRL}.VehicleLost", start=0, timeout=5)
    api.assert_telemetry(f"{CTRL}.Mode", "CRASHED", timeout=5)


# ----------------------------------------------------------------------
# Navigation safety
# ----------------------------------------------------------------------


def test_geofence_and_low_cruise_refused(vehicle):
    """Waypoints outside the geofence and cruises below the minimum height are refused"""
    api = vehicle
    takeoff_and_hover(api, 2.0)

    api.clear_histories()
    api.send_command(f"{CTRL}.GOTO_POSITION", [10.0, 0.0])
    low = api.assert_event(f"{CTRL}.CruiseAltitudeTooLow", start=0, timeout=5)
    assert event_args(low) == pytest.approx([2.0, 3.0])

    api.send_and_assert_command(f"{CTRL}.GOTO_ALTITUDE", [5.0])
    api.assert_event(f"{CTRL}.AltitudeReached", start=0, timeout=20)
    api.send_command(f"{CTRL}.GOTO_POSITION", [120.0, 0.0])
    fence = api.assert_event(f"{CTRL}.GeofenceViolation", start=0, timeout=5)
    assert event_args(fence) == pytest.approx([120.0, 0.0, 90.0])

    # Still hovering above the pad (within the drift of the visual odometry)
    api.assert_telemetry(f"{CTRL}.Mode", "HOVERING", start="NOW", timeout=3)
    assert abs(latest(api, f"{SIM}.PosX")) < 0.5

    api.send_and_assert_command(f"{CTRL}.LAND")
    wait_landed(api)


def test_return_home(vehicle):
    """Fly out to a waypoint, then RETURN_HOME lands back on the pad"""
    api = vehicle
    takeoff_and_hover(api, 5.0)
    fly_to(api, 12.0, -12.0)

    api.clear_histories()
    api.send_and_assert_command(f"{CTRL}.RETURN_HOME")
    # Home is the takeoff point as measured by the (noisy) visual odometry
    home = api.assert_event(f"{CTRL}.ReturningHome", start=0, timeout=5)
    assert all(abs(value) < 0.3 for value in event_args(home))
    landed = wait_landed(api, timeout=60)
    assert event_args(landed)[2] > 30.0, "Should have flown out and back"

    # Visual odometry drifts by a few percent of the distance flown: home within 1.5 m
    assert abs(latest(api, f"{SIM}.PosX")) < 1.5
    assert abs(latest(api, f"{SIM}.PosY")) < 1.5
    touchdown = api.assert_event(f"{SIM}.Touchdown", start=0, timeout=1)
    assert event_args(touchdown)[1] < 3.0, "The pad area is flat"


# ----------------------------------------------------------------------
# Faults
# ----------------------------------------------------------------------


def test_emergency_landing_on_low_battery(vehicle):
    """Battery below the reserve in flight: autonomous landing, then no takeoff"""
    api = vehicle
    takeoff_and_hover(api, 8.0)

    api.clear_histories()
    api.send_and_assert_command(f"{SIM}.SIM_SET_BATTERY", [22.0])
    emergency = api.assert_event(f"{CTRL}.EmergencyLanding", start=0, timeout=5)
    assert event_args(emergency)[1] == pytest.approx(25.0)

    # The operator cannot override the emergency landing
    api.send_command(f"{CTRL}.GOTO_ALTITUDE", [15.0])
    api.assert_event(f"{CTRL}.CommandRefused", start=0, timeout=5)

    wait_landed(api, timeout=60)
    api.assert_event_count(0, f"{SIM}.Crash", start=0)

    # Takeoff refused until the battery is recharged
    api.clear_histories()
    api.send_command(f"{CTRL}.TAKEOFF", [3.0])
    api.assert_event(f"{CTRL}.TakeoffRefusedBattery", start=0, timeout=5)


def test_behavior_rules_low_battery(vehicle):
    """Behavior editor: the same low battery in flight with two rules (LOW_BATTERY_ACTION) gives the two behaviors:
    land here (the default), or fly home and land there. On the flat ground around the pad, 3.5 m apart"""
    api = vehicle
    site = (2.5, -2.5)
    # Rule "land here"
    takeoff_and_hover(api, 4.0)
    api.clear_histories()
    fly_to(api, *site)
    api.clear_histories()
    api.send_and_assert_command(f"{SIM}.SIM_SET_BATTERY", [22.0])
    api.assert_event(f"{CTRL}.EmergencyLanding", start=0, timeout=5)
    wait_landed(api, timeout=60)
    api.assert_event_count(0, f"{CTRL}.LowBatteryReturnHome", start=0)
    assert abs(latest(api, f"{SIM}.PosX") - site[0]) < 1.2
    assert abs(latest(api, f"{SIM}.PosY") - site[1]) < 1.2

    # Rule "fly home": back on the pad, the same flight, the same battery
    api.send_and_assert_command(f"{CTRL}.LOW_BATTERY_ACTION_PRM_SET", [1])
    api.send_and_assert_command(f"{SIM}.SIM_RESET")
    api.assert_telemetry(f"{CTRL}.Mode", "LANDED", timeout=5)
    takeoff_and_hover(api, 4.0)
    api.clear_histories()
    fly_to(api, *site)
    api.clear_histories()
    api.send_and_assert_command(f"{SIM}.SIM_SET_BATTERY", [22.0])
    home = api.assert_event(f"{CTRL}.LowBatteryReturnHome", start=0, timeout=5)
    assert event_args(home)[2] == pytest.approx(3.5, abs=0.6)
    wait_landed(api, timeout=60)
    api.assert_event_count(0, f"{CTRL}.EmergencyLanding", start=0)
    assert abs(latest(api, f"{SIM}.PosX")) < 1.2
    assert abs(latest(api, f"{SIM}.PosY")) < 1.2
    api.assert_event_count(0, f"{SIM}.Crash", start=0)


def lowest_agl_during_gust(api, accel, duration):
    """Apply a vertical gust and return the lowest true height above the terrain"""
    api.clear_histories()
    api.send_and_assert_command(f"{SIM}.SIM_WIND_GUST", [accel, duration])
    gust = api.await_telemetry_count(int(duration) + 4, f"{SIM}.Agl", timeout=15)
    return min(sample.get_val() for sample in gust)


def test_wind_gust_rejection(vehicle):
    """Downdrafts: compensated within the thrust margin, survived beyond it"""
    api = vehicle
    takeoff_and_hover(api, 5.0)
    margin = latest(api, f"{SIM}.MaxThrust") / (1.8 * 3.721) - 1.0
    assert 0.25 < margin < 0.7, f"Unexpected thrust margin {margin:.2f} in the thin air"

    # -1 m/s^2 for 3 s: within the thrust margin (about 1.5 m/s^2), the height is held
    lowest = lowest_agl_during_gust(api, -1.0, 3.0)
    assert lowest > 4.0, f"Gust pushed the vehicle down to {lowest:.2f} m"
    api.assert_telemetry(f"{SIM}.Agl", predicates.within_range(4.7, 5.3), start="NOW", timeout=15)

    # -2 m/s^2 for 3 s: beyond the margin, the rotors cannot stop the descent; the vehicle falls
    # several meters and only the ground effect cushion stops it just before the ground
    strong = lowest_agl_during_gust(api, -2.0, 3.0)
    assert strong < lowest, "A stronger gust should push the vehicle lower"
    assert strong > 0.2, f"Strong gust pushed the vehicle down to {strong:.2f} m"
    api.assert_telemetry(f"{SIM}.Agl", predicates.within_range(4.7, 5.3), start="NOW", timeout=20)
    api.assert_event_count(0, f"{CTRL}.EmergencyLanding", start=0)
    api.assert_event_count(0, f"{SIM}.Crash", start=0)

    api.send_and_assert_command(f"{CTRL}.LAND")
    wait_landed(api)


def test_crash_detection_and_recovery(vehicle):
    """Battery failure in flight: free fall, crash detected, vehicle recovered by reset"""
    api = vehicle
    takeoff_and_hover(api, 6.0)

    api.clear_histories()
    api.send_and_assert_command(f"{SIM}.SIM_SET_BATTERY", [0.0])
    api.assert_event(f"{SIM}.BatteryDepleted", start=0, timeout=5)
    crash = api.assert_event(f"{SIM}.Crash", start=0, timeout=15)
    reason, speed, _limit = event_args(crash)
    assert reason == "HARD_LANDING"
    assert speed > 2.0
    api.assert_event(f"{CTRL}.VehicleLost", start=0, timeout=5)
    api.assert_telemetry(f"{CTRL}.Mode", "CRASHED", timeout=5)

    # A lost vehicle refuses to fly
    api.send_command(f"{CTRL}.TAKEOFF", [3.0])
    api.assert_event(f"{CTRL}.CommandRefused", start=0, timeout=5)

    api.send_and_assert_command(f"{SIM}.SIM_RESET")
    api.assert_event(f"{CTRL}.VehicleRecovered", start=0, timeout=5)
    api.assert_telemetry(f"{CTRL}.Mode", "LANDED", timeout=5)


# ----------------------------------------------------------------------
# Realistic environment and sensors
# ----------------------------------------------------------------------


def test_crosswind_hold(vehicle):
    """Strong steady wind: the vehicle leans into the wind and holds its position"""
    api = vehicle
    api.send_and_assert_command(f"{SIM}.WIND_SPEED_PRM_SET", [6.0])
    api.send_and_assert_command(f"{SIM}.WIND_DIRECTION_PRM_SET", [90.0])  # blowing towards east
    api.send_and_assert_command(f"{SIM}.TURBULENCE_PRM_SET", [0.3])
    takeoff_and_hover(api, 5.0)

    # Let the integral term build up, then check the position hold over 10 s
    api.await_telemetry_count(8, f"{SIM}.PosX", timeout=15)
    api.clear_histories()
    positions = api.await_telemetry_count(10, f"{SIM}.PosX", timeout=15)
    drift = max(abs(sample.get_val()) for sample in positions)
    assert drift < 1.0, f"Wind pushed the vehicle {drift:.2f} m away from the pad"
    # Thrust tilted against the wind (towards west: negative pitch with the nose to the east);
    # in the thin air 6 m/s push with about 0.15 m/s^2, i.e. a lean of about 2 degrees
    assert latest(api, f"{CTRL}.Pitch") < -0.8, "The vehicle should lean into the wind"
    assert latest(api, f"{CTRL}.WindCompensation") > 0.07
    assert latest(api, f"{SIM}.WindSpeed") > 4.0

    api.send_and_assert_command(f"{CTRL}.LAND")
    wait_landed(api)
    api.assert_event_count(0, f"{SIM}.Crash", start=0)


def test_rangefinder_failure(vehicle):
    """Rangefinder lost in flight: blind emergency landing at fixed thrust, no crash"""
    api = vehicle
    takeoff_and_hover(api, 6.0)

    api.clear_histories()
    api.send_and_assert_command(f"{SIM}.SIM_SENSOR_FAULT", ["RANGEFINDER", "DROPOUT"])
    lost = api.assert_event(f"{CTRL}.SensorLost", start=0, timeout=5)
    assert event_args(lost) == ["RANGEFINDER"]
    api.assert_event(f"{CTRL}.SensorEmergencyLanding", start=0, timeout=5)
    api.assert_telemetry(f"{CTRL}.RangeValid", False, start=0, timeout=5)

    # Height unknown: 95% of the hover thrust, the rotor inflow and the ground effect slow the descent
    wait_landed(api, timeout=40)
    touchdown = api.assert_event(f"{SIM}.Touchdown", start=0, timeout=1)
    assert event_args(touchdown)[0] < 1.5
    api.assert_event_count(0, f"{SIM}.Crash", start=0)


def test_dust_storm_blinds_navcam(vehicle):
    """A dust storm hides the ground features: navigation lost, emergency landing, no crash"""
    api = vehicle
    takeoff_and_hover(api, 5.0)

    api.clear_histories()
    api.send_and_assert_command(f"{SIM}.DUST_OPACITY_PRM_SET", [4.0])
    visibility = api.assert_event(f"{SIM}.NavcamVisibility", start=0, timeout=5)
    assert event_args(visibility)[0] is False
    lost = api.assert_event(f"{CTRL}.SensorLost", start=0, timeout=5)
    assert event_args(lost) == ["NAVCAM"]
    # First a short search for ground features (nothing to find in the storm), then the emergency landing
    api.assert_event(f"{CTRL}.NavSearchStarted", start=0, timeout=5)
    api.assert_event(f"{CTRL}.NavSearchFailed", start=0, timeout=15)
    api.assert_event(f"{CTRL}.SensorEmergencyLanding", start=0, timeout=5)
    # The rangefinder still works in the dust
    assert latest(api, f"{SIM}.RangeValid") is True

    wait_landed(api, timeout=40)
    api.assert_event_count(0, f"{SIM}.Crash", start=0)


def test_pause_and_resume(vehicle):
    """Pausing the simulated world freezes the vehicle and the flight software decisions"""
    api = vehicle
    takeoff_and_hover(api, 4.0)

    api.send_and_assert_command(f"{SIM}.SIM_PAUSE")
    api.assert_telemetry(f"{SIM}.Paused", True, start="NOW", timeout=5)
    frozen = latest(api, f"{SIM}.SimTime")
    flight_time = latest(api, f"{CTRL}.FlightTime")
    api.clear_histories()
    samples_paused = api.await_telemetry_count(3, f"{SIM}.SimTime", timeout=10)
    assert all(sample.get_val() == pytest.approx(frozen) for sample in samples_paused), "Simulation time must stop"
    assert latest(api, f"{CTRL}.FlightTime") == pytest.approx(flight_time), "Flight time must stop"
    assert latest(api, f"{CTRL}.Mode") == "HOVERING"

    api.send_and_assert_command(f"{SIM}.SIM_RESUME")
    api.assert_telemetry(f"{SIM}.Paused", False, start="NOW", timeout=5)
    api.assert_telemetry(f"{SIM}.SimTime", predicates.greater_than(frozen + 1.5), start="NOW", timeout=10)
    api.send_and_assert_command(f"{CTRL}.LAND")
    wait_landed(api)


def hover_power(api, solar_hour):
    """Air density, maximum thrust and electrical power while hovering at a given local time"""
    api.send_and_assert_command(f"{SIM}.START_SOLAR_HOUR_PRM_SET", [solar_hour])
    api.clear_histories()
    api.send_and_assert_command(f"{SIM}.SIM_RESET")
    api.assert_telemetry(f"{CTRL}.Mode", "LANDED", timeout=5)
    takeoff_and_hover(api, 3.0)
    api.clear_histories()
    power = [s.get_val() for s in api.await_telemetry_count(4, f"{SIM}.Power", timeout=10)]
    result = (latest(api, f"{SIM}.AirDensity"), latest(api, f"{SIM}.MaxThrust"), sum(power) / len(power))
    api.send_and_assert_command(f"{CTRL}.LAND")
    wait_landed(api)
    return result


def test_hot_thin_air(vehicle):
    """Hot afternoon air is thinner: less thrust margin and more power to hover than in the cold morning"""
    api = vehicle
    # (not at night: in the dark the navigation camera sees nothing and the takeoff is refused)
    cold = hover_power(api, 8.0)
    hot = hover_power(api, 15.0)
    assert hot[0] < 0.9 * cold[0], f"Density {hot[0]:.4f} (15:00) vs {cold[0]:.4f} (08:00)"
    assert hot[1] < cold[1], "Less thrust available in the thinner air"
    assert hot[2] > cold[2], f"Hover power {hot[2]:.0f} W (15:00) vs {cold[2]:.0f} W (08:00)"


def test_noisy_rangefinder(vehicle):
    """A noisy rangefinder (10x noise) does not destabilize the hover"""
    api = vehicle
    takeoff_and_hover(api, 5.0)
    api.send_and_assert_command(f"{SIM}.SIM_SENSOR_FAULT", ["RANGEFINDER", "NOISY"])
    api.clear_histories()
    heights = [s.get_val() for s in api.await_telemetry_count(10, f"{SIM}.Agl", timeout=15)]
    assert min(heights) > 4.3 and max(heights) < 5.7, f"Hover between {min(heights):.2f} and {max(heights):.2f} m"
    assert latest(api, f"{CTRL}.Mode") == "HOVERING"
    api.assert_event_count(0, f"{CTRL}.SensorLost", start=0)

    api.send_and_assert_command(f"{SIM}.SIM_SENSOR_FAULT", ["RANGEFINDER", "NOMINAL"])
    api.send_and_assert_command(f"{CTRL}.LAND")
    wait_landed(api)


# ----------------------------------------------------------------------
# Mars with other values: the flight software adapts by itself
# ----------------------------------------------------------------------

def hover_rpm_model(gravity, density):
    """Rotor speed needed to hover from the vehicle model (T = C_T rho A (Omega R)^2, coaxial loss) [rpm]"""
    radius, thrust_coeff, coaxial_loss, mass = 0.605, 0.0085, 0.15, 1.8
    area = 2.0 * math.pi * radius * radius
    tip = math.sqrt(mass * gravity / ((1.0 - 0.5 * coaxial_loss) * thrust_coeff * density * area))
    return tip / radius * 60.0 / (2.0 * math.pi)


def test_modified_mars(vehicle):
    """Ingenuity+ on a thinner and warmer Mars, nothing told to the flight software: it measures the gravity on the
    pad and the air density with its air data sensors, derives the rotor speed to hover, the thrust margin and its
    limits, and flies; its model agrees with the simulator"""
    api = vehicle
    use_vehicle(api, "ingenuity-plus")
    default_margin = None
    for pressure, temperature in ((720.0, 220.0), (650.0, 240.0)):
        api.send_and_assert_command(f"{SIM}.SURFACE_PRESSURE_PRM_SET", [pressure])
        api.send_and_assert_command(f"{SIM}.TEMP_MEAN_PRM_SET", [temperature])
        api.send_and_assert_command(f"{SIM}.SIM_RESET")
        api.clear_histories()
        api.assert_telemetry(f"{CTRL}.Mode", "LANDED", timeout=5)
        api.await_telemetry_count(4, f"{CTRL}.AirDensity", timeout=10)
        # The flight software measures the world
        gravity, density = latest(api, f"{CTRL}.MeasuredGravity"), latest(api, f"{CTRL}.AirDensity")
        assert abs(gravity - 3.721) < 0.05, f"Gravity measured on the pad {gravity}"
        true_density = latest(api, f"{SIM}.AirDensity")
        assert abs(density - true_density) < 0.03 * true_density, f"Air density {density} against {true_density}"
        assert abs(latest(api, f"{CTRL}.HoverRpm") - hover_rpm_model(gravity, density)) < 0.03 * hover_rpm_model(gravity, density)
        margin = latest(api, f"{CTRL}.ThrustMargin")
        if default_margin is None:
            default_margin = margin
        # ...and it flies there: the rotor speed it predicted is the one the simulator needs to hover
        takeoff_and_hover(api, 3.0)
        rpm = [s.get_val() for s in api.await_telemetry_count(3, f"{SIM}.RotorSpeed", timeout=10)]
        predicted = latest(api, f"{CTRL}.HoverRpm")
        assert abs(sum(rpm) / len(rpm) - predicted) < 0.05 * predicted, f"Hover at {rpm} rpm, predicted {predicted:.0f}"
        heights = [s.get_val() for s in api.await_telemetry_count(4, f"{SIM}.Agl", timeout=10)]
        assert min(heights) > 2.6 and max(heights) < 3.4, f"Hover between {min(heights):.2f} and {max(heights):.2f} m"
        api.send_and_assert_command(f"{CTRL}.LAND")
        wait_landed(api, timeout=60)
        api.assert_event_count(0, f"{SIM}.Crash", start=0)
    # Thinner air: faster rotors for the same weight, less thrust margin left
    assert margin < default_margin, f"Thrust margin {margin} not below {default_margin}"


def test_mars_drone_flies(vehicle):
    """The Mars drone (config/vehicles.json): four rotors, attitude by differential thrust through the motor mixer
    of the simulator, flown by the same flight software with the model of this vehicle. It hovers at the rotor
    speed its model predicts, flies to a point and back, and lands"""
    api = vehicle
    use_vehicle(api, "mars-drone")
    api.await_telemetry_count(3, f"{CTRL}.HoverRpm", timeout=10)
    predicted = latest(api, f"{CTRL}.HoverRpm")
    terrain = Terrain(DEFAULT_SEED)
    out = (12.0, -12.0)
    assert clear_route(terrain, [out, (0.0, 0.0)])
    takeoff_and_hover(api, 4.0)
    rpm = [s.get_val() for s in api.await_telemetry_count(3, f"{SIM}.RotorSpeed", timeout=10)]
    assert abs(sum(rpm) / len(rpm) - predicted) < 0.06 * predicted, f"Hover at {rpm} rpm, predicted {predicted:.0f}"
    api.clear_histories()
    fly_to(api, *out, timeout=60)
    # On the way back, a landing commanded at cruise speed: it stops, then comes down
    api.clear_histories()
    api.send_and_assert_command(f"{CTRL}.GOTO_POSITION", [0.0, 0.0])
    api.assert_telemetry(f"{SIM}.GroundSpeed", predicates.greater_than(1.5), start=0, timeout=20)
    api.send_and_assert_command(f"{CTRL}.LAND")
    wait_landed(api, timeout=60)
    api.assert_event_count(0, f"{SIM}.Crash", start=0)


def test_ingenuity_uses_values_from_the_ground(vehicle):
    """Ingenuity as it was: no air data sensors, the performance model uses the gravity and the air density loaded
    from the ground. A heavier Mars than loaded is reported at the takeoff (the accelerometers measure it), the
    vehicle still flies; the heading is given from the ground"""
    api = vehicle
    loaded = 0.0173  # AIR_DENSITY default of MtkDeployment.flightCtrl: Jezero at the mean temperature
    api.await_telemetry_count(3, f"{CTRL}.AirDensity", timeout=10)
    assert latest(api, f"{CTRL}.AirDensity") == pytest.approx(loaded, abs=1e-4), "No air data: the loaded density"
    # The heading from the ground team
    api.send_and_assert_command(f"{CTRL}.SET_HEADING", [0.0])
    api.assert_event(f"{CTRL}.HeadingSet", start=0, timeout=5)
    # A Mars 8% heavier than the gravity loaded in the flight software
    api.send_and_assert_command(f"{SIM}.GRAVITY_PRM_SET", [4.02])
    api.send_and_assert_command(f"{SIM}.SIM_RESET")
    api.assert_telemetry(f"{CTRL}.Mode", "LANDED", timeout=5)
    api.clear_histories()
    api.await_telemetry_count(3, f"{CTRL}.MeasuredGravity", timeout=10)
    assert latest(api, f"{CTRL}.MeasuredGravity") == pytest.approx(4.02, abs=0.05)
    api.send_and_assert_command(f"{CTRL}.TAKEOFF", [3.0])
    mismatch = api.assert_event(f"{CTRL}.ParameterMismatch", start=0, timeout=5)
    assert event_args(mismatch)[0] == "gravity"
    # (the thrust is computed for the loaded gravity: the height loop makes up for it, a little lower)
    api.assert_telemetry(f"{SIM}.Agl", predicates.greater_than(2.5), start=0, timeout=30)
    api.send_and_assert_command(f"{CTRL}.LAND")
    wait_landed(api, timeout=60)
    api.assert_event_count(0, f"{SIM}.Crash", start=0)


# ----------------------------------------------------------------------
# Navigation
# ----------------------------------------------------------------------


def test_imu_calibration_on_pad(vehicle):
    """On the pad the flight software measures the gyro biases of this power-on (they differ from zero)"""
    api = vehicle
    api.await_telemetry_count(4, f"{CTRL}.GyroBiasX", timeout=10)
    for axis in ("X", "Y", "Z"):
        true_bias = latest(api, f"{SIM}.GyroBias{axis}")
        estimated = latest(api, f"{CTRL}.GyroBias{axis}")
        assert abs(estimated - true_bias) < 0.03, f"Gyro {axis}: estimated {estimated:.3f} deg/s, true {true_bias:.3f} deg/s"
    assert max(abs(latest(api, f"{SIM}.GyroBias{axis}")) for axis in ("X", "Y", "Z")) > 0.01


# ----------------------------------------------------------------------
# Routes, rocks, sand, saved sequences, pilots (added with the route planner)
# ----------------------------------------------------------------------


def leg_points(a, b, step=1.0):
    """Points along a straight leg"""
    n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / step))
    return [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(n + 1)]


def clear_route(terrain, points, start=(0.0, 0.0), margin=3.0):
    """Every leg on textured ground and away from the generated rocks"""
    path = []
    for a, b in zip([start] + points[:-1], points):
        path += leg_points(a, b)
    rocks_clear = all(math.hypot(x - r["x"], y - r["y"]) > r["radius"] + margin for r in terrain.rocks for x, y in path)
    return rocks_clear and textured(terrain, path)


def send_route(api, points):
    """Load a route (x, y, height) into the flight software"""
    api.send_and_assert_command(f"{CTRL}.ROUTE_CLEAR")
    for x, y, height in points:
        api.send_and_assert_command(f"{CTRL}.ROUTE_ADD", [x, y, height])


PLANNER_MARGIN = 0.8  # ROCK_MARGIN of the dashboard: below this gap a leg is flagged


def planner_clearance(terrain, a, z0, b, alt, cruise=2.0, climb=1.5, descent=1.0, gain=0.8, vel_gain=3.0, accel=1.0, reach=0.6):
    """Python twin of the obstacle check of the dashboard (legClearance in viz/index.html): the terrain
    following of the flight software simulated along a leg (vertical speed = slope of the ground under the
    vehicle + height error, changed at most by `accel`); the lowest gap between the landing gear and the
    ground under it or up to `reach` ahead"""
    length = math.hypot(b[0] - a[0], b[1] - a[1])
    n = math.ceil(length / 0.1)
    ux, uy = (b[0] - a[0]) / length, (b[1] - a[1]) / length
    ds = length / n
    dt = ds / cruise
    z, vz, worst = z0, 0.0, float("inf")
    for k in range(n + 1):
        x, y = a[0] + ux * length * k / n, a[1] + uy * length * k / n
        ground = terrain.height(x, y)
        ground_rate = (terrain.height(x + ux * ds, y + uy * ds) - ground) / dt
        target = ground_rate + max(-descent, min(climb, gain * (ground + alt - z)))
        vz += max(-accel, min(accel, vel_gain * (target - vz))) * dt
        z += vz * dt
        ahead = max(terrain.height(x + ux * reach / 2, y + uy * reach / 2), terrain.height(x + ux * reach, y + uy * reach))
        worst = min(worst, z - max(ground, ahead))
    return worst


def test_route_flight(vehicle):
    """A route of three points at different heights is flown in order and ends hovering on the last point"""
    api = vehicle
    terrain = Terrain(DEFAULT_SEED)
    points = [(12.0, -12.0, 5.0), (22.0, 2.0, 6.0), (8.0, 14.0, 4.0)]
    assert clear_route(terrain, [(x, y) for x, y, _ in points]), "The route should avoid sand and rocks"

    send_route(api, points)
    takeoff_and_hover(api, 5.0)
    api.clear_histories()
    api.send_and_assert_command(f"{CTRL}.ROUTE_START")
    api.assert_event(f"{CTRL}.RouteStarted", [3], start=0, timeout=5)
    completed = api.assert_event(f"{CTRL}.RouteCompleted", start=0, timeout=120)
    assert event_args(completed) == [3]
    legs = [event_args(e) for e in api.get_event_test_history().retrieve() if e.template.get_full_name() == f"{CTRL}.RouteLegStarted"]
    assert [leg[0] for leg in legs] == [1, 2, 3], f"Legs flown {legs}"

    # Hovering on the last point at its height (about 70 m of route: the visual odometry drifts by up to
    # about 2 m)
    api.assert_telemetry(f"{CTRL}.Mode", "HOVERING", start="NOW", timeout=5)
    assert math.hypot(latest(api, f"{SIM}.PosX") - 8.0, latest(api, f"{SIM}.PosY") - 14.0) < 2.0
    api.assert_telemetry(f"{SIM}.Agl", predicates.within_range(3.6, 4.4), start="NOW", timeout=15)
    assert latest(api, f"{CTRL}.RouteIndex") == 0
    api.assert_event_count(0, f"{CTRL}.NavSearchStarted", start=0)
    api.assert_event_count(0, f"{SIM}.Crash", start=0)

    api.send_and_assert_command(f"{CTRL}.RETURN_HOME")
    wait_landed(api, timeout=90)


def obstacle_setup(api):
    """A tall, narrow rock placed 15 m east of the pad, on a textured path to (26, 0)"""
    rock = (15.0, 0.0, 2.5, 5.0)
    terrain = Terrain(DEFAULT_SEED, placed=[rock])
    path = leg_points((0.0, 0.0), (26.0, 0.0))
    assert textured(terrain, path)
    others = [r for r in terrain.rocks if (r["x"], r["y"]) != rock[:2]]
    assert all(math.hypot(x - r["x"], y - r["y"]) > r["radius"] + 3.0 for r in others for x, y in path)
    api.send_and_assert_command(f"{SIM}.SIM_PLACE_ROCK", list(rock))
    api.assert_event(f"{SIM}.RockPlaced", start=0, timeout=5)
    return terrain, rock


def test_rock_on_the_route_is_hit_when_flying_low(vehicle):
    """A rock taller than the flight height on the way: the vehicle climbs only once the rock is under it
    (the rangefinder looks down), too late on a steep rock: collision, as the route planner predicts"""
    api = vehicle
    terrain, rock = obstacle_setup(api)
    z0 = terrain.height(0.0, 0.0) + 3.0
    assert planner_clearance(terrain, (0.0, 0.0), z0, (26.0, 0.0), 3.0) < 0.0, "The planner should predict a hit"

    takeoff_and_hover(api, 3.0)
    api.clear_histories()
    send_route(api, [(26.0, 0.0, 3.0)])
    api.send_and_assert_command(f"{CTRL}.ROUTE_START")
    crash = api.assert_event(f"{SIM}.Crash", start=0, timeout=40)
    assert event_args(crash)[0] in ("OBSTACLE_COLLISION", "TIP_OVER"), f"Crash {event_args(crash)}"
    api.assert_event(f"{CTRL}.VehicleLost", start=0, timeout=5)
    # Lost on the rock, not before it
    assert abs(latest(api, f"{SIM}.PosX") - rock[0]) < rock[2] + 1.5


def test_rock_on_the_route_is_cleared_at_the_planned_height(vehicle):
    """The same rock, flown at the height the route planner suggests: the vehicle climbs over it"""
    api = vehicle
    terrain, rock = obstacle_setup(api)
    ground0 = terrain.height(0.0, 0.0)
    height = next(h / 2 for h in range(7, 49) if planner_clearance(terrain, (0.0, 0.0), ground0 + h / 2, (26.0, 0.0), h / 2) >= PLANNER_MARGIN)
    assert height <= rock[3] + 3.0, f"Planned height {height} m"

    takeoff_and_hover(api, height)
    api.clear_histories()
    send_route(api, [(26.0, 0.0, height)])
    api.send_and_assert_command(f"{CTRL}.ROUTE_START")
    api.assert_event(f"{CTRL}.RouteCompleted", start=0, timeout=60)
    rock_top = terrain.height(rock[0], rock[1])
    assert max(samples(api, f"{SIM}.Altitude")) > rock_top, "It should have climbed over the rock"
    api.assert_event_count(0, f"{SIM}.Crash", start=0)

    api.send_and_assert_command(f"{CTRL}.RETURN_HOME")
    wait_landed(api, timeout=90)


def find_sand_target(terrain):
    """A flat point well inside a sand field (the last 20 m of the way are sand, so that the figure-eight of the
    search cannot reach textured ground), 30-70 m from the pad, reached over rock-free ground"""
    for angle in range(0, 360, 10):
        ux, uy = math.cos(math.radians(angle)), math.sin(math.radians(angle))
        for d in range(30, 71):
            x, y = ux * d, uy * d
            inside = all(terrain.roughness(x + ux * k, y + uy * k) < 0.1 for k in range(-20, 6))
            flat = all(terrain.slope_deg(x + dx, y + dy) < 6.0 for dx in (-3, 0, 3) for dy in (-3, 0, 3))
            path = leg_points((0.0, 0.0), (x, y))
            clear = all(math.hypot(px - r["x"], py - r["y"]) > r["radius"] + 5.0 for r in terrain.rocks for px, py in path)
            if inside and flat and clear:
                return x, y
    raise AssertionError("No sand target found")


def test_camera_search_over_sand(vehicle):
    """Over a large sand field the camera loses the ground: the flight software goes a little lower and flies a
    figure-eight looking for features, then lands gently where it is (no crash)"""
    api = vehicle
    api.send_and_assert_command(f"{SIM}.TERRAIN_SAND_PRM_SET", [0.33])
    api.clear_histories()
    set_seed(api, DEFAULT_SEED)
    terrain = Terrain(DEFAULT_SEED, sand=0.33)
    target = find_sand_target(terrain)

    takeoff_and_hover(api, 5.0)
    api.clear_histories()
    api.send_and_assert_command(f"{CTRL}.GOTO_POSITION", list(target))
    lost = api.assert_event(f"{CTRL}.SensorLost", start=0, timeout=60)
    assert event_args(lost) == ["NAVCAM"]
    search = api.assert_event(f"{CTRL}.NavSearchStarted", start=0, timeout=5)
    assert event_args(search)[0] == pytest.approx(3.5, abs=0.05), "The search goes 1.5 m lower"
    api.assert_telemetry(f"{CTRL}.NavSearching", True, start=0, timeout=5)
    # Never below the minimum cruise height while searching
    api.await_telemetry_count(6, f"{SIM}.Agl", timeout=10)
    assert min(samples(api, f"{SIM}.Agl")[-6:]) > 2.7
    api.assert_event(f"{CTRL}.NavSearchFailed", start=0, timeout=20)
    api.assert_event(f"{CTRL}.SensorEmergencyLanding", start=0, timeout=5)
    wait_landed(api, timeout=60)
    touchdown = api.assert_event(f"{SIM}.Touchdown", start=0, timeout=1)
    assert event_args(touchdown)[0] < 0.6, "Gentle blind landing"
    api.assert_event_count(0, f"{SIM}.Crash", start=0)


def test_sand_safe_pilot_flies_back(vehicle):
    """The Sand-safe pilot over the same sand field: when the camera loses the ground it flies back, without the
    camera, to where it saw the ground, and hovers there out of the sand (no search, no emergency landing)"""
    api = vehicle
    for name, value in PILOTS["sand-safe"]["fsw"].items():
        api.send_and_assert_command(f"{CTRL}.{name}_PRM_SET", [value])
    api.send_and_assert_command(f"{SIM}.TERRAIN_SAND_PRM_SET", [0.33])
    api.clear_histories()
    set_seed(api, DEFAULT_SEED)
    terrain = Terrain(DEFAULT_SEED, sand=0.33)
    target = find_sand_target(terrain)

    takeoff_and_hover(api, 5.0)
    api.clear_histories()
    api.send_and_assert_command(f"{CTRL}.GOTO_POSITION", list(target))
    api.assert_event(f"{CTRL}.SensorLost", start=0, timeout=60)
    back = api.assert_event(f"{CTRL}.NavReturnStarted", start=0, timeout=5)
    assert event_args(back)[0] < 20.0
    api.assert_event(f"{CTRL}.NavReturnSucceeded", start=0, timeout=40)
    api.assert_event_count(0, f"{CTRL}.NavSearchStarted", start=0)
    api.assert_event_count(0, f"{CTRL}.SensorEmergencyLanding", start=0)
    # Hovering where the camera tracks the ground
    api.assert_telemetry(f"{CTRL}.Mode", "HOVERING", start="NOW", timeout=5)
    api.await_telemetry_count(3, f"{CTRL}.NavValid", timeout=10)
    assert samples(api, f"{CTRL}.NavValid")[-1], "Out of the sand: the camera tracks the ground"
    api.send_and_assert_command(f"{CTRL}.LAND")
    wait_landed(api, timeout=60)
    api.assert_event_count(0, f"{SIM}.Crash", start=0)


def test_route_actions_and_photo(vehicle):
    """A route with an action at each point, as the flights of Ingenuity were planned: hold 3 s, a full turn, a
    picture with the color camera, then land at the last point"""
    api = vehicle
    terrain = Terrain(DEFAULT_SEED)
    points = [(12.0, -12.0), (22.0, 2.0), (10.0, 6.0)]
    assert clear_route(terrain, points)
    actions = [("HOLD", 3.0), ("LOOK_AROUND", 0.0), ("PHOTO", 0.0)]
    api.send_and_assert_command(f"{CTRL}.ROUTE_CLEAR")
    for (x, y), (action, value) in zip(points, actions):
        api.send_and_assert_command(f"{CTRL}.ROUTE_ADD", [x, y, 5.0])
        api.send_and_assert_command(f"{CTRL}.ROUTE_POINT_ACTION", [action, value])
    api.send_and_assert_command(f"{CTRL}.ROUTE_ADD", [0.0, 0.0, 5.0])
    api.send_and_assert_command(f"{CTRL}.ROUTE_POINT_ACTION", ["LAND", 0.0])
    takeoff_and_hover(api, 5.0)
    api.clear_histories()
    api.send_and_assert_command(f"{CTRL}.ROUTE_START")
    for index, (action, _value) in enumerate(actions, start=1):
        api.assert_event(f"{CTRL}.RouteActionStarted", [index, action], start=0, timeout=60)
        api.assert_event(f"{CTRL}.RouteActionDone", [index, action], start=0, timeout=30)
    photo = api.assert_event(f"{SIM}.PhotoTaken", start=0, timeout=5)
    x, y, agl = event_args(photo)[1:4]
    assert math.hypot(x - 10.0, y - 6.0) < 1.5, f"Picture taken at ({x:.1f}, {y:.1f})"
    assert 4.0 < agl < 6.0
    # The last point: the route ends with a landing there
    wait_landed(api, timeout=90)
    assert math.hypot(latest(api, f"{SIM}.PosX"), latest(api, f"{SIM}.PosY")) < 1.5
    api.assert_event_count(0, f"{SIM}.Crash", start=0)


def test_martian_night(vehicle):
    """A night on Mars, in a few seconds (SIM_WAIT): from the evening to the next morning the heaters keep the
    electronics warm on the battery; with an empty battery at dusk the electronics freeze and the vehicle is lost"""
    api = vehicle
    api.send_and_assert_command(f"{SIM}.START_SOLAR_HOUR_PRM_SET", [17.0])
    api.send_and_assert_command(f"{SIM}.SIM_RESET")
    api.assert_telemetry(f"{CTRL}.Mode", "LANDED", timeout=5)
    api.clear_histories()
    # Until 9:00 the next morning
    api.send_and_assert_command(f"{SIM}.SIM_WAIT", [16.0])
    done = api.assert_event(f"{SIM}.WaitDone", start=0, timeout=10)
    hours, solar_hour, battery, min_temp = event_args(done)
    assert solar_hour == pytest.approx(9.0, abs=0.1)
    assert min_temp > -20.0, f"Electronics at {min_temp:.1f} degC"
    assert 30.0 < battery < 100.0, f"Battery {battery:.1f}% in the morning (the heaters used part of it)"
    api.assert_telemetry(f"{SIM}.SolarPower", predicates.greater_than(0.5), start="NOW", timeout=5)
    # The same night with an empty battery: no heaters, the electronics freeze
    api.send_and_assert_command(f"{SIM}.SIM_RESET")
    api.assert_telemetry(f"{CTRL}.Mode", "LANDED", timeout=5)
    api.send_and_assert_command(f"{SIM}.SIM_SET_BATTERY", [0.0])
    api.clear_histories()
    api.send_and_assert_command(f"{SIM}.SIM_WAIT", [16.0])
    api.assert_event(f"{SIM}.ElectronicsFrozen", start=0, timeout=10)
    api.assert_event(f"{CTRL}.VehicleLost", start=0, timeout=10)
    # A new power-on brings it back (as a reset of the simulation)
    api.send_and_assert_command(f"{SIM}.SIM_RESET")
    api.assert_telemetry(f"{CTRL}.Mode", "LANDED", timeout=10)


def build_sequence(name, lines):
    """Write and compile a command sequence in the seq/ directory of the MtkDeployment application; returns its CS_RUN name"""
    dictionary = sorted(PROJECT.glob("build-artifacts/*/MtkDeployment/dict/MtkDeploymentTopologyDictionary.json"))[0]
    directory = dictionary.parent.parent / "bin" / "seq"
    directory.mkdir(parents=True, exist_ok=True)
    source, binary = directory / f"{name}.seq", directory / f"{name}.bin"
    source.write_text("\n".join(lines) + "\n", encoding="utf-8")
    seqgen = Path(sys.executable).parent / "fprime-seqgen"
    subprocess.run([str(seqgen), "--dictionary", str(dictionary), str(source), str(binary)], check=True, capture_output=True, timeout=60)
    return f"seq/{name}.bin", (source, binary)


def test_saved_route_sequence(vehicle):
    """A route saved as an F´ command sequence (takeoff, route, a weather change) is flown by the command sequencer"""
    api = vehicle
    terrain = Terrain(DEFAULT_SEED)
    points = [(12.0, -12.0, 5.0), (22.0, 2.0, 5.0)]
    assert clear_route(terrain, [(x, y) for x, y, _ in points])
    run_name, files = build_sequence("ftk_test_route", [
        "R00:00:00 MtkDeployment.flightCtrl.ROUTE_CLEAR",
        *[f"R00:00:00 MtkDeployment.flightCtrl.ROUTE_ADD {x} {y} {h}" for x, y, h in points],
        "R00:00:00 MtkDeployment.flightCtrl.TAKEOFF 5.0",
        "R00:00:14 MtkDeployment.flightCtrl.ROUTE_START",
        "R00:00:05 MtkDeployment.heliSim.WIND_SPEED_PRM_SET 4.5",
    ])
    try:
        api.send_and_assert_command("MtkDeployment.cmdSeq.CS_RUN", [run_name, "NO_BLOCK"])
        api.assert_event(f"{CTRL}.RouteStarted", [2], start=0, timeout=30)
        api.assert_event("MtkDeployment.cmdSeq.CS_SequenceComplete", start=0, timeout=15)
        api.assert_telemetry(f"{SIM}.WindSpeed", predicates.greater_than(3.0), start=0, timeout=10)
        api.assert_event(f"{CTRL}.RouteCompleted", [2], start=0, timeout=90)
        api.assert_event_count(0, f"{SIM}.Crash", start=0)
        api.send_and_assert_command(f"{CTRL}.LAND")
        wait_landed(api)
    finally:
        for path in files:
            path.unlink(missing_ok=True)


def test_pilot_profiles(vehicle):
    """The pilot profiles change how the flight software flies: Fast cruises at about 4 m/s, Cautious at 1 m/s"""
    api = vehicle
    terrain = Terrain(DEFAULT_SEED)
    # Short legs, back to the center of the flat pad: the visual odometry drifts by a few percent of the
    # distance flown, and after a long flight the landing could end on the slope at the edge of the pad
    out, back = (20.0, 20.0), (0.0, 0.0)
    assert clear_route(terrain, [out, back], margin=1.0)
    takeoff_and_hover(api, 5.0)
    speeds = {}
    for pilot, target in (("fast", out), ("cautious", back)):
        for name, value in PILOTS[pilot]["fsw"].items():
            api.send_and_assert_command(f"{CTRL}.{name}_PRM_SET", [value])
        api.clear_histories()
        fly_to(api, *target, timeout=90)
        speeds[pilot] = max(samples(api, f"{SIM}.GroundSpeed"))
    # Cruise speeds 4 and 1 m/s; the wind and the turbulence add a few tenths
    assert speeds["fast"] > 3.2, f"Fast pilot: {speeds}"
    assert speeds["cautious"] < 1.6, f"Cautious pilot: {speeds}"
    assert speeds["fast"] > 2.5 * speeds["cautious"], f"Pilot speeds: {speeds}"
    api.send_and_assert_command(f"{CTRL}.LAND")
    wait_landed(api, timeout=60)
    api.assert_event_count(0, f"{SIM}.Crash", start=0)


def test_terrain_sand_and_rocks_match_simulator(vehicle):
    """More sand, more and bigger rocks: the simulator and the Python mission map still agree"""
    api = vehicle
    api.send_and_assert_command(f"{SIM}.TERRAIN_SAND_PRM_SET", [0.6])
    api.send_and_assert_command(f"{SIM}.TERRAIN_ROCKS_PRM_SET", [30])
    api.send_and_assert_command(f"{SIM}.TERRAIN_ROCK_SIZE_PRM_SET", [2.0])
    api.clear_histories()
    set_seed(api, 42)
    terrain = Terrain(42, sand=0.6, rocks=30, rock_size=2.0)
    # (the parameter changes regenerate the old terrain first: look for the one of seed 42)
    generated = api.assert_event(f"{SIM}.TerrainGenerated", [42, None], start=0, timeout=5)
    assert event_args(generated) == [42, len(terrain.rocks)]
    assert len(terrain.rocks) == 30
    spots = [(x, y) for x in (-60.0, -20.0, 30.0, 70.0) for y in (-50.0, 40.0) if terrain.slope_deg(x, y) < 10.0]
    assert len(spots) >= 3
    for x, y in spots[:3]:
        api.send_and_assert_command(f"{SIM}.SIM_SET_POSITION", [x, y])
        expected = terrain.height(x, y)
        api.assert_telemetry(f"{SIM}.TerrainHeight", predicates.within_range(expected - 1e-3, expected + 1e-3), start="NOW", timeout=5)
    api.send_and_assert_command(f"{SIM}.SIM_RESET")


def test_navcam_sees_terrain(vehicle):
    """Hovering over the pad the navigation camera tracks many ground features and the estimate is accurate"""
    api = vehicle
    takeoff_and_hover(api, 5.0)
    api.clear_histories()
    features = [s.get_val() for s in api.await_telemetry_count(4, f"{SIM}.NavFeatures", timeout=10)]
    assert min(features) >= 10, f"Too few features tracked: {features}"
    assert latest(api, f"{SIM}.NavValid") is True
    # The flight software knows where it is (visual odometry + IMU) within a few tens of centimeters
    assert abs(latest(api, f"{CTRL}.PositionX") - latest(api, f"{SIM}.PosX")) < 0.4
    assert abs(latest(api, f"{CTRL}.PositionY") - latest(api, f"{SIM}.PosY")) < 0.4
    assert abs(latest(api, f"{CTRL}.MeasuredAgl") - latest(api, f"{SIM}.Agl")) < 0.2
    api.send_and_assert_command(f"{CTRL}.LAND")
    wait_landed(api)
