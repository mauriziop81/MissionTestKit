"""test_rover_drive.py:

Software-in-the-loop integration tests for the simulated Mars rover.

The real drive software (MtkDeployment.driveCtrl) runs inside the MtkDeployment deployment and drives the simulated rover
(MtkDeployment.roverSim) on the procedural terrain shared with the helicopter. Every test commands the rover from
the ground system like an operator would, then verifies the outcome through events and telemetry. The
drives stay on the flat landing area (4 m around the origin); the slopes are rocks placed by the tests.

    python -m pytest test/int/test_rover_drive.py --dictionary <dictionary> -v
"""
import json
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]

DRIVE = "MtkDeployment.driveCtrl"
SIM = "MtkDeployment.roverSim"
CMD_ERROR = "CdhCore.cmdDisp.OpCodeError"

# The rover of config/vehicles.json, as the dashboard selects it
ROVER = json.loads((ROOT / "config" / "vehicles.json").read_text(encoding="utf-8"))["curiosity"]
# Settings of every test unless the test changes them
DRIVE_DEFAULTS = {
    "HEADING_GAIN": 1.0, "TURN_IN_PLACE_ANGLE": 20.0, "POSITION_TOLERANCE": 0.2, "HEADING_TOLERANCE": 1.0,
    "VO_GAIN": 1.0, "SUN_GAIN": 0.5, "BIAS_GAIN": 0.2,
    **ROVER["fsw"],
}
SIM_DEFAULTS = {
    "TERRAIN_SAND": 0.03, "TERRAIN_ROCKS": -1, "TERRAIN_ROCK_SIZE": 1.0, "START_SOLAR_HOUR": 12.0,
    "DUST_OPACITY": 0.5,
    **ROVER["sim"],
}
DEFAULT_SEED = 1


def event_args(event):
    """Values of the arguments of an event"""
    return [arg.val for arg in event.get_args()]


def latest(api, channel, timeout=5):
    """Latest value of a telemetry channel"""
    return api.await_telemetry(channel, timeout=timeout).get_val()


def hazard(api, kind, timeout):
    """Wait for a hazard stop and check its kind; the measured value"""
    stop = api.assert_event(f"{DRIVE}.HazardStop", start=0, timeout=timeout)
    found, value = event_args(stop)
    assert str(found).endswith(kind), f"hazard stop {found} ({value}) instead of {kind}"
    api.assert_telemetry(f"{DRIVE}.Mode", "HAZARD_STOP", timeout=5)
    return value


@pytest.fixture
def rover(fprime_test_api):
    """Rover parked at the origin of the default terrain, full battery, default parameters, no placed rocks"""
    api = fprime_test_api
    # A previous test may have left the world frozen, a sensor failed or the rover driving
    api.send_and_assert_command(f"{SIM}.SIM_RESUME")
    api.send_and_assert_command(f"{SIM}.SIM_SENSOR_FAULT", ["VISUAL_ODOMETRY", False])
    api.send_and_assert_command(f"{SIM}.SIM_SENSOR_FAULT", ["HAZCAM", False])
    api.send_and_assert_command(f"{SIM}.SIM_CLEAR_ROCKS")
    api.send_and_assert_command(f"{DRIVE}.STOP")
    api.send_and_assert_command(f"{DRIVE}.ROUTE_CLEAR")
    for name, value in DRIVE_DEFAULTS.items():
        api.send_and_assert_command(f"{DRIVE}.{name}_PRM_SET", [value])
    for name, value in SIM_DEFAULTS.items():
        api.send_and_assert_command(f"{SIM}.{name}_PRM_SET", [value])
    api.send_and_assert_command(f"{SIM}.TERRAIN_SEED_PRM_SET", [DEFAULT_SEED])
    api.clear_histories()
    api.send_and_assert_command(f"{SIM}.SIM_RESET")
    # The drive software sees the clock of the rover going back: a new power-on, parked at the origin
    api.assert_event(f"{DRIVE}.PowerOn", start=0, timeout=5)
    api.assert_telemetry(f"{DRIVE}.Mode", "PARKED", timeout=5)
    api.clear_histories()
    yield api
    api.clear_histories()


def drive_to(api, x, y, timeout):
    """Drive to a point and wait for the arrival"""
    api.send_and_assert_command(f"{DRIVE}.DRIVE_TO", [x, y])
    return api.assert_event(f"{DRIVE}.Arrived", start=0, timeout=timeout)


def place_slope(api):
    """A low rock ahead (0.5 m high, 2 m in radius, at 4 m): lower than the ground clearance, the rover climbs it.
    Not a hazard for the cameras (only higher rocks are)"""
    api.send_and_assert_command(f"{SIM}.HAZARD_ROCK_HEIGHT_PRM_SET", [0.6])
    api.send_and_assert_command(f"{SIM}.SIM_PLACE_ROCK", [4.0, 0.0, 2.0, 0.5])


def test_drive_to_point(rover):
    """DRIVE_TO a point straight ahead: the rover arrives within the tolerance and parks"""
    api = rover
    drive_to(api, 3.0, 0.0, timeout=45)
    api.assert_telemetry(f"{DRIVE}.Mode", "PARKED", timeout=5)
    assert latest(api, f"{SIM}.PosX") == pytest.approx(3.0, abs=0.3)
    assert latest(api, f"{SIM}.PosY") == pytest.approx(0.0, abs=0.2)
    # The estimate of the drive software (odometry + visual odometry) agrees with the truth
    assert latest(api, f"{DRIVE}.EstX") == pytest.approx(latest(api, f"{SIM}.PosX"), abs=0.15)
    assert latest(api, f"{DRIVE}.DriveCount") == 1
    assert latest(api, f"{DRIVE}.Odometer") == pytest.approx(3.0, abs=0.4)


def test_turn_in_place_then_drive(rover):
    """A point to the left: the rover turns in place first, then drives there"""
    api = rover
    api.send_and_assert_command(f"{DRIVE}.DRIVE_TO", [0.0, 3.0])
    api.assert_telemetry(f"{DRIVE}.Mode", "TURNING", timeout=5)
    api.assert_event(f"{DRIVE}.Arrived", start=0, timeout=75)
    assert latest(api, f"{SIM}.Yaw") == pytest.approx(90.0, abs=5.0)
    assert latest(api, f"{SIM}.PosX") == pytest.approx(0.0, abs=0.3)
    assert latest(api, f"{SIM}.PosY") == pytest.approx(3.0, abs=0.3)
    # TURN_TO: back to the east
    api.send_and_assert_command(f"{DRIVE}.TURN_TO", [0.0])
    api.assert_event(f"{DRIVE}.TurnDone", start=0, timeout=40)
    assert latest(api, f"{SIM}.Yaw") == pytest.approx(0.0, abs=3.0)


def test_route(rover):
    """A route of three points around a square, then parked at the last point"""
    api = rover
    for x, y in ((2.0, 0.0), (2.0, 2.0), (0.0, 2.0)):
        api.send_and_assert_command(f"{DRIVE}.ROUTE_ADD", [x, y])
    api.send_and_assert_command(f"{DRIVE}.ROUTE_START")
    api.assert_event(f"{DRIVE}.RouteStarted", [3], start=0, timeout=5)
    api.assert_event(f"{DRIVE}.RouteDone", start=0, timeout=200)
    api.assert_event_count(3, f"{DRIVE}.RoutePointReached", start=0, timeout=5)
    assert latest(api, f"{SIM}.PosX") == pytest.approx(0.0, abs=0.35)
    assert latest(api, f"{SIM}.PosY") == pytest.approx(2.0, abs=0.35)
    api.assert_telemetry(f"{DRIVE}.Mode", "PARKED", timeout=5)


def test_obstacle_stop_and_back_up(rover):
    """A rock 1 m high ahead: the hazard cameras see it, the rover stops 1 m before it and waits; it backs up"""
    api = rover
    api.send_and_assert_command(f"{SIM}.SIM_PLACE_ROCK", [3.5, 0.0, 0.8, 1.0])
    api.send_and_assert_command(f"{DRIVE}.DRIVE_TO", [6.0, 0.0])
    distance = hazard(api, "OBSTACLE", timeout=30)
    assert distance < 1.0
    # Its front 1 m from the edge of the rock: center at about 0.7 m from the origin
    assert latest(api, f"{SIM}.PosX") == pytest.approx(0.7, abs=0.2)
    assert latest(api, f"{DRIVE}.LastHazard").endswith("OBSTACLE")
    assert latest(api, f"{SIM}.Crashed") is False
    # The hazard cameras look forward: backing up is allowed
    api.clear_histories()
    api.send_and_assert_command(f"{DRIVE}.BACK_UP", [0.5])
    api.assert_event(f"{DRIVE}.Arrived", start=0, timeout=20)
    assert latest(api, f"{SIM}.PosX") == pytest.approx(0.2, abs=0.2)
    api.assert_telemetry(f"{DRIVE}.Mode", "PARKED", timeout=5)


def test_slip_stop_on_a_slope(rover):
    """Climbing a slope the wheels slip more and more: measured against the visual odometry, the drive stops"""
    api = rover
    place_slope(api)
    # Loose ground: much more slip per degree of slope
    api.send_and_assert_command(f"{SIM}.SLIP_PER_DEG_PRM_SET", [0.06])
    api.send_and_assert_command(f"{DRIVE}.DRIVE_TO", [3.5, 0.0])
    slip = hazard(api, "SLIP", timeout=60)
    assert slip > 0.6
    assert latest(api, f"{SIM}.PosX") < 3.0
    assert latest(api, f"{SIM}.Crashed") is False


def test_tilt_stop(rover):
    """Climbing the same slope with a low tilt limit: the drive stops before it is too steep"""
    api = rover
    place_slope(api)
    api.send_and_assert_command(f"{DRIVE}.TILT_LIMIT_PRM_SET", [8.0])
    api.send_and_assert_command(f"{DRIVE}.DRIVE_TO", [3.5, 0.0])
    tilt = hazard(api, "TILT", timeout=60)
    assert tilt > 8.0
    assert latest(api, f"{SIM}.Pitch") == pytest.approx(8.0, abs=2.0)
    assert latest(api, f"{SIM}.Crashed") is False


def test_rollover_lost_then_reset(rover):
    """A rover that rolls over is lost: every drive is refused until the simulation is reset"""
    api = rover
    place_slope(api)
    api.send_and_assert_command(f"{SIM}.ROLLOVER_TILT_PRM_SET", [8.0])
    api.send_and_assert_command(f"{DRIVE}.TILT_LIMIT_PRM_SET", [30.0])
    api.send_and_assert_command(f"{DRIVE}.DRIVE_TO", [3.5, 0.0])
    api.assert_event(f"{SIM}.Rollover", start=0, timeout=60)
    api.assert_event(f"{DRIVE}.VehicleLost", start=0, timeout=5)
    api.assert_telemetry(f"{DRIVE}.Mode", "LOST", timeout=5)
    api.clear_histories()
    api.send_command(f"{DRIVE}.DRIVE_TO", [0.0, 0.0])
    api.assert_event(f"{DRIVE}.RoverLost", start=0, timeout=5)
    api.assert_event(CMD_ERROR, start=0, timeout=5)
    # A reset: a new rover at the origin
    api.send_and_assert_command(f"{SIM}.SIM_RESET")
    api.assert_event(f"{DRIVE}.PowerOn", start=0, timeout=5)
    api.assert_telemetry(f"{DRIVE}.Mode", "PARKED", timeout=5)


def test_battery_reserve(rover):
    """Below the battery reserve a drive is refused; a drive in progress stops at the reserve"""
    api = rover
    api.send_and_assert_command(f"{SIM}.SIM_SET_BATTERY", [15.0])
    api.await_telemetry_count(2, f"{DRIVE}.Battery", timeout=5)
    api.clear_histories()
    api.send_command(f"{DRIVE}.DRIVE_TO", [3.0, 0.0])
    refused = api.assert_event(f"{DRIVE}.DriveRefused", start=0, timeout=5)
    assert str(event_args(refused)[0]).endswith("BATTERY")
    api.assert_event(CMD_ERROR, start=0, timeout=5)

    api.send_and_assert_command(f"{SIM}.SIM_SET_BATTERY", [60.0])
    api.await_telemetry_count(2, f"{DRIVE}.Battery", timeout=5)
    api.clear_histories()
    api.send_and_assert_command(f"{DRIVE}.DRIVE_TO", [3.5, 0.0])
    api.assert_telemetry(f"{DRIVE}.Mode", "DRIVING", timeout=5)
    api.send_and_assert_command(f"{SIM}.SIM_SET_BATTERY", [18.0])
    level = hazard(api, "BATTERY", timeout=10)
    assert level == pytest.approx(18.0, abs=0.5)
    assert latest(api, f"{SIM}.PosX") < 2.0


def test_visual_odometry_lost(rover):
    """Without visual odometry for 10 s while driving the rover stops; repaired, the drive goes on"""
    api = rover
    api.send_and_assert_command(f"{SIM}.SIM_SENSOR_FAULT", ["VISUAL_ODOMETRY", True])
    api.send_and_assert_command(f"{DRIVE}.DRIVE_TO", [3.5, 0.0])
    lost = hazard(api, "NAVIGATION", timeout=30)
    assert lost == pytest.approx(10.0, abs=1.0)
    assert latest(api, f"{SIM}.PosX") == pytest.approx(1.5, abs=0.4)
    api.send_and_assert_command(f"{SIM}.SIM_SENSOR_FAULT", ["VISUAL_ODOMETRY", False])
    api.clear_histories()
    drive_to(api, 3.5, 0.0, timeout=40)
    assert latest(api, f"{SIM}.PosX") == pytest.approx(3.5, abs=0.3)
