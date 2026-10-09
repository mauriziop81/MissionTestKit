"""test_rover_and_helicopter.py:

Software-in-the-loop integration tests for the pair rover + Ingenuity (config/vehicles.json
"rover-ingenuity"): two vehicles, each with its own software and simulator (MtkDeployment.flightCtrl with
MtkDeployment.heliSim, MtkDeployment.driveCtrl with MtkDeployment.roverSim), at the same time on the same terrain. The helicopter
starts from its pad at the origin, the rover 3 m south of it.

    python -m pytest test/int/test_rover_and_helicopter.py --dictionary <dictionary> -v
"""
import json
import math
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]

CTRL = "MtkDeployment.flightCtrl"
HELI = "MtkDeployment.heliSim"
DRIVE = "MtkDeployment.driveCtrl"
ROVER = "MtkDeployment.roverSim"

PAIR = json.loads((ROOT / "config" / "vehicles.json").read_text(encoding="utf-8"))["rover-ingenuity"]
PILOTS = json.loads((ROOT / "config" / "pilots.json").read_text(encoding="utf-8"))
WORLDS = json.loads((ROOT / "config" / "worlds.json").read_text(encoding="utf-8"))
# The parameters of each component: the world (Mars), the standard pilot, then the pair (it wins)
PARAMS = {
    CTRL: {"MAX_ALTITUDE": 24.0, **PILOTS["standard"]["fsw"], **WORLDS["mars"]["fsw"], **PAIR["fsw"]},
    HELI: {**WORLDS["mars"]["sim"], "WIND_SPEED": 0.0, "TURBULENCE": 0.0, "START_SOLAR_HOUR": 12.0,
           "TERRAIN_SAND": 0.03, "TERRAIN_ROCKS": -1, "TERRAIN_ROCK_SIZE": 1.0, "TERRAIN_SEED": 1, **PAIR["sim"]},
    DRIVE: {"HEADING_GAIN": 1.0, "TURN_IN_PLACE_ANGLE": 20.0, "POSITION_TOLERANCE": 0.2, "VO_GAIN": 1.0,
            **PAIR["roverFsw"]},
    ROVER: {"TERRAIN_SAND": 0.03, "TERRAIN_ROCKS": -1, "TERRAIN_ROCK_SIZE": 1.0, "TERRAIN_SEED": 1,
            "START_SOLAR_HOUR": 12.0, "DUST_OPACITY": 0.5, **PAIR["roverSim"]},
}
START = (PAIR["roverSim"]["START_X"], PAIR["roverSim"]["START_Y"])


def latest(api, channel, timeout=5):
    """Latest value of a telemetry channel"""
    return api.await_telemetry(channel, timeout=timeout).get_val()


@pytest.fixture
def pair(fprime_test_api):
    """Both vehicles at their start, full batteries, the parameters of the pair, no placed rocks"""
    api = fprime_test_api
    for sim in (HELI, ROVER):
        api.send_and_assert_command(f"{sim}.SIM_RESUME")
        api.send_and_assert_command(f"{sim}.SIM_CLEAR_ROCKS")
    api.send_and_assert_command(f"{DRIVE}.STOP")
    mode = latest(api, f"{CTRL}.Mode")
    if mode not in ("LANDED", "CRASHED"):
        api.send_and_assert_command(f"{CTRL}.LAND")
        api.assert_telemetry(f"{CTRL}.Mode", "LANDED", timeout=90)
    for component, params in PARAMS.items():
        for name, value in params.items():
            api.send_and_assert_command(f"{component}.{name}_PRM_SET", [value])
    api.clear_histories()
    api.send_and_assert_command(f"{HELI}.SIM_RESET")
    api.send_and_assert_command(f"{ROVER}.SIM_RESET")
    api.assert_event(f"{DRIVE}.PowerOn", start=0, timeout=5)
    api.assert_telemetry(f"{CTRL}.Mode", "LANDED", timeout=5)
    api.assert_telemetry(f"{DRIVE}.Mode", "PARKED", timeout=5)
    # (Ingenuity has no sun sensor: the ground gives the heading, here the true one)
    api.send_and_assert_command(f"{CTRL}.SET_HEADING", [latest(api, f"{HELI}.Yaw")])
    api.clear_histories()
    yield api
    api.clear_histories()


def test_both_vehicles_start_at_their_places(pair):
    """The helicopter on its pad at the origin, the rover 3 m south, on the same terrain"""
    api = pair
    assert latest(api, f"{HELI}.PosX") == pytest.approx(0.0, abs=0.05)
    assert latest(api, f"{HELI}.PosY") == pytest.approx(0.0, abs=0.05)
    assert latest(api, f"{ROVER}.PosX") == pytest.approx(START[0], abs=0.01)
    assert latest(api, f"{ROVER}.PosY") == pytest.approx(START[1], abs=0.01)
    # The drive software knows where it landed (given by the ground)
    assert latest(api, f"{DRIVE}.EstX") == pytest.approx(START[0], abs=0.05)
    assert latest(api, f"{DRIVE}.EstY") == pytest.approx(START[1], abs=0.05)
    # Beside the pad, on the flat ground of the landing area (the same terrain in both simulators: seed 1)
    assert latest(api, f"{ROVER}.Altitude") == pytest.approx(0.0, abs=0.05)
    assert latest(api, f"{ROVER}.Roll") == pytest.approx(0.0, abs=0.5)


def test_scout_then_drive(pair):
    """The helicopter scouts ahead of the rover (flies there, takes a picture, comes back and lands); then the
    rover drives to the scouted point. Each vehicle is driven by its own software, at the same time"""
    api = pair
    target = (3.0, -3.0)
    api.send_and_assert_command(f"{CTRL}.TAKEOFF", [4.0])
    api.assert_event(f"{CTRL}.AltitudeReached", start=0, timeout=30)
    # While the helicopter flies, the rover turns towards the point (they move together)
    api.send_and_assert_command(f"{DRIVE}.TURN_TO", [0.0])
    api.send_and_assert_command(f"{CTRL}.GOTO_POSITION", list(target))
    api.assert_event(f"{CTRL}.WaypointReached", start=0, timeout=60)
    api.send_and_assert_command(f"{CTRL}.TAKE_PHOTO")
    api.assert_event(f"{HELI}.PhotoTaken", start=0, timeout=10)
    api.send_and_assert_command(f"{CTRL}.RETURN_HOME")
    api.clear_histories()
    # The rover drives to the scouted point while the helicopter flies back
    api.send_and_assert_command(f"{DRIVE}.DRIVE_TO", list(target))
    api.assert_telemetry(f"{DRIVE}.Mode", "DRIVING", timeout=5)
    api.assert_event(f"{CTRL}.Landed", start=0, timeout=90)
    api.assert_event(f"{DRIVE}.Arrived", start=0, timeout=60)
    assert latest(api, f"{ROVER}.PosX") == pytest.approx(target[0], abs=0.3)
    assert latest(api, f"{ROVER}.PosY") == pytest.approx(target[1], abs=0.3)
    # The helicopter is back on its pad, the rover where it was sent: 3 m apart at least
    hx, hy = latest(api, f"{HELI}.PosX"), latest(api, f"{HELI}.PosY")
    assert math.hypot(hx, hy) < 0.5
    assert math.hypot(hx - target[0], hy - target[1]) > 3.0
    assert latest(api, f"{CTRL}.Mode") == "LANDED"
    assert latest(api, f"{DRIVE}.Mode") == "PARKED"


def test_a_shared_rock(pair):
    """A rock placed in both simulators (the dashboard does so for a pair): the hazard cameras of the rover see it
    and the rover stops; the helicopter rangefinder sees it when flying over it"""
    api = pair
    # 3 m east of the rover, 1 m high (higher than its ground clearance)
    rock = [START[0] + 3.0, START[1], 0.8, 1.0]
    for sim in (HELI, ROVER):
        api.send_and_assert_command(f"{sim}.SIM_PLACE_ROCK", rock)
    # The rover drives east, towards the rock: it stops 1 m before it
    api.send_and_assert_command(f"{DRIVE}.DRIVE_TO", [START[0] + 3.5, START[1]])
    stop = api.assert_event(f"{DRIVE}.HazardStop", start=0, timeout=30)
    assert str(stop.get_args()[0].val).endswith("OBSTACLE")
    assert latest(api, f"{ROVER}.PosX") == pytest.approx(START[0] + 0.2, abs=0.2)
    # The helicopter flies over the same rock at 3 m: its rangefinder measures about 2 m above the top
    api.send_and_assert_command(f"{CTRL}.TAKEOFF", [3.0])
    api.assert_event(f"{CTRL}.AltitudeReached", start=0, timeout=30)
    api.send_and_assert_command(f"{CTRL}.GOTO_POSITION", rock[:2])
    api.assert_event(f"{CTRL}.WaypointReached", start=0, timeout=60)
    api.await_telemetry_count(3, f"{HELI}.MeasuredRange", timeout=10)
    assert latest(api, f"{HELI}.TerrainHeight") > 0.5
    api.send_and_assert_command(f"{CTRL}.RETURN_HOME")
    api.assert_event(f"{CTRL}.Landed", start=0, timeout=90)
