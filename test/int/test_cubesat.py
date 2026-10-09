"""test_cubesat.py:

Software-in-the-loop integration tests for the CubeSat in orbit around Mars (config/vehicles.json
"cubesat"): the real attitude software (MtkDeployment.adcsCtrl) drives the simulated CubeSat (MtkDeployment.orbitSim) in the
MtkDeployment deployment. Every test commands it from the ground like an operator, then verifies the outcome through
events and telemetry. The orbit runs faster than real time (TIME_WARP), the attitude in real time.

    python -m pytest test/int/test_cubesat.py --dictionary <dictionary> -v
"""
import json
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]

ADCS = "MtkDeployment.adcsCtrl"
SIM = "MtkDeployment.orbitSim"
CMD_ERROR = "CdhCore.cmdDisp.OpCodeError"

CUBESAT = json.loads((ROOT / "config" / "vehicles.json").read_text(encoding="utf-8"))["cubesat"]
# Settings of every test unless the test changes them: the CubeSat of the dashboard, the default software
ADCS_DEFAULTS = {"MAX_SLEW_RATE": 0.8, "STAR_LOST_LIMIT": 300.0, "IMAGE_POINTING_LIMIT": 1.0, **CUBESAT["fsw"]}
SIM_DEFAULTS = {"DISTURBANCE_TORQUE": 0.000002, **CUBESAT["sim"]}


def event_args(event):
    """Values of the arguments of an event"""
    return [arg.val for arg in event.get_args()]


def latest(api, channel, timeout=5):
    """Latest value of a telemetry channel"""
    return api.await_telemetry(channel, timeout=timeout).get_val()


def wait_until(api, channel, check, timeout):
    """Wait until a telemetry value passes a check; the last value"""
    end = time.time() + timeout
    value = None
    while time.time() < end:
        value = latest(api, channel)
        if check(value):
            return value
    return value


@pytest.fixture
def cubesat(fprime_test_api):
    """The CubeSat at the start of its orbit, out of the deployer (tumbling), full battery and propellant"""
    api = fprime_test_api
    api.send_and_assert_command(f"{SIM}.SIM_RESUME")
    api.send_and_assert_command(f"{SIM}.SIM_SENSOR_FAULT", ["STAR_TRACKER", False])
    api.send_and_assert_command(f"{SIM}.SIM_SENSOR_FAULT", ["SUN_SENSOR", False])
    for name, value in ADCS_DEFAULTS.items():
        api.send_and_assert_command(f"{ADCS}.{name}_PRM_SET", [value])
    for name, value in SIM_DEFAULTS.items():
        api.send_and_assert_command(f"{SIM}.{name}_PRM_SET", [value])
    api.clear_histories()
    api.send_and_assert_command(f"{SIM}.SIM_RESET")
    # The attitude software sees the clock going back: a new power-on, detumbling
    api.assert_event(f"{ADCS}.PowerOn", start=0, timeout=5)
    api.assert_telemetry(f"{ADCS}.Mode", "DETUMBLE", timeout=5)
    yield api
    api.clear_histories()


def to_sun_safe(api):
    """Out of the deployer: detumbled, then the panels to the Sun"""
    detumbled = api.assert_event(f"{ADCS}.SafeMode", start=0, timeout=120)
    assert str(event_args(detumbled)[0]).endswith("DETUMBLED")
    api.assert_telemetry(f"{ADCS}.Mode", "SUN_SAFE", timeout=5)


def test_detumble_then_sun(cubesat):
    """The rotation of the deployer (4 deg/s) damped by the wheels, then the solar panels to the Sun"""
    api = cubesat
    # (the rate written at the reset: the detumbling damps it within seconds)
    rates = [item.get_val() for item in api.get_telemetry_test_history().retrieve()
             if item.template.get_full_name() == f"{SIM}.BodyRate"]
    assert max(rates) > 3.0
    to_sun_safe(api)
    assert latest(api, f"{SIM}.BodyRate") < 0.3
    # The momentum of the rotation is now in the wheels
    assert latest(api, f"{SIM}.WheelMomentum") > 10.0
    angle = wait_until(api, f"{SIM}.SunAngle", lambda a: a < 3.0, timeout=420)
    assert angle < 3.0
    assert latest(api, f"{SIM}.SolarPower") > 14.0
    assert latest(api, f"{ADCS}.SunValid") is True


def test_nadir_and_picture(cubesat):
    """With the star tracker: the camera to the center of Mars, then a picture of the point under the CubeSat"""
    api = cubesat
    to_sun_safe(api)
    # NADIR needs a star tracker solution: as soon as the rotation is slow enough
    wait_until(api, f"{ADCS}.StarValid", lambda v: v is True, timeout=120)
    api.send_and_assert_command(f"{ADCS}.SET_MODE", ["NADIR"])
    api.assert_telemetry(f"{ADCS}.Mode", "NADIR", timeout=5)
    off = wait_until(api, f"{SIM}.OffNadir", lambda a: a < 0.5, timeout=600)
    assert off < 0.5
    assert latest(api, f"{ADCS}.PointingError") < 1.0
    api.clear_histories()
    api.send_and_assert_command(f"{ADCS}.TAKE_IMAGE")
    image = api.assert_event(f"{SIM}.ImageTaken", start=0, timeout=10)
    latitude, longitude, off_nadir = event_args(image)
    # The picture is centered under the CubeSat (the nadir)
    assert latitude == pytest.approx(latest(api, f"{SIM}.Latitude"), abs=2.0)
    assert off_nadir < 1.0
    assert latest(api, f"{SIM}.ImageCount") == 1


def test_safety_battery_and_tumble(cubesat):
    """Below the battery reserve the camera cannot be pointed; a sudden rotation: detumbling again, then the Sun"""
    api = cubesat
    to_sun_safe(api)
    api.send_and_assert_command(f"{SIM}.SIM_SET_BATTERY", [20.0])
    api.await_telemetry_count(2, f"{ADCS}.Battery", timeout=5)
    api.clear_histories()
    api.send_command(f"{ADCS}.SET_MODE", ["NADIR"])
    api.assert_event(f"{ADCS}.ModeRefused", start=0, timeout=5)
    api.assert_event(CMD_ERROR, start=0, timeout=5)
    # A collision with a small debris: 6 deg/s
    api.send_and_assert_command(f"{SIM}.SIM_TUMBLE", [6.0])
    safe = api.assert_event(f"{ADCS}.SafeMode", start=0, timeout=5)
    assert str(event_args(safe)[0]).endswith("RATE_HIGH")
    api.assert_telemetry(f"{ADCS}.Mode", "DETUMBLE", timeout=5)
    api.clear_histories()
    to_sun_safe(api)
    assert latest(api, f"{SIM}.BodyRate") < 0.3


def test_eclipse(cubesat):
    """Half an orbit later the CubeSat is in the shadow of Mars: no sun sensor, no solar power, the battery drains"""
    api = cubesat
    to_sun_safe(api)
    # Faster: the shadow (a third of the orbit) in about half a minute from here
    api.send_and_assert_command(f"{SIM}.TIME_WARP_PRM_SET", [100.0])
    api.clear_histories()
    api.assert_event(f"{SIM}.EclipseEntered", start=0, timeout=60)
    api.await_telemetry_count(3, f"{SIM}.InEclipse", timeout=5)
    assert latest(api, f"{SIM}.InEclipse") is True
    assert latest(api, f"{SIM}.SolarPower") == 0.0
    assert latest(api, f"{ADCS}.SunValid") is False
    # In the shadow the software holds the rates at zero: no tumbling
    assert latest(api, f"{SIM}.BodyRate") < 0.5
    assert latest(api, f"{ADCS}.Mode") == "SUN_SAFE"
    first = latest(api, f"{SIM}.Battery")
    api.await_telemetry_count(5, f"{SIM}.Battery", timeout=10)
    assert latest(api, f"{SIM}.Battery") <= first
    api.assert_event(f"{SIM}.EclipseExited", start=0, timeout=90)
