"""test_dashboard_profiles.py:

Checks of the vehicle profiles of the dashboard (config/profiles.json), without the demo running:
every channel and command a profile names exists in the F´ dictionary of the deployment, every
telemetry and command key the page uses is in the profile of every vehicle that can be flown, and
the page resolves the names of a profile as the GDS expects them.

    python -m pytest test/int/test_dashboard_profiles.py -q
"""
import json
import os
import re
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
# The F Prime project that deploys this library (config/env.sh): MissionTestKitProject inside the repository
PROJECT = Path(os.environ.get("FTK_PROJECT", ROOT / "MissionTestKitProject"))
PAGE = (ROOT / "viz" / "index.html").read_text(encoding="utf-8")
PROFILES = {k: v for k, v in json.loads((ROOT / "config" / "profiles.json").read_text(encoding="utf-8")).items()
            if not k.startswith("_")}
VEHICLES = {k: v for k, v in json.loads((ROOT / "config" / "vehicles.json").read_text(encoding="utf-8")).items()
            if not k.startswith("_")}


def dictionary():
    """The F´ dictionary of the MtkDeployment deployment (built), or None"""
    found = sorted(PROJECT.glob("build-artifacts/*/MtkDeployment/dict/MtkDeploymentTopologyDictionary.json"))
    return json.loads(found[0].read_text(encoding="utf-8")) if found else None


def profile_of(vehicle):
    return next((p for p in PROFILES.values() if vehicle.get("type") in p.get("types", [])), None)


def page_keys():
    """Telemetry and command keys the page uses through the profile"""
    channels = set(re.findall(r'(?:gvp|chan)\("(\w+)"', PAGE))
    commands = set(re.findall(r'cmdName\("(\w+)"\)', PAGE)) | set(re.findall(r'data-cmd="(\w+)"', PAGE))
    return channels, commands


def test_profiles_name_existing_channels_and_commands():
    """Every channel and command of every profile is in the F´ dictionary (role names resolved)"""
    d = dictionary()
    if d is None:
        pytest.skip("The MtkDeployment deployment is not built: no dictionary")
    channels = {c["name"] for c in d["telemetryChannels"]}
    commands = {c["name"] for c in d["commands"]}
    for name, profile in PROFILES.items():
        components = profile["components"]
        for key, ref in profile["channels"].items():
            role, channel = ref.split(".", 1)
            assert f"MtkDeployment.{components[role]}.{channel}" in channels, f"{name}: channel {key} = {ref} not in the dictionary"
        for key, ref in profile["commands"].items():
            role, command = ref.split(".", 1)
            assert f"MtkDeployment.{components[role]}.{command}" in commands, f"{name}: command {key} = {ref} not in the dictionary"


def test_every_vehicle_has_a_profile():
    """A vehicle that can be flown has the profile of its type"""
    for name, vehicle in VEHICLES.items():
        if vehicle.get("available", True):
            assert profile_of(vehicle) is not None, f"vehicle {name}: no profile for the type {vehicle.get('type')}"


# Keys every profile has: the parts of the page shown for every vehicle (state, map, route, simulation)
COMMON_CHANNELS = {"mode", "battery", "posX", "posY", "positionX", "positionY", "yaw", "routeIndex", "routeLength",
                   "simTime", "terrainSeed", "terrainSand", "terrainRocks", "terrainRockSize"}
COMMON_COMMANDS = {"simReset", "simSetBattery", "simPause", "simResume", "simPlaceRock", "simClearRocks",
                   "routeAdd", "routeClear", "routeStart", "setHeading", "terrainSeedPrmSet", "terrainSandPrmSet",
                   "terrainRocksPrmSet", "terrainRockSizePrmSet"}


# Keys of the orbit view (the CubeSat)
ORBIT_CHANNELS = {"mode", "battery", "simTime", "satX", "satY", "satZ", "quatW", "quatX", "quatY", "quatZ",
                  "latitude", "longitude", "satAltitude", "inEclipse", "pointingError", "wheelMomentum"}
ORBIT_COMMANDS = {"setMode", "pointTarget", "takeImage", "dumpMomentum", "simReset", "simSetBattery", "timeWarpPrmSet"}


def test_page_keys_are_in_the_profiles():
    """Every key the page reads or commands is in a profile (the rotorcraft or the rover parts of the page), every
    profile has the keys of the common parts, and the page names no component directly"""
    channels, commands = page_keys()
    assert channels and commands
    known_channels = set().union(*(set(p["channels"]) for p in PROFILES.values()))
    known_commands = set().union(*(set(p["commands"]) for p in PROFILES.values()))
    assert channels <= known_channels, f"channels in no profile: {channels - known_channels}"
    assert commands <= known_commands, f"commands in no profile: {commands - known_commands}"
    for name, profile in PROFILES.items():
        if profile.get("view") == "orbit":
            # (a spacecraft: the orbit view instead of the terrain, the attitude bar instead of the route)
            assert ORBIT_CHANNELS <= set(profile["channels"]), f"{name}: {ORBIT_CHANNELS - set(profile['channels'])}"
            assert ORBIT_COMMANDS <= set(profile["commands"]), f"{name}: {ORBIT_COMMANDS - set(profile['commands'])}"
            continue
        assert COMMON_CHANNELS <= set(profile["channels"]), f"{name}: {COMMON_CHANNELS - set(profile['channels'])}"
        assert COMMON_COMMANDS <= set(profile["commands"]), f"{name}: {COMMON_COMMANDS - set(profile['commands'])}"
    script = re.search(r'<script type="module">(.*)</script>', PAGE, re.S).group(1)
    code = "\n".join(line for line in script.splitlines() if not line.strip().startswith("//"))
    direct = re.findall(r'["`]MtkDeployment\.\w+\.[A-Z]|gv\("\w+\.\w+"', code)
    assert not direct, f"the page names components directly: {direct[:5]}"


@pytest.mark.skipif(shutil.which("node") is None, reason="node is not installed")
def test_page_resolves_a_profile():
    """The functions of the page give the GDS names of the profile in use, and nothing for a missing key"""
    start = PAGE.index("function chan(key)")
    end = PAGE.index("const roleCmd")
    end = PAGE.index("\n", end)
    functions = PAGE[start:end]
    probe = f"""
let profile = {{ components: {{ fsw: "driveCtrl", sim: "roverSim" }},
                channels: {{ mode: "fsw.DriveMode", battery: "sim.Battery" }},
                commands: {{ land: "fsw.STOP" }} }};
const gds = {{ values: {{ "driveCtrl.DriveMode": {{ val: "PARKED" }} }} }};
function gv(k, d = null) {{ return gds.values[k] ? gds.values[k].val : d; }}
{functions}
console.log(JSON.stringify([chan("mode"), gvp("mode"), gvp("battery", 7), chan("rpm"), cmdName("land"), cmdName("takeoff"),
                            roleCmd("sim", "WIND_SPEED_PRM_SET"), roleCmd("payload", "X")]));
"""
    out = subprocess.run(["node", "-e", probe], capture_output=True, text=True, timeout=30, check=True).stdout
    assert json.loads(out) == ["driveCtrl.DriveMode", "PARKED", 7, None, "MtkDeployment.driveCtrl.STOP", None,
                               "MtkDeployment.roverSim.WIND_SPEED_PRM_SET", None]
