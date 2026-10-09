#!/usr/bin/env python3
"""heli_dashboard.py: live dashboard and flight replay for the simulated Mars helicopter.

Serves a web page that shows the vehicle flying in 3D, its telemetry and events,
lets the operator send commands, runs the integration tests, and replays the
flight recordings written by the simulator (one JSON Lines file per session,
20 frames per second) with play, pause, step and seek.

Live data goes through the F Prime GDS REST API, exactly as the standard GDS web
interface does. The flight software events received from the GDS are also kept
in <recordings>/fsw_events.jsonl so that they can be shown on the replay timeline.

Usage:
    python3 heli_dashboard.py --dictionary <MtkDeploymentTopologyDictionary.json>
                              [--gds http://127.0.0.1:5000] [--recordings <dir>]
"""
import argparse
import bisect
import collections
import json
import math
import os
import re
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request
from functools import lru_cache
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

HERE = Path(__file__).resolve().parent
# The F Prime project that deploys this library (config/env.sh): MissionTestKitProject inside the repository
PROJECT = Path(os.environ.get("FTK_PROJECT", HERE.parent / "MissionTestKitProject"))
sys.path.insert(0, str(HERE.parent / "tools"))
from terrain import DEFAULT_SAND, Terrain  # noqa: E402
# The integration tests run from the dashboard: the helicopter flights, the rover drives, the two together
TEST_FILES = [HERE.parent / "test" / "int" / name for name in (
    "test_heli_flight.py", "test_rover_drive.py", "test_rover_and_helicopter.py")]


def profile_components():
    """The F´ components of the vehicles (config/profiles.json): the only ones the dashboard reads and commands"""
    try:
        profiles = json.loads((HERE.parent / "config" / "profiles.json").read_text(encoding="utf-8"))
        names = {c for k, p in profiles.items() if not k.startswith("_") for c in p.get("components", {}).values()}
    except (OSError, ValueError, AttributeError):
        names = set()
    return tuple(sorted(f"MtkDeployment.{name}." for name in names | {"flightCtrl", "heliSim"}))


COMPONENTS = profile_components()
# Duration of a gust sent by a weather change along a route [s]
GUST_DURATION = 3.0
# Text of the RockPlaced event (same text in the GDS and in the flight recordings)
PLACED_ROCK = re.compile(r"Rock placed at \((-?[\d.]+), (-?[\d.]+)\): radius ([\d.]+) m, height ([\d.]+) m")
EXTRA_EVENTS = ("CdhCore.cmdDisp.OpCodeError",)
COMMAND_KEY = "0xfeedcafe"
FSW_EVENTS_FILE = "fsw_events.jsonl"
TEST_RUNS_FILE = "test_runs.json"
STATIC = {".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8", ".css": "text/css"}
# Safety limits of a Monte Carlo campaign started from the dashboard
MAX_CAMPAIGN_RUNS = 5000
MAX_CAMPAIGN_PROCESSES = 16
CONFIG_DIR = HERE.parent / "config"
# Parameters of MtkDeployment.flightCtrl from the F´ dictionary: {name: {default, kind, annotation}} (filled at the start)
FSW_PARAMS = {}
# Documents shown by the dashboard (header: Roadmap)
DOCS = {name: HERE.parent / "docs" / f"{name}.md" for name in ("USER_GUIDE", "ARCHITECTURE", "FEATURES", "CHANGELOG")}
# Their pictures: docs/img/<name>.jpg or .png only
DOC_IMAGE = re.compile(r"[A-Za-z0-9_\-]{1,80}\.(jpg|png)")
WORLDS_FILE = CONFIG_DIR / "worlds.json"


def load_config(name):
    """Entries of a configuration file of config/ (keys starting with '_' are comments)"""
    entries = json.loads((CONFIG_DIR / name).read_text(encoding="utf-8"))
    return {key: value for key, value in entries.items() if not key.startswith("_")}


def vehicle_components(vehicle):
    """The F´ components of a vehicle by role ({"fsw": "MtkDeployment.flightCtrl", "sim": "MtkDeployment.heliSim"}): those of the
    profile of its type (config/profiles.json), the rotorcraft ones if no profile has the type"""
    kind = vehicle.get("type", "helicopter")
    try:
        profiles = load_config("profiles.json")
    except (OSError, ValueError):
        profiles = {}
    for profile in profiles.values():
        if kind in profile.get("types", []):
            return {role: f"MtkDeployment.{name}" for role, name in profile.get("components", {}).items()}
    return {"sim": "MtkDeployment.heliSim", "fsw": "MtkDeployment.flightCtrl"}


def load_worlds():
    """Worlds of config/worlds.json (single source for the dashboard, the tests and the Monte Carlo runner)"""
    return load_config("worlds.json")


class GdsLink:
    """Polls the GDS REST API in the background and keeps the latest helicopter telemetry and events"""

    def __init__(self, url, dictionary, recordings):
        with open(dictionary) as file:
            content = json.load(file)
        self.url = url.rstrip("/")
        self.channel_names = {ch["id"]: ch["name"] for ch in content["telemetryChannels"]}
        self.event_info = {ev["id"]: (ev["name"], ev["severity"]) for ev in content["events"]}
        self.events_file = Path(recordings) / FSW_EVENTS_FILE
        self.lock = threading.Lock()
        self.session = None
        self.values = {}
        self.events = collections.deque(maxlen=200)
        self.event_counter = 0
        self.connected = False
        # Rocks placed with SIM_PLACE_ROCK, rebuilt from the RockPlaced / RocksCleared events
        self.placed_rocks = []
        self.last_rock_event = 0.0
        threading.Thread(target=self._loop, daemon=True).start()

    def _get(self, path):
        with urllib.request.urlopen(f"{self.url}{path}", timeout=2) as response:
            return json.load(response)

    @staticmethod
    def _seconds(fsw_time):
        return fsw_time["seconds"] + fsw_time["microseconds"] / 1e6

    def _loop(self):
        while True:
            self.poll()
            time.sleep(0.3)

    def poll(self):
        """Fetch new telemetry and events from the GDS"""
        try:
            if self.session is None:
                self.session = self._get("/session")["session"]
            channels = self._get(f"/channels?session={self.session}")["history"]
            events = self._get(f"/events?session={self.session}")["history"]
        except (urllib.error.URLError, OSError, KeyError, ValueError):
            with self.lock:
                self.connected = False
                self.session = None
            return
        stored = []
        with self.lock:
            self.connected = True
            for item in channels:
                name = self.channel_names.get(item["id"], "")
                if name.startswith(COMPONENTS):
                    self.values[name.split(".", 1)[1]] = {"val": item["val"], "t": self._seconds(item["time"])}
            for item in events:
                name, severity = self.event_info.get(item["id"], ("", ""))
                if not (name.startswith(COMPONENTS) or name in EXTRA_EVENTS):
                    continue
                self.event_counter += 1
                event = {
                    "n": self.event_counter,
                    "fsw": self._seconds(item["time"]),
                    "name": name.split(".")[-1],
                    "component": name.split(".")[-2],
                    "severity": severity,
                    "text": item["display_text"],
                }
                self.events.append(event)
                stored.append(event)
                rock = PLACED_ROCK.search(event["text"]) if event["name"] == "RockPlaced" else None
                if rock:
                    self.placed_rocks.append([float(v) for v in rock.groups()])
                    self.last_rock_event = event["fsw"]
                elif event["name"] == "RocksCleared":
                    self.placed_rocks = []
            # A restarted simulator has no placed rocks (and sent no event about it). The telemetry comes
            # once per second: only a value newer than the last RockPlaced event counts
            placed = self.values.get("heliSim.PlacedRocks", {})
            if placed.get("val") == 0 and placed.get("t", 0) > self.last_rock_event:
                self.placed_rocks = []
        if stored:
            try:
                with self.events_file.open("a") as file:
                    for event in stored:
                        file.write(json.dumps(event) + "\n")
            except OSError:
                pass

    def state(self):
        with self.lock:
            # Copies: the poll thread keeps updating the originals while the response is serialized
            return {
                "connected": self.connected,
                "values": dict(self.values),
                "events": list(self.events)[-60:],
                "placedRocks": [list(rock) for rock in self.placed_rocks],
            }

    def send_command(self, command, arguments):
        """Send a command through the GDS, returns (ok, message)"""
        body = json.dumps({"key": COMMAND_KEY, "arguments": [str(arg) for arg in arguments]}).encode()
        request = urllib.request.Request(
            f"{self.url}/commands/{command}",
            data=body,
            method="PUT",
            headers={"Content-Type": "application/json"},
        )
        try:
            with urllib.request.urlopen(request, timeout=3) as response:
                return True, json.load(response).get("message", "ok")
        except urllib.error.HTTPError as error:
            return False, error.read().decode(errors="replace")
        except (urllib.error.URLError, OSError) as error:
            return False, str(error)


class Recordings:
    """Flight recordings written by the simulator, parsed incrementally (files may still be growing)"""

    MODE_CHANGE = re.compile(r"Flight mode (\w+) -> (\w+)")
    VALID_NAME = re.compile(r"^(campaigns/[\w\-]+/)?[\w\-.]+\.jsonl$")
    MAX_CACHED = 40

    def __init__(self, directory):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=True)
        self.lock = threading.Lock()
        self.cache = collections.OrderedDict()
        self.summaries = {}  # name -> (file size, summary)
        self.fsw_cache = {"size": -1, "events": []}

    def valid(self, name):
        return bool(self.VALID_NAME.match(name)) and ".." not in name and (self.directory / name).is_file()

    def _parse(self, name):
        """Parsed content of a recording, reading only what was appended since the last call"""
        path = self.directory / name
        entry = self.cache.get(name)
        if entry is None:
            entry = {"offset": 0, "meta": None, "fields": [], "frames": [], "events": [], "images": [], "pending": b""}
            self.cache[name] = entry
            # Keep the memory bounded (a campaign has hundreds of recordings)
            while len(self.cache) > self.MAX_CACHED:
                self.cache.popitem(last=False)
        self.cache.move_to_end(name)
        size = path.stat().st_size
        if size < entry["offset"]:
            entry.update(offset=0, meta=None, fields=[], frames=[], events=[], images=[], pending=b"")
        if size > entry["offset"]:
            with path.open("rb") as file:
                file.seek(entry["offset"])
                data = entry["pending"] + file.read()
            entry["offset"] = size
            lines = data.split(b"\n")
            entry["pending"] = lines.pop()
            for raw in lines:
                if not raw.strip():
                    continue
                try:
                    item = json.loads(raw)
                except ValueError:
                    continue
                if isinstance(item, list):
                    entry["frames"].append(item)
                elif "meta" in item:
                    entry["meta"] = item["meta"]
                    entry["fields"] = item["fields"]
                elif "event" in item:
                    item["component"] = "heliSim"
                    entry["events"].append(item)
                elif "navcam" in item:
                    entry["images"].append(item)
        entry["mtime"] = path.stat().st_mtime
        return entry

    def image(self, name, t):
        """Navigation camera picture closest to a simulation time"""
        if not self.valid(name):
            return None
        with self.lock:
            images = self._parse(name)["images"]
            size = (self._parse(name)["meta"] or {}).get("imageSize", 96)
        if not images:
            return {"found": False}
        best = min(images, key=lambda image: abs(image["t"] - t))
        return {"found": True, "size": size, **best}

    def _fsw_events(self):
        path = self.directory / FSW_EVENTS_FILE
        try:
            size = path.stat().st_size
        except OSError:
            return []
        if size != self.fsw_cache["size"]:
            events = []
            with path.open() as file:
                for line in file:
                    try:
                        event = json.loads(line)
                    except ValueError:
                        continue
                    # Simulator events are already in the recordings
                    if event.get("component") != "heliSim":
                        events.append(event)
            self.fsw_cache = {"size": size, "events": events}
        return self.fsw_cache["events"]

    def names(self):
        return sorted((p.name for p in self.directory.glob("*.jsonl") if p.name != FSW_EVENTS_FILE), reverse=True)

    def flights(self):
        """Recordings with at least one frame (sessions that only moved the vehicle on the ground are skipped)"""
        return [name for name in self.names() if self.summary(name)["frames"] > 0]

    def summary(self, name):
        """Short description of a recording for the list"""
        # Summaries are cached apart from the parsed recordings (whose cache is bounded): listing many
        # recordings must not parse them all again at every request
        stat = (self.directory / name).stat()
        growing = time.time() - stat.st_mtime < 3.0
        with self.lock:
            cached = self.summaries.get(name)
        if cached and cached[0] == stat.st_size:
            return dict(cached[1], growing=growing)
        with self.lock:
            entry = self._parse(name)
        meta, fields, frames = entry["meta"] or {}, entry["fields"], entry["frames"]
        result = {
            "name": name,
            "created": meta.get("created", ""),
            "seed": meta.get("seed"),
            "gravity": meta.get("gravity"),
            "mass": meta.get("mass"),
            "frames": len(frames),
            "duration": round(len(frames) * meta.get("period", 0.05), 1),
            "growing": growing,
            "crashed": False,
            "maxAgl": 0.0,
            "distance": 0.0,
            "events": len(entry["events"]),
        }
        if frames and fields:
            index = {field: i for i, field in enumerate(fields)}
            result["crashed"] = bool(frames[-1][index["crashed"]])
            result["maxAgl"] = round(max(f[index["agl"]] or 0.0 for f in frames), 2)
            distance = 0.0
            for a, b in zip(frames, frames[1:]):
                step = ((b[index["x"]] - a[index["x"]]) ** 2 + (b[index["y"]] - a[index["y"]]) ** 2) ** 0.5
                distance += step if step < 5.0 else 0.0
            result["distance"] = round(distance, 1)
        with self.lock:
            self.summaries[name] = (entry["offset"], result)
        return result

    def load(self, name, since=0):
        """Frames from index `since`, all events (simulator + flight software) placed on the simulation time"""
        if not self.valid(name):
            return None
        with self.lock:
            entry = self._parse(name)
            fsw_events = self._fsw_events()
        fields, frames = entry["fields"], entry["frames"]
        events = list(entry["events"])
        modes = []
        if frames and fields:
            t_index, fsw_index = fields.index("t"), fields.index("fsw")
            fsw_times = [f[fsw_index] for f in frames]
            first, last = fsw_times[0], fsw_times[-1]
            start = bisect.bisect_left([e["fsw"] for e in fsw_events], first - 3.0)
            for event in fsw_events[start:]:
                if event["fsw"] > last + 3.0:
                    break
                k = bisect.bisect_left(fsw_times, event["fsw"])
                if k >= len(frames):
                    t = frames[-1][t_index] + (event["fsw"] - last)
                elif k == 0:
                    t = frames[0][t_index] - (first - event["fsw"])
                else:
                    t = frames[k][t_index]
                events.append(
                    {
                        "event": event["name"],
                        "component": event["component"],
                        "severity": event["severity"],
                        "t": round(t, 3),
                        "text": event["text"],
                    }
                )
            events.sort(key=lambda e: e["t"])
            for event in events:
                change = self.MODE_CHANGE.search(event["text"]) if event["event"] == "ModeChanged" else None
                if change:
                    modes.append({"t": event["t"], "from": change.group(1), "to": change.group(2)})
        return {
            "name": name,
            "meta": entry["meta"],
            "fields": fields,
            "total": len(frames),
            "since": since,
            "frames": frames[since:],
            "events": events,
            "modes": modes,
            "images": [image["t"] for image in entry["images"]],
            "growing": time.time() - entry["mtime"] < 3.0,
        }

    def created_epoch(self, name):
        """Creation time of a recording, from its name (YYYYmmdd-HHMMSS-...)"""
        try:
            return time.mktime(time.strptime(name[:15], "%Y%m%d-%H%M%S"))
        except ValueError:
            return 0.0


class TestRunner:
    """Runs the integration tests (helicopter and rover) with pytest, tracks their progress and their recordings"""

    # "-rA" short summary lines, e.g. "PASSED path/test_heli_flight.py::test_first_flight"
    RESULT = re.compile(r"^(PASSED|FAILED|ERROR|SKIPPED) \S+::(test_\w+)")
    STARTING = re.compile(r"\[STARTING CASE\]\s+(test_\w+)")

    def __init__(self, dictionary, cwd, recordings):
        self.dictionary = dictionary
        self.cwd = cwd
        self.recordings = recordings
        self.runs_file = recordings.directory / TEST_RUNS_FILE
        self.lock = threading.Lock()
        self.names = [name for path in TEST_FILES
                      for name in re.findall(r"^def (test_\w+)\(", path.read_text(encoding="utf-8"), re.MULTILINE)]
        self.running = False
        self.results = {}
        self.windows = {}
        self.current = None
        self.messages = collections.deque(maxlen=40)
        self.summary = ""
        self.started = 0.0
        self.process = None
        self.stopped = False
        # Called when a run ends (the tests fly their own vehicle: the one of the dashboard is set again)
        self.on_finished = None
        self._load_last_run()

    def _load_last_run(self):
        try:
            runs = json.loads(self.runs_file.read_text())
        except (OSError, ValueError):
            return
        if runs:
            last = runs[-1]
            self.summary = last.get("summary", "")
            self.started = last.get("started", 0.0)
            for test in last.get("tests", []):
                self.results[test["name"]] = test["status"]
                self.windows[test["name"]] = (test.get("start", 0.0), test.get("end", 0.0))

    def start(self):
        with self.lock:
            if self.running:
                return False
            self.running = True
            self.results = {name: "PENDING" for name in self.names}
            self.windows = {}
            self.current = None
            self.messages.clear()
            self.summary = ""
            self.started = time.time()
            self.stopped = False
        threading.Thread(target=self._run, daemon=True).start()
        return True

    def status_running(self):
        with self.lock:
            return self.running

    def stop(self):
        """Stop the test run in progress (pytest is terminated); False if no run is in progress"""
        with self.lock:
            if not self.running or self.process is None:
                return False
            self.stopped = True
            self.process.terminate()
        return True

    def _close_window(self, name):
        start, _end = self.windows.get(name, (time.time(), 0.0))
        self.windows[name] = (start, time.time())

    def _run(self):
        command = [
            sys.executable, "-m", "pytest", *map(str, TEST_FILES),
            "--dictionary", self.dictionary,
            "--logs", "/tmp/heli-int-logs",
            "-v", "-s", "-rA", "-p", "no:cacheprovider", "--color=no",
        ]
        process = subprocess.Popen(
            command, cwd=self.cwd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True
        )
        with self.lock:
            self.process = process
        for line in process.stdout:
            line = line.rstrip()
            with self.lock:
                started = self.STARTING.search(line)
                if started:
                    if self.current is not None:
                        self._close_window(self.current)
                        if self.results.get(self.current) == "RUNNING":
                            self.results[self.current] = "DONE"
                    self.current = started.group(1)
                    self.results[self.current] = "RUNNING"
                    self.windows[self.current] = (time.time(), 0.0)
                result = self.RESULT.search(line)
                if result:
                    if self.current is not None:
                        self._close_window(self.current)
                        self.current = None
                    self.results[result.group(2)] = result.group(1)
                if line.startswith("E ") or line.startswith("FAILED") or " passed" in line or " failed" in line:
                    self.messages.append(line)
                if re.match(r"^=+ .*(passed|failed|error).* =+$", line):
                    self.summary = line.strip("= ")
        process.wait()
        with self.lock:
            if self.current is not None:
                self._close_window(self.current)
            self.running = False
            self.current = None
            self.process = None
            if self.stopped:
                # Tests not run to the end are marked as not run
                for name, status in self.results.items():
                    if status in ("PENDING", "RUNNING", "DONE"):
                        self.results[name] = "-"
                done = sum(1 for status in self.results.values() if status in ("PASSED", "FAILED", "ERROR"))
                self.summary = f"stopped by the operator after {done} of {len(self.names)} tests"
            elif not self.summary:
                self.summary = f"pytest exited with code {process.returncode}"
            self._save_run()
        if self.on_finished is not None:
            self.on_finished()

    def _save_run(self):
        try:
            runs = json.loads(self.runs_file.read_text())
        except (OSError, ValueError):
            runs = []
        runs.append(
            {
                "started": self.started,
                "summary": self.summary,
                "tests": [
                    {
                        "name": name,
                        "status": self.results.get(name, "-"),
                        "start": self.windows.get(name, (0.0, 0.0))[0],
                        "end": self.windows.get(name, (0.0, 0.0))[1],
                    }
                    for name in self.names
                ],
            }
        )
        self.runs_file.write_text(json.dumps(runs[-20:], indent=1))

    @staticmethod
    def external_running():
        """A pytest of the integration tests runs on this machine, outside the dashboard (Linux: /proc)"""
        proc = Path("/proc")
        if not proc.is_dir():
            return False
        for entry in proc.iterdir():
            if not entry.name.isdigit():
                continue
            try:
                command = (entry / "cmdline").read_bytes().replace(b"\0", b" ")
            except OSError:
                continue
            if b"pytest" in command and b"test/int/test_" in command:
                return True
        return False

    def status(self):
        names = self.recordings.flights()
        created = {name: self.recordings.created_epoch(name) for name in names}
        with self.lock:
            tests = []
            for name in self.names:
                start, end = self.windows.get(name, (0.0, 0.0))
                if start and not end and self.current == name:
                    end = time.time() + 1.0
                linked = sorted(n for n in names if start and start - 1.0 <= created[n] <= end + 1.0)
                tests.append({"name": name, "status": self.results.get(name, "-"), "recordings": linked})
            return {
                "running": self.running,
                # Tests started outside the dashboard (pytest from a terminal) use the same demo
                "external": (not self.running) and self.external_running(),
                "current": self.current,
                "results": tests,
                "messages": list(self.messages),
                "summary": self.summary,
            }


class Campaigns:
    """Monte Carlo campaigns: many missions run by FlightTestKitBatch (flight software + simulator, no GDS)"""

    RUN_LINE = re.compile(r"^RUN (\d+) (\w+)")

    def __init__(self, recordings, binary):
        self.directory = Path(recordings) / "campaigns"
        self.directory.mkdir(parents=True, exist_ok=True)
        self.binary = Path(binary)
        self.lock = threading.Lock()
        self.active = {}  # id -> {"total": n, "done": k, "processes": [...]}

    def start(self, runs, seed, faults, world, workers):
        if not self.binary.is_file():
            return None, f"FlightTestKitBatch not found: {self.binary} (build it with 'ninja FlightTestKitBatch' in the unit test build)"
        worlds = load_worlds()
        if world not in worlds:
            return None, f"Unknown world {world!r} (one of {', '.join(worlds)})"
        runs = max(1, min(int(runs), MAX_CAMPAIGN_RUNS))
        workers = max(1, min(int(workers), runs, MAX_CAMPAIGN_PROCESSES))
        campaign = time.strftime("%Y%m%d-%H%M%S") + f"-seed{int(seed)}"
        # Two campaigns started in the same second with the same seed get distinct directories
        suffix = 1
        while (self.directory / campaign).exists():
            suffix += 1
            campaign = time.strftime("%Y%m%d-%H%M%S") + f"-seed{int(seed)}-{suffix}"
        out = self.directory / campaign
        out.mkdir(parents=True)
        settings = {"runs": runs, "seed": int(seed), "faults": bool(faults), "world": world, "workers": workers,
                    "created": time.strftime("%Y-%m-%dT%H:%M:%S")}
        (out / "campaign.json").write_text(json.dumps(settings, indent=1))
        env = dict(os.environ, ASAN_OPTIONS="detect_leaks=0", GCOV_PREFIX="/tmp/gcov-batch")
        processes = []
        first = 1
        for k in range(workers):
            count = runs // workers + (1 if k < runs % workers else 0)
            command = [str(self.binary), "--out", str(out), "--runs", str(count), "--first", str(first),
                       "--seed", str(int(seed)), "--world", world, "--faults", "1" if faults else "0",
                       "--worlds", str(WORLDS_FILE), "--campaign", str(CONFIG_DIR / "campaign.json")]
            processes.append(subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, env=env))
            first += count
        with self.lock:
            self.active[campaign] = {"total": runs, "done": 0, "processes": processes}
        for process in processes:
            threading.Thread(target=self._watch, args=(campaign, process), daemon=True).start()
        return campaign, "ok"

    def _watch(self, campaign, process):
        for line in process.stdout:
            if self.RUN_LINE.match(line):
                with self.lock:
                    self.active[campaign]["done"] += 1
        process.wait()

    def rows(self, campaign):
        if not re.fullmatch(r"[\w\-]+", campaign or ""):
            return []
        rows = []
        for path in (self.directory / campaign).glob("summary-*.jsonl"):
            for line in path.read_text().splitlines():
                try:
                    rows.append(json.loads(line))
                except ValueError:
                    pass
        rows.sort(key=lambda r: r["run"])
        return rows

    def list(self):
        result = []
        for path in sorted(self.directory.iterdir(), reverse=True):
            if not (path / "campaign.json").is_file():
                continue
            settings = json.loads((path / "campaign.json").read_text())
            rows = self.rows(path.name)
            with self.lock:
                active = self.active.get(path.name)
                running = bool(active) and any(p.poll() is None for p in active["processes"])
            result.append(
                {
                    "id": path.name,
                    **settings,
                    "done": len(rows),
                    "running": running,
                    "outcomes": dict(collections.Counter(r["outcome"] for r in rows)),
                }
            )
        return result[:30]


class Terrains:
    """Terrain presets: config/terrains.json (part of the sources) and the terrains saved from the dashboard
    (terrains.json in the recordings directory, which the sync scripts leave alone)"""

    NAME = re.compile(r"[\w \-]{1,40}")
    MAX_SAVED = 50
    MAX_PLACED = 16

    def __init__(self, recordings):
        self.saved_file = Path(recordings) / "terrains.json"
        self.lock = threading.Lock()

    def _saved(self):
        try:
            return json.loads(self.saved_file.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return {}

    @classmethod
    def _valid(cls, item):
        """Checked copy of a terrain (raises ValueError)"""
        placed = item.get("placed", [])
        if not isinstance(placed, list) or len(placed) > cls.MAX_PLACED:
            raise ValueError(f"at most {cls.MAX_PLACED} placed rocks")
        terrain = {
            "seed": int(item["seed"]) & 0xFFFFFFFF,
            "sand": min(max(float(item["sand"]), 0.0), 1.0),
            "rocks": max(-1, min(int(item["rocks"]), 40)),
            "rockSize": min(max(float(item["rockSize"]), 0.2), 3.0),
            "placed": [[round(float(v), 2) for v in rock[:4]] for rock in placed],
        }
        if any(len(rock) != 4 or not all(math.isfinite(v) for v in rock) for rock in terrain["placed"]):
            raise ValueError("a placed rock is [x, y, radius, height]")
        return terrain

    def list(self):
        result = [{"key": key, "saved": False, **value} for key, value in load_config("terrains.json").items()]
        with self.lock:
            result += [{"key": key, "saved": True, **value} for key, value in self._saved().items()]
        return result

    def save(self, name, description, terrain):
        name = str(name).strip()
        if not self.NAME.fullmatch(name):
            raise ValueError("the name may only contain letters, digits, spaces, '-' and '_' (at most 40)")
        item = {"label": name, "description": str(description or "")[:200], **self._valid(terrain)}
        with self.lock:
            saved = self._saved()
            if name not in saved and len(saved) >= self.MAX_SAVED:
                raise ValueError(f"at most {self.MAX_SAVED} saved terrains: delete some first")
            saved[name] = item
            self.saved_file.write_text(json.dumps(saved, indent=1), encoding="utf-8")

    def delete(self, name):
        with self.lock:
            saved = self._saved()
            if saved.pop(str(name), None) is None:
                return False
            self.saved_file.write_text(json.dumps(saved, indent=1), encoding="utf-8")
            return True


class MarsSettings:
    """Values of Mars changed and saved from the dashboard (mars.json in the recordings directory, which the sync
    scripts leave alone). config/worlds.json keeps the reference Mars of the flight tests and the Monte Carlo runner"""

    # Parameter: (lowest, highest) accepted
    LIMITS = {
        "GRAVITY": (0.5, 30.0),
        "SURFACE_PRESSURE": (0.0, 200000.0),
        "TEMP_MEAN": (20.0, 400.0),
        "TEMP_AMPLITUDE": (0.0, 200.0),
        "GAS_CONSTANT": (50.0, 5000.0),
    }

    def __init__(self, recordings):
        self.file = Path(recordings) / "mars.json"
        self.lock = threading.Lock()

    def get(self):
        """The saved values, or {} (the reference Mars)"""
        with self.lock:
            try:
                saved = json.loads(self.file.read_text(encoding="utf-8"))
                return {k: float(v) for k, v in saved.items() if k in self.LIMITS}
            except (OSError, ValueError, TypeError, AttributeError):
                return {}

    def save(self, values):
        checked = {}
        for key, (low, high) in self.LIMITS.items():
            value = float(values[key])
            if not (math.isfinite(value) and low <= value <= high):
                raise ValueError(f"{key} must be between {low} and {high}")
            checked[key] = value
        with self.lock:
            self.file.write_text(json.dumps(checked, indent=1), encoding="utf-8")

    def reset(self):
        with self.lock:
            try:
                self.file.unlink()
            except FileNotFoundError:
                pass


class PilotSettings:
    """Pilot profiles changed and saved from the dashboard (pilots.json in the recordings directory, which the
    sync scripts leave alone). config/pilots.json keeps the reference profiles of the flight tests"""

    KEY = re.compile(r"[a-z0-9_\-]{1,24}")
    PARAM = re.compile(r"[A-Z][A-Z0-9_]{0,39}")

    def __init__(self, recordings):
        self.file = Path(recordings) / "pilots.json"
        self.lock = threading.Lock()

    def text(self):
        """The text of the profiles in use (the saved ones, or the reference ones) and whether they are the saved"""
        with self.lock:
            if self.file.exists():
                return self.file.read_text(encoding="utf-8"), True
            return (CONFIG_DIR / "pilots.json").read_text(encoding="utf-8"), False

    def pilots(self):
        """The profiles in use; the reference ones if the saved file cannot be read. A setting missing from a saved
        profile (saved before the setting existed) takes the value of the reference standard profile: every profile
        sets the same parameters"""
        text, _ = self.text()
        reference = load_config("pilots.json")
        try:
            pilots = self.check(text)
        except ValueError:
            return reference
        base = reference.get("standard", next(iter(reference.values()), {})).get("fsw", {})
        for profile in pilots.values():
            profile["fsw"] = {**base, **profile["fsw"]}
        return pilots

    @staticmethod
    def rules():
        """The behaviors a pilot chooses (the "_rules" of the reference profiles): for each parameter, when it
        applies and the meaning of each value"""
        try:
            entries = json.loads((CONFIG_DIR / "pilots.json").read_text(encoding="utf-8"))
            return entries.get("_rules", {})
        except (OSError, ValueError):
            return {}

    def check(self, text):
        """The profiles of the text (keys starting with '_' are comments); ValueError if not valid"""
        entries = json.loads(text)
        if not isinstance(entries, dict):
            raise ValueError("the file must be a JSON object of profiles")
        pilots = {k: v for k, v in entries.items() if not k.startswith("_")}
        if not pilots:
            raise ValueError("at least one profile is needed")
        for key, profile in pilots.items():
            if not self.KEY.fullmatch(key):
                raise ValueError(f'profile "{key}": names are lowercase letters, digits, "_" or "-"')
            if not isinstance(profile, dict) or not isinstance(profile.get("fsw"), dict) or not profile["fsw"]:
                raise ValueError(f'profile "{key}": "fsw" must be an object of flight software parameters')
            for field in ("label", "description"):
                if field in profile and not isinstance(profile[field], str):
                    raise ValueError(f'profile "{key}": "{field}" must be a text')
            ranges = self.ranges()
            for name, value in profile["fsw"].items():
                if not self.PARAM.fullmatch(name):
                    raise ValueError(f'profile "{key}": "{name}" is not a parameter name (e.g. CRUISE_SPEED)')
                if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                    raise ValueError(f'profile "{key}": {name} must be a number')
                low, high = ranges.get(name, (-math.inf, math.inf))
                if not low <= value <= high:
                    raise ValueError(f'profile "{key}": {name} must be between {low:g} and {high:g}')
        return pilots

    @staticmethod
    def ranges():
        """Allowed range of every setting (the "_ranges" of the reference profiles, config/pilots.json)"""
        try:
            entries = json.loads((CONFIG_DIR / "pilots.json").read_text(encoding="utf-8"))
            return {name: tuple(r) for name, r in entries.get("_ranges", {}).items()}
        except (OSError, ValueError, TypeError):
            return {}

    def save(self, text):
        self.check(text)
        with self.lock:
            self.file.write_text(text if text.endswith("\n") else text + "\n", encoding="utf-8")

    def reset(self):
        with self.lock:
            try:
                self.file.unlink()
            except FileNotFoundError:
                pass


class VehicleSettings:
    """The vehicle flown from the dashboard (config/vehicles.json), kept in vehicle.json of the recordings
    directory. A vehicle is a set of parameters of the simulator (the vehicle in the simulated world, its
    sensors) and of the flight software: they are sent again whenever the flight software starts again
    (new GDS session) and after the flight tests, which fly their own vehicle"""

    RETRY_SECONDS = 3.0
    # Pause between two commands: a burst of tens of commands overflows the queue of the command dispatcher
    # of the deployment (it then stops on an assert)
    COMMAND_GAP_SECONDS = 0.1

    def __init__(self, recordings, gds, busy):
        self.file = Path(recordings) / "vehicle.json"
        self.gds = gds
        self.busy = busy  # True while the flight tests run: they set their own vehicle
        self.lock = threading.Lock()
        self.pending = True  # sent at the start, once the flight software answers
        threading.Thread(target=self._loop, daemon=True).start()

    @staticmethod
    def vehicles():
        return load_config("vehicles.json")

    def available(self):
        """The vehicles that can be flown (the planned ones, "available": false, are only shown)"""
        return {key: vehicle for key, vehicle in self.vehicles().items() if vehicle.get("available", True)}

    def selected(self):
        vehicles = self.available()
        try:
            key = json.loads(self.file.read_text(encoding="utf-8")).get("vehicle")
        except (OSError, ValueError, AttributeError):
            key = None
        return key if key in vehicles else next(iter(vehicles))

    def select(self, key, reset=True):
        """Fly this vehicle from now on: its parameters are sent, then the world is reset (vehicle on the pad)"""
        vehicles = self.available()
        if key not in vehicles:
            raise ValueError(f"vehicle not available: {key}")
        with self.lock:
            self.file.write_text(json.dumps({"vehicle": key}), encoding="utf-8")
        return self.apply(reset)

    def apply(self, reset=False):
        """Send the parameters of the selected vehicle; (ok, message)"""
        vehicle = self.available()[self.selected()]
        # (the components of its profile, by role: the rover has its own drive software and simulator, the rover
        # with the helicopter has both pairs)
        components = vehicle_components(vehicle)
        for role, component in components.items():
            for name, value in vehicle.get(role, {}).items():
                ok, message = self.gds.send_command(f"{component}.{name}_PRM_SET", [value])
                if not ok:
                    return False, f"{name}: {message}"
                time.sleep(self.COMMAND_GAP_SECONDS)
        if reset:
            for role, component in components.items():
                if role.lower().endswith("sim"):
                    ok, message = self.gds.send_command(f"{component}.SIM_RESET", [])
                    if not ok:
                        return False, message
        return True, "ok"

    def apply_later(self):
        """Send the parameters again as soon as the flight software answers"""
        self.pending = True

    def _sim_time(self):
        with self.gds.lock:
            return self.gds.values.get("heliSim.SimTime", {}).get("val")

    def _loop(self):
        session = None
        start_time = None
        while True:
            time.sleep(self.RETRY_SECONDS)
            # A new GDS session is a new start of the flight software: its parameters are the defaults again
            current = self.gds.session
            if current is not None and current != session:
                session = current
                start_time = self._sim_time()
                self.pending = True
            # Only once the deployment sends telemetry (the GDS may be up before the flight software)
            alive = self.gds.connected and self._sim_time() not in (None, start_time)
            if self.pending and alive and not self.busy():
                ok, _message = self.apply(reset=False)
                self.pending = not ok


class Sequences:
    """Routes saved as F´ command sequences: a text file (.seq) and its binary (.bin), compiled with
    fprime-seqgen, run on board by the command sequencer (MtkDeployment.cmdSeq.CS_RUN <file> NO_BLOCK)"""

    # The file name argument of CS_RUN is at most FW_CMD_STRING_MAX_SIZE (40) characters: the sequences are
    # kept in "seq/" under the working directory of the MtkDeployment application and run as "seq/<name>.bin"
    NAME = re.compile(r"[A-Za-z0-9_\-]{1,24}")
    SUBDIR = "seq"
    ROUTE_ADD = re.compile(r"MtkDeployment\.flightCtrl\.ROUTE_ADD\s+(\S+)\s+(\S+)\s+(\S+)")
    ROUTE_LINE = re.compile(r"MtkDeployment\.flightCtrl\.(ROUTE_ADD|ROUTE_POINT_ACTION)\s+(.*)$", re.MULTILINE)
    TAKEOFF = re.compile(r"MtkDeployment\.flightCtrl\.TAKEOFF\s+(\S+)")
    MAX_POINTS = 16
    # Actions at the route points (MissionTestKit.RouteAction): the values accepted
    ACTIONS = {"NONE": (0, 0), "HOLD": (1, 120), "LOOK_AROUND": (0, 720), "PHOTO": (0, 0), "LAND": (0, 0)}

    def __init__(self, dictionary):
        self.dictionary = str(Path(dictionary).resolve())
        # The GDS starts the application in its own directory: build-artifacts/<platform>/MtkDeployment/bin
        self.dir = Path(self.dictionary).parent.parent / "bin" / self.SUBDIR

    def path(self, name, suffix):
        if not self.NAME.fullmatch(name):
            raise ValueError("the name may only contain letters, digits, '-' and '_' (at most 24)")
        return self.dir / f"{name}{suffix}"

    def onboard(self, name):
        """File name of a sequence for CS_RUN, relative to the working directory of the application"""
        return f"{self.SUBDIR}/{self.path(name, '.bin').name}"

    def list(self):
        if not self.dir.is_dir():
            return []
        files = sorted(self.dir.glob("*.seq"), key=lambda p: p.stat().st_mtime, reverse=True)
        return [{"name": p.stem, "file": self.onboard(p.stem), "ready": p.with_suffix(".bin").is_file()} for p in files]

    def load(self, name):
        """Points, takeoff height and weather changes of a saved sequence"""
        text = self.path(name, ".seq").read_text(encoding="utf-8")
        # Each ROUTE_ADD, possibly followed by the action of that point
        points = []
        for kind, args in self.ROUTE_LINE.findall(text):
            values = args.split()
            if kind == "ROUTE_ADD" and len(values) >= 3:
                points.append({"x": float(values[0]), "y": float(values[1]), "alt": float(values[2]),
                               "action": "NONE", "value": 0.0})
            elif kind == "ROUTE_POINT_ACTION" and points and len(values) >= 2:
                points[-1]["action"], points[-1]["value"] = values[0], float(values[1])
        takeoff = self.TAKEOFF.search(text)
        weather = self.WEATHER_LINE.search(text)
        return {
            "name": name,
            "points": points,
            "takeoff": float(takeoff[1]) if takeoff else None,
            "weather": json.loads(weather[1]) if weather else [],
        }

    # Weather changes along the route: the commands of each type, built here from the values (the page does
    # not choose the commands). Values: (name, minimum, maximum)
    WEATHER = {
        "wind": ([("speed", 0, 20), ("dir", 0, 360)],
                 lambda w: [("MtkDeployment.heliSim.WIND_SPEED_PRM_SET", w["speed"]), ("MtkDeployment.heliSim.WIND_DIRECTION_PRM_SET", w["dir"])]),
        "dust": ([("tau", 0, 8)], lambda w: [("MtkDeployment.heliSim.DUST_OPACITY_PRM_SET", w["tau"])]),
        "gust": ([("accel", -5, 5)], lambda w: [("MtkDeployment.heliSim.SIM_WIND_GUST", f"{w['accel']:g} {GUST_DURATION:g}")]),
        "turb": ([("sigma", 0, 5)], lambda w: [("MtkDeployment.heliSim.TURBULENCE_PRM_SET", w["sigma"])]),
    }
    WEATHER_LINE = re.compile(r"^; weather: (\[.*\])$", re.MULTILINE)
    MAX_WEATHER = 32

    def _weather(self, changes):
        """Validated weather changes: [{t, type, values...}] sorted by time"""
        if not isinstance(changes, list) or len(changes) > self.MAX_WEATHER:
            raise ValueError(f"at most {self.MAX_WEATHER} weather changes")
        result = []
        for change in changes:
            fields, _ = self.WEATHER[str(change["type"])]
            item = {"t": float(change["t"]), "type": str(change["type"])}
            for key, low, high in fields:
                item[key] = float(change[key])
                if not (math.isfinite(item[key]) and low <= item[key] <= high):
                    raise ValueError(f"{item['type']} {key} must be between {low} and {high}")
            if not (math.isfinite(item["t"]) and 0 <= item["t"] <= 3600):
                raise ValueError("the time of a weather change must be between 0 and 3600 s")
            result.append(item)
        return sorted(result, key=lambda w: w["t"])

    @staticmethod
    def _relative(seconds):
        """Relative time of a sequence line: R<hh:mm:ss.sss>"""
        hours, rest = divmod(max(seconds, 0.0), 3600)
        minutes, rest = divmod(rest, 60)
        return f"R{int(hours):02d}:{int(minutes):02d}:{rest:06.3f}"

    def save(self, name, points, takeoff, weather=()):
        """Write the sequence and compile it; returns (ok, message, binary path)"""
        seq, binary = self.path(name, ".seq"), self.path(name, ".bin")
        if not isinstance(points, list) or not 1 <= len(points) <= self.MAX_POINTS:
            raise ValueError(f"from 1 to {self.MAX_POINTS} points")
        route = [(float(p["x"]), float(p["y"]), float(p["alt"])) for p in points]
        if not all(math.isfinite(v) for point in route for v in point):
            raise ValueError("the points must be numbers")
        actions = []
        for p in points:
            action, value = str(p.get("action") or "NONE"), float(p.get("value") or 0.0)
            if action not in self.ACTIONS:
                raise ValueError(f"unknown action {action}")
            low, high = self.ACTIONS[action]
            if action == "HOLD" and not (math.isfinite(value) and low <= value <= high):
                raise ValueError(f"hold from {low} to {high} s")
            actions.append((action, value))
        changes = self._weather(list(weather or []))
        lines = [
            f"; FlightTestKit route '{name}', {len(route)} points, {len(changes)} weather changes, "
            f"created {time.strftime('%Y-%m-%d %H:%M:%S')}",
            f"; Run it from the GDS with MtkDeployment.cmdSeq.CS_RUN {self.onboard(name)} NO_BLOCK",
            "; Format: R<hh:mm:ss> = wait after the previous command, then the command and its arguments",
            f"; weather: {json.dumps(changes)}",
        ]
        # (time from the start of the sequence, command) in time order
        timeline = [(0.0, "MtkDeployment.flightCtrl.ROUTE_CLEAR")]
        for (x, y, alt), (action, value) in zip(route, actions):
            timeline.append((0.0, f"MtkDeployment.flightCtrl.ROUTE_ADD {x:.1f} {y:.1f} {alt:.1f}"))
            if action != "NONE":
                timeline.append((0.0, f"MtkDeployment.flightCtrl.ROUTE_POINT_ACTION {action} {value:g}"))
        start = 0.0
        if takeoff is not None:
            height = float(takeoff)
            if not math.isfinite(height):
                raise ValueError("the takeoff height must be a number")
            # The route can start once the vehicle is in the air: calibration on the pad, spin-up, liftoff
            timeline.append((0.0, f"MtkDeployment.flightCtrl.TAKEOFF {height:.1f}"))
            start = 10.0 + math.ceil(height / 1.5)
        timeline.append((start, "MtkDeployment.flightCtrl.ROUTE_START"))
        # The weather changes are timed from the start of the route
        for change in changes:
            for command, args in self.WEATHER[change["type"]][1](change):
                timeline.append((start + change["t"], f"{command} {args:g}" if isinstance(args, float) else f"{command} {args}"))
        timeline.sort(key=lambda item: item[0])
        previous = 0.0
        for at, command in timeline:
            lines.append(f"{self._relative(at - previous)} {command}")
            previous = at
        self.dir.mkdir(parents=True, exist_ok=True)
        seq.write_text("\n".join(lines) + "\n", encoding="utf-8")
        seqgen = Path(sys.executable).parent / "fprime-seqgen"
        result = subprocess.run(
            [str(seqgen) if seqgen.exists() else "fprime-seqgen", "--dictionary", self.dictionary, str(seq), str(binary)],
            capture_output=True, text=True, timeout=60,
        )
        if result.returncode != 0:
            binary.unlink(missing_ok=True)
            return False, (result.stderr or result.stdout).strip()[-400:], None
        return True, f"Saved {seq.name} and {binary.name}", self.onboard(name)


@lru_cache(maxsize=8)
def terrain_payload(seed, sand, rock_count, rock_size):
    """Height map (hills, 2 m grid), generated rocks and sand of a terrain, for the 3D view (the rocks placed
    by the operator are added by the page)"""
    terrain = Terrain(seed, sand, rock_count, rock_size)
    coords, heights = terrain.grid(half_size=100.0, step=2.0)
    rocks = [
        {"x": r["x"], "y": r["y"], "radius": r["radius"], "height": r["height"], "base": terrain.ground(r["x"], r["y"])}
        for r in terrain.rocks
    ]
    # Visual texture of the ground on the same grid (0 = smooth sand: the navigation camera sees nothing),
    # used to check the routes
    roughness = [[round(terrain.roughness(x, y), 3) for x in coords] for y in coords]
    return json.dumps({"seed": seed, "sand": sand, "rockCount": rock_count, "rockSize": rock_size, "coords": coords, "heights": heights, "rocks": rocks, "roughness": roughness}).encode()


def make_handler(gds, tests, recordings, campaigns, sequences, terrains, mars, pilots, vehicles):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def _send(self, code, payload, content_type="application/json"):
            data = payload if isinstance(payload, bytes) else json.dumps(payload).encode()
            self.send_response(code)
            self.send_header("Content-Type", content_type)
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            try:
                self._get()
            except (ValueError, KeyError, TypeError) as error:
                self._send(400, {"error": f"bad request: {error}"})

        def _get(self):
            url = urlparse(self.path)
            query = parse_qs(url.query)
            if url.path in ("/", "/index.html"):
                self._send(200, (HERE / "index.html").read_bytes(), STATIC[".html"])
            elif url.path.startswith("/vendor/") and re.fullmatch(r"/vendor/[\w.\-]+\.js", url.path):
                path = HERE / url.path.lstrip("/")
                if path.is_file():
                    self._send(200, path.read_bytes(), STATIC[".js"])
                else:
                    self._send(404, {"error": "not found"})
            elif url.path == "/api/terrain":
                seed = int(query.get("seed", ["1"])[0]) & 0xFFFFFFFF
                # Rounded to the precision of the telemetry: the same terrain is not computed twice
                sand = round(min(max(float(query.get("sand", [str(DEFAULT_SAND)])[0]), 0.0), 1.0), 2)
                rocks = max(-1, min(int(query.get("rocks", ["-1"])[0]), 40))
                rock_size = round(min(max(float(query.get("rockSize", ["1"])[0]), 0.2), 3.0), 2)
                self._send(200, terrain_payload(seed, sand, rocks, rock_size))
            elif url.path == "/api/state":
                self._send(200, gds.state())
            elif url.path == "/api/worlds":
                self._send(200, {"worlds": load_worlds()})
            elif url.path == "/api/pilots":
                self._send(200, {"pilots": pilots.pilots()})
            elif url.path == "/api/doc":
                # The documents the dashboard shows (the roadmap, the change log): only these, by name
                name = query.get("name", [""])[0]
                path = DOCS.get(name)
                if path is None or not path.is_file():
                    self._send(404, {"error": "unknown document"})
                else:
                    self._send(200, {"name": name, "text": path.read_text(encoding="utf-8")})
            elif url.path == "/api/docimg":
                name = query.get("name", [""])[0]
                path = HERE.parent / "docs" / "img" / name
                if not DOC_IMAGE.fullmatch(name) or not path.is_file():
                    self._send(404, {"error": "unknown picture"})
                else:
                    kind = "image/png" if name.endswith(".png") else "image/jpeg"
                    data = path.read_bytes()
                    self.send_response(200)
                    self.send_header("Content-Type", kind)
                    self.send_header("Content-Length", str(len(data)))
                    self.send_header("Cache-Control", "max-age=300")
                    self.end_headers()
                    self.wfile.write(data)
            elif url.path == "/api/vehicles":
                self._send(200, {"vehicles": vehicles.vehicles(), "selected": vehicles.selected()})
            elif url.path == "/api/profiles":
                self._send(200, json.loads((CONFIG_DIR / "profiles.json").read_text(encoding="utf-8")))
            elif url.path == "/api/pilots/params":
                # The settings a pilot may change: range, default and description from the F´ dictionary
                info = {}
                for name, (low, high) in pilots.ranges().items():
                    param = FSW_PARAMS.get(name, {})
                    info[name] = {"min": low, "max": high, "default": param.get("default"),
                                  "integer": param.get("kind") == "integer", "doc": param.get("annotation", "")}
                self._send(200, {"params": info, "rules": pilots.rules()})
            elif url.path == "/api/pilots/file":
                text, saved = pilots.text()
                self._send(200, {"text": text, "saved": saved})
            elif url.path == "/api/tests":
                self._send(200, tests.status())
            elif url.path == "/api/recordings":
                self._send(200, {"recordings": [recordings.summary(n) for n in recordings.flights()[:60]]})
            elif url.path == "/api/recording":
                data = recordings.load(query.get("name", [""])[0], int(query.get("since", ["0"])[0]))
                self._send(200 if data else 404, data or {"error": "not found"})
            elif url.path == "/api/navcam":
                data = recordings.image(query.get("name", [""])[0], float(query.get("t", ["0"])[0]))
                self._send(200 if data else 404, data or {"error": "not found"})
            elif url.path == "/api/terrains":
                self._send(200, {"terrains": terrains.list()})
            elif url.path == "/api/mars":
                self._send(200, {"saved": mars.get()})
            elif url.path == "/api/sequences":
                self._send(200, {"sequences": sequences.list()})
            elif url.path == "/api/sequence":
                try:
                    self._send(200, sequences.load(query.get("name", [""])[0]))
                except FileNotFoundError:
                    self._send(404, {"error": "not found"})
            elif url.path == "/api/campaigns":
                self._send(200, {"campaigns": campaigns.list()})
            elif url.path == "/api/campaign":
                self._send(200, {"rows": campaigns.rows(query.get("id", [""])[0])})
            else:
                self._send(404, {"error": "not found"})

        def _local_request(self):
            """Protection against cross-site requests from other web pages open in the operator's browser:
            a JSON content type (which forces a CORS preflight) and, when present, a local origin"""
            if self.headers.get("Content-Type", "").split(";")[0].strip() != "application/json":
                return False
            origin = self.headers.get("Origin")
            if origin is None:
                return True
            host = urlparse(origin).hostname
            return host in ("localhost", "127.0.0.1") and urlparse(origin).port == self.server.server_port

        def do_POST(self):
            if not self._local_request():
                self._send(403, {"ok": False, "message": "Only JSON requests from the dashboard page are accepted"})
                return
            try:
                length = int(self.headers.get("Content-Length", 0))
                body = json.loads(self.rfile.read(length) or b"{}")
                if not isinstance(body, dict):
                    raise ValueError("the body must be a JSON object")
                self._post(body)
            except (ValueError, KeyError, TypeError) as error:
                self._send(400, {"ok": False, "message": f"bad request: {error}"})

        def _post(self, body):
            if self.path == "/api/command":
                if tests.status()["running"]:
                    self._send(409, {"ok": False, "message": "Tests running: manual commands disabled"})
                    return
                command = str(body["command"])
                # Only the helicopter components: the deployment also has commands such as fileManager.ShellCommand
                if not command.startswith(COMPONENTS):
                    self._send(403, {"ok": False, "message": f"Command not allowed from the dashboard: {command}"})
                    return
                ok, message = gds.send_command(command, body.get("args", []))
                self._send(200 if ok else 400, {"ok": ok, "message": message})
            elif self.path == "/api/tests/run":
                started = tests.start()
                self._send(200 if started else 409, {"ok": started})
            elif self.path == "/api/tests/stop":
                stopped = tests.stop()
                if stopped:
                    # The vehicle may be in the middle of a test flight: back on the pad
                    time.sleep(1.0)
                    gds.send_command("MtkDeployment.heliSim.SIM_RESET", [])
                self._send(200 if stopped else 409, {"ok": stopped})
            elif self.path == "/api/terrains/save":
                terrains.save(body["name"], body.get("description", ""), body["terrain"])
                self._send(200, {"ok": True})
            elif self.path == "/api/mars/save":
                mars.save(body["values"])
                self._send(200, {"ok": True})
            elif self.path == "/api/mars/reset":
                mars.reset()
                self._send(200, {"ok": True})
            elif self.path == "/api/vehicles/select":
                if tests.status_running():
                    self._send(409, {"ok": False, "message": "Tests running: the vehicle cannot be changed"})
                    return
                ok, message = vehicles.select(str(body["vehicle"]))
                self._send(200 if ok else 400, {"ok": ok, "message": message})
            elif self.path == "/api/pilots/save":
                pilots.save(str(body["text"]))
                self._send(200, {"ok": True})
            elif self.path == "/api/pilots/reset":
                pilots.reset()
                self._send(200, {"ok": True})
            elif self.path == "/api/terrains/delete":
                deleted = terrains.delete(body["name"])
                self._send(200 if deleted else 404, {"ok": deleted})
            elif self.path == "/api/sequences/save":
                ok, message, binary = sequences.save(str(body["name"]), body["points"], body.get("takeoff"), body.get("weather", []))
                self._send(200 if ok else 400, {"ok": ok, "message": message, "file": binary})
            elif self.path == "/api/sequences/run":
                if tests.status()["running"]:
                    self._send(409, {"ok": False, "message": "Tests running: manual commands disabled"})
                    return
                binary = sequences.path(str(body["name"]), ".bin")
                if not binary.is_file():
                    self._send(404, {"ok": False, "message": f"{binary.name} not found: save the route again"})
                    return
                ok, message = gds.send_command("MtkDeployment.cmdSeq.CS_RUN", [sequences.onboard(str(body["name"])), "NO_BLOCK"])
                self._send(200 if ok else 400, {"ok": ok, "message": message})
            elif self.path == "/api/campaigns/run":
                campaign, message = campaigns.start(
                    body.get("runs", 100), body.get("seed", 1), body.get("faults", True),
                    body.get("world", "mars"), body.get("workers", max(1, (os.cpu_count() or 2) // 2)),
                )
                self._send(200 if campaign else 400, {"ok": bool(campaign), "id": campaign, "message": message})
            else:
                self._send(404, {"error": "not found"})

    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--dictionary", required=True, help="MtkDeployment topology dictionary JSON")
    parser.add_argument("--gds", default="http://127.0.0.1:5000", help="GDS web server URL")
    parser.add_argument("--port", type=int, default=8800, help="Dashboard port")
    parser.add_argument("--test-cwd", default=str(PROJECT), help="Working directory for pytest")
    parser.add_argument("--recordings", default=str(HERE.parent / "recordings"), help="Flight recordings directory")
    parser.add_argument(
        "--batch",
        default=str(PROJECT / "build-fprime-automatic-native-ut" / "bin" / "Linux" / "FlightTestKitBatch"),
        help="Monte Carlo runner executable",
    )
    args = parser.parse_args()

    # The parameters of the flight software in the F´ dictionary: default and description (pilot editor)
    with open(args.dictionary, encoding="utf-8") as file:
        for param in json.load(file).get("parameters", []):
            if param["name"].startswith("MtkDeployment.flightCtrl."):
                FSW_PARAMS[param["name"].split(".")[-1]] = {
                    "default": param.get("default"), "kind": param.get("type", {}).get("kind"),
                    "annotation": param.get("annotation", "")}
    recordings = Recordings(args.recordings)
    sequences = Sequences(args.dictionary)
    terrains = Terrains(args.recordings)
    mars = MarsSettings(args.recordings)
    pilots = PilotSettings(args.recordings)
    gds = GdsLink(args.gds, args.dictionary, args.recordings)
    tests = TestRunner(str(Path(args.dictionary).resolve()), args.test_cwd, recordings)
    vehicles = VehicleSettings(args.recordings, gds, lambda: tests.status_running())
    tests.on_finished = vehicles.apply_later
    campaigns = Campaigns(args.recordings, args.batch)
    server = ThreadingHTTPServer(("127.0.0.1", args.port), make_handler(gds, tests, recordings, campaigns, sequences, terrains, mars, pilots, vehicles))
    print(f"[INFO] Mars helicopter dashboard on http://localhost:{args.port}", flush=True)
    server.serve_forever()


if __name__ == "__main__":
    main()
