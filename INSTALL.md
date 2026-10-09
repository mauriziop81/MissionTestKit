# Installing MissionTestKit

*Author: Maurizio Pagano, Italy — mpagano81@gmail.com*

MissionTestKit is an [F´](https://github.com/nasa/fprime) library. It is built and run through the F´
project inside this repository, **MissionTestKitProject**, that deploys it (deployment `MtkDeployment`).

## 1. Requirements

* Linux, macOS, or Windows with WSL 2 (Ubuntu)
* git, Python 3.10 or newer, a C++ compiler (GCC or Clang), CMake
* about 5 GB of disk for F´, the builds and the Python tools

## 2. Get F´ and MissionTestKit, side by side

The repository holds the library and, in `MissionTestKitProject/`, the F´ project that deploys it. The
project expects F´ next to the repository (its `settings.ini`: `framework_path: ../../fprime`,
`library_locations: ..`).

```bash
cd ~
git clone https://github.com/nasa/fprime.git
git clone https://github.com/mauriziop81/MissionTestKit.git
```

Tested with F´ `devel` at commit `55f597d` (2026-10-02): to use the same version,
`cd fprime && git checkout 55f597d && cd ..`.

## 3. Python tools of F´

```bash
cd ~/fprime
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

## 4. Configure

`MissionTestKit/config/env.sh` holds the paths and ports used by the scripts. With the layout of step 2
(both in your home directory) the defaults are right; otherwise edit them, or export the variables before
running a script:

| Variable | Default | Meaning |
|---|---|---|
| `FTK_LIBRARY` | `$HOME/MissionTestKit` | This repository |
| `FTK_PROJECT` | `$FTK_LIBRARY/MissionTestKitProject` | The F´ project inside it |
| `FTK_DEPLOYMENT` | `MtkDeployment` | The deployment |
| `FTK_VENV` | `$HOME/fprime/.venv` | The Python environment of step 3 |
| `FTK_GDS_HOST`, `FTK_GDS_PORT` | `127.0.0.1`, `5000` | F´ ground system (web) |
| `FTK_DASHBOARD_PORT` | `8800` | MissionTestKit dashboard |
| `FTK_LOG_DIR` | `/tmp` | Logs of the GDS |

If F´ is somewhere else, change also `framework_path` in `MissionTestKitProject/settings.ini`.

## 5. Build

```bash
source ~/fprime/.venv/bin/activate
cd ~/MissionTestKit/MissionTestKitProject/MtkDeployment
fprime-util generate
fprime-util build -j8
```

## 6. Run

```bash
bash ~/MissionTestKit/viz/start_demo.sh
```

Then open the dashboard at <http://localhost:8800> (the F´ GDS at <http://localhost:5000>).

## 7. Test

Unit tests, in each component directory of `MissionTestKit/MissionTestKit/` (e.g. `HeliSim`, `FlightCtrl`,
`RoverSim`, `DriveCtrl`, `OrbitSim`, `AdcsCtrl`):

```bash
fprime-util generate --ut && fprime-util check -j8
```

End-to-end tests, with the demo running (about 1 h 40 min for all of them):

```bash
cd ~/MissionTestKit/MissionTestKitProject
python -m pytest ../test/int \
    --dictionary build-artifacts/Linux/MtkDeployment/dict/MtkDeploymentTopologyDictionary.json
```

More: [docs/README.md](docs/README.md), [docs/BUILD_AND_RUN.md](docs/BUILD_AND_RUN.md), [docs/TESTING.md](docs/TESTING.md),
[docs/USER_GUIDE.md](docs/USER_GUIDE.md).
