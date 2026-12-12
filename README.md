# uuv-navigation-research

Open, reproducible research stack for navigation of a BlueROV2-class underwater vehicle:
Fossen-based reference dynamics, Stonefish simulation with ROS 2, thruster and dynamics
identification, and (planned) a navigation baseline, underwater image processing and hardware-in-the-loop with ArduSub.

> **Status:** early-stage private research project, work in progress. Interfaces and parameters will change.
> All model parameters are starting values unless marked as identified.

## Goals

1. **Valid simulation** – thrusters calibrated against manufacturer data, documented sensor models,
   vehicle dynamics described as a "plant of record" (values, origin, known artefacts).
2. **Navigation baseline** – EKF on simulated data, rosbag2 datasets, ATE/RPE evaluation, repeatable runs.
3. **Comparison methods** – open-source underwater localisation / SLAM methods on the same data.
4. **Hardware + ArduSub** – bench setup, MAVROS, SITL/HIL coupled with Stonefish.
5. **Sim-to-real** – test runs in a tank or pond and comparison with simulation.

## Repository layout

```
uuv-shell, uuv_rc.sh   isolated shell: only /opt/ros/jazzy, venv, ROS_DOMAIN_ID=42
python_sim/            Fossen 6-DoF reference model (no ROS) + run_checks.py
tools/                 scene patching, thruster probing, step identification, ODE fit, added-mass check
ros2_ws/src/           own ROS 2 packages (uuv_*); third-party packages come from uuv.repos
docs/                  setup notes, decisions, experiment logs
hardware/              hardware notes for the BlueROV2 build
data/README.md         description of datasets (data itself is not stored in git)
uuv.repos              pinned third-party packages (vcstool)
```

## Requirements

- Ubuntu 24.04, ROS 2 Jazzy (`ros-jazzy-desktop`), `python3-colcon-common-extensions`, `python3-vcstool`, `python3-rosdep`
- [Stonefish](https://github.com/patrykcieslak/stonefish) library **v1.6.0**, commit `09208f913daf688cc8abc775d45742c860c81f19`,
  installed to `/usr/local` (dependencies: see the Stonefish README)
- OpenGL 4.x capable GPU (tested on AMD Radeon 680M with Mesa)

## Build

```bash
git clone git@github.com:2lucas0/uuv-navigation-research.git ~/uuv_research
cd ~/uuv_research
python3 -m venv --system-site-packages .venv
~/uuv_research/uuv-shell                      # all further commands inside this shell
mkdir -p ros2_ws/src && cd ros2_ws && vcs import src < ../uuv.repos
colcon build --symlink-install
source install/setup.bash
```

Keep numpy at 1.26 inside the venv: the ROS 2 Jazzy packages are built against it.

## Run

Reference model checks (no ROS needed):

```bash
cd ~/uuv_research/python_sim && python3 run_checks.py
```

Stonefish BlueROV2 tank scene:

```bash
S=$(ros2 pkg prefix stonefish_bluerov2)/share/stonefish_bluerov2
ros2 launch stonefish_ros2 stonefish_simulator.launch.py \
  simulation_data:=$S/data scenario_desc:=$S/scenarios/bluerov2_tank.scn \
  simulation_rate:=1000.0 window_res_x:=1400 window_res_y:=850 rendering_quality:=medium
```

Topics are published under `/bluerov2` (`imu`, `pressure`, `dvl_sim`, `odometry`, stereo cameras, `multibeam`, `thruster_state`);
thrusters are commanded on `/bluerov2/setpoint/pwm` (normalised −1…+1).

## Roadmap

| Phase | Content | State |
|---|---|---|
| 0–2 | inventory, isolated base, venv + Fossen reference sim | done |
| 3 | Stonefish library, ROS 2 wrapper, BlueROV2 scene, dynamics identification | done; tuning pending |
| 4 | lean core stack, standard messages | open |
| 5–6 | bench bring-up (BlueOS, Pixhawk 6X, Bar30), MAVROS | open |
| 7 | ArduSub SITL coupled with Stonefish | open |
| 8 | navigation baseline: EKF, rosbag2, ATE/RPE | open |
| – | underwater image processing in the pipeline (ROS 2) | planned |

## Data

Recorded data (CSV, PNG, rosbag2) is not stored in git. Datasets referenced in results will be
published as GitHub Releases or on Zenodo with a hash; see `data/README.md`.

## License and third-party code

Own code in this repository: [Apache-2.0](LICENSE).

Third-party packages are **not** included; they are fetched via `uuv.repos` and keep their own licenses:

- [stonefish](https://github.com/patrykcieslak/stonefish) and
  [stonefish_ros2](https://github.com/patrykcieslak/stonefish_ros2) by Patryk Cieślak – GPL-3.0
- [stonefish_bluerov2](https://github.com/bvibhav/stonefish_bluerov2) – Apache-2.0; used through the fork
  [2lucas0/stonefish_bluerov2](https://github.com/2lucas0/stonefish_bluerov2) with scene patches for Stonefish 1.6.0
