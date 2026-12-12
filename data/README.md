# Data

Recorded data is not stored in git (see `.gitignore`).

| Pattern | Content | Produced by |
|---|---|---|
| `thruster_probe_*`, `thruster_first_*`, `thruster_mpi_*` | single-thruster pulses (CSV + plot) | `tools/thruster_probe.py` |
| `step_*`, `step45_*`, `floatring_*` | pure-DOF step responses: `_odom.csv`, `_thrust.csv`, plots, `_odefit.png` | `tools/step_identify.py`, `tools/fit_ode.py` |
| `bags/` | rosbag2 recordings | `ros2 bag record` |

Datasets that results depend on will be published as GitHub Releases or on Zenodo,
together with scene commit, parameters and a SHA-256 hash.
