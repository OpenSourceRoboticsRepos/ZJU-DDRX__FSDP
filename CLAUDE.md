# CLAUDE.md

## What this is
FSDP (Hu et al., IROS 2025): overtaking planner for 1:10 racing cars, a ROS 1 Noetic package (`fsdp`) for the
`planner/` folder of the ForzaETH race_stack. It is derived from the race_stack's `predictive_spliner`.

- `src/gp/opponent_trajectory.py` projects the detected opponent on the race line; `gaussian_process_opp_traj.py` fits
  its lateral offset and speed over s with a sparse GP (GPyTorch, fitted online) and K-means data selection.
- `src/soc/collision_prediction.py` rolls ego and opponent forward and publishes the region of collision.
- `src/sqp/sqp_avoidance_node.py` (legacy name) picks the side, builds a rough path, fits a quintic polynomial and
  refines it with a Frenet-frame MPC QP (`src/mpc/`, C++ extension `mpc_builder`); publishes `/planner/avoidance/otwpnts`.
- `src/waypoint/update_waypoints.py` learns the ego's own speed profile.
- `src/sqp/reference.py`, `src/common/` are helpers. Simulator, controller and state machine come from the race_stack.

## Build and run
In a catkin workspace with the race_stack: `catkin build fsdp`, then the three `roslaunch` commands of the README.
The README's check `import mpc_builder` fails outside the package (the `.so` stays in `src/`); the nodes find it with
`src/mpc/mpc_builder_loader.py`. `osqp` and `casadi` are needed and not listed in `package.xml`.

## Docker
- `Dockerfile`: ros:noetic, race_stack pinned to a3d85ba (last commit with the SIM car), this package, CPU only.
- `docker/run_demo.sh`: sessions for FSDP and the Predictive Spliner, then `docker/report.py` (Table II / IV, PASS|FAIL).
- `docker/session.sh <planner> <opponent scale> <out.npz>`: one session. `record.py` records, `evaluate.py` measures.
- `docker/slow_clock.py`: simulated clock at `RTF` x real time, optional (default 1: wall clock, not used), for slow computers.
- `docker/noisy_opponent.py`, `docker/prediction.sh`, `docker/prediction.py`: prediction test with a noisy opponent.

```
docker build -t osrr/zju-ddrx__fsdp:demo .
docker run --rm --cpuset-cpus=1,3 osrr/zju-ddrx__fsdp:demo
```
Use `--cpuset-cpus` (it must contain CPU 1, `launch/fsdp.launch` pins the GP node there) and not only `--cpus`: with a
quota of 2 CPUs the simulator and the state machine reached only 0.8 of their nominal rates; with two pinned cores 0.97
or more. `report.py` does not judge sessions below 0.8.
