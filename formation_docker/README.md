# formation_cbf — V-formation + CBF collision avoidance (MAV1 leader, MAV2/MAV3 followers)

## What actually works right now vs. what's a stub

I built and test-ran the safety-critical part of this myself before handing
it to you (see "What I verified" below). Be clear-eyed about the rest:

| Piece | Status |
|---|---|
| `formation_cbf_core` (V-formation offset math, CBF-QP solver) | **Implemented and test-run**, now with per-pair anisotropic safety envelopes for heterogeneous airframes (250-class leader / 450-class followers) + mocap-marker-to-propeller-plane height correction — see below |
| `stage0_replay_test` (Stage 0 verification executable) | **Implemented and test-run** |
| `formation_cbf_ros2` node (mocap in -> PX4 setpoints out) | Implemented, but **never built or run** (no ROS2/px4_msgs available in my sandbox) — compile this first thing in your dev container |
| `qos_relay` (now includes MAV3) | Straightforward port of your existing script, not run |
| Takeoff/arm/offboard-mode coordination | **NOT included.** This repo only does steady-state formation+CBF control once a vehicle is already in OFFBOARD. Arming, mode switching, and synchronized takeoff is a separate node you still need to write (see Stage 1 in your verification plan) |
| Formation slot offsets, safety radius, gains | Placeholder numbers (2m/1.5m spacing, 1.5m safety radius). Tune these for your actual field and vehicle size |
| px4_msgs version pin | Left as `main` branch — **you must pin this** to match your Pix32 v6 firmware's message definitions |

## What I verified myself (in this sandbox, not on your hardware)

I don't have ROS2/px4_msgs available here, so I couldn't build `formation_cbf_ros2`.
I could, and did, build and run the ROS-independent core:

- Compiled `laplacian_consensus.cpp` against Eigen3 — OK
- **Found a real, current bug**: `osqp`'s `main` branch is now a v1.x rewrite
  that `osqp-eigen`'s `main` branch does not build against (`fatal error:
  auxil.h: No such file or directory`). I pinned both to a tested-compatible
  pair: `osqp v0.6.3` + `osqp-eigen v0.9.0`. Both `Dockerfile` and
  `install_native_deps.sh` already use these pins — don't casually bump
  either without re-testing the combination.
- With that pin, compiled + linked `cbf_qp_solver.cpp` and the full
  `stage0_replay_test` executable
- Ran it against a synthetic "jittery RC pilot" trajectory
  (`scripts/gen_sample_leader_csv.py`: drift → sharp turn → sudden stop →
  resume) — it printed `PASS`, min pairwise distance 2.4m, zero QP solver
  failures
- **Re-tested after reworking the CBF for your actual hardware**: your
  followers are 450-class, leader is 250-class, and the two frames have
  different body/landing-gear heights. A single global spherical safety
  radius was wrong for this, so I reworked `formation_cbf_core` to use:
  - a **per-pair combined safety envelope** (leader↔follower ≠
    follower↔follower, computed from each airframe's actual prop radius)
  - an **anisotropic (horizontal vs. vertical) envelope**, since prop
    downwash needs more vertical clearance than pure geometric overlap
    would suggest
  - a **mocap-marker-to-propeller-plane height correction**, since your two
    frame heights mean equal marker z ≠ equal propeller-plane z

  Re-ran `stage0_replay_test` after this rework — still compiles, links,
  and passes (leader-follower envelope 0.72m, follower-follower 0.76m,
  computed from placeholder prop radii 0.09m/0.13m — **you still need to
  give me the real prop-plane height offsets**, currently 0.0 on all three
  drones, which is almost certainly wrong).

This proves the QP formulation and the build toolchain are sound. It does
**not** prove your real formation spacing/safety-radius/gains are safe, and
it does not touch the ROS2/PX4 half at all — that's what Stage 1+ is for.

---

## Two separate environments, on purpose

- **Dev machine (any OS, has Docker)** → build/edit/test here. `docker/`
- **Drone Pi's + ground station PC (native Ubuntu 22.04 + ROS2 Humble)** →
  no Docker. Just `colcon build`, exactly like the rest of your team's
  existing setup. `scripts/install_native_deps.sh` + `ros2_ws/`

Nothing about the actual `ros2_ws/` packages differs between the two — the
dev container just gives you a disposable, reproducible place to iterate
without touching your host's ROS install.

## 1. Dev machine: build & Stage 0 test in Docker

```bash
cd formation_docker/docker
docker compose -f docker-compose.dev.yml build dev
docker compose -f docker-compose.dev.yml run --rm dev
```

Inside the container:

```bash
cd /opt/ros2_ws
colcon build --symlink-install
source install/setup.bash

# Stage 0: pure math, no ROS, no PX4
python3 /opt/ros2_ws/src/../../scripts/gen_sample_leader_csv.py > /tmp/leader.csv \
  || python3 /path/to/scripts/gen_sample_leader_csv.py > /tmp/leader.csv
ros2 run formation_cbf_core stage0_replay_test /tmp/leader.csv
```

(Adjust the script path — `scripts/` isn't mounted into the container by
default; either bind-mount it too or `docker cp` the CSV in.)

Once you have a real recorded bag from the field (see your Stage 0 plan),
extract the leader trajectory with:

```bash
python3 scripts/bag_to_csv.py <bag_dir> --topic /vrpn_mocap/MAV1/pose_reliable > real_leader.csv
ros2 run formation_cbf_core stage0_replay_test real_leader.csv
```

Every run prints a `PASS`/`FAIL` plus the min pairwise distance and whether
any QP solve failed — use this as your standard pass/fail check at every
later stage too (SITL, bag replay, real flight logs).

Want multi-vehicle SITL in the same dev environment (Stage 1-3)?

```bash
docker compose -f docker-compose.dev.yml --profile sitl build sitl
docker compose -f docker-compose.dev.yml --profile sitl run --rm sitl
```

## 2. Ground station PC + each drone's Pi: native install, no Docker

Once you're happy with a build in the dev container, deploy the same
source natively:

```bash
# on the ground station AND on each drone's Pi
scp -r formation_cbf_docker/scripts <host>:~/
scp -r formation_cbf_docker/ros2_ws <host>:~/ws_formation_src   # temp staging

ssh <host>
bash ~/scripts/install_native_deps.sh ~/ws_formation
mkdir -p ~/ws_formation/src
cp -r ~/ws_formation_src/formation_cbf_core ~/ws_formation/src/
cp -r ~/ws_formation_src/formation_cbf_ros2 ~/ws_formation/src/
cp -r ~/ws_formation_src/qos_relay          ~/ws_formation/src/

cd ~/ws_formation
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

This is deliberately the same `git clone` + `colcon build` shape as your
team's existing `ws_sensor_combined` — `install_native_deps.sh` just
automates the osqp/osqp-eigen/Micro-XRCE-DDS-Agent steps your teammate's doc
already documents by hand.

### Running it (per your architecture: distributed, one process per Pi)

**MAV1 (leader, RC-controlled)** — do NOT run `formation_cbf_node` here in
`follower` role. If you want it running for future logging, use `role:=leader`
(the node subscribes to all poses but publishes nothing):

```bash
ros2 launch formation_cbf_ros2 formation_cbf.launch.py \
  self_name:=MAV1 role:=leader
```

**MAV2 / MAV3 (followers)**:

```bash
ros2 launch formation_cbf_ros2 formation_cbf.launch.py \
  self_name:=MAV2 role:=follower \
  formation_slot_offset:="[-2.0, -1.5, 0.0]"   # left wing

ros2 launch formation_cbf_ros2 formation_cbf.launch.py \
  self_name:=MAV3 role:=follower \
  formation_slot_offset:="[-2.0, 1.5, 0.0]"    # right wing
```

**Ground station**: unchanged from your existing pipeline —
`vrpn_mocap` → `qos_relay` (now with `drone_names:="[MAV1, MAV2, MAV3]"`,
no more hardcoded 2-drone list) → `mocap_px4_bridge` per drone.

```bash
ros2 run qos_relay qos_relay_node --ros-args -p drone_names:="[MAV1, MAV2, MAV3]"
```

### DDS unicast config for a 4th machine (ground + 3 Pi's)

`scripts/render_fastdds.sh` generates `fastdds_unicast.xml` from two env
vars instead of hand-editing 4 XML files every time you add a drone:

```bash
# on MAV2's Pi, for example
SELF_IP=192.168.1.153 \
PEER_IPS="192.168.1.121,192.168.1.177,192.168.1.153,192.168.1.XXX" \
  bash scripts/render_fastdds.sh ~/fastdds_unicast.xml

export FASTRTPS_DEFAULT_PROFILES_FILE=~/fastdds_unicast.xml
export ROS_DOMAIN_ID=42
```

Run this (with the right `SELF_IP`) on all 4 machines — `PEER_IPS` should be
the *same full list* everywhere, `SELF_IP` differs per machine. **You still
need to tell me MAV3's actual IP** to fill in `192.168.1.XXX` above.

---

## Honest list of what to double-check before any real flight

1. **Pin `px4_msgs`** to your exact firmware version (`ros2_ws/src/px4_msgs`
   currently tracks `main`) — mismatched message definitions between PX4
   firmware and `px4_msgs` will silently misinterpret fields.
2. **Measure and fill in the real numbers** in
   `formation_cbf_ros2/launch/formation_cbf.launch.py`:
   - `drone_prop_radii_m`: propeller tip-to-center radius per drone (250-class
     leader vs 450-class followers are NOT the same — placeholders assume
     0.09m / 0.13m, confirm against your actual props)
   - `drone_prop_plane_z_offsets_m`: **you must measure this** — vertical
     distance from each drone's mocap marker cluster down to its propeller
     plane. 250 and 450 frames have different body/landing-gear heights, so
     this is currently a 0.0 placeholder on all three and is almost
     certainly wrong. See the doc comment on `AirframeSpec` in
     `cbf_qp_solver.hpp` for how the correction is applied.
   - `safety_margin_m` / `vertical_safety_multiplier` / `cbf_alpha` — tune
     against your actual mocap jitter and control latency, not just
     geometry
   - `formation_slot_offset` z-component — this is also where an
     *intentional* leader/follower altitude offset goes, if you want one,
     separate from the physical marker-offset correction above
3. **Write the takeoff/arm/offboard coordinator** — this repo intentionally
   does not touch arming or mode switching.
4. **Build `formation_cbf_ros2` at least once** in the dev container before
   trusting it — I could not compile this half myself in this sandbox.
5. Follow the verification stages you already planned (Stage 0 here is
   done; Stage 1 onward is still ahead of you) before ever pairing this
   with spinning propellers.
