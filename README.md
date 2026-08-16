# EBiM Task 3 — Level Bowl Transfer Policy

This public submission repository contains a reproducible Docker deployment
for **Task 3 — Assisted Living & Feeding**. It implements the complete policy:

1. navigate from the saved corridor start to the pickup table;
2. place the spoon inside the bowl;
3. close the right gripper on the bowl and lift it level;
4. return through the doorway to the saved start;
5. move to the table on the left of the start pose; and
6. lower the bowl onto that table and release it.

The repository satisfies the EBiM submission contract with a public-buildable
`Dockerfile` and this run guide. It contains the source overlay and the three
final trajectory arrays required at runtime; recordings, unsuccessful tuning
trajectories, screenshots, and rosbag data are intentionally excluded.

## Runtime behavior

- The bowl attachment is contact-gated: it is established only after the
  gripper reaches the bowl and closes.
- The transport pose keeps the bowl level. Coffee beans and the spoon are
  carried as bowl payload instead of remaining suspended in world space.
- Physical milestones (`spoon_in_bowl`, `bowl_attached`, and `bowl_placed`)
  must be observed before the policy can report success.
- Every failed attempt tears down the entire simulator and creates a fresh
  tabletop scene before retrying. If all attempts fail, a clean initial scene
  is left running.
- Head, front, left-wrist, and right-wrist RGB streams are enabled. The GUI
  uses a stable world-fixed camera to avoid articulation-induced shake.

## Requirements

- Linux and an NVIDIA GPU supported by Isaac Sim 5.1.0
- a compatible NVIDIA driver and NVIDIA Container Toolkit
- Docker Engine with Docker Compose v2
- access to `nvcr.io/nvidia/isaac-sim:5.1.0` and acceptance of NVIDIA's EULA
- X11 for GUI mode; headless mode does not require a display

No GELLO device or other teleoperation hardware is required.

## Build and run

Clone this repository and enter it, then optionally copy the documented
defaults:

```bash
cp .env.example .env
```

If the Isaac Sim image is not already available, authenticate to NVIDIA NGC
as required by your installation:

```bash
docker login nvcr.io
```

Host-only proxy variables such as `http://127.0.0.1:7890` are deliberately
not inherited by the build. If a proxy is required, set the container-reachable
`DOCKER_BUILD_HTTP_PROXY` and `DOCKER_BUILD_HTTPS_PROXY` values in `.env`.

Run with the Isaac Sim GUI:

```bash
bash run.sh
```

Run without a GUI while retaining all ROS camera publications:

```bash
bash run.sh --headless
```

The default maximum is three complete attempts. It can be changed explicitly:

```bash
bash run.sh --headless --max-attempts 5
```

On success, the simulator and browser remain running. Open
<http://localhost:8090> to inspect the four camera feeds. If that port is
already occupied, set `BROWSER_PORT` in `.env` (for example `18090`) before
starting the stack. Useful commands are:

```bash
docker compose ps
docker compose logs -f simulator
docker compose logs policy
bash run.sh --down
```

Failure logs are written under `logs/`, which is excluded from Git.

## Reproducibility design

`src/runtime/` vendors the minimal files needed from benchmark commit
`5d5943f17249b5c990d32562908f90d08db8605c` and Franka description commit
`7b4a32f20b0a1fbcc0dd6bf781f0be0ac5c54899`. `src/overlay/` contains the
auditable Task 3 changes applied on top. No mutable branch or source archive is
downloaded during a build, and unrelated recordings and the Newton submodule
are excluded. Every repository file is below GitHub's 100 MB per-file limit;
Git LFS is not required for this submission.

The Dockerfile has three final targets:

- `simulator`: Isaac Sim, the room, robot, physics bridge, and camera graph;
- `policy`: ROS 2 Jazzy, the topic republisher, and complete policy; and
- `browser`: the local four-camera operator interface.

Docker Compose places all three on the host ROS network with a configurable
`ROS_DOMAIN_ID` (default `31`).

## Validation

Run the repository-level checks without launching Isaac Sim:

```bash
bash tests/smoke.sh
```

The checks validate shell syntax, Docker Compose rendering, Python syntax,
the exact trajectory allowlist, finite action values, and each trajectory's
20-column action contract. A full image build can be checked separately:

```bash
docker compose build simulator policy browser
```

## Submission

Publish this repository on GitHub, then open one EBiM submission issue for
Task 3. The issue must use the team name and point-of-contact email from the
competition registration. See [docs/SUBMISSION_CHECKLIST.md](docs/SUBMISSION_CHECKLIST.md).

## License and third-party material

Project code is distributed under Apache-2.0; see [LICENSE](LICENSE) and
[NOTICE](NOTICE). The Docker build also consumes NVIDIA Isaac Sim and the
pinned EBiM benchmark dependencies under their respective licenses and terms.
See [docs/THIRD_PARTY.md](docs/THIRD_PARTY.md).
