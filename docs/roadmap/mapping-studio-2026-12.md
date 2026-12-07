# Mapping Studio: the ROS-free core becomes the product (2026-12)

Goal: the project is presented, installed and laid out as **Mapping Studio**, a LiDAR mapping
application that turns a sensor log into an Autoware map without a ROS 2 install. ROS 2 stays as
a thin integration layer for live robots and Autoware users; it is no longer the centre of the
repository.

Decisions (maintainer, 2026-12-07):

- **Option A**, not a full removal: the ROS-free core (`lidarslam_core/`, `pip install
  lidarslam`) becomes the primary product, and the ROS 2 packages stay as an adapter. Removing
  them (live input straight from sensor SDKs, dropping the Humble/Jazzy matrix) is out of scope.
- **Name: Mapping Studio.** A descriptive name rather than a coined one: the project is found
  through its maintainer and its repository, so the name only has to say what it does.

## Names

| Surface | Today | After |
| --- | --- | --- |
| Display name (README, docs, CITATION) | lidar_slam | **Mapping Studio** |
| GitHub repository | `rsasaki0109/lidar_slam` | `rsasaki0109/mapping-studio` |
| Docs site | `rsasaki0109.github.io/lidar_slam/` | `rsasaki0109.github.io/mapping-studio/` |
| PyPI distribution | `lidarslam` | `mapping-studio` (free on 2026-12-07) |
| Python import | `lidarslam` (`python -m lidarslam`) | `mapping_studio` (`python -m mapping_studio`) |
| Product command | `lidarslam-map` | `mapping-studio` |
| Release images | `ghcr.io/rsasaki0109/lidar_slam` | `ghcr.io/rsasaki0109/mapping-studio` (follows `github.repository`) |
| ROS 2 packages | `lidarslam`, `lidarslam_msgs`, `scanmatcher`, `graph_based_slam`, `lidarslam_*` | **unchanged** |
| C++ namespaces, CMake options, `LIDARSLAM_*` variables | as today | unchanged (internal) |

The ROS 2 package names stay because they are a published interface: `lidarslam_msgs`
(`MapArray`, `SubMap`) is used by downstream code, launch files are named in user scripts, and
the bloom/rosdistro release (`docs/rosdistro-release.md`) is under review with these names.
Renaming them is a separate decision for after v1.

## Compatibility promises

Everything a user types or imports today keeps working through v1, as
`docs/cli-compatibility.md` requires for `lidarslam-map`:

- `lidarslam-map` stays an installed command, the same entry point as `mapping-studio`, and is
  listed in `contracts/cli-v1.json` as a deprecated alias (no warning until v1, then a one-line
  notice on stderr).
- `import lidarslam` and `python -m lidarslam` keep working through a shim package that
  re-exports `mapping_studio` (same objects, not copies).
- The PyPI project `lidarslam` keeps receiving releases: an empty distribution that depends on
  `mapping-studio==<same version>`, so `pip install -U lidarslam` lands on the new package.
- `LIDARSLAM_*` environment variables are read as they are today; no `MAPPING_STUDIO_*`
  spellings are added unless a variable is user-facing and documented.
- Product schemas accept the old and new repository and docs URLs; their `$id`s do not change
  (as in the `lidar_slam_ros2` → `lidar_slam` rename, CHANGELOG v0.13.0).
- Release images up to the last pre-rename version keep their `ghcr.io/rsasaki0109/lidar_slam`
  name; the release checker and the `lidarslam-map-docker` launcher pick the image name from the
  version, as they already do for `lidar_slam_ros2`.
- Map outputs are byte-identical before and after every milestone (the checks below).

## Milestones

Each milestone is one reviewable PR (M1 may be two). Nothing is renamed before the layout work,
so the rename PRs are mechanical and the layout PRs carry no rename noise.

### M0, pre-checks (no code)

1. Search GitHub, PyPI and a trademark database (J-PlatPat, USPTO, EUIPO) for "Mapping Studio"
   in mapping or GIS software. Record the result here.
2. Reserve the PyPI name: add a *pending* Trusted Publisher for `mapping-studio` on PyPI and
   TestPyPI (owner `rsasaki0109`, repository `mapping-studio`, workflow `wheels.yml`,
   environments `pypi` / `testpypi`). A pending publisher binds the name to the repository's
   *future* name, so it is ready when the repository is renamed in M3.
3. Note what the repository rename does not redirect: the GitHub Pages URL (222 files link
   `rsasaki0109.github.io/lidar_slam`), the Trusted Publisher of the `lidarslam` project (bound
   to the repository name) and the `ghcr.io` image path.

### M1, layout: the core at the top, ROS 2 under `ros/`

Target tree:

```
core/            # was lidarslam_core/: C++ core, Python package, wheel build
ros/             # the colcon workspace content
  lidarslam/  lidarslam_msgs/  scanmatcher/  graph_based_slam/
  lidarslam_active/  lidarslam_benchmark_tools/  lidarslam_registration_loader/
  lidarslam_plugin_interfaces/  lidarslam_default_plugins/  lidarslam_fake_registration_plugins/
web/  scripts/  tools/  configs/  docs/  Thirdparty/
```

- **M1a, move the ROS 2 packages into `ros/`.** colcon discovers packages recursively, so
  `colcon build` from the root still works; what changes is every path that names a package
  directory: `lidarslam_core/CMakeLists.txt` (`GBS_ROOT`), CI workflows, `scripts/`,
  `run_default_ci_checks.sh`, Dockerfiles, `docs/repository-layout.md`, AGENTS.md.
  `git mv` only, plus path edits.
- **M1b, the shared C++ sources belong to the core.** Today `lidarslam_core/CMakeLists.txt` names
  `graph_based_slam/` sources and include directories 22 times (the ROS-free backend). Move those into `core/`
  and let `graph_based_slam` build against them, so the ROS package is the adapter and the core
  no longer reaches into it. `test_lidarslam_core_build.py`, which keeps the two builds in step,
  changes direction accordingly.
- **M1c, the product files belong to the Python package.** The wheel installs the product
  scripts and schemas from the ROS package `lidarslam/` (`product-runtime-files.txt`,
  `product-schema-files.txt`) and `scripts/`. Make the Python package the owner of that list,
  and the ROS package install from it.

Rename `lidarslam_core/` to `core/` in M1a, together with the ROS move, so paths change once.

### M2, Python package and command rename

- `core/python/lidarslam/` → `core/python/mapping_studio/`; the shim `core/python/lidarslam/`
  re-exports it (`sys.modules` aliasing for submodules, so `lidarslam.io.SensorLog is
  mapping_studio.io.SensorLog`).
- `pyproject.toml`: `name = "mapping-studio"`, scripts `mapping-studio` and `lidarslam-map`
  (same entry point), URLs to the new repository.
- A second, pure-Python `pyproject` for the `lidarslam` compatibility distribution, built and
  published by `wheels.yml` with the same version.
- `contracts/cli-v1.json` and `docs/cli-compatibility.md`: `mapping-studio` is the product
  command; `lidarslam-map` is a documented alias.
- The ROS 2 `lidarslam` package keeps installing `lidarslam-map` (the Docker images and the
  ROS path call it), and also installs `mapping-studio`.

### M3, branding and repository rename

1. README, docs, `mkdocs.yml` (`site_name`, `site_url`, `repo_url`), `CITATION.cff`, the browser
   app's title, social images: "Mapping Studio". The first README line says what it is
   ("LiDAR mapping to Autoware maps, without ROS 2") and that ROS 2 packages are included.
2. Rename the repository on GitHub. GitHub redirects git and web URLs; Pages does not, so the
   same PR updates every `github.io/lidar_slam` link, and the release notes give the new site.
3. Update the `lidarslam` project's Trusted Publisher to the new repository name before the
   next tag, or its publish job fails.
4. rosdistro: update the source and release repository URLs in the pending entries (the old
   URLs work through the redirect meanwhile).

### M4, release

One minor release (v0.14.0) carries M1-M3. Release notes lead with the new name, the install
line `pip install mapping-studio`, and the compatibility list above. Then:
`pip install lidarslam` → installs `mapping-studio`; `lidarslam-map --version` and
`mapping-studio --version` print the same version.

### Later (not part of this plan)

- What makes it a *Studio*: one front door. `mapping-studio` with no command already opens an
  interactive home (`docs/cli-compatibility.md`); the browser app, the map editor and the map
  review are the visual side. A separate plan decides whether they become one local app
  (`mapping-studio ui`).
- Renaming the ROS 2 packages, after v1.

## Checks per milestone

Every layout and rename PR must leave the outputs byte-identical. The references are the runs
recorded in `docs/roadmap/ros-free-core-2026-11.md`:

| Check | Command | Expected |
| --- | --- | --- |
| ROS 2 build and tests | `bash scripts/run_default_ci_checks.sh` (Humble and Jazzy in CI) | pass |
| ROS-free build | `.github/workflows/ros-free-core.yml` | pass, 49 backend unit tests |
| Wheels | `.github/workflows/wheels.yml` (cp310-cp313, x86_64/aarch64/macOS arm64) | build, install on clean runners, package tests pass |
| Core map bytes | `lidarslam-map run --engine core` on HILTI exp14 | the same 24 data files as M6 step 3 |
| ROS 2 runner bytes | `graph_slam_offline_runner` on MapsHD calibration-room 2 | the same 7 files |
| Determinism gates | `run_offline_determinism_check.sh`, `run_frontend_determinism_check.sh` | byte-identical N runs |
| Release gate | `run_release_readiness_checks.sh` | APE RMSE <= 0.10 m, Autoware map check |
| Compatibility (M2 on) | `lidarslam-map --version`, `python -m lidarslam inspect <log>`, `import lidarslam` in the package tests | same output as `mapping-studio` / `mapping_studio` |

## Open questions

- Shim lifetime: drop `import lidarslam`, `lidarslam-map` and the `lidarslam` PyPI shim at v1,
  or keep them through v1.x?
- A short command alias besides `mapping-studio`? Check for clashes before adding one.
- `core/` and `ros/` as directory names, or `src/` / `ros2/`?
