# mviewCRG — OpenCRG 3D Surface Viewer & Vehicle Simulator

[![C++17](https://img.shields.io/badge/C%2B%2B-17-blue.svg)](https://en.cppreference.com/w/cpp/17)
[![Qt 6](https://img.shields.io/badge/Qt-6-41CD52.svg)](https://www.qt.io/)
[![OpenGL 3.3 Core](https://img.shields.io/badge/OpenGL-3.3%20Core-5586A4.svg)](https://www.khronos.org/opengl/)
[![OpenCRG 2.0.1](https://img.shields.io/badge/ASAM%20OpenCRG-2.0.1-orange.svg)](https://www.asam.net/standards/detail/opencrg/)
[![Platform Linux x86_64](https://img.shields.io/badge/Platform-Linux%20x86__64-lightgrey.svg)](https://ubuntu.com/)
[![License Proprietary](https://img.shields.io/badge/License-Proprietary%20(No%20Commercial%20%2F%20Redist.%20%2F%20Patent)-red.svg)](LICENSE)

**mviewCRG** is an interactive 3D road-surface viewer, `$ROAD_CRG_MODS` debugger, and lightweight vehicle/contact-point simulator built on top of the **ASAM OpenCRG C-API (`libOpenCRG`)**, **Qt 6**, and **OpenGL 3.3 Core**.

It is designed for inspecting high-resolution `.crg` road scans, verifying coordinate offsets/rotations and `$ROAD_CRG_MODS` transforms, comparing two CRG files side by side, and testing wheel-to-road contact queries with live telemetry.

![mviewCRG Annotated Interface Layout](docs/images/ui-overview.png)

> *Note: The image above is an annotated layout schematic of `mviewCRG`'s panels, controls, and shortcuts with a real `libOpenCRG` evaluation of `crg-txt/handmade_curved_banked_sloped.crg` embedded in the viewport. You can replace `docs/images/ui-overview.png` with a live desktop capture at any time.*

---

## Contents

- [Features](#features)
- [Quick Start (Prebuilt Portable Bundle)](#quick-start-prebuilt-portable-bundle)
- [Building from Source](#building-from-source)
- [Command-Line Usage](#command-line-usage)
- [Opening & Comparing CRG Files](#opening--comparing-crg-files)
- [Surface Visualization Modes](#surface-visualization-modes)
- [Camera, Mouse & Keyboard Controls](#camera-mouse--keyboard-controls)
- [Spawning Objects & Vehicle Simulation](#spawning-objects--vehicle-simulation)
- [Live Telemetry & Domain Diagnostics](#live-telemetry--domain-diagnostics)
- [Troubleshooting](#troubleshooting)
- [Project Structure](#project-structure)
- [License & Notice](#license--notice)

---

## Features

- **Real OpenCRG C-API evaluation** — Reads ASCII and binary `.crg` files via `libOpenCRG` (v2.0.1), using origin-relative float32 GPU buffers for jitter-free rendering even at large world coordinates.
- **Active resolution diagnostics** — Displays native file step (`du × dv`), grid point count, 3D mesh step, and whether the viewport is rendering `1:1 Native` or downsampled geometry.
- **Adaptive LOD & local hi-res patches** — Switch between full-track adaptive meshes (`~360k` or `~800k` vertices) and zoomed local windows (`±25 m` or `±10 m` around the active object).
- **`$ROAD_CRG_MODS` inspection & reload modes** — Inspect raw modifier header text, reload between *File Mods Only*, *Raw (Ignore Mods)*, and *Force OpenCRG Defaults* without losing spawned objects.
- **Ghost & file comparison overlay** — Overlay the unmodified raw road or any second `.crg` file as a cyan/magenta wireframe and inspect `ΔStart`, `ΔφStart`, `ΔEnd`, `Max |ΔXY|`, `Max |ΔZ|`, and `RMS ΔZ`.
- **Four shader visualization modes** — *Elevation (Z)*, *Local Roughness (`Z - Zref`)*, *Asphalt + Markings*, and *Slope / Tilt*, plus adjustable Z exaggeration (`1.0x–30.0x`), wireframe, world grid, reference line/border arrows, and wheel contact markers.
- **Interactive object simulation** — Spawn a **Small Car** (4 wheel contacts), **Bike** (2 wheel contacts), or **Probe Ball** (1 contact); drive in *Auto-Cruise*, *Straight-Line*, or *Manual (WASD / Arrow keys)*.
- **World-pose spawn presets** — Quickly reproduce simulator start poses (e.g., `Bike @(0,0) -X`, `Bike @(+5,0) -X`, `Car @(0,0) -X`, `Bike @End (uMax)`, or custom `X / Y / heading°`).
- **Live telemetry & wheel-profile chart** — Real-time domain status (`IN CRG CORE`, `OUTSIDE U`, `OUTSIDE V`, `[REVERSED!]`), per-wheel validity flags, chassis heave/pitch/roll, and a rolling front/rear/chassis profile plot.

---

## Quick Start (Prebuilt Portable Bundle)

If you downloaded the portable Linux x86_64 bundle (`mviewCRG-ubuntu24-x86_64.tar.gz`):

```bash
tar -xzf mviewCRG-ubuntu24-x86_64.tar.gz
cd dist-ubuntu24
./mviewCRG
```

Open a specific `.crg` file directly on startup:

```bash
./mviewCRG /path/to/road.crg
```

> **Important:** Always run the launcher script `./mviewCRG` — do **not** run `./mviewCRG.bin` directly. The launcher isolates Qt6 plugin lookup via `qt.conf` / `QT_PLUGIN_PATH`, clears `LD_LIBRARY_PATH` so child processes are unaffected, and invokes the bundled `lib/ld-linux-x86-64.so.2` loader with the bundled `lib/` shared libraries (including glibc 2.43, Qt 6.10.2, and ICU 78).

See [Troubleshooting](#troubleshooting) if your Ubuntu 24.04 machine hits a Wayland or OpenGL driver mismatch.

---

## Building from Source

> **Important:** This repository ships **`mviewCRG` only** — it does **not** include `OpenCRG-v2.0.1`. Obtain ASAM OpenCRG v2.0.1 separately and point CMake to it using the flags below.

### 1. Prerequisites (Ubuntu / Debian)

```bash
sudo apt update
sudo apt install -y \
  build-essential cmake \
  qt6-base-dev qt6-base-dev-tools \
  libgl-dev libxkbcommon-dev
```

*(Optional for Wayland & SVG/image plugin support at runtime: `qt6-wayland`, `libqt6svg6`.)*

Obtain **ASAM OpenCRG v2.0.1** separately (e.g., clone or unpack it to `/path/to/OpenCRG-v2.0.1`).

### 2. CMake Flags Reference

| Flag | Default | Description |
| --- | --- | --- |
| `-DCMAKE_BUILD_TYPE=<type>` | `Release` | Build type: `Release`, `Debug`, `RelWithDebInfo`, or `MinSizeRel`. |
| `-DOPENCRG_ROOT=<path>` | *(empty)* | Path to your external `OpenCRG-v2.0.1` root directory. Automatically sets `OPENCRG_BASELIB_DIR` to `<path>/c-api/baselib`. |
| `-DOPENCRG_BASELIB_DIR=<path>` | `<OPENCRG_ROOT>/c-api/baselib` (or `../baselib`) | Path to `OpenCRG-v2.0.1/c-api/baselib` (must contain `CMakeLists.txt` and `inc/crgBaseLib.h`). |
| `-DOPENCRG_BASELIB_INC=<path>` | `<OPENCRG_BASELIB_DIR>/inc` | Directory containing `crgBaseLib.h` (required when using `-DOPENCRG_LIBRARY`). |
| `-DOPENCRG_LIBRARY=<file>` | *(empty)* | Optional path to a prebuilt `libOpenCRG.a` / `libOpenCRG.so` / `OpenCRG.lib`. Skips compiling `baselib`. |
| `-DMVIEWCRG_OUTPUT_DIR=<path>` | `<mviewCRG>/bin` | Output directory where the compiled `mviewCRG` binary is written. |
| `-DCMAKE_PREFIX_PATH=<path>` | *(system Qt6)* | Path to a custom Qt 6 installation (e.g. `~/Qt/6.x.x/gcc_64`). |

### 3. Option A — Build against an external `OpenCRG-v2.0.1` source tree

Compiles `libOpenCRG` automatically from `OpenCRG-v2.0.1/c-api/baselib` and links it into `mviewCRG`:

```bash
cmake -S . -B build \
  -DCMAKE_BUILD_TYPE=Release \
  -DOPENCRG_ROOT=/path/to/OpenCRG-v2.0.1

cmake --build build -j"$(nproc)"
./bin/mviewCRG
```

If you only copied `c-api/baselib` instead of the full `OpenCRG-v2.0.1` tree:

```bash
cmake -S . -B build \
  -DCMAKE_BUILD_TYPE=Release \
  -DOPENCRG_BASELIB_DIR=/path/to/baselib

cmake --build build -j"$(nproc)"
./bin/mviewCRG
```

### 4. Option B — Link against a prebuilt `libOpenCRG` library

If you already compiled `libOpenCRG.a` (or `libOpenCRG.so`), pass both the header directory and library path:

```bash
cmake -S . -B build \
  -DCMAKE_BUILD_TYPE=Release \
  -DOPENCRG_BASELIB_INC=/path/to/OpenCRG-v2.0.1/c-api/baselib/inc \
  -DOPENCRG_LIBRARY=/path/to/OpenCRG-v2.0.1/c-api/baselib/lib/libOpenCRG.a

cmake --build build -j"$(nproc)"
./bin/mviewCRG
```

### 5. Option C — Custom Qt 6 path or custom output directory

```bash
cmake -S . -B build \
  -DCMAKE_BUILD_TYPE=Release \
  -DOPENCRG_ROOT=/path/to/OpenCRG-v2.0.1 \
  -DCMAKE_PREFIX_PATH=/path/to/Qt/6.x.x/gcc_64 \
  -DMVIEWCRG_OUTPUT_DIR=./build/out

cmake --build build -j"$(nproc)"
./build/out/mviewCRG
```

### 6. Build error if OpenCRG flags are omitted

Because `OpenCRG-v2.0.1` is not bundled with `mviewCRG`, running `cmake -S . -B build` without specifying `-DOPENCRG_ROOT`, `-DOPENCRG_BASELIB_DIR`, or `-DOPENCRG_LIBRARY` + `-DOPENCRG_BASELIB_INC` will stop with a clear `FATAL_ERROR` showing the required flags.

---

## Command-Line Usage

```text
Usage: mviewCRG [options] crg_file
mviewCRG — OpenCRG 3D Surface Renderer & Vehicle Simulator

Options:
  -h, --help     Displays help on commandline options.
  --help-all     Displays help, including generic Qt options.
  -v, --version  Displays version information.

Arguments:
  crg_file       Optional path to a .crg file to load on startup.
```

If no `crg_file` is passed, `mviewCRG` searches common relative locations for `crg-txt/handmade_curved_banked_sloped.crg` and opens it automatically with a spawned car.

---

## Opening & Comparing CRG Files

You can load a `.crg` file in four ways:
1. Click **Open CRG File...** in the left panel, toolbar, or **File → Open CRG File...** (`Ctrl+O`).
2. **Drag and drop** any `.crg` file directly onto the window.
3. Choose from **File → Open Sample CRG** (auto-discovers `crg-txt/`, `crg-bin/`, and `data/Delivery_03-12-2026/` when present).
4. Pass the path as a command-line argument.

### `$ROAD_CRG_MODS` & Ghost/Compare Overlay

![$ROAD_CRG_MODS Reload Modes and Ghost/Compare Overlay Workflow](docs/images/mods-compare-workflow.png)

| Mods Mode | Behavior |
| --- | --- |
| **File `$ROAD_CRG_MODS` Only** *(default)* | Calls `crgDataSetModifiersApply` only when a `$ROAD_CRG_MODS` section exists in the file header. |
| **Raw (Ignore `$ROAD_CRG_MODS`)** | Loads raw, unmodified road coordinates without applying modifiers. |
| **Force OpenCRG Defaults** | Always calls `crgDataSetModifiersApply`, matching the behavior of the upstream `crgSimple` demo. |

To compare geometry:
- Check **Show Unmodified (Raw) Ghost** to overlay the raw version of the active file.
- Click **Compare CRG File...** to overlay any second `.crg` file in the primary scene's origin frame.
- Toggle **Display Ghost/Compare Overlay** on/off or click **Clear** to remove it.
- Read the live diff summary in the panel: `Other Start/End`, `ΔStart dist`, `ΔφStart`, `ΔEnd dist`, `Same-(u,v) Max |ΔXY|`, `Max |ΔZ|`, and `RMS ΔZ`.

---

## Surface Visualization Modes

![mviewCRG Surface Visualization Modes on handmade_curved_banked_sloped.crg](docs/images/color-modes.png)

| Color Mode | Description |
| --- | --- |
| **Elevation (Z)** | Turbo-inspired colormap mapped over the road's world Z span. Best for overall slope, camber, and hills. |
| **Local Roughness (`Z - Zref`)** | Blue–neutral–red diverging colormap removing the reference-line elevation trend to expose potholes, bumps, and cobbles. |
| **Asphalt + Markings** | Dark shaded asphalt modulated by local roughness, with white road-edge stripes and a dashed yellow centerline at `v = 0`. |
| **Slope / Tilt** | Turbo colormap of surface tilt `(1 - N.z) × 12`. Highlights banking transitions, curbs, and steep local gradients. |

Additional rendering toggles in **Surface Visualization**:
- **Z Scale (`1.0x–30.0x`)** — Vertical exaggeration for inspecting subtle millimeter-level unevenness.
- **Wireframe Overlay** — Renders triangle edges over the surface.
- **World Grid & `(0,0,0)` Triad** — Displays the reference grid and RGB world origin axes (`X` red, `Y` green, `Z` blue).
- **Ref Line, Borders & Arrows** — Shows the centerline (`v = 0`), road borders, and heading arrows.
- **Wheel Contact Markers** — Draws contact spheres under each simulated wheel.

### Mesh Resolution / Scope

For large scanned tracks (hundreds of MB), select the appropriate mesh budget in **Mesh Resolution / Scope**:
- **Full Track (Adaptive ~360k verts)** *(default)*
- **Full Track High (~800k verts)**
- **Local Hi-Res (`±25 m` around active)**
- **Local Ultra (`±10 m` around active)**

Use **Recenter Local Hi-Res Window** after moving the vehicle to rebuild the high-resolution patch at the new `u` position.

---

## Camera, Mouse & Keyboard Controls

![Camera Modes and CRG Coordinate Diagnostics](docs/images/camera-and-coords.png)

### Mouse Controls

| Input | Action |
| --- | --- |
| **Left-Drag** | Orbit camera around target *(switches to Orbit from Chase/Wheel Side)* |
| **Right-Drag** / **Middle-Drag** / **Shift + Left-Drag** | Pan camera target |
| **Scroll Wheel** | Zoom in / out (`0.6 m` to `6000 m`) |
| **Hover** | Live `(u, v)` and world `(X, Y, Z)` readout in the status bar |
| **Left-Click** | Pick road surface coordinates — or spawn the selected object when **Click Road to Spawn** is toggled on |

### Keyboard Shortcuts

| Key | Action |
| --- | --- |
| `1` | **Orbit** camera |
| `2` | **Chase** camera (follows behind active object) |
| `3` | **Wheel Side** camera (close-up contact & suspension view) |
| `4` | **Top-Down** camera (overhead path & comparison view) |
| `F` | Fit entire road in view |
| `O` | Focus world origin `(0, 0, 0)` |
| `G` | Focus active object |
| `P` | Pause / Resume simulation |
| `R` | Reset all objects to their spawn poses |
| `W` / `↑` | Throttle / forward *(Manual mode)* |
| `S` / `↓` | Reverse *(Manual mode)* |
| `A` / `←` | Steer left *(Manual mode)* |
| `D` / `→` | Steer right *(Manual mode)* |
| `Space` | Brake *(Manual mode)* |

---

## Spawning Objects & Vehicle Simulation

In the **Objects & Simulation** panel (right dock):

1. **Quick spawn along the road:** Click **+ Small Car** (4 wheels, default `6.0 m/s`), **+ Bike** (2 wheels, default `7.0 m/s`), or **+ Ball** (1 contact, default `5.0 m/s`).
2. **Click-to-spawn:** Toggle **Click Road to Spawn**, pick an object type, and click anywhere on the rendered road mesh.
3. **World Pose Spawn (VI-Motorcycle Straight-Line Repro):** Spawn directly at world coordinates and heading angle in *Straight-Line* mode:
   - **Bike @(0,0) -X** — World `(0, 0)`, heading `180°`
   - **Bike @(+5,0) -X** — World `(5, 0)`, heading `180°`
   - **Car @(0,0) -X** — World `(0, 0)`, heading `180°`
   - **Bike @End (uMax)** — Near `uMax` to inspect end-of-road extrapolation behavior
   - **Custom** — Arbitrary `X`, `Y`, and heading (`-180°` to `+180°`)

### Drive Modes & Sliders

| Control | Description |
| --- | --- |
| **Auto-Cruise** | Follows the road centerline / configured lane offset `v` automatically. Loops back to start when **Loop to Start at Road End** is checked. |
| **Straight-Line** | Holds its initial world heading regardless of road curvature (useful for straight-line analyzer debugging). |
| **Manual (WASD)** | Interactive driving using `WASD` or Arrow keys and `Space` to brake. |
| **Cruise Speed** | `0.0 – 25.0 m/s` target speed. |
| **Lane Offset (`v`)** | Lateral offset scaled across `[vMin, vMax]`. |
| **Object Scale** | `0.5x – 2.5x` visual and wheelbase scale. |
| **Sim Rate** | `0.1x – 2.0x` simulation time multiplier. |

---

## Live Telemetry & Domain Diagnostics

![Live Telemetry Wheel Profile on belgian_block.crg](docs/images/telemetry-profile.png)

*Example wheel/chassis elevation profile evaluated directly from `crg-bin/belgian_block.crg` (`u ∈ [730, 740] m`, wheelbase `1.6 m`) in the style of `mviewCRG`'s built-in telemetry plot.*

The **Live Telemetry & Domain Diagnostics** panel updates in real time for the selected object:

- **CRG Domain status:**
  - `IN CRG CORE` — Object center is inside `[uMin, uMax] × [vMin, vMax]`.
  - `OUTSIDE U (u < uMin: EXTRAPOLATED!)` / `OUTSIDE U (u > uMax: EXTRAPOLATED!)` — Past longitudinal ends.
  - `OUTSIDE V (v out of width!)` — Past lateral road borders.
- **Heading delta:** Shows vehicle yaw, road `φ`, and `Δφ`. Flags **`[REVERSED!]`** when `|Δφ| > 120°`.
- **Per-wheel ground Z:** Lists `FL/FR/RL/RR` (car) or `Front/Rear` (bike) with `!` / `[OUT]` markers when an individual wheel falls outside the CRG core domain.
- **Live rolling plot:** Traces **Front Z** (cyan), **Rear Z** (orange), and **Chassis** (green) with automatic vertical scaling and `span XX.X mm` readout.

---

## Troubleshooting

### Ubuntu 24.04 portable bundle: display or OpenGL errors

- **Wayland issues or blank window:** Force X11 / XWayland:
  ```bash
  QT_QPA_PLATFORM=xcb ./mviewCRG
  ```
- **GPU driver / Mesa mismatch with bundled glibc/libstdc++:** Fall back to software OpenGL:
  ```bash
  LIBGL_ALWAYS_SOFTWARE=1 QT_QPA_PLATFORM=xcb ./mviewCRG
  ```
- **Qt plugin error (`could not find the Qt platform plugin`):** Ensure you run `./mviewCRG` (not `./mviewCRG.bin`) and that `plugins/` and `qt.conf` sit in the same folder as the launcher.
- **Best long-term option for Ubuntu 24.04:** Compile natively inside an Ubuntu 24.04 machine or `ubuntu:24.04` Docker container (targeting glibc 2.39 and Qt 6.4.2).

### No display / headless test

To verify the binary and plugins load without a display server:

```bash
QT_QPA_PLATFORM=offscreen ./mviewCRG --version
```

---

## Project Structure

```text
mviewCRG/
├── CMakeLists.txt             # Standalone CMake (external OpenCRG flags)
├── LICENSE                    # Proprietary restricted license (All Rights Reserved)
├── NOTICE                     # Copyright & external dependency notices
├── README.md                  # This guide
├── docs/
│   └── images/
│       ├── ui-overview.png
│       ├── color-modes.png
│       ├── camera-and-coords.png
│       ├── mods-compare-workflow.png
│       └── telemetry-profile.png
├── src/
│   ├── main.cpp               # App entry point, Fusion dark palette, CLI parser
│   ├── MainWindow.{h,cpp}     # Docks, menus, toolbar, mods/compare UI, telemetry
│   ├── CrRendererWidget.{h,cpp} # OpenGL 3.3 Core renderer, shaders, camera, raycasting
│   ├── CrgRoadModel.{h,cpp}   # libOpenCRG wrapper, mesh builder, ghost/compare overlay
│   ├── Simulation.{h,cpp}     # Car/Bike/Ball contact-point kinematics & telemetry
│   ├── MeshPrimitives.h       # Procedural 3D car, bike, ball, and marker meshes
│   └── TelemetryChartWidget.{h,cpp} # Live rolling Front/Rear/Chassis Z plot
└── bin/                       # Local build output (created by CMake)
```

*(Sample `.crg` files such as `handmade_curved_banked_sloped.crg` and `belgian_block.crg` come from the separate ASAM `OpenCRG-v2.0.1` distribution in `crg-txt/` and `crg-bin/`.)*

---

## License & Notice

**Copyright (c) 2026 `Aman Ranjan <er.amanranjan@gmail.com>`. All Rights Reserved.**

`mviewCRG` is released under a **proprietary, source-available, restricted license** ([LICENSE](LICENSE)):

- **Permitted:** Private, internal, non-commercial viewing, compilation, and evaluation/study only.
- **Strictly prohibited without prior written permission:**
  - **Commercial use** (production, business, consulting, SaaS, or revenue-generating use)
  - **Redistribution** (sharing, mirroring, sublicensing, selling, or publishing source or binaries, modified or unmodified)
  - **Derivative distribution / relicensing**
  - **Patent use or claims** (no patent license is granted; using the code, algorithms, or outputs for patent filings, prosecution, or infringement assertions is prohibited)

See [LICENSE](LICENSE) for full terms and [NOTICE](NOTICE) for external third-party dependency notices (**ASAM OpenCRG v2.0.1** under Apache License 2.0 and **Qt 6** under LGPL v3 / GPL v3 / Commercial — neither is bundled in the `mviewCRG` source repository).


