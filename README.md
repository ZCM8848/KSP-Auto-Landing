# KSP-Auto-Landing

Extensible multi-booster kRPC rocket recovery framework for Kerbal Space Program (`ksp-auto-landing`, package `recovery`). Requires Python **>= 3.12** and kRPC **>= 0.9.0**, and uses a `src/` layout.

## Architecture

```mermaid
flowchart TB
    subgraph SCRIPTS["scripts/ — Live Entrypoints & Diagnostics"]
        S_VTVL["vtvl_grasshopper.py"]
        S_DIAG["test_action_groups.py"]
    end

    subgraph MISSIONS["src/recovery/missions/ — Thin State Machines (Zero kRPC)"]
        M_HOP["grasshopper.py — GrasshopperMission"]
        M_SIZE["hop_sizing.py — Ascent / MECO Sizing"]
    end

    subgraph GUIDANCE["src/recovery/guidance/ — Pure Functional GNC Library"]
        G_CORE["constraints.py + plan.py — Shared Contracts"]
        G_MODES["modes/ — base / landing (VerticalLandingMode)"]
        G_CTL["control/ — tracking / terminal / estimation / propulsion / ignition / tuning"]
        G_PLAN["planning/ — OpenSCvx pdg / service / replan / tofnet (+ assets/)"]
        G_DYN["dynamics/ — _numba / aerodynamics / ballistics / schedule / predictor"]
    end

    subgraph DATA["src/recovery/ — Data & Utilities"]
        D_TARGETS["data/targets.py — STOCK / JNSQ LandingSite"]
        D_CLOCK["clock.py — FramePacer / perf.py"]
    end

    subgraph BOUNDARY["Pure-Data Boundary"]
        B_TYPES["types.py — FlightState / Vector3 / Quaternion"]
        B_SPECS["specs.py — BodySpec / DragSpec"]
    end

    subgraph KSP_LAYER["src/recovery/ksp/ — Only Layer Importing krpc"]
        K_MGR["manager.py + connection.py"]
        K_TEL["vessel.py + telemetry.py + inspection.py"]
        K_CTL["control.py + reference_frames.py"]
        K_DBG["sampling.py + debug.py (AsyncDebugDrawer)"]
    end

    KSP_EXT["KSP + kRPC Server"]

    SCRIPTS --> MISSIONS
    SCRIPTS --> D_TARGETS
    SCRIPTS --> D_CLOCK
    SCRIPTS -->|"VesselControls / AsyncDebugDrawer"| KSP_LAYER
    MISSIONS --> G_MODES
    MISSIONS --> G_CTL
    MISSIONS --> G_PLAN
    MISSIONS --> G_DYN
    MISSIONS --> G_CORE
    G_MODES --> G_CTL
    G_MODES --> G_PLAN
    G_MODES --> G_DYN
    G_MODES --> G_CORE
    G_CTL --> G_PLAN
    G_CTL --> G_DYN
    G_CTL --> G_CORE
    G_PLAN --> G_CORE
    G_CORE --> G_DYN
    BOUNDARY --> GUIDANCE
    KSP_LAYER -->|"FlightState / BodySpec / DragSpec"| BOUNDARY
    KSP_EXT <-->|"kRPC streams & commands"| KSP_LAYER
```

## Installation

```bash
pip install -e .
```

Optional extras:

```bash
pip install -e ".[scvx]"    # OpenSCvx PDG planner backend (openscvx)
pip install -e ".[tofnet]"  # ONNX Runtime backend for TOF-Net
pip install -e ".[dev]"     # pytest, ruff, mypy
```

## Development & Testing

```bash
python -m pytest          # unit tests (no KSP required; live tests skipped)
python -m pytest -m live  # live integration tests (requires KSP + kRPC server)
ruff check .              # lint
mypy                      # strict type checking (src/ and tests/)
```

## References

- [G-FOLD-Python](https://github.com/jonnyhyman/G-FOLD-Python)
- [G-FOLD](https://github.com/Wrg1t/G-FOLD)
- [GFOLD_KSP](https://github.com/xdedss/GFOLD_KSP)
- [Lossless Convexification of Nonconvex Control Bound and Pointing Constraints of the Soft Landing Optimal Control Problem](http://www.larsblackmore.com/iee_tcst13.pdf)
- [ksp_simple_landing_mission](https://github.com/laishere/ksp_simple_landing_mission)

## Links

- [GFOLD-solver](https://github.com/ZCM8848/GFOLD-solver)

## License

Licensed under the GNU General Public License v3.0 — see [LICENSE](LICENSE).
