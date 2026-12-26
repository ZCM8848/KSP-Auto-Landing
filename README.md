# KSP-Auto-Landing

Extensible multi-booster kRPC rocket recovery framework for Kerbal Space Program (`ksp-auto-landing`, package `recovery`). Requires Python **>= 3.12** and uses a `src/` layout.

## Architecture

```mermaid
flowchart TB
    subgraph SCRIPTS["scripts/ — Live Entrypoints & Diagnostics"]
        S_VTVL["vtvl_grasshopper.py"]
        S_ZEM["zem_boosterback.py / zem_aero_to_landing.py"]
        S_AERO["aero.py / aero_to_landing.py"]
        S_DIAG["test_action_groups.py"]
    end

    subgraph DATA["src/recovery/ — Data & Utilities"]
        D_TARGETS["data/targets.py — STOCK / JNSQ LandingSite"]
        D_CLOCK["clock.py — FramePacer / perf.py"]
    end

    subgraph GUIDANCE["src/recovery/guidance/ — KSP-Free Guidance & Prediction"]
        subgraph G_PRED["Prediction & Estimation"]
            GP_CTRL["controlled.py + control.py + _numba.py"]
            GP_AERO["aerodynamics.py — LiftDrag / LiftTable"]
            GP_TOF["tofnet.py + assets/tofnet.onnx"]
        end

        subgraph G_OPT["Optimal Guidance & Mission Control"]
            GO_PDG["pdg.py — OpenSCvx 3-DOF PDG"]
            GO_SCVX["scvx.py — Async 3-DOF/6-DOF ScvxSolveService"]
            GO_HOP["grasshopper.py + vtvl_controllers.py + mission_params.py"]
        end

        subgraph G_EXEC["Plan Execution, Constraints & Terminal"]
            GE_PLAN["plan.py + tracking.py"]
            GE_CONST["constraints.py — FlightEnvelope / CommandGuard"]
            GE_TERM["terminal.py + correction.py"]
        end
    end

    subgraph BOUNDARY["Pure-Data Boundary"]
        B_TYPES["types.py — FlightState / Vector3 / Quaternion"]
        B_SPECS["specs.py — BodySpec / DragSpec"]
    end

    subgraph KSP_LAYER["src/recovery/ksp/ — Only Layer Importing krpc"]
        K_MGR["manager.py + connection.py"]
        K_TEL["vessel.py + telemetry.py"]
        K_CTL["control.py + reference_frames.py"]
        K_DBG["sampling.py + debug.py"]
    end

    KSP_EXT["KSP + kRPC Server"]

    SCRIPTS --> D_TARGETS
    SCRIPTS --> D_CLOCK
    GUIDANCE -->|"Plan / GuidanceCommand"| SCRIPTS
    SCRIPTS -->|"VesselControls / DebugProxy"| KSP_LAYER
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
pip install -e ".[scvx]"    # OpenSCvx PDG / SCvx planner backend (openscvx)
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
