# KSP-Auto-Landing

Extensible multi-booster kRPC rocket recovery framework for Kerbal Space Program (`ksp-auto-landing`, package `recovery`). Requires Python **>= 3.12** and uses a `src/` layout.

## Architecture

- `src/recovery/ksp/` — kRPC gateway layer and the only module importing `krpc`: `ConnectionManager`, `VesselHandle`, `VesselControls`, telemetry streaming, reference frames, environment/aero sampling (`sampling.py`), and debug drawing.
- `src/recovery/guidance/` — KSP-free guidance and trajectory prediction library:
  - `ControlledPredictor` (Numba RK4 integrator) and `LiftDragModel` / `LiftTableModel` aerodynamic models
  - `TofPredictor` ONNX time-of-flight inference (`tofnet.py`)
  - Immutable `Plan` and `PlanExecutor`, cubic `PolynomialTerminalGuidance`, and predictor-in-the-loop `TerminalCorrector`
  - Unified TWR-normalized OpenSCvx 3-DOF PDG (`pdg.py`: `PdgSolver`, `PdgPlanner`, `PdgPlannerProtocol`)
  - Asynchronous 3-DOF and 6-DOF OpenSCvx descent planner (`scvx.py`: `ScvxSolveService`, `ScvxPlanner`)
  - Adaptive VTVL Grasshopper hop stack (`grasshopper.py`, `vtvl_controllers.py`, `mission_params.py`)
- `src/recovery/data/targets.py` — frozen `LandingSite` coordinates for STOCK and JNSQ.
- `scripts/` — live KSP demo and diagnostic entrypoints:
  - `vtvl_grasshopper.py`
  - `zem_boosterback.py`
  - `zem_aero_to_landing.py`
  - `aero_to_landing.py`
  - `aero.py`
  - `test_action_groups.py`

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

## Demo

- [Fixed-point landing terminal guidance of rockets based on GFOLD algorithm](https://www.bilibili.com/video/BV1M6gNe7ECU)
- [Demonstration of the whole process of the return-fixed-point landing algorithm of the New Glenn-like rocket](https://www.bilibili.com/video/BV1oXYDeLE3L/)
- [Use K.A.L. and chopsticks to catch a rocket](https://www.bilibili.com/video/BV1FKfSYFEAo/)

## License

Licensed under the GNU General Public License v3.0 — see [LICENSE](LICENSE).
