# AGENTS.md

KSP booster-recovery framework (`ksp-auto-landing`). Python **>= 3.12**, `src/` layout, package name `recovery`.

## Commands

```powershell
pip install -e .              # editable install (one-time setup; makes `recovery` importable everywhere)
pip install -e ".[scvx]"      # optional OpenSCvx PDG / SCvx planner backend (openscvx)
python -m pytest              # unit tests — no KSP needed (fake kRPC client)
python -m pytest -m live      # live integration — needs KSP + kRPC server running
ruff check .                  # lint
mypy                         # typecheck (strict)
mkdocs build                 # build the docs site (site/)
mkdocs serve                 # live-reload docs server (http://127.0.0.1:8000)
```

- Install the package editable (`pip install -e .`) so `recovery` is importable everywhere; `scripts/` run against the installed package. pytest additionally uses `pythonpath = ["src"]` from pyproject, so tests also work without installing.
- `python -m pytest` **skips** `live`-marked tests automatically (see `tests/conftest.py`); only `-m live` runs them.
- Live tests target vessel `$env:KSP_VESSEL` (default `"Booster 1"`).
- Docs reference a miniforge env `KRPC` (`D:\miniforge3\envs\KRPC\python.exe`); `.vscode/settings.json` also assumes conda. The kRPC client and server are **0.7**: `Client.add_stream()` starts streams server-side, so there is no `Stream.start()`.

## Architecture

- `src/recovery/ksp/` is the **only** place that imports `krpc`. All KSP I/O goes through this layer (`ConnectionManager`, `VesselHandle`, `VesselControls`) plus `ksp/sampling.py` — the sole producer of the pure-data specs that guidance consumes. Guidance/data must stay KSP-free.
- `src/recovery/types.py` — shared value types (`FlightState`, `Vector3`, `Quaternion`, `Situation`). `src/recovery/specs.py` — pure-data sampling specs (`BodySpec`, `DragSpec`).
- `src/recovery/guidance/` — trajectory predictor (`ControlledPredictor`, numba RK4; the sole integrator — ballistic = coast segment), Numba ballistic helpers (`ballistics.py`), aero models (`LiftDragModel` linearised / drag-only, `LiftTableModel` nonlinear tables), TOF-Net (`TofPredictor`, `features_of`), immutable `Plan` + `PlanExecutor`, cubic `PolynomialTerminalGuidance`, predictor-in-the-loop `TerminalCorrector`, unified TWR-normalized OpenSCvx 3-DOF PDG (`pdg.py`: `PdgSolver`, `PdgPlanner`, `PdgPlannerProtocol`), modular VTVL hop stack (`vtvl_controllers.py`, `mission_params.py`, `grasshopper.py`), and the asynchronous OpenSCvx descent planner (`scvx.py`: 3-DOF and 6-DOF quaternion+torque builders, `ScvxSolveService` for multiple boosters, `ScvxPlanner` single-vessel wrapper; lazy `openscvx` import). Pure — imports only `types`/`specs`, never `ksp`.
- Attitude control is done via the kRPC server-side `AutoPilot` through `VesselControls.apply(target_direction=..., up=..., roll_angle=...)`; there is no client-side attitude controller. Raw stick inputs (`roll`/`yaw`/`pitch` on `VesselControls.apply`) remain available for external control loops but are not used by the demo scripts.
- `src/recovery/data/targets.py` — frozen `LandingSite` coordinates (STOCK and JNSQ).
- `main.py` and `scripts/*.py` are live demo/diagnostic entrypoints, not library code.

## Framework gotchas

- Lifecycle order matters: `add_booster()` → `register_target()` → `start()`. `register_target` after `start()` raises; frame `"target"` requires it.
- `snapshot()` returns `None` until the telemetry thread produces its first frame — poll for readiness before driving a control loop.
- Snapshots are frozen `FlightState` objects (thread-safe reads). Control loop reads snapshots; only throttle/attitude setters do RPCs.
- Building a predictor: `b.sample_predictor_specs(mass=float(b.raw.mass))` → `(BodySpec, DragSpec)` (the body part is the cached `b.body_spec`, one-time ~25 ms RPC) → `ControlledPredictor.from_body_spec()` + `LiftDragModel.from_drag_spec(spec, mass_ref=mass)` (pure, `cd0_area = mass/β`). `predict()` after that is pure local and safe at control-loop rates. Ballistic/boosterback uses a coast `VirtualControl` + drag-only `LiftDragModel`; aero/landing uses `sample_lift_table` → `LiftTableModel`.
- The `"target"` reference-frame axis convention is inherited verbatim from the legacy implementation (`reference_frames.py` says "do not reinterpret these axes"). Don't "fix" it.
- `abort_all()`/`close()` must run **inside** the `with` block; `abort_all()` returns the ids of boosters it could not abort (connection died mid-flight) and silently skips already-closed ones.

## Lint / type config quirks

- Third-party libs without type stubs (`numba`, `onnxruntime`, `scipy`) use `ignore_missing_imports` in mypy; all first-party `src/` code (including the `_numba` kernels) typechecks under strict mypy.

## Key docs

- `docs/ksp-gateway-api.md` — authoritative API reference for the KSP layer (English narrative + auto-generated reference from source docstrings via mkdocstrings): lifecycle, coordinate frames, thread model, debug drawing, guidance usage. Read it before changing `src/recovery/ksp/`. The docstrings in `src/` are the single source of truth for API details.
- `docs/krpc/` — vendored kRPC reference material.

## Conventions

- Tests use `tests/fakes.py` (a `FakeClient`) injected via `monkeypatch.setattr("recovery.ksp.connection.krpc.connect", ...)`. Follow this for new connection-level tests.
- Commit messages are short and terse (see `git log`).
