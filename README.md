# Brickflow — Robo.Innovate 2026

Industrial brick inspection, sorting and factory automation.

Our flagship deliverable is **Task 3: Brickflow**, a factory simulation developed from a Python/SimPy model into a full-cart interactive factory and a native Unreal Engine production film.

[![Brickflow native Unreal cinematic — delivered film contact sheet](task3/task3_checkpoint/unreal_evidence/unreal_continuous/delivery/quality-frames/contact-sheet.jpg)](https://github.com/Programmercloud-cmd/robo.innovate26/releases/tag/simulation-handoff-20261027)

**[Watch the finished factory film (1080p)](https://github.com/Programmercloud-cmd/robo.innovate26/releases/download/simulation-handoff-20261027/brickflow-continuous-1080p.mp4)** · [All release assets — video, 4K master and Linux build](https://github.com/Programmercloud-cmd/robo.innovate26/releases/tag/simulation-handoff-20261027) · [Explore Task 3](task3/README.md)

## Start here: the factory

| Explore | Where |
| --- | --- |
| Original Python factory simulation | [Python/SimPy model and reproduction instructions](task3/docs/task3_revision14_handoff.md) |
| Latest adapted factory view | [Greenfield 37 layout and recorded replay](task3/docs/greenfield37_layout_handoff.md) |
| Alternate operational model | [Jacob's operational simulation](task3/task3_checkpoint/operational_jacob1/README.txt) |
| Unreal Engine project | [Native C++ simulation, rendering and build guide](task3/unreal/README.md) |
| Output video | [Continuous cinematic workflow](task3/docs/unreal_continuous_film.md) |

To open the recorded Greenfield 37 interactive factory, use Python 3.10+:

```bash
cd task3
python3 scripts/open_cart37_checkpoint.py
```

Open the resulting HTML in a WebGL-enabled browser. The frozen replay does not need Unreal, Isaac Sim or a remote GPU.

![Adapted Greenfield 37 browser model overview](task3/task3_checkpoint/greenfield_37/evidence/brickflow37-final-overview.png)

## Task 2 — live Franka digital twin

The physical LEGO sorting workcell mirrors measured robot state in Isaac Sim and uses an external camera to update brick occupancy and color at the designated source and conveyor positions.

![Recorded live Task 2 digital twin and external camera display](task2/digital_twin/perception/viewer_live.png)

[Task 2 overview, screenshots and setup](task2/README.md) · [Saved USD workcell](task2/digital_twin/isaac/model/fr3_registered_workcell.usdc) · [Perception pipeline](task2/digital_twin/perception/README.md)

## Repository structure

| Project | Description |
| --- | --- |
| [`task3/`](task3/README.md) | Flagship industrial factory: Python models, full-cart WebGL, Unreal project, cinematic, tests and evidence |
| [`task1/`](task1/README.md) | Industrial brick inspection: live YOLO segmentation, tracking and color-based good/bad classification |
| [`task2/`](task2/README.md) | Primary Franka LEGO sorting and live Isaac digital twin, external camera perception, conveyor handling and historical simulation work |
| [`docs/`](docs/repository-map.md) | Branch provenance, repository organization and integration status |

Run project commands from the corresponding subdirectory; original handoff instructions refer to that project root. The original branches and release assets remain available.

## What the project demonstrates

The industrial factory simulations model material flow from unloading to inspection, rejection, shade blending, layer formation, storage and dispatch. The original Python model, the later JavaScript event engine and the Unreal C++ engine are related but distinct versions. The delivered Unreal film is based on the pinned revision 30, while the adapted Greenfield 37 replay is a later factory layout.

Task 2 contains the archived live robot and camera synchronized Isaac workcell, including fixed-slot brick detection and a saved USD snapshot. The Task 3 industrial factory remains a separate simulation with synthetic inputs and kinematic assumptions; its throughput is modeled, not measured industrial performance.

See the [consolidation map](docs/repository-map.md) and [Task 3 guide](task3/README.md) for the exact source snapshots and limitations.
