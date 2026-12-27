# Task 2 — live Franka LEGO digital twin and sorting

A Franka FR3 transfers LEGO bricks from the sorting table to a conveyor. The digital twin mirrors the arm and shows which brick colors the camera sees at each designated position.

**Start here.** [View the workcell](digital_twin/isaac/model/fr3_registered_workcell.usdc) for a static 3D view, or [inspect the camera pipeline](digital_twin/perception/README.md) to see how the display updates. For robot setup, start with the [annotated workcell](resources/factory_layout.jpg) and [setup guide](teaching/factory_cycle/SETUPS.md).

![Actual recorded live digital twin, external camera and brick color display](digital_twin/perception/viewer_live.png)

*Recorded live WebGL monitor on October 27: measured robot state and camera-driven brick display, including retained/uncertain observations. This is a monitor of the Isaac-backed twin, not an RTX render.*

## What it does

- Mirrors measured Franka FR3 joints and available hand measurements into Isaac PhysX through a **read-only** telemetry bridge.
- Registers a fixed external Logitech C920 camera to a known layout: 144 source brick slots and 24 designated conveyor slots.
- Displays detected brick presence and color. Confirmed colors persist through ambiguous or occluded observations; the display distinguishes retained, empty, and unknown states. Manual additions, color changes and removals can update the display after positive evidence.
- Provides slim factory and wide board gripper/scene variants through a browser monitor.
- Preserves separately taught robot motion, tabletop and conveyor transfer work, and whole-layer/contact experiments.

```mermaid
flowchart TD
    R["Physical FR3"] --> B["Read-only state bridge"]
    B --> I["Isaac PhysX articulation"]
    C["External C920 camera"] --> P["Registered slot detection"]
    P --> D["Confirmed display state"]
    I --> V["WebGL twin monitor"]
    D --> V
```

The observation/display pipeline has no execution-inventory authority. The scene uses estimated table registration (about 10 mm uncertainty); full 3D object tracking, calibrated contact dynamics, and unrestricted scene reconstruction are not claimed.

## Open or inspect the twin

| Resource | Location |
| --- | --- |
| Saved recorded-state USD | [fr3_registered_workcell.usdc](digital_twin/isaac/model/fr3_registered_workcell.usdc) |
| Isaac twin and original runtime instructions | [digital_twin/isaac/README.md](digital_twin/isaac/README.md) |
| Live camera display and persistent state | [digital_twin/perception/README.md](digital_twin/perception/README.md) |
| External camera, conveyor slot registration and tests | [teaching/external_layout/README.md](teaching/external_layout/README.md) |
| Read-only robot telemetry | [digital_twin/bridge/README.md](digital_twin/bridge/README.md) |
| Scene and gripper variants | [digital_twin/isaac/environments/README.md](digital_twin/isaac/environments/README.md) |
| Taught poses and conveyor handling | [Teaching guide](teaching/README.md) · [Tabletop, stopped and moving conveyor setups](teaching/factory_cycle/SETUPS.md) |
| Layer stacking | [Whole-layer placement guide](teaching/layer_stacking/README.md) |

The committed 26 MB USD preserves a recorded robot pose, table, tape, board and modified fingers. The saved model inspection explicitly records **no LEGO geometry** in that static snapshot: the colorful bricks in the live screenshots are added by the perception/display path. Opening the USD alone does not recreate the live feed. See [saved model inspection](digital_twin/isaac/evidence/saved_model_inspection.json).

Run project commands from `task2/`. The original live launchers require the configured Isaac 5.1 environment, corresponding FR3 assets, the original workstation and VM setup, camera and appropriate hardware access; those runtime services are not bundled. The archived addresses and machine paths describe the original deployment, not confirmed current availability. Use the source guides and review the setup before operating hardware.

## Check a transfer path offline

From `task2/` in the configured planning environment, the following command checks a single conveyor transfer without connecting to the robot.

```bash
./run_rows_conveyor.sh --validate-only --execute-task 5_0
```

The [teaching guide](teaching/README.md) explains how the source grid maps to columns of four bricks. The [setup guide](teaching/factory_cycle/SETUPS.md) describes the placement offsets for each physical setup.

## Recorded screenshots and verification

![Registered measured-state robot and workcell](digital_twin/isaac/evidence/live_registered_monitor.png)

*Registered robot and workcell before the live brick overlay.*

![Wide-gripper board variant showing retained camera display](digital_twin/isaac/environments/evidence/wide_stl_selector.png)

*Wide-gripper/board variant with retained camera colors, including conveyor bricks; this recorded view explicitly indicates stale camera and hand telemetry. It does not show a live hardware session.*

Evidence includes [live camera-to-Isaac visibility](digital_twin/perception/live_display_verification.json), [display memory](digital_twin/perception/display_memory_verification.json), [live transport](digital_twin/perception/live_transport_verification.json) and [recorded scene verification](digital_twin/isaac/evidence/saved_model_inspection.json). The live camera visibility record reports 36 displayed bricks, five observed color categories and about 0.46 s source-to-display age; it does not independently confirm every physical color label. Some detailed camera recordings and runtime logs referenced by the historical guides were excluded from Git. All screenshots above are original saved evidence from the source branch.
