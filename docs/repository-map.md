# Repository map

Each task has one starting point on `main`. Run commands from the relevant task directory. The source links below point to the exact commits used for the hackathon handoff.

| Task | Start here | Source |
| --- | --- | --- |
| 1 · Brick inspection | [Camera classifier](../task1/README.md) | [`4e99c328cd21`](https://github.com/Programmercloud-cmd/robo.innovate26/commit/4e99c328cd2102a42f8358f755580d2f4934092b) |
| 2 · Franka LEGO sorting | [Digital twin, camera and robot](../task2/README.md) | [`095b102ac5f8`](https://github.com/Programmercloud-cmd/robo.innovate26/commit/095b102ac5f818aed8b840663f20af7a53903223) |
| 3 · Brickflow | [Factory replay and Unreal film](../task3/README.md) | [`44bbbef5812f`](https://github.com/Programmercloud-cmd/robo.innovate26/commit/44bbbef5812f7b8b6f88af4961d81ba2aa254f5e) |

Task 2 uses the factory workcell with read-only FR3 telemetry and a camera that measures occupancy and color at fixed positions. The saved USD contains the static workcell. The running perception pipeline supplies the brick display. For the live setup, see the [camera guide](../task2/digital_twin/perception/README.md).

Task 3 uses the Greenfield 37 layout for its interactive replay. The delivered Unreal film uses the revision 30 reference. The [factory guide](../task3/README.md) explains how to replay the layout, reproduce the Python model, and inspect the Unreal project. Recorded checkpoints supply inputs for the replay and tests.

## Historical source branches

These projects can be browsed independently. Each commit link opens the original snapshot, even if its branch moves.

| Project | Branch | Snapshot |
| --- | --- | --- |
| Initial Franka pose teaching and control | [`task2/jacob`](https://github.com/Programmercloud-cmd/robo.innovate26/tree/task2/jacob) | [`13f37dad1980`](https://github.com/Programmercloud-cmd/robo.innovate26/tree/13f37dad1980bcbc4491b7f27d8962602e49fea0) |
| RGB-D sorting and hand–eye calibration | [`task2/nitish`](https://github.com/Programmercloud-cmd/robo.innovate26/tree/task2/nitish) | [`6642362b9538`](https://github.com/Programmercloud-cmd/robo.innovate26/tree/6642362b953898a1d4fc3f91def2348dacef6ebc) |
| Photo-based LEGO scene, BrickSim and synthetic perception | [`simulation/demo-progress-20261025`](https://github.com/Programmercloud-cmd/robo.innovate26/tree/simulation/demo-progress-20261025) | [`5fcda264779a`](https://github.com/Programmercloud-cmd/robo.innovate26/tree/5fcda264779a675ae39bc3d7f511f6ceebc61d67) |
| Alternate factory operations model | [`task3/jacob1`](https://github.com/Programmercloud-cmd/robo.innovate26/tree/task3/jacob1) | [`22a5c6b938aa`](https://github.com/Programmercloud-cmd/robo.innovate26/tree/22a5c6b938aad47c08482352d7783580139a3408) |

The [previous consolidated checkout](https://github.com/Programmercloud-cmd/robo.innovate26/tree/b0a5fbfcc2002652f6dc6adb18389e4c457f848b) preserves the former directory layout, including the original factory notes and historical files. Machine-specific paths in the handoff documents describe the hackathon setup.
