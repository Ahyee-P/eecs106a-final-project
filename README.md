# eecs106a-final-project

UR7e + Robotiq Hand-E + wrist RealSense D435i playing Chinese checkers on a laser-cut board,
with a constrained MPC for the precision phases of each move. Plan:
[ME_206A_Final_Project_Workflow.md](ME_206A_Final_Project_Workflow.md).

* **How to run things: [docs/user_guide.md](docs/user_guide.md)** · Session 1: [docs/session1_checklist.md](docs/session1_checklist.md)
* Design: [docs/architecture.md](docs/architecture.md) · Recon: [docs/phase0_recon.md](docs/phase0_recon.md)
* All physical constants: [src/cc_bringup/config/](src/cc_bringup/config/)

## Layout

```text
board_single_layer.dxf     board geometry source of truth (mm)
src/cc_board/              geometry library + DXF -> YAML generator (pure Python)
src/cc_bringup/            config (YAML) and launch files
src/cc_interfaces/         msgs / srvs / actions
src/cc_tools/              bring-up checks, velocity test, hand-eye, poses, bag recording
prevLabs/                  previous lab code (reference only; being ported)
docs/                      design notes
```

## Board geometry

`src/cc_bringup/config/board_geometry.yaml` is generated — do not edit it. After changing the
DXF or any input YAML:

```bash
pip install ezdxf                      # generator only
cd src/cc_board
python -m cc_board.generate            # rewrite board_geometry.yaml
python -m cc_board.generate --check    # CI-style staleness check
python -m pytest test                  # unit tests (DXF tests skip without ezdxf)
```

## Build (lab container)

```bash
cd ~/ros_workspaces/<this repo>        # the repo root is the colcon workspace
colcon build --symlink-install --packages-select cc_interfaces cc_board cc_bringup
source install/setup.bash
colcon test --packages-select cc_board && colcon test-result --verbose
```
