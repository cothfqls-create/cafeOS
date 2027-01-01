# Team integration preflight (not deployment)

Baseline: cothfqls-create/cafeOS main merge bfa2dfa4c3d0a63cc849a4b2cef508b3e0c1403d.
Team common contract: cafeOS-robotics/cafe_interfaces, pinned in repos/integration.repos.
The team package remains an external source; there is no copied implementation in this repository.

## Run
From a fresh terminal in this repository:
```bash
bash scripts/integration_preflight.sh --check-only
# On Ubuntu 24.04 with ROS 2 Jazzy, colcon and dependencies installed:
bash scripts/integration_preflight.sh --build
```

The script creates an isolated .local/integration-preflight-<revision> workspace, verifies the
checkout revision, compiles source syntax, runs the original Bringup mocks, runs an offline
contract/Modbus regression smoke test and (with --build) builds the two team packages and
runs their message unit tests. It does not start any ROS nodes, write any physical control
configuration, source the existing arm overlay, install system packages, or launch hardware.

## Integration boundaries

- Existing E0509 HTTP UI uses localhost:8765 (simulation may use 8766), and existing robot
  topics/services are under the configured robot namespace (default dsr01).
- The team contract uses /cafe/order, /cafe/arm/task, /cafe/omx/task, /cafe/serving/task,
  /cafe/request, and corresponding status topics. These are distinct from the existing
  arm endpoints, but an adapter is needed. Do not treat a free endpoint name as proof
  of runtime compatibility.
- Keep the existing motion/vision/gripper/report internals unchanged. The future adapter
  must enforce existing approval/freshness/safety gates, single command ownership, task ID
  deduplication, cancellation, actual completion before success and no automatic retries.
- Do not launch the common fake arm action server together with a real arm adapter; do not
  run fake orchestration on a live robot network. Full fake-flow testing requires an isolated
  ROS environment before any real-device trial.
- The whole cup-pick source and field calibration are not in the public baseline. Do not
  replace local calibration or claim cup placement succeeded based on static tests.

## Status and verification limits

The authoritative delivery project devjunsang/cafe-auto-delivery-ari is not accessible from
the current GitHub connector. Public cafeOS-robotics/cafeOS had 108 identical blobs and no
team-only files compared to our main, except our additional tray/driver patches and changed
backend.py. The publicly accessible cafe_interfaces contains the contract and fake nodes,
not the real Pinky, kiosk or OMX application implementation.

A Debian 13 sandbox without ROS 2 Jazzy, colcon or Docker was used for syntax/offline tests.
Full package build, runtime/ROS graph checks and physical regression remain pending on a
supported isolated Ubuntu 24.04/Jazzy environment with the missing team source.
This branch is not ready to merge into main until those gates are verified.
