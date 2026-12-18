# GtsamBridge (WPILib 2027 C++ Vendordep)

Prebuilt, symbol-isolated **GTSAM 4.3.0** (`gtsam::IncrementalFixedLagSmoother`) C++ pose-graph bridge for WPILib 2027 robot programs (SystemCore + desktop simulation).

All internal GTSAM, Eigen, CCOLAMD, and Cephes symbols are strictly localized inside `libgtsam_bridge.a` (only `frc5687::detail::GtsamPoseGraphBridge` symbols are exported) so robot projects never hit Eigen header or ODR collisions with WPILib's Eigen and never need to download or build GTSAM with CMake locally.

- **Current Version:** `2027.0.2` (bundles GTSAM `4.3.0`)
- **WPILib Year:** `2027_alpha7`
- **Platforms:** `linuxsystemcore`, `linuxx86-64`, `osxuniversal`
- **Online Install URL:** `https://deslobodzian.github.io/gtsam-vendordep/GtsamBridge.json`

## Install in WPILib VS Code

1. Open your WPILib 2027 C++ robot project in VS Code.
2. Press `Ctrl+Shift+P` (macOS: `Cmd+Shift+P`) and run **WPILib: Manage Vendor Libraries**.
3. Choose **Install new libraries (online)** and paste:

```text
https://deslobodzian.github.io/gtsam-vendordep/GtsamBridge.json
```

Or install from the command line with GradleRIO:

```bash
./gradlew vendordep --url=https://deslobodzian.github.io/gtsam-vendordep/GtsamBridge.json
```

## Quick Start (C++23 / C++17)

```cpp
#include <gtsam_bridge/GtsamPoseGraphBridge.hpp>

frc5687::detail::BridgeConfig cfg{};
cfg.smootherLagSec = 1.5;
frc5687::detail::GtsamPoseGraphBridge bridge{cfg};
bridge.Reset(0, 0.0, {0.0, 0.0, 0.0});
```

## Rebuilding / Publishing New Releases

This repository includes the bridge source (`bridge/`), standalone smoke test (`tests/smoke_test.cpp`), local build/packaging scripts (`scripts/build_bridge.py`, `scripts/package_vendordep.py`), and a GitHub Actions workflow (`.github/workflows/build-and-publish.yml`) that cross-compiles `linuxsystemcore`, builds `linuxx86-64` and `osxuniversal`, runs smoke tests, and packages the Maven repository.

## License

See [LICENSE](LICENSE) for full verbatim license texts and third-party notices:
- Bridge wrapper & packaging: MIT License
- Bundled GTSAM 4.3.0: BSD 3-Clause License
- Bundled CCOLAMD 2.9.6: BSD 3-Clause License
- Bundled SuiteSparse_config: No licensing restrictions
- Bundled Cephes: MIT License
- Bundled Eigen 3.4.0: MPL-2.0
