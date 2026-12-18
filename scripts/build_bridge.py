#!/usr/bin/env python3
"""Downloads GTSAM 4.3.0 (verified via SHA-256) and builds the localized
gtsam_bridge static archive for a WPILib 2027 target platform.

Supported platforms:
  - linuxsystemcore (WPILib 2027 aarch64-systemcore2027-linux-gnu toolchain)
  - linuxx86-64     (native Linux x86-64 GCC/Clang)
  - osxuniversal    (macOS arm64 + x86_64 universal Mach-O archive)
  - windowsx86-64   (Windows x64 MSVC)
"""

from __future__ import annotations

import argparse
import hashlib
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tarfile
import urllib.request

GTSAM_VERSION = "4.3.0"
GTSAM_URL = f"https://github.com/borglab/gtsam/archive/refs/tags/{GTSAM_VERSION}.tar.gz"
GTSAM_SHA256 = "4539afcd47d336864deb8399e0a9a5c283a638f605892c942ec46f3541fd4fb0"

COMMON_CMAKE_FLAGS: tuple[str, ...] = (
    "-DGTSAM_FORCE_STATIC_LIB=ON",
    "-DBUILD_SHARED_LIBS=OFF",
    "-DGTSAM_BUILD_TYPE_POSTFIXES=OFF",
    "-DGTSAM_USE_BOOST_FEATURES=OFF",
    "-DGTSAM_ENABLE_BOOST_SERIALIZATION=OFF",
    "-DGTSAM_USE_SYSTEM_EIGEN=OFF",
    "-DGTSAM_USE_SYSTEM_CCOLAMD=OFF",
    "-DGTSAM_USE_SYSTEM_SPECTRA=OFF",
    "-DGTSAM_WITH_TBB=OFF",
    "-DGTSAM_SUPPORT_NESTED_DISSECTION=OFF",
    "-DGTSAM_BUILD_UNSTABLE=OFF",
    "-DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF",
    "-DGTSAM_BUILD_TIMING_ALWAYS=OFF",
    "-DGTSAM_BUILD_PYTHON=OFF",
    "-DGTSAM_INSTALL_MATLAB_TOOLBOX=OFF",
    "-DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF",
    "-DGTSAM_BUILD_WITH_CCACHE=OFF",
    "-DGTSAM_BUILD_WITH_WERROR=OFF",
    "-DGTSAM_ENABLE_GEOGRAPHICLIB=OFF",
    "-DCMAKE_DISABLE_FIND_PACKAGE_CHOLMOD=ON",
    "-DCMAKE_DISABLE_FIND_PACKAGE_TBB=ON",
    "-DCMAKE_DISABLE_FIND_PACKAGE_MKL=ON",
    "-DCMAKE_DISABLE_FIND_PACKAGE_OpenMP=ON",
    "-DCMAKE_DISABLE_FIND_PACKAGE_Ceres=ON",
    "-DCMAKE_DISABLE_FIND_PACKAGE_Doxygen=ON",
    "-DCMAKE_POSITION_INDEPENDENT_CODE=ON",
    "-DCMAKE_CXX_VISIBILITY_PRESET=hidden",
    "-DCMAKE_C_VISIBILITY_PRESET=hidden",
    "-DCMAKE_VISIBILITY_INLINES_HIDDEN=ON",
)


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def prepare_gtsam_source(cache_dir: Path) -> Path:
    cache_dir.mkdir(parents=True, exist_ok=True)
    tarball = cache_dir / f"gtsam-{GTSAM_VERSION}.tar.gz"
    source_dir = cache_dir / f"gtsam-{GTSAM_VERSION}"
    stamp_file = cache_dir / f"gtsam-{GTSAM_VERSION}.stamp"

    if (
        stamp_file.exists()
        and stamp_file.read_text(encoding="utf-8").strip() == GTSAM_SHA256
        and (source_dir / "CMakeLists.txt").exists()
    ):
        print(f"Using cached GTSAM {GTSAM_VERSION} at {source_dir}")
        return source_dir

    if not tarball.exists() or sha256_file(tarball).lower() != GTSAM_SHA256:
        tmp_tarball = cache_dir / f"gtsam-{GTSAM_VERSION}.tar.gz.tmp"
        if tmp_tarball.exists():
            tmp_tarball.unlink()
        print(f"Downloading GTSAM {GTSAM_VERSION} from {GTSAM_URL}...")
        urllib.request.urlretrieve(GTSAM_URL, tmp_tarball)
        actual = sha256_file(tmp_tarball)
        if actual.lower() != GTSAM_SHA256:
            tmp_tarball.unlink(missing_ok=True)
            raise RuntimeError(
                f"GTSAM {GTSAM_VERSION} SHA-256 mismatch: expected {GTSAM_SHA256}, got {actual}"
            )
        tmp_tarball.replace(tarball)

    extract_tmp = cache_dir / f"gtsam-{GTSAM_VERSION}-extract-tmp"
    if extract_tmp.exists():
        shutil.rmtree(extract_tmp)
    extract_tmp.mkdir(parents=True, exist_ok=True)

    print(f"Extracting {tarball}...")
    with tarfile.open(tarball, "r:gz") as tf:
        try:
            tf.extractall(extract_tmp, filter="data")
        except TypeError:
            tf.extractall(extract_tmp)

    extracted_root = extract_tmp / f"gtsam-{GTSAM_VERSION}"
    if not (extracted_root / "CMakeLists.txt").exists():
        raise RuntimeError(f"Extracted archive missing CMakeLists.txt at {extracted_root}")

    if source_dir.exists():
        shutil.rmtree(source_dir)
    extracted_root.replace(source_dir)
    shutil.rmtree(extract_tmp, ignore_errors=True)
    stamp_file.write_text(f"{GTSAM_SHA256}\n", encoding="utf-8")
    return source_dir


def find_systemcore_toolchain(explicit_path: Path | None, wpilib_year: str) -> Path:
    if explicit_path is not None:
        if not explicit_path.exists():
            raise FileNotFoundError(f"Toolchain file not found: {explicit_path}")
        return explicit_path.resolve()

    env_path = os.environ.get("SYSTEMCORE_TOOLCHAIN_FILE")
    if env_path:
        p = Path(env_path)
        if p.exists():
            return p.resolve()

    home = Path.home()
    xdg_data_home = Path(os.environ.get("XDG_DATA_HOME", home / ".local" / "share"))
    candidates = [
        xdg_data_home / "wpilib" / wpilib_year / "systemcore" / "toolchain-config.cmake",
        home / ".local" / "share" / "wpilib" / wpilib_year / "systemcore" / "toolchain-config.cmake",
        home / ".wpilib" / wpilib_year / "systemcore" / "toolchain-config.cmake",
        home / "wpilib" / wpilib_year / "systemcore" / "toolchain-config.cmake",
    ]
    for candidate in candidates:
        if candidate.exists():
            return candidate.resolve()

    raise FileNotFoundError(
        "Could not locate SystemCore toolchain-config.cmake. Checked:\n  "
        + "\n  ".join(str(c) for c in candidates)
    )


def verify_elf_symbol_isolation(lib_path: Path, nm_bin: str | None) -> None:
    if not nm_bin:
        return
    proc = subprocess.run(
        [nm_bin, "--defined-only", "-g", str(lib_path)],
        check=True,
        capture_output=True,
        text=True,
    )
    exported: list[str] = []
    leaked: list[str] = []
    for line in proc.stdout.splitlines():
        parts = line.split()
        if len(parts) < 3:
            continue
        sym_type, sym_name = parts[1], parts[2]
        if sym_type.islower():
            continue
        exported.append(sym_name)
        if "gtsam" in sym_name.lower() and "GtsamPoseGraphBridge" not in sym_name:
            leaked.append(sym_name)
        elif "Eigen" in sym_name and "GtsamPoseGraphBridge" not in sym_name:
            leaked.append(sym_name)

    if not any("GtsamPoseGraphBridge" in s for s in exported):
        raise RuntimeError(
            f"Expected exported GtsamPoseGraphBridge symbols in {lib_path}, found none!"
        )
    if leaked:
        preview = ", ".join(leaked[:10])
        raise RuntimeError(
            f"Found {len(leaked)} leaked GTSAM/Eigen global symbol(s) in {lib_path}: {preview}"
        )
    print(
        f"Verified symbol isolation in {lib_path.name}: "
        f"{len(exported)} exported global symbol(s), 0 leaked GTSAM/Eigen symbols."
    )


def build_platform(
    repo_root: Path,
    platform: str,
    output_path: Path,
    cache_dir: Path,
    build_root: Path,
    build_type: str,
    wpilib_year: str,
    toolchain_file: Path | None,
    jobs: int,
) -> Path:
    gtsam_source_dir = prepare_gtsam_source(cache_dir)
    bridge_dir = repo_root / "bridge"
    build_dir = build_root / f"{platform}-{build_type.lower()}"

    cmake_bin = shutil.which("cmake") or "cmake"
    ninja_bin = shutil.which("ninja")

    cmake_args: list[str] = [
        cmake_bin,
        "-S",
        str(bridge_dir),
        "-B",
        str(build_dir),
        f"-DGTSAM_SOURCE_DIR={gtsam_source_dir}",
        f"-DCMAKE_BUILD_TYPE={build_type}",
        *COMMON_CMAKE_FLAGS,
    ]

    if ninja_bin and platform != "windowsx86-64":
        cmake_args.extend(["-G", "Ninja", f"-DCMAKE_MAKE_PROGRAM={ninja_bin}"])

    nm_bin: str | None = None
    if platform == "linuxsystemcore":
        tc = find_systemcore_toolchain(toolchain_file, wpilib_year)
        cmake_args.append(f"-DCMAKE_TOOLCHAIN_FILE={tc}")
        tc_nm = tc.parent / "bin" / "aarch64-systemcore2027-linux-gnu-nm"
        nm_bin = str(tc_nm) if tc_nm.exists() else shutil.which("nm")
        built_lib = build_dir / "lib" / "libgtsam_bridge_bundled.a"
    elif platform == "linuxx86-64":
        nm_bin = shutil.which("nm")
        built_lib = build_dir / "lib" / "libgtsam_bridge_bundled.a"
    elif platform == "osxuniversal":
        cmake_args.extend(
            [
                "-DCMAKE_OSX_ARCHITECTURES=arm64;x86_64",
                "-DCMAKE_OSX_DEPLOYMENT_TARGET=13.3",
                "-DCMAKE_IGNORE_PREFIX_PATH=/opt/homebrew;/usr/local",
            ]
        )
        built_lib = build_dir / "lib" / "libgtsam_bridge_bundled.a"
    elif platform == "windowsx86-64":
        cmake_args.extend(["-A", "x64"])
        built_lib = build_dir / "lib" / "gtsam_bridge_bundled.lib"
    else:
        raise ValueError(f"Unsupported platform: {platform}")

    print(f"Configuring gtsam_bridge for {platform} ({build_type})...")
    subprocess.run(cmake_args, check=True)

    build_cmd = [
        cmake_bin,
        "--build",
        str(build_dir),
        "--target",
        "gtsam_bridge_bundled",
        "--parallel",
        str(jobs),
    ]
    if platform == "windowsx86-64":
        build_cmd.extend(["--config", build_type])

    print(f"Building gtsam_bridge_bundled for {platform} with {jobs} jobs...")
    subprocess.run(build_cmd, check=True)

    if not built_lib.exists():
        raise FileNotFoundError(f"Expected bundled static library not found at {built_lib}")

    if platform in ("linuxsystemcore", "linuxx86-64"):
        verify_elf_symbol_isolation(built_lib, nm_bin)

    output_path.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(built_lib, output_path)
    size_mb = output_path.stat().st_size / (1024 * 1024)
    print(f"Wrote {output_path} ({size_mb:.2f} MiB)")
    return output_path


def main() -> int:
    repo_root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description="Build localized GTSAM 4.3.0 bridge static library.")
    parser.add_argument(
        "--platform",
        required=True,
        choices=["linuxsystemcore", "linuxx86-64", "osxuniversal", "windowsx86-64"],
        help="WPILib target platform to build.",
    )
    parser.add_argument(
        "--output",
        type=Path,
        required=True,
        help="Destination path for the built static library (e.g. dist/linuxsystemcore/libgtsam_bridge.a).",
    )
    parser.add_argument(
        "--build-type",
        default="Release",
        choices=["Release", "Debug", "RelWithDebInfo"],
        help="CMake build type (default: Release).",
    )
    parser.add_argument(
        "--wpilib-year",
        default="2027_alpha7",
        help="WPILib installation year folder for auto-discovering SystemCore toolchain.",
    )
    parser.add_argument(
        "--toolchain-file",
        type=Path,
        default=None,
        help="Explicit path to SystemCore toolchain-config.cmake.",
    )
    parser.add_argument(
        "--cache-dir",
        type=Path,
        default=repo_root / ".cache" / "gtsam",
        help="Cache directory for GTSAM tarball and extracted source.",
    )
    parser.add_argument(
        "--build-root",
        type=Path,
        default=repo_root / "build",
        help="CMake build directory root.",
    )
    parser.add_argument(
        "--jobs",
        type=int,
        default=max(1, os.cpu_count() or 1),
        help="Parallel build jobs.",
    )

    args = parser.parse_args()
    build_platform(
        repo_root=repo_root,
        platform=args.platform,
        output_path=args.output,
        cache_dir=args.cache_dir,
        build_root=args.build_root,
        build_type=args.build_type,
        wpilib_year=args.wpilib_year,
        toolchain_file=args.toolchain_file,
        jobs=args.jobs,
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
