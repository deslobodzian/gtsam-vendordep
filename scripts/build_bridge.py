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
import platform as py_platform
import shutil
import subprocess
import sys
import tarfile
import tempfile
import urllib.request

GTSAM_VERSION = "4.3.0"
GTSAM_URL = f"https://github.com/borglab/gtsam/archive/refs/tags/{GTSAM_VERSION}.tar.gz"
GTSAM_SHA256 = "4539afcd47d336864deb8399e0a9a5c283a638f605892c942ec46f3541fd4fb0"

ALLOWED_ELF_SYMBOL_PREFIXES: tuple[str, ...] = (
    "_ZN7frc56876detail20GtsamPoseGraphBridge",
    "_ZNK7frc56876detail20GtsamPoseGraphBridge",
)

ALLOWED_MACHO_SYMBOL_PREFIXES: tuple[str, ...] = (
    "__ZN7frc56876detail20GtsamPoseGraphBridge",
    "__ZNK7frc56876detail20GtsamPoseGraphBridge",
)

COMMON_CMAKE_FLAGS: tuple[str, ...] = (
    "-DGTSAM_FORCE_STATIC_LIB=ON",
    "-DBUILD_SHARED_LIBS=OFF",
    "-DGTSAM_BUILD_TYPE_POSTFIXES=OFF",
    "-DGTSAM_BUILD_TESTS=OFF",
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


def _safe_extract_tar(tf: tarfile.TarFile, dest: Path) -> None:
    try:
        tf.extractall(dest, filter="data")
        return
    except TypeError:
        pass

    dest_resolved = dest.resolve()
    members = tf.getmembers()
    for member in members:
        if member.isdev() or member.ischr() or member.isblk() or member.isfifo():
            raise RuntimeError(
                f"Refusing to extract special device/FIFO tar member: {member.name!r}"
            )
        if os.path.isabs(member.name):
            raise RuntimeError(f"Refusing absolute path in tar archive: {member.name!r}")
        target = (dest_resolved / member.name).resolve()
        if target != dest_resolved and dest_resolved not in target.parents:
            raise RuntimeError(
                f"Refusing path traversal in tar archive: {member.name!r}"
            )
        if member.issym() or member.islnk():
            if os.path.isabs(member.linkname):
                raise RuntimeError(
                    f"Refusing absolute link target in tar archive: "
                    f"{member.name!r} -> {member.linkname!r}"
                )
            link_base = target.parent if member.issym() else dest_resolved
            link_target = (link_base / member.linkname).resolve()
            if link_target != dest_resolved and dest_resolved not in link_target.parents:
                raise RuntimeError(
                    f"Refusing link escaping extraction root: "
                    f"{member.name!r} -> {member.linkname!r}"
                )
    tf.extractall(dest, members=members)


def _download_with_sha256(url: str, dest: Path, expected_sha256: str) -> None:
    h = hashlib.sha256()
    with urllib.request.urlopen(url, timeout=60) as resp, dest.open("wb") as out:
        while True:
            chunk = resp.read(65536)
            if not chunk:
                break
            out.write(chunk)
            h.update(chunk)
    actual = h.hexdigest()
    if actual.lower() != expected_sha256.lower():
        dest.unlink(missing_ok=True)
        raise RuntimeError(
            f"GTSAM {GTSAM_VERSION} SHA-256 mismatch: expected {expected_sha256}, got {actual}"
        )


def _is_cached_source_ready(source_dir: Path, stamp_file: Path) -> bool:
    return (
        stamp_file.exists()
        and stamp_file.read_text(encoding="utf-8").strip() == GTSAM_SHA256
        and (source_dir / "CMakeLists.txt").exists()
    )


def prepare_gtsam_source(cache_dir: Path) -> Path:
    cache_dir.mkdir(parents=True, exist_ok=True)
    tarball = cache_dir / f"gtsam-{GTSAM_VERSION}.tar.gz"
    source_dir = cache_dir / f"gtsam-{GTSAM_VERSION}"
    stamp_file = cache_dir / f"gtsam-{GTSAM_VERSION}.stamp"

    if _is_cached_source_ready(source_dir, stamp_file):
        print(f"Using cached GTSAM {GTSAM_VERSION} at {source_dir}")
        return source_dir

    if not tarball.exists() or sha256_file(tarball).lower() != GTSAM_SHA256:
        with tempfile.TemporaryDirectory(
            prefix=f"gtsam-{GTSAM_VERSION}-dl-", dir=cache_dir
        ) as dl_dir:
            tmp_tarball = Path(dl_dir) / f"gtsam-{GTSAM_VERSION}.tar.gz"
            print(f"Downloading GTSAM {GTSAM_VERSION} from {GTSAM_URL}...")
            _download_with_sha256(GTSAM_URL, tmp_tarball, GTSAM_SHA256)
            tmp_tarball.replace(tarball)

    with tempfile.TemporaryDirectory(
        prefix=f"gtsam-{GTSAM_VERSION}-extract-", dir=cache_dir
    ) as extract_dir_str:
        extract_tmp = Path(extract_dir_str)
        print(f"Extracting {tarball}...")
        with tarfile.open(tarball, "r:gz") as tf:
            _safe_extract_tar(tf, extract_tmp)

        extracted_root = extract_tmp / f"gtsam-{GTSAM_VERSION}"
        if not (extracted_root / "CMakeLists.txt").exists():
            raise RuntimeError(
                f"Extracted archive missing CMakeLists.txt at {extracted_root}"
            )

        if _is_cached_source_ready(source_dir, stamp_file):
            return source_dir

        if source_dir.exists():
            old_dir = extract_tmp / "old-source"
            try:
                source_dir.rename(old_dir)
            except OSError:
                if _is_cached_source_ready(source_dir, stamp_file):
                    return source_dir
                shutil.rmtree(source_dir, ignore_errors=True)

        try:
            extracted_root.rename(source_dir)
        except OSError:
            if _is_cached_source_ready(source_dir, stamp_file):
                return source_dir
            raise

        tmp_stamp = extract_tmp / "stamp"
        tmp_stamp.write_text(f"{GTSAM_SHA256}\n", encoding="utf-8")
        tmp_stamp.replace(stamp_file)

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
    if not nm_bin or not Path(nm_bin).exists():
        raise RuntimeError(
            f"Cannot verify ELF symbol isolation for {lib_path}: required 'nm' binary not found."
        )
    proc = subprocess.run(
        [nm_bin, "--defined-only", "-g", str(lib_path)],
        check=True,
        capture_output=True,
        text=True,
    )
    exported: list[str] = []
    leaked: list[str] = []
    for raw_line in proc.stdout.splitlines():
        line = raw_line.strip()
        if not line or line.endswith(":"):
            continue
        parts = line.split()
        if len(parts) < 3:
            continue
        sym_name = parts[2]
        exported.append(sym_name)
        if not sym_name.startswith(ALLOWED_ELF_SYMBOL_PREFIXES):
            leaked.append(f"{parts[1]}:{sym_name}")

    if not exported:
        raise RuntimeError(
            f"Expected exported GtsamPoseGraphBridge symbols in {lib_path}, found none!"
        )
    if leaked:
        preview = ", ".join(leaked[:15])
        raise RuntimeError(
            f"Found {len(leaked)} disallowed exported ELF symbol(s) in {lib_path}: {preview}"
        )
    print(
        f"Verified strict ELF symbol isolation in {lib_path.name}: "
        f"{len(exported)} allowed GtsamPoseGraphBridge symbol(s), 0 leaked symbols."
    )


def verify_macho_symbol_isolation(lib_path: Path, nm_bin: str | None) -> None:
    if not nm_bin or not Path(nm_bin).exists():
        raise RuntimeError(
            f"Cannot verify Mach-O symbol isolation for {lib_path}: required 'nm' binary not found."
        )
    proc = subprocess.run(
        [nm_bin, "-gjU", str(lib_path)],
        check=True,
        capture_output=True,
        text=True,
    )
    exported: list[str] = []
    leaked: list[str] = []
    for raw_line in proc.stdout.splitlines():
        line = raw_line.strip()
        if not line or line.endswith(":"):
            continue
        exported.append(line)
        if not line.startswith(ALLOWED_MACHO_SYMBOL_PREFIXES):
            leaked.append(line)

    if not exported:
        raise RuntimeError(
            f"Expected exported GtsamPoseGraphBridge symbols in {lib_path}, found none!"
        )
    if leaked:
        preview = ", ".join(leaked[:15])
        raise RuntimeError(
            f"Found {len(leaked)} disallowed exported Mach-O symbol(s) in {lib_path}: {preview}"
        )
    print(
        f"Verified strict Mach-O symbol isolation in {lib_path.name}: "
        f"{len(exported)} allowed GtsamPoseGraphBridge symbol(s) across slices, 0 leaked symbols."
    )


def run_smoke_test(
    repo_root: Path,
    platform: str,
    lib_path: Path,
    build_root: Path,
    toolchain_file: Path | None,
) -> None:
    smoke_cpp = repo_root / "tests" / "smoke_test.cpp"
    include_dir = repo_root / "bridge" / "include"
    if not smoke_cpp.exists():
        raise FileNotFoundError(f"Smoke test source not found: {smoke_cpp}")

    smoke_dir = build_root / f"smoke-{platform}"
    smoke_dir.mkdir(parents=True, exist_ok=True)

    if platform == "linuxx86-64":
        cxx = os.environ.get("CXX") or shutil.which("g++") or shutil.which("clang++")
        if not cxx:
            raise RuntimeError("No C++ compiler found to build linuxx86-64 smoke test.")
        smoke_bin = smoke_dir / "smoke_test"
        cmd = [
            cxx,
            "-std=c++23",
            "-O2",
            "-Wall",
            "-Wextra",
            "-Werror",
            f"-I{include_dir}",
            str(smoke_cpp),
            str(lib_path),
            "-lm",
            "-lpthread",
            "-o",
            str(smoke_bin),
        ]
        print(f"Building smoke test ({platform}): {' '.join(cmd)}")
        subprocess.run(cmd, check=True)
        print(f"Running smoke test ({platform})...")
        subprocess.run([str(smoke_bin)], check=True)
    elif platform == "linuxsystemcore":
        if toolchain_file is None:
            raise RuntimeError("toolchain_file is required for linuxsystemcore smoke link check.")
        tc_root = toolchain_file.parent
        tc_gxx = tc_root / "bin" / "aarch64-systemcore2027-linux-gnu-g++"
        sysroot = tc_root / "aarch64-linux-gnu" / "sysroot"
        if not tc_gxx.exists():
            raise FileNotFoundError(f"SystemCore g++ not found at {tc_gxx}")
        smoke_bin = smoke_dir / "smoke_test_aarch64"
        cmd = [
            str(tc_gxx),
            f"--sysroot={sysroot}",
            "-std=c++23",
            "-O2",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-Wno-psabi",
            f"-I{include_dir}",
            str(smoke_cpp),
            str(lib_path),
            "-lm",
            "-lpthread",
            "-o",
            str(smoke_bin),
        ]
        print(f"Cross-compiling & linking smoke test ({platform})...")
        subprocess.run(cmd, check=True)
        print(f"Cross-link succeeded: {smoke_bin} ({smoke_bin.stat().st_size} bytes)")
    elif platform == "osxuniversal":
        cxx = os.environ.get("CXX") or shutil.which("clang++") or "clang++"
        host_arch = py_platform.machine()
        ran_native = False
        for arch in ("arm64", "x86_64"):
            smoke_bin = smoke_dir / f"smoke_test_{arch}"
            cmd = [
                cxx,
                "-std=c++23",
                "-O2",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-arch",
                arch,
                f"-I{include_dir}",
                str(smoke_cpp),
                str(lib_path),
                "-o",
                str(smoke_bin),
            ]
            print(f"Building smoke test ({platform} / {arch})...")
            subprocess.run(cmd, check=True)
            if arch == host_arch:
                print(f"Running smoke test ({platform} / {arch})...")
                subprocess.run([str(smoke_bin)], check=True)
                ran_native = True
        if not ran_native:
            raise RuntimeError(
                f"Did not run native macOS smoke test for host architecture {host_arch!r}"
            )
    elif platform == "windowsx86-64":
        cl = shutil.which("cl")
        if not cl:
            raise RuntimeError(
                "MSVC cl.exe not found in PATH for windowsx86-64 smoke test."
            )
        smoke_bin = smoke_dir / "smoke_test.exe"
        cmd = [
            cl,
            "/nologo",
            "/std:c++20",
            "/EHsc",
            "/MD",
            "/O2",
            f"/I{include_dir}",
            str(smoke_cpp),
            str(lib_path),
            f"/Fe:{smoke_bin}",
        ]
        print(f"Building smoke test ({platform})...")
        subprocess.run(cmd, check=True, cwd=smoke_dir)
        print(f"Running smoke test ({platform})...")
        subprocess.run([str(smoke_bin)], check=True)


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
    should_run_smoke_test: bool = False,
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
    resolved_tc: Path | None = None
    if platform == "linuxsystemcore":
        resolved_tc = find_systemcore_toolchain(toolchain_file, wpilib_year)
        cmake_args.append(f"-DCMAKE_TOOLCHAIN_FILE={resolved_tc}")
        tc_nm = resolved_tc.parent / "bin" / "aarch64-systemcore2027-linux-gnu-nm"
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
        nm_bin = shutil.which("nm")
        built_lib = build_dir / "lib" / "libgtsam_bridge_bundled.a"
    elif platform == "windowsx86-64":
        cmake_args.extend(["-A", "x64"])
        built_lib = build_dir / "lib" / build_type / "gtsam_bridge_bundled.lib"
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
    elif platform == "osxuniversal":
        verify_macho_symbol_isolation(built_lib, nm_bin)

    output_path.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(built_lib, output_path)
    size_mb = output_path.stat().st_size / (1024 * 1024)
    print(f"Wrote {output_path} ({size_mb:.2f} MiB)")

    if should_run_smoke_test:
        run_smoke_test(
            repo_root=repo_root,
            platform=platform,
            lib_path=output_path,
            build_root=build_root,
            toolchain_file=resolved_tc,
        )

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
    parser.add_argument(
        "--run-smoke-test",
        action="store_true",
        help="Compile and run (or cross-link on linuxsystemcore) tests/smoke_test.cpp against the built archive.",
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
        should_run_smoke_test=args.run_smoke_test,
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
