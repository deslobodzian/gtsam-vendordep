#!/usr/bin/env python3
"""Packages GtsamBridge as a WPILib 2027 C++ static vendordep Maven site.

Produces a deterministic GitHub Pages site matching `deslobodzian/theia-vendordep`
layout:
  - GtsamBridge.json
  - index.html
  - README.md
  - .nojekyll
  - maven/com/github/deslobodzian/gtsam/gtsambridge-cpp/<version>/...
"""

from __future__ import annotations

import argparse
from datetime import datetime, timezone
import hashlib
import html
import json
from pathlib import Path
import re
import shutil
import sys
from urllib.parse import urlparse
from xml.sax.saxutils import escape as xml_escape
import zipfile

VENDORDEP_FILE_NAME = "GtsamBridge.json"
VENDORDEP_NAME = "GtsamBridge"
VENDORDEP_UUID = "b441a2b1-f1ce-4872-a630-4c83e6b050d3"
DEFAULT_VERSION = "2027.0.2"
DEFAULT_WPILIB_YEAR = "2027_alpha7"
DEFAULT_BASE_URL = "https://deslobodzian.github.io/gtsam-vendordep"
GTSAM_VERSION = "4.3.0"

MAVEN_SUBDIR = "maven"
MAVEN_GROUP_ID = "com.github.deslobodzian.gtsam"
MAVEN_ARTIFACT_ID = "gtsambridge-cpp"
CPP_LIB_NAME = "gtsam_bridge"
HEADER_CLASSIFIER = "headers"
SOURCES_CLASSIFIER = "sources"

ZIP_DETERMINISTIC_DATE_TIME: tuple[int, int, int, int, int, int] = (1980, 2, 1, 0, 0, 0)
ZIP_FILE_UNIX_MODE = 0o100644

PLATFORM_ARCHIVE_PATHS: dict[str, str] = {
    "linuxsystemcore": "linux/systemcore/static/libgtsam_bridge.a",
    "linuxx86-64": "linux/x86-64/static/libgtsam_bridge.a",
    "linuxarm64": "linux/arm64/static/libgtsam_bridge.a",
    "osxuniversal": "osx/universal/static/libgtsam_bridge.a",
    "windowsx86-64": "windows/x86-64/static/gtsam_bridge.lib",
}

SEMVER_RE = re.compile(
    r"^(?P<major>0|[1-9][0-9]*)\.(?P<minor>0|[1-9][0-9]*)\.(?P<patch>0|[1-9][0-9]*)"
    r"(?:-(?P<prerelease>[0-9A-Za-z]+(?:[.-][0-9A-Za-z]+)*))?\Z"
)
TIMESTAMP_RE = re.compile(r"^\d{14}\Z")
WPILIB_YEAR_RE = re.compile(r"^[0-9A-Za-z._-]+\Z")
BAD_URL_CHARS_RE = re.compile(r'[\s<>"\'\\\x00-\x1f\x7f]')

CHECKSUM_ALGORITHMS: tuple[tuple[str, str], ...] = (
    ("md5", "md5"),
    ("sha1", "sha1"),
    ("sha256", "sha256"),
    ("sha512", "sha512"),
)


def _version_sort_key(version: str) -> tuple[int, int, int, int, tuple[tuple[int, int | str], ...]]:
    m = SEMVER_RE.match(version)
    if not m:
        raise ValueError(f"Invalid semantic version: {version!r}")
    major, minor, patch = int(m.group("major")), int(m.group("minor")), int(m.group("patch"))
    pre = m.group("prerelease")
    if pre is None:
        return (major, minor, patch, 1, ())
    tokens: list[tuple[int, int | str]] = []
    for part in re.split(r"[.-]", pre):
        tokens.append((0, int(part)) if part.isdigit() else (1, part))
    return (major, minor, patch, 0, tuple(tokens))


def _is_prerelease(version: str) -> bool:
    m = SEMVER_RE.match(version)
    return bool(m and m.group("prerelease") is not None)


def _validate_base_url(raw_url: str) -> str:
    url = raw_url.strip().rstrip("/")
    if not url or BAD_URL_CHARS_RE.search(url):
        raise ValueError(f"Invalid --base-url (contains unsafe or whitespace chars): {raw_url!r}")
    parsed = urlparse(url)
    if parsed.scheme not in ("http", "https") or not parsed.netloc:
        raise ValueError(
            f"Invalid --base-url (must be http(s)://host[/path]): {raw_url!r}"
        )
    if parsed.query or parsed.fragment:
        raise ValueError(
            f"Invalid --base-url (must not include query or fragment): {raw_url!r}"
        )
    return url


def _validate_timestamp(raw_timestamp: str) -> str:
    if not TIMESTAMP_RE.match(raw_timestamp):
        raise ValueError(
            f"Invalid --timestamp {raw_timestamp!r}; expected 14 digits YYYYMMDDHHMMSS."
        )
    try:
        datetime.strptime(raw_timestamp, "%Y%m%d%H%M%S")
    except ValueError as exc:
        raise ValueError(
            f"Invalid calendar date/time in --timestamp {raw_timestamp!r}: {exc}"
        ) from exc
    return raw_timestamp


def _validate_wpilib_year(raw_year: str) -> str:
    if not WPILIB_YEAR_RE.match(raw_year):
        raise ValueError(
            f"Invalid --wpilib-year {raw_year!r}; expected [0-9A-Za-z._-]+."
        )
    return raw_year


def _write_bytes_atomic(path: Path, data: bytes) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_bytes(data)
    tmp.replace(path)


def _write_checksums(path: Path, data: bytes) -> list[Path]:
    written: list[Path] = []
    for ext, algo in CHECKSUM_ALGORITHMS:
        digest = hashlib.new(algo, data).hexdigest()
        sidecar = path.with_name(f"{path.name}.{ext}")
        _write_bytes_atomic(sidecar, digest.encode("ascii"))
        written.append(sidecar)
    return written


def _build_deterministic_zip(entries: list[tuple[str, bytes]], dest: Path) -> bytes:
    dest.parent.mkdir(parents=True, exist_ok=True)
    tmp = dest.with_suffix(dest.suffix + ".tmp")
    with zipfile.ZipFile(tmp, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=9) as zf:
        for arcname, payload in sorted(entries, key=lambda item: item[0]):
            zi = zipfile.ZipInfo(filename=arcname, date_time=ZIP_DETERMINISTIC_DATE_TIME)
            zi.create_system = 3
            zi.external_attr = ZIP_FILE_UNIX_MODE << 16
            zi.compress_type = zipfile.ZIP_DEFLATED
            zf.writestr(zi, payload)
    data = tmp.read_bytes()
    tmp.replace(dest)
    return data


def _parse_platform_map(items: list[str], flag_name: str) -> dict[str, Path]:
    result: dict[str, Path] = {}
    for item in items:
        if "=" not in item:
            raise ValueError(f"Expected PLATFORM=PATH for {flag_name}, got: {item!r}")
        plat, raw_path = item.split("=", 1)
        plat = plat.strip()
        if plat not in PLATFORM_ARCHIVE_PATHS:
            raise ValueError(
                f"Unsupported platform {plat!r} in {flag_name}; supported: {sorted(PLATFORM_ARCHIVE_PATHS)}"
            )
        if plat in result:
            raise ValueError(f"Duplicate platform {plat!r} specified in {flag_name}")
        p = Path(raw_path).resolve()
        if not p.exists():
            raise FileNotFoundError(f"Library for {plat} ({flag_name}) not found: {p}")
        result[plat] = p
    return result


def _render_pom(version: str, base_url: str) -> str:
    return (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<project xsi:schemaLocation="http://maven.apache.org/POM/4.0.0 '
        'https://maven.apache.org/xsd/maven-4.0.0.xsd" '
        'xmlns="http://maven.apache.org/POM/4.0.0"\n'
        '    xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance">\n'
        "  <modelVersion>4.0.0</modelVersion>\n"
        f"  <groupId>{xml_escape(MAVEN_GROUP_ID)}</groupId>\n"
        f"  <artifactId>{xml_escape(MAVEN_ARTIFACT_ID)}</artifactId>\n"
        f"  <version>{xml_escape(version)}</version>\n"
        "  <packaging>pom</packaging>\n"
        f"  <name>{xml_escape(VENDORDEP_NAME)}</name>\n"
        f"  <description>Prebuilt symbol-isolated GTSAM {xml_escape(GTSAM_VERSION)} "
        "IncrementalFixedLagSmoother C++ pose-graph bridge for WPILib 2027.</description>\n"
        f"  <url>{xml_escape(base_url)}</url>\n"
        "  <licenses>\n"
        "    <license>\n"
        "      <name>MIT License (GtsamBridge wrapper &amp; Cephes math library)</name>\n"
        "      <url>https://opensource.org/licenses/MIT</url>\n"
        "    </license>\n"
        "    <license>\n"
        "      <name>BSD 3-Clause License (GTSAM 4.3.0 &amp; CCOLAMD 2.9.6)</name>\n"
        "      <url>https://opensource.org/licenses/BSD-3-Clause</url>\n"
        "    </license>\n"
        "    <license>\n"
        "      <name>Mozilla Public License 2.0 (Eigen 3.4.0)</name>\n"
        "      <url>https://www.mozilla.org/en-US/MPL/2.0/</url>\n"
        "    </license>\n"
        "    <license>\n"
        "      <name>No Licensing Restrictions (SuiteSparse_config)</name>\n"
        "      <url>https://github.com/DrTimothyAldenDavis/SuiteSparse</url>\n"
        "    </license>\n"
        "  </licenses>\n"
        "</project>\n"
    )


def _render_maven_metadata(versions: list[str], timestamp: str) -> str:
    latest = versions[-1]
    stable_versions = [v for v in versions if not _is_prerelease(v)]
    release = stable_versions[-1] if stable_versions else latest
    versions_xml = "\n".join(f"      <version>{xml_escape(v)}</version>" for v in versions)
    return (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        "<metadata>\n"
        f"  <groupId>{xml_escape(MAVEN_GROUP_ID)}</groupId>\n"
        f"  <artifactId>{xml_escape(MAVEN_ARTIFACT_ID)}</artifactId>\n"
        "  <versioning>\n"
        f"    <latest>{xml_escape(latest)}</latest>\n"
        f"    <release>{xml_escape(release)}</release>\n"
        "    <versions>\n"
        f"{versions_xml}\n"
        "    </versions>\n"
        f"    <lastUpdated>{xml_escape(timestamp)}</lastUpdated>\n"
        "  </versioning>\n"
        "</metadata>\n"
    )


def _render_vendordep_json(
    version: str, wpilib_year: str, base_url: str, platforms: list[str]
) -> str:
    payload = {
        "fileName": VENDORDEP_FILE_NAME,
        "name": VENDORDEP_NAME,
        "version": version,
        "uuid": VENDORDEP_UUID,
        "wpilibYear": wpilib_year,
        "mavenUrls": [f"{base_url}/{MAVEN_SUBDIR}"],
        "jsonUrl": f"{base_url}/{VENDORDEP_FILE_NAME}",
        "javaDependencies": [],
        "jniDependencies": [],
        "cppDependencies": [
            {
                "groupId": MAVEN_GROUP_ID,
                "artifactId": MAVEN_ARTIFACT_ID,
                "version": version,
                "libName": CPP_LIB_NAME,
                "headerClassifier": HEADER_CLASSIFIER,
                "sourcesClassifier": SOURCES_CLASSIFIER,
                "sharedLibrary": False,
                "skipInvalidPlatforms": True,
                "binaryPlatforms": platforms,
            }
        ],
    }
    return json.dumps(payload, indent=2) + "\n"


def _render_readme(
    version: str, wpilib_year: str, base_url: str, platforms: list[str]
) -> str:
    plat_list = ", ".join(f"`{p}`" for p in platforms)
    json_url = f"{base_url}/{VENDORDEP_FILE_NAME}"
    return f"""# {VENDORDEP_NAME} (WPILib 2027 C++ Vendordep)

Prebuilt, symbol-isolated **GTSAM {GTSAM_VERSION}** (`gtsam::IncrementalFixedLagSmoother`) C++ pose-graph bridge for WPILib 2027 robot programs (SystemCore + desktop simulation).

All internal GTSAM, Eigen, CCOLAMD, and Cephes symbols are strictly localized inside `libgtsam_bridge.a` (only `frc5687::detail::GtsamPoseGraphBridge` symbols are exported) so robot projects never hit Eigen header or ODR collisions with WPILib's Eigen and never need to download or build GTSAM with CMake locally.

- **Current Version:** `{version}` (bundles GTSAM `{GTSAM_VERSION}`)
- **WPILib Year:** `{wpilib_year}`
- **Platforms:** {plat_list}
- **Online Install URL:** `{json_url}`

## Install in WPILib VS Code

1. Open your WPILib 2027 C++ robot project in VS Code.
2. Press `Ctrl+Shift+P` (macOS: `Cmd+Shift+P`) and run **WPILib: Manage Vendor Libraries**.
3. Choose **Install new libraries (online)** and paste:

```text
{json_url}
```

Or install from the command line with GradleRIO:

```bash
./gradlew vendordep --url={json_url}
```

## Quick Start (C++23 / C++17)

```cpp
#include <gtsam_bridge/GtsamPoseGraphBridge.hpp>

frc5687::detail::BridgeConfig cfg{{}};
cfg.smootherLagSec = 1.5;
frc5687::detail::GtsamPoseGraphBridge bridge{{cfg}};
bridge.Reset(0, 0.0, {{0.0, 0.0, 0.0}});
```

## Rebuilding / Publishing New Releases

This repository includes the bridge source (`bridge/`), standalone smoke test (`tests/smoke_test.cpp`), local build/packaging scripts (`scripts/build_bridge.py`, `scripts/package_vendordep.py`), and a GitHub Actions workflow (`.github/workflows/build-and-publish.yml`) that cross-compiles `linuxsystemcore`, builds `linuxx86-64` and `osxuniversal`, runs smoke tests, and packages the Maven repository.

## License

See [LICENSE](LICENSE) for full verbatim license texts and third-party notices:
- Bridge wrapper & packaging: MIT License
- Bundled GTSAM {GTSAM_VERSION}: BSD 3-Clause License
- Bundled CCOLAMD 2.9.6: BSD 3-Clause License
- Bundled SuiteSparse_config: No licensing restrictions
- Bundled Cephes: MIT License
- Bundled Eigen 3.4.0: MPL-2.0
"""


def _render_index_html(
    version: str,
    wpilib_year: str,
    base_url: str,
    platforms: list[str],
    all_versions: list[str],
) -> str:
    json_url = f"{base_url}/{VENDORDEP_FILE_NAME}"
    plat_badges = "\n        ".join(
        f'<span class="badge">{html.escape(p)}</span>' for p in platforms
    )
    version_items = "\n          ".join(
        f"<li><code>{html.escape(v)}</code></li>" for v in reversed(all_versions)
    )
    group_path = MAVEN_GROUP_ID.replace(".", "/")
    metadata_rel = f"./{MAVEN_SUBDIR}/{group_path}/{MAVEN_ARTIFACT_ID}/maven-metadata.xml"

    return f"""<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>{html.escape(VENDORDEP_NAME)} — WPILib 2027 C++ Vendordep</title>
  <style>
    :root {{
      color-scheme: light dark;
      --bg: #0f1419;
      --card: #182028;
      --border: #2c3845;
      --text: #e8eef5;
      --muted: #9eb0c2;
      --accent: #38bdf8;
      --accent-dark: #0284c7;
      --code-bg: #0b0f14;
      --ok: #34d399;
    }}
    @media (prefers-color-scheme: light) {{
      :root {{
        --bg: #f6f8fa;
        --card: #ffffff;
        --border: #d0d7de;
        --text: #1f2328;
        --muted: #59636e;
        --accent: #0969da;
        --accent-dark: #0550ae;
        --code-bg: #f0f3f6;
        --ok: #1a7f37;
      }}
    }}
    * {{ box-sizing: border-box; }}
    body {{
      margin: 0;
      padding: 2rem 1rem 4rem;
      font-family: system-ui, -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif;
      background: var(--bg);
      color: var(--text);
      line-height: 1.55;
    }}
    main {{
      max-width: 820px;
      margin: 0 auto;
    }}
    .badges {{
      display: flex;
      flex-wrap: wrap;
      gap: 0.5rem;
      margin: 0.75rem 0 1.5rem;
    }}
    .badge {{
      display: inline-block;
      padding: 0.2rem 0.65rem;
      border-radius: 999px;
      border: 1px solid var(--border);
      background: var(--card);
      font-size: 0.85rem;
      color: var(--muted);
    }}
    .card {{
      background: var(--card);
      border: 1px solid var(--border);
      border-radius: 10px;
      padding: 1.25rem 1.5rem;
      margin-bottom: 1.25rem;
    }}
    h1 {{ margin: 0; font-size: 2rem; }}
    h2 {{ margin-top: 0; font-size: 1.2rem; }}
    p.lead {{ color: var(--muted); margin: 0.4rem 0 0; }}
    .url-row {{
      display: flex;
      gap: 0.5rem;
      flex-wrap: wrap;
      align-items: stretch;
    }}
    .url-input {{
      flex: 1 1 320px;
      padding: 0.6rem 0.75rem;
      border: 1px solid var(--border);
      border-radius: 6px;
      background: var(--code-bg);
      color: var(--text);
      font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace;
      font-size: 0.92rem;
    }}
    button {{
      padding: 0.6rem 1rem;
      border: 0;
      border-radius: 6px;
      background: var(--accent);
      color: #ffffff;
      font-weight: 600;
      cursor: pointer;
    }}
    button:hover {{ background: var(--accent-dark); }}
    .status {{
      margin-left: 0.5rem;
      font-size: 0.9rem;
      color: var(--ok);
      align-self: center;
    }}
    pre {{
      background: var(--code-bg);
      border: 1px solid var(--border);
      border-radius: 6px;
      padding: 0.9rem 1rem;
      overflow-x: auto;
      font-size: 0.88rem;
    }}
    code {{
      font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace;
    }}
    a {{ color: var(--accent); }}
    ul {{ padding-left: 1.25rem; }}
  </style>
</head>
<body>
  <main>
    <header>
      <h1>{html.escape(VENDORDEP_NAME)}</h1>
      <p class="lead">Prebuilt, symbol-isolated GTSAM {html.escape(GTSAM_VERSION)} fixed-lag smoother C++ vendordep for WPILib 2027.</p>
      <div class="badges">
        <span class="badge">Version: <strong>{html.escape(version)}</strong></span>
        <span class="badge">WPILib Year: <strong>{html.escape(wpilib_year)}</strong></span>
        <span class="badge">GTSAM {html.escape(GTSAM_VERSION)}</span>
        {plat_badges}
      </div>
    </header>

    <section class="card">
      <h2>1-Click Online Vendor Library URL</h2>
      <div class="url-row">
        <input id="vendordep-url" class="url-input" type="text" readonly value="{html.escape(json_url)}" aria-label="{html.escape(VENDORDEP_FILE_NAME)} URL">
        <button id="copy-btn" type="button">Copy URL</button>
        <span id="copy-status" class="status" role="status" aria-live="polite"></span>
      </div>
      <p>
        In WPILib VS Code: <strong>WPILib: Manage Vendor Libraries &rarr; Install new libraries (online)</strong> and paste the URL above,
        or download <a href="./{html.escape(VENDORDEP_FILE_NAME)}">{html.escape(VENDORDEP_FILE_NAME)}</a> directly.
      </p>
      <pre><code>./gradlew vendordep --url={html.escape(json_url)}</code></pre>
    </section>

    <section class="card">
      <h2>Quick Start (C++23 / C++17)</h2>
      <pre><code>#include &lt;gtsam_bridge/GtsamPoseGraphBridge.hpp&gt;

frc5687::detail::BridgeConfig cfg{{}};
cfg.smootherLagSec = 1.5;
frc5687::detail::GtsamPoseGraphBridge bridge{{cfg}};
bridge.Reset(0, 0.0, {{0.0, 0.0, 0.0}});</code></pre>
    </section>

    <section class="card">
      <h2>Packaged Headers &amp; Maven Artifacts</h2>
      <ul>
          <li><code>#include &lt;gtsam_bridge/GtsamPoseGraphBridge.hpp&gt;</code></li>
      </ul>
      <p>
        Maven metadata: <a href="{html.escape(metadata_rel)}"><code>maven-metadata.xml</code></a>
      </p>
      <h3>Published Versions</h3>
      <ul>
          {version_items}
      </ul>
    </section>
  </main>
  <script>
    (function () {{
      var btn = document.getElementById("copy-btn");
      var input = document.getElementById("vendordep-url");
      var status = document.getElementById("copy-status");
      if (!btn || !input || !status) return;
      btn.addEventListener("click", function () {{
        var text = input.value;
        if (navigator.clipboard && navigator.clipboard.writeText) {{
          navigator.clipboard.writeText(text).then(function () {{
            status.textContent = "Copied!";
          }}).catch(function () {{
            input.select();
            document.execCommand("copy");
            status.textContent = "Copied!";
          }});
        }} else {{
          input.select();
          document.execCommand("copy");
          status.textContent = "Copied!";
        }}
      }});
    }})();
  </script>
</body>
</html>
"""


def main() -> int:
    repo_root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description="Package GtsamBridge WPILib 2027 vendordep site.")
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=repo_root,
        help="Destination directory for GitHub Pages / Maven site (default: repo root).",
    )
    parser.add_argument(
        "--version",
        default=DEFAULT_VERSION,
        help=f"Semantic version to publish (default: {DEFAULT_VERSION}).",
    )
    parser.add_argument(
        "--wpilib-year",
        default=DEFAULT_WPILIB_YEAR,
        help=f"WPILib vendordep wpilibYear (default: {DEFAULT_WPILIB_YEAR}).",
    )
    parser.add_argument(
        "--base-url",
        default=DEFAULT_BASE_URL,
        help=f"Public GitHub Pages base URL (default: {DEFAULT_BASE_URL}).",
    )
    parser.add_argument(
        "--platform-lib",
        action="append",
        required=True,
        help="Repeatable PLATFORM=PATH mapping for release static libraries.",
    )
    parser.add_argument(
        "--platform-debug-lib",
        action="append",
        default=[],
        help="Optional repeatable PLATFORM=PATH mapping for debug static libraries (required for windowsx86-64).",
    )
    parser.add_argument(
        "--timestamp",
        default=None,
        help="Optional UTC YYYYMMDDHHMMSS timestamp for maven-metadata.xml.",
    )
    parser.add_argument(
        "--overwrite",
        action="store_true",
        help="Allow replacing an existing maven/.../<version> directory.",
    )

    args = parser.parse_args()
    _version_sort_key(args.version)
    wpilib_year = _validate_wpilib_year(args.wpilib_year)
    base_url = _validate_base_url(args.base_url)
    timestamp = _validate_timestamp(
        args.timestamp or datetime.now(timezone.utc).strftime("%Y%m%d%H%M%S")
    )
    output_dir = args.output_dir.resolve()

    release_libs = _parse_platform_map(args.platform_lib, "--platform-lib")
    debug_libs = _parse_platform_map(args.platform_debug_lib, "--platform-debug-lib")

    orphan_debug = sorted(set(debug_libs.keys()) - set(release_libs.keys()))
    if orphan_debug:
        raise ValueError(
            f"Orphan --platform-debug-lib platform(s) without matching --platform-lib: {orphan_debug}"
        )

    if "windowsx86-64" in release_libs and "windowsx86-64" not in debug_libs:
        raise ValueError(
            "windowsx86-64 requires an explicit --platform-debug-lib windowsx86-64=PATH "
            "(never reuse /MD release .lib for /MDd debug builds)."
        )

    platforms = sorted(release_libs.keys())

    header_file = repo_root / "bridge" / "include" / "gtsam_bridge" / "GtsamPoseGraphBridge.hpp"
    source_file = repo_root / "bridge" / "src" / "GtsamPoseGraphBridge.cpp"
    license_file = repo_root / "LICENSE"
    for req in (header_file, source_file, license_file):
        if not req.exists():
            raise FileNotFoundError(f"Required input file missing: {req}")

    header_bytes = header_file.read_bytes()
    source_bytes = source_file.read_bytes()
    license_bytes = license_file.read_bytes()

    group_rel = Path(*MAVEN_GROUP_ID.split("."))
    artifact_root = output_dir / MAVEN_SUBDIR / group_rel / MAVEN_ARTIFACT_ID
    version_dir = artifact_root / args.version
    if version_dir.exists():
        if not args.overwrite:
            raise FileExistsError(
                f"Version directory already exists: {version_dir} "
                "(pass --overwrite to clean and replace it)."
            )
        shutil.rmtree(version_dir)
    version_dir.mkdir(parents=True, exist_ok=True)

    # 1. headers.zip
    headers_zip = version_dir / f"{MAVEN_ARTIFACT_ID}-{args.version}-{HEADER_CLASSIFIER}.zip"
    headers_data = _build_deterministic_zip(
        [
            ("LICENSE", license_bytes),
            ("gtsam_bridge/GtsamPoseGraphBridge.hpp", header_bytes),
        ],
        headers_zip,
    )
    _write_checksums(headers_zip, headers_data)

    # 2. sources.zip
    sources_zip = version_dir / f"{MAVEN_ARTIFACT_ID}-{args.version}-{SOURCES_CLASSIFIER}.zip"
    sources_data = _build_deterministic_zip(
        [
            ("LICENSE", license_bytes),
            ("gtsam_bridge/GtsamPoseGraphBridge.hpp", header_bytes),
            ("gtsam_bridge/GtsamPoseGraphBridge.cpp", source_bytes),
        ],
        sources_zip,
    )
    _write_checksums(sources_zip, sources_data)

    # 3. Platform static release + debug zips
    for plat in platforms:
        arc_path = PLATFORM_ARCHIVE_PATHS[plat]
        rel_bytes = release_libs[plat].read_bytes()
        dbg_bytes = debug_libs[plat].read_bytes() if plat in debug_libs else rel_bytes

        rel_zip = version_dir / f"{MAVEN_ARTIFACT_ID}-{args.version}-{plat}static.zip"
        rel_zip_bytes = _build_deterministic_zip(
            [("LICENSE", license_bytes), (arc_path, rel_bytes)], rel_zip
        )
        _write_checksums(rel_zip, rel_zip_bytes)

        dbg_zip = version_dir / f"{MAVEN_ARTIFACT_ID}-{args.version}-{plat}staticdebug.zip"
        dbg_zip_bytes = _build_deterministic_zip(
            [("LICENSE", license_bytes), (arc_path, dbg_bytes)], dbg_zip
        )
        _write_checksums(dbg_zip, dbg_zip_bytes)

        print(
            f"  Packaged {plat}: release={len(rel_zip_bytes) / (1024 * 1024):.2f} MiB, "
            f"debug={len(dbg_zip_bytes) / (1024 * 1024):.2f} MiB"
        )

    # 4. POM
    pom_path = version_dir / f"{MAVEN_ARTIFACT_ID}-{args.version}.pom"
    pom_bytes = _render_pom(args.version, base_url).encode("utf-8")
    _write_bytes_atomic(pom_path, pom_bytes)
    _write_checksums(pom_path, pom_bytes)

    # 5. Merge versions into maven-metadata.xml
    discovered_versions: set[str] = {args.version}
    if artifact_root.exists():
        for child in artifact_root.iterdir():
            if child.is_dir() and SEMVER_RE.match(child.name):
                discovered_versions.add(child.name)
    all_versions = sorted(discovered_versions, key=_version_sort_key)

    meta_path = artifact_root / "maven-metadata.xml"
    meta_bytes = _render_maven_metadata(all_versions, timestamp).encode("utf-8")
    _write_bytes_atomic(meta_path, meta_bytes)
    _write_checksums(meta_path, meta_bytes)

    # 6. Site files
    vendordep_json = _render_vendordep_json(args.version, wpilib_year, base_url, platforms)
    _write_bytes_atomic(output_dir / VENDORDEP_FILE_NAME, vendordep_json.encode("utf-8"))
    _write_bytes_atomic(output_dir / ".nojekyll", b"")
    _write_bytes_atomic(
        output_dir / "README.md",
        _render_readme(args.version, wpilib_year, base_url, platforms).encode("utf-8"),
    )
    _write_bytes_atomic(
        output_dir / "index.html",
        _render_index_html(
            args.version, wpilib_year, base_url, platforms, all_versions
        ).encode("utf-8"),
    )

    print(
        f"Packaged {VENDORDEP_NAME} {args.version} ({', '.join(platforms)}) -> {output_dir}"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
