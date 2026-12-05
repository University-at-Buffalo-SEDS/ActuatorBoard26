#!/usr/bin/env python3
"""Install a packaged image over the ActuationBoard's UART4 recovery link.

The bootloader runs LaunchCore's LCRP recovery core, so this wrapper runs
LaunchCore's own host tool (tools/launchcore_recover.py) from the exact
LaunchCore commit CMakeLists.txt pins. The board and host therefore always
speak the same protocol revision. The wrapper adds the board's slot-A base
(Bootloader/board_config.h) as --slot-base unless one is given, so an image
linked for another address is refused before anything is sent.

    python3 tools/launchcore_recover.py /dev/ttyUSB0 build/Release_Script/ActuationBoard.launchcore.img
    python3 tools/launchcore_recover.py /dev/ttyUSB0 --info

Every LaunchCore option is accepted (--baud, --chunk-size, --info, --abort,
--reset, --wait-for-bootloader, ...); see --help. The LaunchCore source is the
one a firmware configure fetched (build/*/_deps/sedslaunchcore-src), else
LAUNCHCORE_SOURCE, else the pinned commit exported once into build/host-deps.
"""

from __future__ import annotations

import importlib.util
import os
import re
import subprocess
import sys
from pathlib import Path
from types import ModuleType
from typing import Optional

ROOT = Path(__file__).resolve().parents[1]


def slot_a_base(root: Path = ROOT) -> int:
    """ACTUATOR_SLOT_A_BASE from Bootloader/board_config.h."""
    text = (root / "Bootloader" / "board_config.h").read_text()
    match = re.search(r"#define\s+ACTUATOR_SLOT_A_BASE\s+(0x[0-9A-Fa-f]+)u?\b", text)
    if match is None:
        raise RuntimeError("ACTUATOR_SLOT_A_BASE is missing from Bootloader/board_config.h")
    return int(match[1], 16)


def _native_sdk() -> ModuleType:
    spec = importlib.util.spec_from_file_location("actuator_native_sdk", ROOT / "tests" / "native_sdk.py")
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _head(source: Path) -> Optional[str]:
    """The commit of a LaunchCore git checkout at `source`, or None.

    An exported copy (build/host-deps) has no .git of its own; git would then
    answer for the enclosing board repository, so only a checkout whose
    top level is `source` itself counts."""
    try:
        result = subprocess.run(["git", "-C", str(source), "rev-parse", "--show-toplevel", "HEAD"],
                                capture_output=True, text=True, check=False)
    except OSError:
        return None
    lines = result.stdout.split()
    if result.returncode != 0 or len(lines) != 2:
        return None
    if Path(lines[0]).resolve() != source.resolve():
        return None
    return lines[1].lower()


def launchcore_source(root: Path = ROOT) -> Path:
    """The LaunchCore checkout matching the firmware's pinned commit."""
    explicit = os.environ.get("LAUNCHCORE_SOURCE")
    if explicit:
        source = Path(explicit).resolve()
        if not (source / "tools" / "launchcore_recover.py").is_file():
            raise RuntimeError(f"LAUNCHCORE_SOURCE has no tools/launchcore_recover.py: {source}")
        return source
    sdk = _native_sdk()
    pin = sdk.pinned_dependency(root, "sedslaunchcore")
    if pin is None:
        raise RuntimeError("CMakeLists.txt does not pin SEDSLaunchCore to a commit")
    commit = pin[1]
    for source in sorted([*root.glob("build/*/_deps/sedslaunchcore-src"), *root.glob(".deps/launchcore-*")]):
        if (source / "tools" / "launchcore_recover.py").is_file() and _head(source) == commit:
            return source.resolve()
    exported = sdk.materialize_pinned_dependency(root, "sedslaunchcore")
    if exported is None or not (exported / "tools" / "launchcore_recover.py").is_file():
        raise RuntimeError(f"SEDSLaunchCore {commit[:12]} is not available; configure the firmware "
                           "once (python3 build.py build) or set LAUNCHCORE_SOURCE")
    return exported


def load_tool(source: Optional[Path] = None) -> ModuleType:
    """Import LaunchCore's tools/launchcore_recover.py."""
    path = (source or launchcore_source()) / "tools" / "launchcore_recover.py"
    spec = importlib.util.spec_from_file_location("launchcore_recover", path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules.setdefault("launchcore_recover", module)
    spec.loader.exec_module(module)
    return module


def board_arguments(argv: list[str], root: Path = ROOT) -> list[str]:
    """argv for LaunchCore's tool with this board's defaults added."""
    if any(arg in ("-h", "--help") for arg in argv):
        return list(argv)
    if any(arg == "--slot-base" or arg.startswith("--slot-base=") for arg in argv):
        return list(argv)
    return [*argv, "--slot-base", f"0x{slot_a_base(root):08X}"]


def main(argv: Optional[list[str]] = None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    try:
        tool = load_tool()
    except (OSError, RuntimeError) as error:
        print(f"launchcore_recover: {error}", file=sys.stderr)
        return 2
    return tool.main(board_arguments(argv))


if __name__ == "__main__":
    raise SystemExit(main())
