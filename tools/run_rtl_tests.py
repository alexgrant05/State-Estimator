#!/usr/bin/env python3
"""Compile and run each SystemVerilog testbench with Verilator."""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile


ROOT = Path(__file__).resolve().parents[1]
RTL_ROOT = ROOT / "src" / "rtl"
TB_ROOT = ROOT / "src" / "tb"
# Verilator's --binary make step cannot handle a --Mdir containing spaces, so
# fall back to the temp dir on Windows or when the repo path has a space.
BUILD_ROOT = Path(
    os.environ.get(
        "RTL_BUILD_ROOT",
        str(Path(tempfile.gettempdir()) / "cornell_state_estimation_rtl")
        if os.name == "nt" or " " in str(ROOT)
        else str(ROOT / ".rtl_build"),
    )
)


def verilator_command() -> tuple[list[str], dict[str, str]]:
    environment = os.environ.copy()
    configured = environment.get("VERILATOR")
    if configured:
        return [configured], environment
    executable = shutil.which("verilator")
    if executable:
        return [executable], environment
    if os.name == "nt":
        msys_root = Path(environment.get("MSYS2_ROOT", r"C:\msys64"))
        binary = msys_root / "ucrt64" / "bin" / "verilator_bin.exe"
        if binary.exists():
            environment["PATH"] = os.pathsep.join(
                [
                    str(msys_root / "ucrt64" / "bin"),
                    str(msys_root / "usr" / "bin"),
                    environment.get("PATH", ""),
                ]
            )
            environment["VERILATOR_ROOT"] = str(
                msys_root / "ucrt64" / "share" / "verilator"
            )
            return [str(binary)], environment
    raise RuntimeError(
        "Verilator was not found. Run 'bash tools/install_rtl_tools.sh', "
        "install Verilator with your package manager, or set VERILATOR."
    )


def discover(pattern: str | None) -> list[Path]:
    benches = sorted(TB_ROOT.rglob("tb_*.sv"))
    if pattern:
        benches = [path for path in benches if pattern.lower() in path.stem.lower()]
    if not benches:
        raise RuntimeError("no matching SystemVerilog testbenches were found")
    return benches


def run_command(
    command: list[str], environment: dict[str, str], cwd: Path = ROOT
) -> None:
    print("+", subprocess.list2cmdline(command), flush=True)
    subprocess.run(command, cwd=cwd, env=environment, check=True)


FAILURE_MARKERS = ("TEST FAILED", "ERROR:")


def run_simulation(binary: Path, environment: dict[str, str], cwd: Path) -> None:
    """Run a testbench binary and fail on a nonzero exit or a failure marker.

    Some testbenches report failures with $display and then call $finish, which
    exits 0, so the exit status alone is not enough.
    """

    print("+", subprocess.list2cmdline([str(binary)]), flush=True)
    result = subprocess.run(
        [str(binary)],
        cwd=cwd,
        env=environment,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        errors="replace",
    )
    sys.stdout.write(result.stdout)
    sys.stdout.flush()
    if result.returncode != 0:
        raise subprocess.CalledProcessError(result.returncode, [str(binary)])
    failures = [
        line
        for line in result.stdout.splitlines()
        if line.lstrip().startswith(FAILURE_MARKERS)
    ]
    if failures:
        raise RuntimeError(
            f"{binary.name} reported {len(failures)} failure line(s), first: "
            f"{failures[0].strip()}"
        )


def tool_path(path: Path) -> str:
    """Use forward slashes so generated C++ locations are escaped correctly."""

    return path.resolve().as_posix()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--test", help="run testbenches whose name contains this text")
    parser.add_argument("--list", action="store_true", help="list testbenches and exit")
    parser.add_argument(
        "--lint-only",
        action="store_true",
        help="lint synthesizable RTL without running testbenches",
    )
    parser.add_argument("--trace", action="store_true", help="enable VCD tracing")
    arguments = parser.parse_args()

    # Packages must be parsed before modules that import them.
    packages = sorted((RTL_ROOT / "generated").rglob("*_pkg.sv"))
    rtl_sources = packages + [
        path
        for path in sorted(RTL_ROOT.rglob("*.sv"))
        if path not in packages and not path.name.endswith("_model.sv")
    ] + sorted(RTL_ROOT.rglob("*.v"))
    if not rtl_sources:
        raise RuntimeError("no RTL sources were found")
    # Behavioral simulation models are excluded from lint but must be compiled
    # alongside testbenches that instantiate them.
    model_sources = sorted(RTL_ROOT.rglob("*_model.sv")) + sorted(
        TB_ROOT.rglob("*_model.sv")
    )
    benches = discover(arguments.test) if not arguments.lint_only else []
    if arguments.list:
        for bench in benches:
            print(bench.relative_to(ROOT))
        return 0

    verilator, environment = verilator_command()
    common_options = [
        "--language",
        "1800-2017",
        "--assert",
        "--Wall",
        "--Wno-MULTITOP",
    ]
    if arguments.lint_only:
        run_command(
            verilator
            + common_options
            + ["--lint-only", *map(tool_path, rtl_sources)],
            environment,
        )
        print(f"PASS linted {len(rtl_sources)} RTL source files")
        return 0

    passed = 0
    for bench in benches:
        top = bench.stem
        build_directory = BUILD_ROOT / top
        build_directory.mkdir(parents=True, exist_ok=True)
        output_name = f"{top}.exe" if os.name == "nt" else top
        command = verilator + common_options + [
            "--binary",
            "--timing",
            "-j",
            "0",
            "--top-module",
            top,
            "--Mdir",
            tool_path(build_directory),
            "-o",
            output_name,
        ]
        if arguments.trace:
            command.extend(["--trace", "-DTRACE"])
        command.extend(map(tool_path, rtl_sources))
        command.extend(map(tool_path, model_sources))
        command.append(tool_path(bench))
        run_command(command, environment)
        run_simulation(build_directory / output_name, environment, build_directory)
        passed += 1

    print(f"PASS {passed} Verilator module tests")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (OSError, RuntimeError, subprocess.CalledProcessError) as error:
        print(f"ERROR: {error}", file=sys.stderr)
        raise SystemExit(1)
