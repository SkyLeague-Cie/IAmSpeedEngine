"""Compile and run the engine-free network suites of this repository.

    python3 Tests/Netcode/run_portable.py --out <folder> --faults

Needs Python 3.10 and a C++20 compiler, nothing else. World and vehicle states
are synthetic bytes here: a pass says nothing about a networked game.
"""
from __future__ import annotations

import argparse
import concurrent.futures
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
TESTS = "Tests/Netcode/Standalone/"
SOURCE = "Source/IAmSpeed/"
SUITES = {
    "forward-cadence": TESTS + "forward-cadence/ForwardCadenceAuditTests.cpp",
    "input": TESTS + "transport/TransportTests.cpp",
    "state": TESTS + "transport/StateTransportTests.cpp",
    "envelope": TESTS + "state-authority-envelope-v2/StateEnvelopeTests.cpp",
}
# Each fault undoes one protection. Its suite must compile and then fail.
FAULTS = [
    ("forward-cadence", SOURCE + "World/Simulation/ForwardCadenceAudit.h",
     "if (AboveStepBudget(Seconds)) ++OverBudget;", ""),
    ("input", SOURCE + "Netcode/transport/AuthorityCaptureCredit.h",
     "std::min(CommittedFrame, NextCapturedFrame - 1)", "CommittedFrame"),
    ("input", SOURCE + "Netcode/transport/AuthorityCaptureCredit.h",
     "CatchingUp = CatchingUp || NextFrame <= *ClosedThrough;", ""),
    ("state", SOURCE + "Netcode/transport/NetStateTransport.h",
     "if (Peer != Binding.ServerPeer) return EResult::WrongPeer;", ""),
    ("envelope", SOURCE + "Netcode/state-authority-envelope-v2/StateFragmentsV2.h",
     "if(TrustedSender!=Binding.AuthorityPeer)return EResult::WrongPeer;", ""),
]


def engine_suite(path: str):
    """A suite of this repository: its main file, its include folders and its arguments."""
    def describe(trees: dict[str, Path], work: Path) -> tuple[Path, list[Path], list[str]]:
        return trees["ias"] / path, [], [str(work)] if path.endswith("EmptyInputFrameTests.cpp") else []
    return describe


def run_checks(suites: dict, faults: list, trees: dict[str, Path], out: Path, compiler: str, jobs: int) -> int:
    """Run every suite, then each fault on a private copy of the tree it edits.

    A host repository can pass its own suites, with the "ias" tree pointing here.
    """
    out = out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    trees = {name: path.resolve() for name, path in trees.items()}

    def run(name: str, label: str, used: dict[str, Path]) -> dict:
        ias, work, binary = used["ias"], out / f"{label}-work", out / label
        work.mkdir(exist_ok=True)
        main_file, extra, arguments = suites[name](used, work)
        includes = [ias / "Source", *extra]
        for root in (ias / SOURCE / "Netcode", ias / TESTS):
            includes += sorted(path for path in root.iterdir() if path.is_dir())
        commands = {
            "compile": [compiler, "-std=c++20", "-O1", "-pthread", "-DWITH_DEV_AUTOMATION_TESTS=0",
                        "-DUE_BUILD_SHIPPING=0", *(f"-I{item}" for item in includes), str(main_file),
                        str(ias / SOURCE / "Input/InputPresentationScope.cpp"), "-o", str(binary)],
            "run": [str(binary), *arguments],
        }
        started = time.monotonic()
        for step, command in commands.items():
            try:
                done = subprocess.run(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=300)
                code, text = done.returncode, done.stdout.decode(errors="replace")
            except subprocess.TimeoutExpired:
                code, text = "timeout", ""
            (out / f"{label}-{step}.log").write_text(text, encoding="utf-8")
            if code != 0:
                break
        return {"check": label, "step": step, "exit": code, "seconds": round(time.monotonic() - started, 1),
                "tail": text.strip().splitlines()[-1 if code == 0 else -25:]}

    def run_fault(index: int, name: str, tree: str, path: str, old: str, new: str) -> dict:
        label = f"fault-{index}-{name}"
        copy = out / f"{label}-source"
        shutil.copytree(trees[tree], copy, ignore=shutil.ignore_patterns(".git"), dirs_exist_ok=True)
        text = (copy / path).read_text(encoding="utf-8")
        if text.count(old) != 1:
            return {"check": label, "ok": False, "tail": [f"the fault no longer applies to {path}"]}
        (copy / path).write_text(text.replace(old, new), encoding="utf-8")
        row = run(name, label, {**trees, tree: copy})
        return {**row, "ok": row["step"] == "run" and row["exit"] not in (0, "timeout")}

    with concurrent.futures.ThreadPoolExecutor(jobs) as pool:
        pending = [pool.submit(run, name, name, trees) for name in suites]
        broken = [pool.submit(run_fault, index, *fault) for index, fault in enumerate(faults, 1)]
        rows = [{**row.result(), "ok": row.result()["exit"] == 0} for row in pending]
        rows += [row.result() for row in broken]
    for row in rows:
        print(json.dumps(row), flush=True)
    failed = [row["check"] for row in rows if not row["ok"]]
    print(json.dumps({"suites": len(suites), "faults": len(faults), "failed": failed}), flush=True)
    return 1 if failed else 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--compiler", default="g++")
    parser.add_argument("--jobs", type=int, default=os.cpu_count() or 2)
    parser.add_argument("--suite", action="append", choices=sorted(SUITES))
    parser.add_argument("--faults", action="store_true", help="also prove that each suite fails on a deliberate fault")
    args = parser.parse_args()
    names = args.suite or list(SUITES)
    return run_checks({name: engine_suite(SUITES[name]) for name in names},
                      [(name, "ias", *fault) for name, *fault in FAULTS if args.faults and name in names],
                      {"ias": ROOT}, args.out, args.compiler, args.jobs)


if __name__ == "__main__":
    sys.exit(main())
