"""Run every test of this repository that needs no Unreal Engine, as listed in Tests/EngineFree.json.

A run is red when a listed test is missing, does not compile, fails, reports fewer checks than its recorded
minimum, or when a test file is neither listed nor explained under "not_run". A pass says nothing about the
Unreal build, the native tests or a match: those run in the game repository.
"""
from __future__ import annotations

import argparse
import concurrent.futures
import json
import os
from pathlib import Path
import re
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
COUNT = re.compile(r"\b(?:checks|cases|assertions)=(\d+)|\b(\d+) checks\b(?!=)|^Ran (\d+) tests? in", re.M)


MAIN = re.compile(r"^\s*int\s+main\s*\(", re.M)
NETWORK = "Tests/Netcode/run_portable.py"


def checks(text: str) -> int | None:
    """How many checks the test says it made; None when it does not say."""
    found = [int(next(filter(None, groups))) for groups in COUNT.findall(text)]
    return max(found) if found else None


def verdict(code: int | str, text: str, minimum: int | None) -> str | None:
    """None when the test passed, otherwise the reason. A minimum of None is for tests that only print PASS."""
    if code != 0:
        return f"exit {code}"
    count = checks(text)
    if minimum is None:
        return None if re.search(r"\bPASS\b", text) else "no PASS line"
    if count is None:
        return "the test does not say how many checks it made"
    return None if count >= minimum else f"{count} checks, at least {minimum} expected"


def unlisted(root: Path, plan: dict) -> list[str]:
    """Test files nobody listed or explained, and listed files that do not exist."""
    known = {item["file"] for item in plan["cpp"] + plan["python"]} | set(plan["not_run"])
    present = {path.relative_to(root).as_posix() for path in (root / "Tests").rglob("*.cpp")
               if MAIN.search(path.read_text(encoding="utf-8-sig", errors="replace"))}
    present |= {path.relative_to(root).as_posix() for path in (root / "Tests").rglob("test_*.py")}
    present |= {path.relative_to(root).as_posix() for path in (root / "HostProject/Scripts").glob("Test*.py")}
    present = {name for name in present if not name.startswith("Tests/Netcode/")}  # see network_files
    return [f"not listed: {name}" for name in sorted(present - known)] + [f"missing: {name}" for name in sorted(known - present)]


def network_files(root: Path) -> list[str]:
    """Network tests that Tests/Netcode/run_portable.py does not name."""
    names = (root / NETWORK).read_text(encoding="utf-8")
    return [f"not in {NETWORK}: {path.relative_to(root).as_posix()}" for path in sorted((root / "Tests/Netcode").rglob("*.cpp"))
            if MAIN.search(path.read_text(encoding="utf-8-sig", errors="replace")) and path.name not in names]


def network_verdict(code: int | str, text: str, minimum: dict) -> str | None:
    """The network runner ends with one JSON line: suites run, deliberate faults detected, failures."""
    if code != 0:
        return f"exit {code}"
    try:
        last = json.loads(text.strip().splitlines()[-1])
        if last["failed"]:
            return f"failed: {last['failed']}"
        short = [f"{last[name]} {name}, at least {minimum[name]} expected" for name in ("suites", "faults") if last[name] < minimum[name]]
    except (IndexError, KeyError, TypeError, ValueError):
        return "no final result line"
    return "; ".join(short) or None


def execute(command: list[str], log: Path) -> tuple[int | str, str]:
    try:
        done = subprocess.run(command, cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=900)
        code, text = done.returncode, done.stdout.decode(errors="replace")
    except subprocess.TimeoutExpired:
        code, text = "timeout", ""
    log.write_text(text, encoding="utf-8")
    return code, text


def run_cpp(item: dict, compiler: str, out: Path) -> tuple[str | None, str]:
    name = item["file"].replace("/", "-")
    includes = ["Source", *item.get("includes", [])]
    command = [compiler, "-std=c++20", "-O1", "-pthread", "-Wall", "-Wextra", *(f"-I{path}" for path in includes),
               item["file"], *item.get("sources", []), "-o", str(out / f"{name}.bin")]
    code, text = execute(command, out / f"{name}.compile.log")
    if code != 0:
        return f"does not compile ({code})", text
    code, text = execute([str(out / f"{name}.bin")], out / f"{name}.run.log")
    return verdict(code, text, item["minimum"]), text


def run_python(item: dict, out: Path) -> tuple[str | None, str]:
    code, text = execute([sys.executable, "-B", item["file"]], out / f"{item['file'].replace('/', '-')}.run.log")
    return verdict(code, text, item["minimum"]), text


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--compiler", default="g++")
    args = parser.parse_args()
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    plan = json.loads((ROOT / "Tests/EngineFree.json").read_text(encoding="utf-8"))
    failed = unlisted(ROOT, plan)
    if (ROOT / NETWORK).is_file() != ("netcode" in plan):
        failed.append(f"{NETWORK} and the \"netcode\" minimum of Tests/EngineFree.json go together")
    with concurrent.futures.ThreadPoolExecutor(os.cpu_count() or 2) as pool:
        jobs = [(item, pool.submit(run_cpp, item, args.compiler, out)) for item in plan["cpp"] if (ROOT / item["file"]).is_file()]
        jobs += [(item, pool.submit(run_python, item, out)) for item in plan["python"] if (ROOT / item["file"]).is_file()]
        for item, job in jobs:
            reason, text = job.result()
            print(f"{'FAIL' if reason else 'ok  '} {item['file']} checks={checks(text)}{' : ' + reason if reason else ''}")
            if reason:
                failed.append(item["file"])
                print("    " + "\n    ".join(text.strip().splitlines()[-30:]))
    if (ROOT / NETWORK).is_file() and "netcode" in plan:
        failed += network_files(ROOT)
        code, text = execute([sys.executable, "-B", NETWORK, "--compiler", args.compiler, "--out", str(out / "netcode"), "--faults"], out / "netcode.log")
        reason = network_verdict(code, text, plan["netcode"])
        print(f"{'FAIL' if reason else 'ok  '} {NETWORK} {(text.strip().splitlines() or [''])[-1]}{' : ' + reason if reason else ''}")
        if reason:
            failed.append(NETWORK)
            print("    " + "\n    ".join(text.strip().splitlines()[-30:]))
    print(*failed, sep="\n")
    print(f"{len(jobs)} tests, {len(plan['not_run'])} not run here, {len(failed)} problems")
    return 1 if failed or not jobs else 0


if __name__ == "__main__":
    sys.exit(main())
