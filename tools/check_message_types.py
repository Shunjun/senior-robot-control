"""Check real shared DTO construction, including exact negative locations/categories."""

from __future__ import annotations

import os
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FIXTURES = ROOT / "tests" / "typing"
NEGATIVES = (
    "negative_missing_version.py",
    "negative_wrong_field.py",
    "negative_wrong_return.py",
    "negative_wrong_request_payload.py",
    "negative_wrong_response_data.py",
)
DIAGNOSTIC = re.compile(r"^(.+?):(\d+):(?:\d+:)? error: (.+)  \[([a-z-]+)\]$")
EXPECTATION = re.compile(r"# expect: ([a-z-]+)$")


def check() -> int:
    expected: set[tuple[str, int, str]] = set()
    for name in NEGATIVES:
        path = FIXTURES / name
        for number, line in enumerate(path.read_text().splitlines(), 1):
            match = EXPECTATION.search(line)
            if match:
                expected.add((str(path.relative_to(ROOT)), number, match[1]))
    if len(expected) != len(NEGATIVES):
        raise RuntimeError("each negative fixture must declare one diagnostic location")
    environment = dict(os.environ)
    paths = [str(ROOT / "contracts/src"), str(ROOT)]
    environment["PYTHONPATH"] = os.pathsep.join(paths)
    environment["MYPYPATH"] = os.pathsep.join(paths)
    targets = ["contracts/src/senior_contracts", "tests/typing/positive_producer_consumer.py"]
    targets.extend(f"tests/typing/{name}" for name in NEGATIVES)
    command = [
        sys.executable,
        "-m",
        "mypy",
        "--config-file",
        str(ROOT / "pyproject.toml"),
        "--no-incremental",
        "--show-error-codes",
        "--no-error-summary",
        "--no-pretty",
        "--no-color-output",
        *targets,
    ]
    result = subprocess.run(command, cwd=ROOT, env=environment, capture_output=True, text=True)
    observed: set[tuple[str, int, str]] = set()
    unexpected: list[str] = []
    for line in (result.stdout + result.stderr).splitlines():
        match = DIAGNOSTIC.match(line)
        if match:
            filename = Path(match[1])
            if filename.is_absolute():
                filename = filename.relative_to(ROOT)
            diagnostic = (str(filename), int(match[2]), match[4])
            if diagnostic in expected:
                observed.add(diagnostic)
            else:
                unexpected.append(line)
        elif ": note:" not in line and line.strip():
            unexpected.append(line)
    missing = expected - observed
    if result.returncode != 1 or missing or unexpected:
        print(result.stdout + result.stderr, end="")
        print(f"FAIL: mypy exit={result.returncode}; missing={sorted(missing)}")
        for line in unexpected:
            print(f"unexpected: {line}")
        return 1
    print(
        "PASS: shared contracts and positive fixture have zero errors; "
        "all five negatives match their exact lines and categories."
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(check())
