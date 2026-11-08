#!/usr/bin/env python3
"""Compile and check the optional trace without starting DDS or a simulator."""
import argparse
import json
from pathlib import Path
import subprocess
import tempfile


def check(condition, reason):
    if not condition:
        raise AssertionError(reason)


def invalid_json_constant(value):
    raise AssertionError(f"Nonfinite JSON constant: {value}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cxx", default="c++")
    parser.add_argument("--output", type=Path, help="Optional validation JSON")
    args = parser.parse_args()
    repo = Path(__file__).resolve().parents[1]
    with tempfile.TemporaryDirectory(prefix="anakin-command-trace-") as directory:
        temporary = Path(directory)
        binary, trace = temporary / "trace-test", temporary / "receipts.jsonl"
        compiled = subprocess.run([args.cxx, "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pedantic",
                                   "-I", str(repo / "simulate/src"), str(repo / "tests/command_trace.cpp"),
                                   "-o", str(binary)], capture_output=True, text=True, check=True)
        ran = subprocess.run([str(binary), str(trace), directory], capture_output=True, text=True, check=True)
        rows = [json.loads(line, parse_constant=invalid_json_constant) for line in trace.read_text().splitlines()]
        check(len(rows) == 3, "Zero cache and repeated CRC must not create receipt records")
        for index, row in enumerate(rows[:2], 1):
            check(row["event"] == "sim_lowcmd_applied" and row["record_seq"] == index,
                  "Receipt event/sequence differs")
            check(row["source"] == "rt/lowcmd" and row["receipt"] == "subscriber_cache_to_mj_ctrl",
                  "Trace must identify the actual evidence boundary")
            check(row["num_motors"] == 29 and row["steady_ns"] > 0, "Motor count/time differs")
            expected_q = [.125] * 29
            if index == 2:
                expected_q[0] = -.375
            expected = {"motor_mode": [1] * 29, "q": expected_q, "dq": [-.25] * 29,
                        "tau": [.5] * 29, "kp": [40.] * 29, "kd": [2.] * 29,
                        "measured_q": [.25 + i for i in range(29)],
                        "measured_dq": [-.5 - i for i in range(29)],
                        "applied_ctrl": [100.5 + i for i in range(29)]}
            for field, values in expected.items():
                check(row[field] == values, f"Trace changed {field}")
        check([row["crc"] for row in rows] == [1234, 2345, 3456], "Receipt CRC identity differs")
        check([row["sim_time"] for row in rows[:2]] == [1.5, 1.75], "Simulation time differs")
        check(rows[2]["event"] == "sim_command_trace_error" and
              rows[2]["reason"] == "non_finite_command_or_feedback", "Malformed measurements must fail explicitly")
        check("trace disabled" in ran.stderr, "Trace failure must be visible in simulator diagnostics")
        evidence = {"result": "passed", "scope": "standard-library diagnostic fixture; no DDS, simulator or hardware",
                    "compile_returncode": compiled.returncode, "fixture_returncode": ran.returncode,
                    "receipt_records": 2, "error_records": 1,
                    "checks": ["disabled trace does not inspect commands", "zero default cache excluded",
                               "unchanged CRC suppressed", "29 SDK-order fields and applied ctrl preserved",
                               "record visible before writer destruction", "invalid path fails explicitly",
                               "nonfinite values produce valid error JSON and disable tracing"],
                    "stdout": ran.stdout.strip()}
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(evidence, indent=2) + "\n")
    print(json.dumps(evidence, indent=2))


if __name__ == "__main__":
    main()
