#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$script_dir/../.."

python3 -u - "${1:-$script_dir/board-control-bench.json}" <<'PY'
import json
import socket
import subprocess
import sys
import time
from pathlib import Path


def run_bench(bench):
    settings = bench["run"]
    output_dir = Path(settings["output_dir"]).resolve()
    output_dir.mkdir(parents=True, exist_ok=True)
    run = output_dir / f"manual-{time.time_ns()}"
    sock_path = run.with_suffix(".sock")
    trace = run.with_suffix(".jsonl")
    diag = run.with_suffix(".err")
    bench_calibration = run.with_suffix(".calibration.json")

    calibration = json.loads(Path(settings["calibration"]).read_text())
    joints_by_id = {str(joint["id"]): joint for joint in calibration["joints"]}
    # Intersect bench caps with the joint's existing command limits.
    for key, end, restrict in (("policy_goal_min_rad", 0, max), ("policy_goal_max_rad", 1, min)):
        for joint_id, limit in bench.get(key, {}).items():
            joint = joints_by_id[joint_id]
            bounds = list(joint.get("policy_goal_range_rad", joint["safe_range_rad"]))
            bounds[end] = restrict(bounds[end], limit)
            joint["policy_goal_range_rad"] = bounds

    with bench_calibration.open("x") as config:
        json.dump(calibration, config, indent=2)
        config.write("\n")

    args = [
        str(Path(settings["robotd"]).resolve()), "--board-control",
        "--config", settings["runtime_config"],
        "--onnx", settings["onnx"],
        "--calibration", str(bench_calibration),
        "--command-socket", str(sock_path),
        "--ticks", str(settings["ticks"]),
        "--print-every", str(settings["print_every"]),
    ]
    if "ort_library" in settings:
        args.extend(["--ort-library", settings["ort_library"]])
    command = json.dumps(settings["command"]).encode()
    duration = settings["duration_s"]

    with trace.open("xb") as out, diag.open("xb") as err, \
         trace.open("rb") as log, socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as sender:
        proc = subprocess.Popen(args, stdout=out, stderr=err)
        started = time.monotonic()
        first_write = None
        next_send = started
        completed = False
        try:
            while proc.poll() is None:
                while True:
                    offset = log.tell()
                    line = log.readline()
                    if not line.endswith(b"\n"):
                        log.seek(offset)
                        break
                    control = json.loads(line).get("control", {})
                    if first_write is None and control.get("write_us") is not None:
                        first_write = time.monotonic()
                        print(f"First write to all 14 servos completed. Starting the {duration:g}-second timer.")

                now = time.monotonic()
                if first_write is not None and now - first_write >= duration:
                    completed = True
                    break
                if first_write is None and now - started >= settings["startup_timeout_s"]:
                    break
                if now >= next_send and sock_path.exists():
                    try:
                        sender.sendto(command, str(sock_path))
                    except (FileNotFoundError, ConnectionRefusedError):
                        pass
                    next_send = now + settings["command_period_s"]
                time.sleep(settings["poll_interval_s"])
        finally:
            if proc.poll() is None:
                proc.terminate()
            status = proc.wait()
            print(diag.read_text())
            print(f"Bench calibration saved to {bench_calibration}")
            print(f"Run log saved to {trace}")
    if status != 0:
        raise SystemExit(status if status > 0 else 128 - status)
    if not completed:
        raise SystemExit("Board control ended before the configured trial completed.")
    print(f"Completed {duration:g} seconds of board control.")


bench = json.loads(Path(sys.argv[1]).read_text())
run_bench(bench)
PY
