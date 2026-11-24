#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."

python3 -u - "${1:-calibration/board-control-bench.json}" <<'PY'
import fcntl
import json
import socket
import subprocess
import sys
import time
from pathlib import Path


def run_bench(bench, lock):
    settings = bench["run"]
    output_dir = Path(settings["output_dir"]).resolve()
    run = output_dir / f"manual-{time.time_ns()}"
    sock_path = run.with_suffix(".sock")
    trace = run.with_suffix(".jsonl")
    diag = run.with_suffix(".err")
    bench_calibration = run.with_suffix(".calibration.json")

    calibration = json.loads(Path(settings["calibration"]).read_text())
    joints_by_id = {str(joint["id"]): joint for joint in calibration["joints"]}
    for joint_id, upper_limit in bench["policy_goal_max_rad"].items():
        joint = joints_by_id[joint_id]
        joint["policy_goal_range_rad"] = [joint["safe_range_rad"][0], upper_limit]

    with bench_calibration.open("x") as config:
        json.dump(calibration, config, indent=2)
        config.write("\n")

    args = [
        str(Path(settings["robotd"]).resolve()), "--board-control",
        "--config", settings["runtime_config"],
        "--onnx", settings["onnx"],
        "--ort-library", settings["ort_library"],
        "--calibration", str(bench_calibration),
        "--command-socket", str(sock_path),
        "--ticks", str(settings["ticks"]),
        "--print-every", str(settings["print_every"]),
    ]
    command = json.dumps(settings["command"]).encode()
    duration = settings["duration_s"]

    with trace.open("xb") as out, diag.open("xb") as err, \
         trace.open("rb") as log, socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as sender:
        proc = subprocess.Popen(args, stdout=out, stderr=err, pass_fds=(lock.fileno(),))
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
lock_path = Path(bench["run"]["lock_path"])
lock_path.parent.mkdir(parents=True, exist_ok=True)
with lock_path.open("a") as lock:
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        raise SystemExit(f"Servo bus lock is already held: {lock_path}")
    run_bench(bench, lock)
PY
