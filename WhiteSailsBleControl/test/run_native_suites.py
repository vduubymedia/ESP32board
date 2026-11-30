"""Run all candidate native suites, including transport recovery and control guards."""
import json
import os
from pathlib import Path
import shutil
import subprocess

HERE = Path(__file__).resolve().parent
def find_compiler():
    executable = shutil.which(os.environ.get("CXX") or "g++")
    if not executable:
        raise SystemExit("C++ compiler not found. Set CXX to a host g++ executable or add g++ to PATH.")
    return Path(executable).resolve()

COMPILER = find_compiler()
OUTPUT = HERE.parent / "test-results/native"
OUTPUT.mkdir(parents=True, exist_ok=True)
env = dict(os.environ, PATH=str(COMPILER.parent) + os.pathsep + os.environ.get("PATH", ""))
results = []
for source in sorted(HERE.glob("*_test.cpp")):
    flags = ["-DWS_BENCH_CONTINUOUS_SETUP=1"] if source.stem.startswith("bench_") else []
    if source.stem in ("history_wire_test", "rtu_fault_wire_test"):
        flags += ["-I", str(HERE.parent / ".deps/seeed_xiao_esp32c3_antenna/ArduinoJson/src")]
    exe = OUTPUT / (source.stem + ".exe")
    command = [str(COMPILER), "-std=c++11", "-Wall", "-Wextra", "-Werror", "-pedantic", "-static", *flags,
               "-I", str(HERE.parent / "include"), str(source), "-o", str(exe)]
    compiled = subprocess.run(command, env=env, capture_output=True, text=True)
    entry = {"suite": source.name, "compileCommand": command, "compileExitCode": compiled.returncode,
             "compileOutput": compiled.stdout + compiled.stderr}
    if compiled.returncode == 0:
        result = subprocess.run([str(exe)], env=env, capture_output=True, text=True)
        entry.update(testExitCode=result.returncode, output=result.stdout + result.stderr)
    print(entry.get("output", entry["compileOutput"]), end="", flush=True)
    results.append(entry)
(OUTPUT / "results.json").write_text(json.dumps(results, indent=2) + "\n")
required = {"bounded_modbus_test.cpp", "rtu_first_fault_test.cpp", "rtu_recovery_test.cpp",
            "control_engine_test.cpp", "rtu_fault_wire_test.cpp", "cycle_journal_test.cpp"}
assert required.issubset({r["suite"] for r in results}), "Required regression suites missing"
assert all(r["compileExitCode"] == 0 and r.get("testExitCode") == 0 for r in results), "Native regression failure"
print(f"All {len(results)} native suites compiled and passed.")
