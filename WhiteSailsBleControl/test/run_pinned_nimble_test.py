"""Characterize our build configuration against verbatim pinned NimBLE code.

Break caught: level-4-only gating rejects the configured Just Works owner write.
This is native permission/selector execution, not a radio or pairing integration test.
Pairing request/response call sites are separate source evidence, not executed paths.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys

HERE = Path(__file__).resolve().parent
DEFAULT = HERE.parent / "platformio.ini"
SDK = Path.home() / ".platformio/packages/framework-arduinoespressif32/tools/sdk/esp32c3/qio_qspi/include"

def find_compiler():
    executable = shutil.which(os.environ.get("CXX") or "g++")
    if not executable:
        raise SystemExit("C++ compiler not found. Set CXX to a host g++ executable or add g++ to PATH.")
    return Path(executable).resolve()

def sha(data):
    return hashlib.sha256(data).hexdigest()

def extract_function(source, name):
    match = re.search(r"(?m)^static (?:int|bool)\r?\n" + name + r"\(", source)
    if not match:
        raise ValueError(f"Cannot find {name}")
    body = source.index("{", match.start())
    depth = 1
    end = body + 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[match.start():end]

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", type=Path, default=DEFAULT)
    parser.add_argument("--deps", type=Path, default=HERE.parent / ".deps/seeed_xiao_esp32c3_antenna/NimBLE-Arduino/src")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    compiler = find_compiler()
    args.out.mkdir(parents=True, exist_ok=True)
    base = args.deps / "nimble/nimble/host"
    files = {name: (base / path).read_bytes() for name, path in {
        "att": "src/ble_att_svr.c", "sm": "src/ble_sm.c", "att_header": "include/host/ble_att.h",
        "hs_header": "include/host/ble_hs.h", "sm_header": "include/host/ble_sm.h", "gap_header": "include/host/ble_gap.h"
    }.items()}
    src = {k: v.decode() for k, v in files.items()}
    att = extract_function(src["att"], "ble_att_svr_check_perms")
    sm = extract_function(src["sm"], "ble_sm_verify_auth_requirements")
    constant_patterns = [r"BLE_ATT_F_\w+", r"BLE_ATT_ERR_\w+", r"BLE_HS_EREJECT", r"BLE_HS_ERR_ATT_BASE", r"BLE_HS_ATT_ERR\(x\)", r"BLE_SM_PAIR_AUTHREQ_\w+", r"BLE_GAP_AUTHORIZE_REJECT"]
    constant_regex = r"^#define\s+(?:" + "|".join(constant_patterns) + r")(?:\s+).*?$"
    constants = "\n".join(m.group(0) for v in src.values() for m in re.finditer(constant_regex, v, re.M))
    state = re.search(r"struct ble_gap_sec_state \{.*?\n\};", src["gap_header"], re.S).group(0)
    text = (HERE / "pinned_nimble_harness.cpp.in").read_text()
    for marker, body in {"CONSTANTS": constants, "SEC_STATE": state, "ATT_FUNCTION": att, "SM_FUNCTION": sm}.items():
        text = text.replace("@" + marker + "@", body)
    generated = args.out / "pinned_nimble_generated.cpp"
    generated.write_text(text, newline="")
    calls = []
    for m in re.finditer(r"else if \(!ble_sm_verify_auth_requirements\((req|rsp)->authreq\)\) \{", src["sm"]):
        end = src["sm"].index("\n        }", m.start())
        calls.append({"line": src["sm"].count("\n", 0, m.start()) + 1, "argument": m.group(1), "source": src["sm"][m.start():end]})
    assert {x["argument"] for x in calls} == {"req", "rsp"}
    definitions = re.findall(r"-D\s+(\w+)=([0-9]+)\s*$", args.config.read_text(), re.M)
    command = [str(compiler), "-std=c++11", "-Wall", "-Wextra", "-Werror", "-pedantic", "-static", "-DESP_PLATFORM",
               *[f"-D{k}={v}" for k, v in definitions], "-I", str(args.deps), "-I", str(SDK), "-I", str(HERE.parent / "include"),
               str(generated), "-o", str(args.out / "pinned_nimble_test.exe")]
    report = {"config": str(args.config.resolve()), "configSha256": sha(args.config.read_bytes()),
              "dependencyRoot": str(args.deps.resolve()), "sourceSha256": {k: sha(v) for k, v in files.items()},
              "attFunctionSha256": sha(att.encode()), "selectorFunctionSha256": sha(sm.encode()),
              "pairingRequestResponseSourceEvidenceNotExecuted": calls,
              "compileCommand": command, "scope": "Extracted functions executed with minimal fake host state; no live pairing, radio, or stored-bond resume test"}
    env = dict(os.environ, PATH=str(compiler.parent) + os.pathsep + os.environ.get("PATH", ""))
    print("Compiling verbatim pinned permission and auth-selector functions", flush=True)
    compile_result = subprocess.run(command, env=env, capture_output=True, text=True)
    print(compile_result.stdout + compile_result.stderr, end="", flush=True)
    report["compileExitCode"] = compile_result.returncode
    if compile_result.returncode == 0:
        result = subprocess.run([str(args.out / "pinned_nimble_test.exe")], env=env, capture_output=True, text=True)
        print(result.stdout + result.stderr, end="", flush=True)
        report["testExitCode"] = result.returncode
        report["output"] = result.stdout + result.stderr
    (args.out / "result.json").write_text(json.dumps(report, indent=2) + "\n")
    return report.get("testExitCode", compile_result.returncode)

if __name__ == "__main__":
    sys.exit(main())
