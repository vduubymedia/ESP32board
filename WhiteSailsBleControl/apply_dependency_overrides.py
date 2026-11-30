"""Apply the two frozen rc5 NimBLE files only to this candidate's dependency cache."""
from pathlib import Path
from hashlib import sha256

Import("env")
root = Path(env.subst("$PROJECT_DIR"))
package = Path(env.subst("$PROJECT_LIBDEPS_DIR/$PIOENV/NimBLE-Arduino"))
properties = package / "library.properties"
if not properties.is_file() or "version=2.5.0" not in properties.read_text().splitlines():
    raise RuntimeError("Install the exact pinned NimBLE-Arduino 2.5.0 before building.")
expected = {
    "NimBLEDevice.cpp": "ca89c8656c55470b3ab4f9e62e687ea66ce63eca0baaf5a7797cfac7eae7f7e1",
    "NimBLEServer.cpp": "994e837ba82f2c5d40d87a555a55c31fa8b12566bfe64616db1e129277664802",
}
for name, digest in expected.items():
    data = (root / "dependency-overrides/NimBLE-Arduino/src" / name).read_bytes()
    if sha256(data).hexdigest() != digest:
        raise RuntimeError("Frozen rc5 dependency override changed: " + name)
    target = package / "src" / name
    if target.read_bytes() != data:
        target.write_bytes(data)
    if sha256(target.read_bytes()).hexdigest() != digest:
        raise RuntimeError("Failed to verify compiled dependency: " + name)
