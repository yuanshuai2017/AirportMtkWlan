"""Run the interface TX pump and radio change callback against a two-channel radio."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
source = (root / "AirportMtkWlan/MtkAwdlInterface.cpp").read_text()
methods = ["const uint8_t *MtkAWDLInterface::queuedUnicastPeer",
           "void MtkAWDLInterface::radioChanged", "void MtkAWDLInterface::scheduleDataPump",
           "void MtkAWDLInterface::serviceData"]
with tempfile.TemporaryDirectory(dir=root / "build") as tmp:
    out = Path(tmp)
    bodies = []
    for method in methods:
        start = source.index(method + "(")
        bodies.append(source[start:source.index("\n}\n", start) + 3])
    (out / "pump.inc").write_text("\n".join(bodies))
    exe = out / "peer-channel-tx"
    subprocess.run(["clang++", "-std=c++14", "-Wall", "-Wextra", "-Werror",
                    "-fsanitize=address,undefined", "-I", str(out), "-I", str(root / "include"),
                    str(Path(__file__).with_name("peer-channel-tx.cpp")), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
