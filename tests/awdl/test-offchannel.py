"""Exercise the production visit transaction and channel commands against a simulated MT7922."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
hal = root / "SimpleMtkWlan/hal_mwx"
driver = (hal / "MtkMwx.cpp").read_text()
worker = (hal / "MtkMwxOffchannel.inc").read_text()

def section(text, start, end):
    first = text.index(start)
    return text[first:text.index(end, first)]

with tempfile.TemporaryDirectory(dir=root / "build") as tmp:
    out = Path(tmp)
    (out / "radio.inc").write_text(
        section(driver, "static bool\nmwx_offchan_split(", "#endif") +
        section(driver, "int\nmt7921_mcu_set_chan_info(", "/* hardcoded version") +
        section(worker, "static void\nmwx_offchan_release_filter(", "static void\nmwx_offchan_publish(") +
        section(worker, "static bool\nmwx_offchan_ready(", "static void\nmwx_offchan_task("))
    exe = out / "visit"
    subprocess.run(["clang++", "-std=c++14", "-Wall", "-Wextra", "-Werror",
                    "-fsanitize=address,undefined", "-I", str(out), "-I", str(hal), "-I", str(root / "include"),
                    str(Path(__file__).with_name("offchannel.cpp")), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
