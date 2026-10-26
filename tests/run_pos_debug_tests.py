"""Run native control tests after configuring the firmware CMake build."""
import json
from pathlib import Path
import re
import subprocess

root = Path(__file__).resolve().parent.parent
build = root / "build"
entry = next(
    item for item in json.loads((build / "compile_commands.json").read_text())
    if item["file"].replace("\\", "/").endswith("/chassis_balance.c")
)
# Reuse the real board's includes/defines, omitting ARM CPU/linker options.
flags = re.findall(r"(?:-I|-D)[^ ]+", entry["command"])
for source in sorted((root / "tests").glob("test_pos_debug_*.c")):
    output = build / (source.stem + ".exe")
    command = ["gcc", "-std=gnu11", "-O1"]
    if source.stem.endswith("_integration"):
        command += ["-flto", "-fwhole-program", "-w", *flags, str(source)]
        command += [str(root / name) for name in (
            "components/controller/pid.c",
            "components/algorithm/user_lib.c",
            "application/chassis/chassis_balance_extras.c",
        )]
    else:
        command += ["-Wall", "-Wextra", "-Werror", str(source)]
    subprocess.run(command + ["-lm", "-o", str(output)], check=True, cwd=root)
    subprocess.run([str(output)], check=True, cwd=root)
