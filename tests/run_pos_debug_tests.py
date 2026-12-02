"""Run native control tests after configuring the firmware CMake build."""
import json
from pathlib import Path
import re
import subprocess

root = Path.cwd()
if not (root / "tests" / "run_pos_debug_tests.py").exists():
    root = Path(__file__).resolve().parent.parent
build = root / "build"
entry = next(
    item for item in json.loads((build / "compile_commands.json").read_text())
    if item["file"].replace("\\", "/").endswith("/chassis_balance.c")
)
# Reuse the real board's includes/defines, omitting ARM CPU/linker options.
# Make include paths relative so MSYS2 GCC does not choke on the Unicode project
# path (the ARM build handles it, the host test compiler is less forgiving).
flags = []
project_marker = "SUEP_RM2027_balance_chassis/"
for token in re.findall(r"(?:-I|-D)[^ ]+", entry["command"]):
    if token.startswith("-I"):
        include = token[2:].replace("\\", "/")
        # The Windows console may expose the Unicode project directory with a
        # different encoding than compile_commands.json. Strip by the known
        # project directory name instead of comparing against Path.cwd().
        if project_marker in include:
            include = include.split(project_marker, 1)[1]
        token = "-I" + include
    flags.append(token)

for source in sorted((root / "tests").glob("test_pos_debug_*.c")):
    output = build / (source.stem + ".exe")
    output_arg = output.relative_to(root).as_posix()
    source_arg = source.relative_to(root).as_posix()
    command = ["gcc", "-std=gnu11", "-O1"]
    if source.stem.endswith("_integration"):
        command += ["-flto", "-fwhole-program", "-w",
                    "-include", "tests/host_cmsis_shim.h", *flags, source_arg]
        command += [
            "components/controller/pid.c",
            "components/algorithm/user_lib.c",
            "application/chassis/chassis_balance_extras.c",
            "application/chassis/chassis_drawback.c",
        ]
    elif source.stem == "test_pos_debug_drawback":
        command += [*flags, source_arg, "application/chassis/chassis_drawback.c"]
    else:
        command += ["-Wall", "-Wextra", "-Werror", source_arg]
    subprocess.run(command + ["-lm", "-o", output_arg], check=True, cwd=root)
    subprocess.run([output_arg], check=True, cwd=root)
