"""Native host-only verification; never connects to board or ROS."""
from pathlib import Path
import hashlib
import json
import shutil
import subprocess
import tempfile

root = Path(__file__).resolve().parent
gcc = shutil.which("gcc")
if not gcc:
    raise SystemExit("gcc not found")
flags = ["-std=c11", "-Wall", "-Wextra", "-Werror", "-Wconversion", "-pedantic"]
reports = []
with tempfile.TemporaryDirectory(prefix="amr_startup_offline_") as tmp:
    for optimization in ("-O0", "-O2"):
        exe = Path(tmp) / ("supervisor_" + optimization[1:] + ".exe")
        cmd = [gcc, *flags, optimization, "-I", str(root.parents[1] / "interfaces"),
               str(root / "supervisor.c"), str(root / "test_supervisor.c"),
               "-o", str(exe)]
        subprocess.run(cmd, check=True)
        result = subprocess.run([str(exe)], capture_output=True, text=True)
        if result.returncode:
            raise SystemExit(result.stdout + result.stderr)
        reports.append({"optimization": optimization, "result": result.stdout.strip()})
        print(optimization, result.stdout.strip())
report = {
    "scope": "offline host logic only; no firmware/board/ROS operations",
    "compiler": subprocess.check_output([gcc, "--version"], text=True).splitlines()[0],
    "flags": flags,
    "runs": reports,
    "sha256": {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
               for p in (root / "supervisor.h", root / "supervisor.c",
                         root / "test_supervisor.c", root / "run_checks.py")},
}
(root / "verification.json").write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
