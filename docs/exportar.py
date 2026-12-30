"""Read simulation test output with SGL_REPLAY=1. Run from the project root."""
import json
import sys
from pathlib import Path

frames = {}
rows = []
for line in sys.stdin:
    if "TRIAL," in line:
        rows.append(line.split("TRIAL,", 1)[1].strip())
    if "FRAME;" not in line:
        continue
    name, phase, t, pose, tracks, target, count = line.split("FRAME;", 1)[1].split(";")
    series = frames.setdefault(name.replace("SGL | ", ""), [])
    if series and series[-1][0] in ("Chegou", "Ausente"):
        continue
    pose, tracks = [[round(x, 3) for x in json.loads(s)] for s in (pose, tracks)]
    series.append([phase, round(float(t), 2), pose, tracks, int(float(target)), int(count)])
if len(rows) != 19 or len(frames) != 5:
    sys.exit("Incomplete trial data. Check SGL_REPLAY and the test results.")
Path("docs/angulos.csv").write_text("giro_graus,rotina,estado,busca_s,x_m,y_m,yaw_graus\n"+"\n".join(rows)+"\n")
page = Path("docs/SGL.html")
before, tail = page.read_text().split("const frames=", 1)
after = tail.split("; // dados", 1)[1]
page.write_text(before+"const frames="+json.dumps(frames, separators=(",", ":"))+"; // dados"+after)
