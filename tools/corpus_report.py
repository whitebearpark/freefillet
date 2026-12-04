"""Run every corpus case at G1/G2/G3 and print a table.  freecadcmd tools/corpus_report.py"""
import os, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))) if "__file__" in globals() else os.getcwd()
sys.path.insert(0, ROOT)
import freecad
freecad.__path__.append(os.path.join(ROOT, "freecad"))
from tests.corpus import CASES
from freecad.g2fillet.core.fillet import g2_fillet, required_level

only = os.environ.get("G2F_CASES", "").split(",") if os.environ.get("G2F_CASES") else None
levels = [int(x) for x in os.environ.get("G2F_LEVELS", "1,2,3").split(",")]
rows = []
for name, build in CASES.items():
    if only and name not in only:
        continue
    try:
        shape, edges, size, expect = build()
    except Exception as exc:
        rows.append((name, "-", "BUILD ERROR", str(exc)[:90])); continue
    for k in levels:
        t = time.time()
        r = g2_fillet(shape, edges, size, continuity=k)
        dt = time.time() - t
        if not r.ok:
            status = "clean fail" if expect == "fail" else "FAIL"
            rows.append((name, f"G{k}", status, "; ".join(r.messages)[:110])); continue
        contact = [rep.level() for lab, rep in r.reports if required_level(lab, k) == k]
        joint = [rep.level() for lab, rep in r.reports if required_level(lab, k) != k]
        below = any(rep.level() < required_level(lab, k) for lab, rep in r.reports) or not r.reports
        detail = " / ".join(rep.summary().split(" | n=")[0] for _, rep in r.reports[:1])
        status = ("BELOW" if below else "pass") if expect == "ok" else "UNEXPECTED OK"
        jtxt = f" joints={len(joint)} (worst G{min(joint)})" if joint else ""
        rows.append((name, f"G{k}", status, f"{dt:.1f}s valid={r.shape.isValid()} "
                     f"faces={len(r.fillet_faces)} worst contact=G{min(contact, default=-9)}{jtxt} {detail}"))
for row in rows:
    print(" | ".join(row))
sys.stdout.flush(); os._exit(0)
