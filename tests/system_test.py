"""全链路回归。无需第三方包。"""
import csv
import io
import re
import subprocess


def run(program, *args, code=0):
    result = subprocess.run(["./build/" + program, *args], capture_output=True,
                            text=True, timeout=25)
    assert result.returncode == code, (args, result.stderr)
    return result


for args in (("--delay-ms", "-1"), ("--delay-ms", "101"), ("--delay-ms", "1s"),
             ("--delay-ms", ""), ("--delay-ms",), ("--csv", "--csv"), ("--bad",)):
    run("kairtos", *args, code=2)

for delay, ref in ((0, 4.256), (40, 6.109), (80, 30.209)):
    p = run("kairtos", "--delay-ms", str(delay), "--csv")
    assert ("FELL" if delay == 80 else "UPRIGHT") in p.stderr
    assert abs(float(re.search(r"peak_deg=([0-9.]+)", p.stderr)[1]) - ref) < 0.002
    frames = list(csv.DictReader(io.StringIO(p.stdout)))
    assert len(frames) == (331 if delay == 80 else 1400)
    for i, row in enumerate(frames):
        t = i * 5
        src = max(0, t - delay)
        assert int(row["t_ms"]) == t and int(row["sampled_ms"]) == src
        assert int(row["age_ms"]) == t - src
        assert row["seen_deg"] == frames[src // 5]["pitch_deg"]
        assert abs(float(row["applied_N"])) <= 20
    if delay == 40:
        assert float(frames[200]["applied_N"]) == 0
        assert abs(float(frames[208]["applied_N"]) - 6.95) < 1e-8

assert "sampled_ms" in run("kairtos", "--delay-ms", "100", "--csv").stdout
p = run("kairtos", "--delay-ms", "7", "--csv")
assert list(csv.DictReader(io.StringIO(p.stdout)))[2]["sampled_ms"] == "3"
print("PASS closed loop / C and C++, 0/40/80 ms, fractional periods and CSV")

p = run("timing", "--csv")
rows = list(csv.DictReader(io.StringIO(p.stdout)))
assert len(rows) == 400
for i, row in enumerate(rows, start=1):
    assert int(row["planned_ns"]) == i * 5000000
    assert int(row["actual_ns"]) - int(row["planned_ns"]) == int(row["late_ns"]) >= 0
late = sorted(int(r["late_ns"]) for r in rows)
for name, idx in (("p50", 199), ("p99", 395), ("max", 399)):
    assert f"{name}={late[idx]/1000:.3f}" in p.stderr
print("PASS Linux clock / 400 monotonic timestamps and summary")
