#!/usr/bin/env python3
"""Flies the ROS 2 fixed-wing Trajectory mode in JSBSim wind and measures how well it follows the path.

  tests/jsbsim/run_wind_test.py                 every case below, 3 at a time (about 7 min per round)
  tests/jsbsim/run_wind_test.py calm steady6    only these cases
  tests/jsbsim/run_wind_test.py --analyse       evaluate the saved flights again

Every case is a new flight in its own containers (docker-compose.yaml), which are removed afterwards: take off without
wind, loiter, set the wind, wait for PX4's wind estimate, upload the path (plan.mjs, needs node), start the mode.
Errors come from JSBSim's true position, not PX4's estimate. Logs go to results/<case>/.
"""
import argparse
import json
import math
import re
import statistics
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
RESULTS = HERE / "results"
BIN = "/app/PX4-Autopilot/build/px4_sitl_default/bin/px4-"

# "<speed m/s> <from deg> <1-cosine gust m/s> <turbulence: MIL-F-8785C wind at 20 ft, m/s>", mode parameters
CASES = {
    "calm": ("0 0 0 0", {}),
    "steady3": ("3 270 0 0", {}),
    "steady6": ("6 270 0 0", {}),
    "steady9": ("9 270 0 0", {}),
    "gusts": ("4 270 5 0", {}),
    "turb_light": ("6 270 0 7.7", {}),
    "turb_moderate": ("6 270 0 15.4", {}),
    "calm_phi0": ("0 0 0 0", {"traj_smc_phi": "0.0"}),
    "steady6_phi0": ("6 270 0 0", {"traj_smc_phi": "0.0"}),
}
SETTLE = 250.0  # [m] of the path left out of the statistics: joining the path (as in ros2/README.md)
EARTH = 6371000.0  # [m] as in PX4's map projection


class Flight:
    def __init__(self, name):
        self.name = name
        self.dir = RESULTS / name
        self.compose = ["docker", "compose", "-p", f"vtp_jsbsim_{name}", "-f", str(HERE / "docker-compose.yaml")]

    def run(self, *args, check=True, **kw):
        r = subprocess.run([*self.compose, *args], capture_output=True, text=True, **kw)
        if check and r.returncode:
            raise RuntimeError(f"{' '.join(args)[:80]}: {(r.stderr or r.stdout).strip()[-300:]}")
        return r.stdout

    def sh(self, cmd, service="px4_jsbsim", **kw):
        return self.run("exec", "-T", service, "bash", "-c", cmd, **kw)

    def wait(self, what, cond, timeout):
        end = time.time() + timeout
        while time.time() < end:
            if cond():
                return
            time.sleep(1)
        raise RuntimeError(f"timeout: {what}")

    def altitude(self):
        line = self.sh("tail -n 2 /log/truth.csv | head -n 1", check=False).split(",")
        return float(line[4]) if len(line) == 18 and line[4][0] in "-0123456789" else 0.0

    def ros_log(self):
        return self.run("logs", "--no-log-prefix", "trajectory_mode_fw", check=False)

    def fly(self, path_json):
        wind, params = CASES[self.name]
        self.dir.mkdir(parents=True, exist_ok=True)
        for old in self.dir.iterdir():
            old.unlink()
        say = lambda s: print(f"[{self.name}] {s}", flush=True)
        try:
            self.run("up", "-d")
            self.wait("PX4 ready", lambda: "Ready for takeoff" in self.sh("cat /log/px4.log", check=False), 90)
            self.wait("mode registration", lambda: "registered" in self.ros_log(), 60)
            time.sleep(3)
            self.sh(f"{BIN}commander takeoff")
            self.wait("takeoff", lambda: self.altitude() > 72, 120)
            time.sleep(15)
            for k, v in params.items():
                out = self.sh(f"source /ws/install/setup.bash; ros2 param set /trajectory_mode_fw {k} {v}",
                              "trajectory_mode_fw")
                say(out.strip())
            self.sh(f"echo '{wind}' > /tmp/wind_cmd")
            time.sleep(40)
            self.sh("source /ws/install/setup.bash; python3 /send_path.py", "trajectory_mode_fw", input=path_json)
            self.sh(f"{BIN}commander mode ext1")
            say(f"mode started, wind '{wind}'")
            self.wait("end of the path", lambda: "finished, holding" in self.ros_log(), 480)
            say("path finished")
            result = "finished"
        except RuntimeError as e:
            say(f"FAILED: {e}")
            result = str(e)
        finally:
            ref = self.sh(f"{BIN}listener vehicle_local_position 1; {BIN}listener wind 1; {BIN}commander status", check=False)
            (self.dir / "px4_state.txt").write_text(ref)
            (self.dir / "ros2.log").write_text(self.ros_log())
            (self.dir / "case.json").write_text(json.dumps({"wind": wind, "params": params, "result": result}))
            (self.dir / "path.json").write_text(path_json)
            for f in ("truth.csv", "px4.log", "bridge.log"):
                self.run("cp", f"px4_jsbsim:/log/{f}", str(self.dir / f), check=False)
            self.sh('cp "$(find $PX4_BUILD -name "*.ulg" -printf "%T@ %p\\n" | sort -n | tail -1 | cut -d" " -f2-)" /log/a.ulg',
                    check=False)
            self.run("cp", "px4_jsbsim:/log/a.ulg", str(self.dir / "flight.ulg"), check=False)
            self.run("down", check=False)


def analyse(name):
    d = RESULTS / name
    case = json.loads((d / "case.json").read_text())
    points = json.loads((d / "path.json").read_text())["points"]
    state = (d / "px4_state.txt").read_text()
    log = re.sub(r"\x1b\[[0-9;]*m", "", (d / "ros2.log").read_text())

    out = {"case": name, "wind": case["wind"], "result": case["result"]}
    events = [(float(m[1]), m[2]) for m in re.finditer(r"\[(\d+\.\d+)\] \[trajectory_mode_fw\]: (.*)", log)]
    tracking = [t for t, s in events if "on the path, tracking" in s]
    finished = [t for t, s in events if "finished, holding" in s]
    out["captures"] = len(tracking)
    ref = [re.search(rf"ref_{k}: (-?\d+\.\d+)", state) for k in ("lat", "lon")]
    if not tracking or not all(ref):
        return out
    end = finished[0] if finished else float("inf")

    # PX4's azimuthal equidistant projection around its local origin
    lat0, lon0 = (math.radians(float(m[1])) for m in ref)

    def ned(lat, lon):
        lat, lon = math.radians(lat), math.radians(lon)
        c = math.acos(max(-1, min(1, math.sin(lat0) * math.sin(lat)
                                  + math.cos(lat0) * math.cos(lat) * math.cos(lon - lon0))))
        k = c / math.sin(c) if c > 1e-9 else 1.0
        return (k * EARTH * (math.cos(lat0) * math.sin(lat) - math.sin(lat0) * math.cos(lat) * math.cos(lon - lon0)),
                k * EARTH * math.cos(lat) * math.sin(lon - lon0))

    rows = []
    with open(d / "truth.csv") as f:
        header = f.readline().strip().split(",")
        for line in f:
            v = line.strip().split(",")
            if len(v) == len(header) and tracking[0] <= float(v[0]) <= end:
                rows.append(dict(zip(header, map(float, v))))
    out["rtf"] = (rows[-1]["sim"] - rows[0]["sim"]) / (rows[-1]["wall"] - rows[0]["wall"])

    samples = []
    for r in rows[::5]:  # 10 Hz
        n, e = ned(r["lat"], r["lon"])
        i = min(range(len(points)), key=lambda j: (points[j][0] - n) ** 2 + (points[j][1] - e) ** 2)
        x, y, vx, vy, at, _, t = points[i]
        v = math.hypot(vx, vy)
        samples.append({**r, "n": n, "e": e, "s": t * v, "at": at, "ce": (-(n - x) * vy + (e - y) * vx) / v,
                        "leg": "NESW"[round(math.degrees(math.atan2(vy, vx)) / 90) % 4] if abs(at) < 0.1 else "turn",
                        "gs": math.hypot(r["vn"], r["ve"])})
    with open(d / "track.csv", "w") as f:
        keys = ["sim", "s", "n", "e", "ce", "roll", "gs", "tas", "alt", "throttle", "wind_n", "wind_e", "leg"]
        f.write(",".join(keys) + "\n")
        f.writelines(",".join(f"{s[k]:.3f}" if k != "leg" else s[k] for k in keys) + "\n" for s in samples)

    use = [s for s in samples if s["s"] >= SETTLE and s["s"] < points[-1][6] * 16 - 1]
    if len(use) < 100:
        return out
    rms = lambda v: math.sqrt(sum(x * x for x in v) / len(v))
    ce = [abs(s["ce"]) for s in use]
    straight = [s for s in use if s["leg"] != "turn"]
    turn = [s for s in use if s["leg"] == "turn"]
    out.update(rms=rms(ce), p95=sorted(ce)[int(0.95 * len(ce))], max=max(ce), join_max=max(abs(s["ce"]) for s in samples),
               rms_straight=rms([s["ce"] for s in straight]), rms_turn=rms([s["ce"] for s in turn]),
               alt_dev=max(abs(s["alt"] - statistics.median(q["alt"] for q in use)) for s in use[::5]),
               tas=(min(s["tas"] for s in use), max(s["tas"] for s in use)),
               gs=(min(s["gs"] for s in use), max(s["gs"] for s in use)), max_roll=max(abs(s["roll"]) for s in use))
    out["legs"] = {}
    for leg in "NESW":
        q = [s for s in straight if s["leg"] == leg]
        q = [s for s in q if s["s"] > q[0]["s"] + 80] if q else q  # after rolling out of the turn
        if len(q) > 20:
            roll = sorted(s["roll"] for s in q)
            out["legs"][leg] = dict(mean=statistics.mean(s["ce"] for s in q), rms=rms([s["ce"] for s in q]),
                                    roll_pp=roll[-1] - roll[0], gs=statistics.mean(s["gs"] for s in q),
                                    tas=statistics.mean(s["tas"] for s in q))
    return out


def report(names):
    res = [analyse(n) for n in names if (RESULTS / n / "case.json").exists()]
    (RESULTS / "summary.json").write_text(json.dumps(res, indent=1))
    print(f"\nPath error [m] after the first {SETTLE:.0f} m, true position. Wind from the west.")
    print(f"{'case':14} {'wind':>12} {'RMS':>5} {'95%':>5} {'max':>5} {'straight':>8} {'turn':>5} {'joining':>7} "
          f"{'TAS':>9} {'ground':>9} {'alt+-':>5} {'roll':>4} {'capt':>4} {'RTF':>5}  result")
    for r in res:
        if "rms" not in r:
            print(f"{r['case']:14} {r['wind']:>12}  no data; captures {r['captures']}; {r['result']}")
            continue
        print(f"{r['case']:14} {r['wind']:>12} {r['rms']:5.2f} {r['p95']:5.2f} {r['max']:5.2f} {r['rms_straight']:8.2f} "
              f"{r['rms_turn']:5.2f} {r['join_max']:7.1f} {r['tas'][0]:4.1f}-{r['tas'][1]:4.1f} "
              f"{r['gs'][0]:4.1f}-{r['gs'][1]:4.1f} {r['alt_dev']:5.1f} {r['max_roll']:4.0f} {r['captures']:4} "
              f"{r['rtf']:5.3f}  {r['result']}")
    print("\nStraights: mean offset (+ = right of the path) / RMS [m], roll peak to peak [deg], ground speed / TAS [m/s]")
    print(f"{'case':14} " + " ".join(f"{t:>28}" for t in ("north (wind from left)", "east (tailwind)",
                                                           "south (wind from right)", "west (headwind)")))
    for r in res:
        cells = [f"{q['mean']:+.2f}/{q['rms']:.2f} {q['roll_pp']:4.1f} {q['gs']:4.1f}/{q['tas']:4.1f}" if q else "-"
                 for q in (r.get("legs", {}).get(leg) for leg in "NESW")]
        print(f"{r['case']:14} " + " ".join(f"{c:>28}" for c in cells))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cases", nargs="*", metavar="case", help=", ".join(CASES))
    ap.add_argument("--analyse", action="store_true")
    ap.add_argument("--jobs", type=int, default=3)
    args = ap.parse_args()
    names = args.cases or list(CASES)
    if bad := [n for n in names if n not in CASES]:
        sys.exit(f"Unknown case {bad}; choose from {', '.join(CASES)}")
    if not args.analyse:
        path_json = subprocess.run(["node", str(HERE / "plan.mjs")], capture_output=True, text=True, check=True).stdout
        subprocess.run(["docker", "compose", "-f", str(HERE / "docker-compose.yaml"), "build", "-q"], check=True)
        with ThreadPoolExecutor(args.jobs) as pool:
            list(pool.map(lambda n: Flight(n).fly(path_json), names))
    report(names)


if __name__ == "__main__":
    main()
