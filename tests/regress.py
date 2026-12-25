"""Regression run for the hand: model checks (regress_model.py) + page scenarios (public/regress.js), compared with
tests/baseline.json. One command, no server to start by hand:

  .venv\\Scripts\\python.exe tests\\regress.py              # everything (~2 s model + a few min page)
  ... regress.py --skip-page | --skip-model                                  # one half
  ... regress.py --model build\\myohand_r.lr_v1.xml                   # test another model file with the current page
  ... regress.py --update                                                    # accept this run as the new baseline
  ... regress.py --headed                                                    # show the browser window (debugging)

The page half serves public on a free local port (with /model/myohand_r.xml mapped to --model), opens
index.html?regress=post in headless Edge or Chrome (whichever is installed; nothing is installed), and receives the
result by POST. Verdicts:
  FAIL     worse than the baseline beyond its tolerance, or a hard rule broken (NaN, page error, wrap jump) -> exit 1
  CHANGED  different, not clearly worse (e.g. another set of injuries): look at it, then --update if intended
  BETTER   better than the baseline beyond its tolerance: --update to lock it in
Report: tests/last_report.json (metrics + verdicts).
"""
import argparse, functools, http.server, json, os, re, shutil, subprocess, sys, tempfile, threading, time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
rel = lambda p: Path(p).resolve().relative_to(ROOT).as_posix() if Path(p).resolve().is_relative_to(ROOT) else Path(p).name   # no machine paths in reports
PUBLIC = ROOT / "public"
BASELINE = HERE / "baseline.json"
REPORT = HERE / "last_report.json"
BROWSERS = [r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe", r"C:\Program Files\Microsoft\Edge\Application\msedge.exe",
            r"C:\Program Files\Google\Chrome\Application\chrome.exe", r"C:\Program Files (x86)\Google\Chrome\Application\chrome.exe"]


# ------------------------------------------------------------------ page half
class Handler(http.server.SimpleHTTPRequestHandler):
    model_path = None
    result = None
    done = threading.Event()

    def log_message(self, *a):
        pass

    def end_headers(self):
        self.send_header("Cache-Control", "no-store")
        super().end_headers()

    def do_GET(self):
        if self.path.split("?")[0] == "/model/myohand_r.xml" and Handler.model_path:
            data = Path(Handler.model_path).read_bytes()
            self.send_response(200); self.send_header("Content-Type", "application/xml"); self.send_header("Content-Length", str(len(data)))
            self.end_headers(); self.wfile.write(data); return
        super().do_GET()

    def do_POST(self):
        if self.path != "/__regress":
            self.send_error(404); return
        body = self.rfile.read(int(self.headers.get("Content-Length", 0)))
        Handler.result = json.loads(body)
        self.send_response(204); self.end_headers()
        Handler.done.set()


def run_page(model, timeout, headed, browser):
    exe = browser or next((b for b in BROWSERS if os.path.exists(b)), None)
    if not exe:
        raise SystemExit("no Edge or Chrome found: pass --browser PATH")
    Handler.model_path = str(model); Handler.result = None; Handler.done.clear()
    srv = http.server.ThreadingHTTPServer(("127.0.0.1", 0), functools.partial(Handler, directory=str(PUBLIC)))
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    url = f"http://127.0.0.1:{srv.server_address[1]}/index.html?regress=post"
    prof = tempfile.mkdtemp(prefix="hand_regress_")
    args = [exe, f"--user-data-dir={prof}", "--no-first-run", "--no-default-browser-check", "--disable-extensions",
            "--disable-background-timer-throttling", "--disable-renderer-backgrounding", "--disable-backgrounding-occluded-windows",
            "--use-angle=swiftshader", "--enable-unsafe-swiftshader", "--window-size=1280,800", "--mute-audio"]
    if not headed:
        args.append("--headless=new")
    print(f"page: {Path(exe).name} -> {url}", flush=True)
    proc = subprocess.Popen(args + [url], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    t0 = time.time()
    try:
        while not Handler.done.wait(30):
            if time.time() - t0 > timeout:
                raise SystemExit(f"page: no result after {timeout} s")
            print(f"  ... {int(time.time() - t0)} s", flush=True)
    finally:
        proc.terminate()
        try:
            proc.wait(10)
        except subprocess.TimeoutExpired:
            proc.kill()
        srv.shutdown()
        time.sleep(1); shutil.rmtree(prof, ignore_errors=True)
    print(f"page: done in {int(time.time() - t0)} s (in-page {Handler.result.get('wall_s')} s)", flush=True)
    return Handler.result


# ------------------------------------------------------------------ comparison
class Verdicts:
    def __init__(self):
        self.rows = []

    def add(self, status, name, detail):
        self.rows.append({"status": status, "check": name, "detail": detail})

    def num(self, name, cur, base, tol, worse="up"):
        """worse='up': larger is worse (errors, misses); 'down': smaller is worse (lift)"""
        if base is None:
            self.add("CHANGED", name, f"{cur} (not in baseline)"); return
        d = cur - base if worse == "up" else base - cur
        st = "FAIL" if d > tol else "BETTER" if d < -tol else "PASS"
        self.add(st, name, f"{cur} (baseline {base}, tol {tol})")


def get(d, *path):
    for p in path:
        if not isinstance(d, dict) or p not in d:
            return None
        d = d[p]
    return d


def compare_model(cur, base, V):
    for k, v in cur["structure"].items():
        b = get(base, "structure", k)
        V.add("PASS" if v == b else "FAIL", f"model.structure.{k}", f"{v} (baseline {b})")
    for mus, v in cur["fibre"].items():
        b = get(base, "fibre", mus)
        if b is None:
            V.add("CHANGED", f"model.fibre.{mus}", "new muscle"); continue
        if v["no_force"] > b["no_force"]:
            V.add("FAIL", f"model.fibre.{mus}", f"{v['no_force']} of 600 postures outside 0.5-1.6 (baseline {b['no_force']}), range {v['min']}-{v['max']}")
        elif (v["min"] < 0.65 <= b["min"]) or (v["max"] > 1.45 >= b["max"]):   # active force below ~25 % of its peak
            V.add("FAIL", f"model.fibre.{mus}", f"normalised length {v['min']}-{v['max']} reaches the weak ends (<0.65 or >1.45; baseline {b['min']}-{b['max']})")
        elif abs(v["min"] - b["min"]) > 0.05 or abs(v["max"] - b["max"]) > 0.05:
            V.add("CHANGED", f"model.fibre.{mus}", f"normalised length {v['min']}-{v['max']} (baseline {b['min']}-{b['max']})")
    nfib = sum(1 for r in V.rows if r["check"].startswith("model.fibre."))
    if nfib == 0:
        V.add("PASS", "model.fibre", f"{len(cur['fibre'])} muscles, normalised length unchanged")
    wj = cur["wrap_jumps"]
    V.add("FAIL" if wj["count"] else "PASS", "model.wrap_jumps", f"{wj['count']} jumps > 0.5 mm; largest step {wj['largest_step']}"
          + (f"; {wj['list'][:5]}" if wj["count"] else ""))
    key = lambda s: re.sub(r"\s*\([^)]*\)", "", s)
    now = {key(s): s for s in cur["arms"]["list"]}; was = {key(s) for s in get(base, "arms", "list") or []}
    new = [now[k] for k in now if k not in was]; gone = [k for k in was if k not in now]
    V.add("FAIL" if new else "PASS", "model.arms.signs", f"{len(now)} violations, {len(now) - len(new)} already in the baseline"
          + (f"; NEW: {new}" if new else ""))
    if gone:
        V.add("BETTER", "model.arms.signs", f"no longer violated: {gone}")
    for f, v in cur["arms"]["edc_pip_mean_mm"].items():
        b = get(base, "arms", "edc_pip_mean_mm", f)
        if b is None or abs(v - b) <= 0.3:
            V.add("PASS" if b is not None else "CHANGED", f"model.arms.edc_pip.{f}", f"{v} mm (baseline {b})")
        else:   # the EDC must extend the PIP: a less negative arm is a weaker extensor
            V.add("FAIL" if v > b else "CHANGED", f"model.arms.edc_pip.{f}", f"{v} mm (baseline {b}, tol 0.3)")
    for f, v in cur["holdable"].items():
        V.num(f"model.not_holdable.{f}", v, get(base, "holdable", f), 1)
    # Elson's test: with the PIP at 90 deg the lateral bands must be clearly slack (EDC's DIP extension at most half of
    # the straight finger's; the model before the slack gave 103-105 %) and no slacker-to-tighter drift beyond 5 points
    # from the baseline. The literature says "lax" with no figure, so 50 % is a guard, not a measurement
    for f, v in (cur.get("terminal") or {}).items():
        b = get(base, "terminal", f, "ratio")
        bad = v["ratio"] > 0.5 or (b is not None and v["ratio"] > b + 0.05)
        V.add("FAIL" if bad else "PASS", f"model.terminal.{f}",
              f"EDC DIP extension at PIP 90: {v['pip90_nm']} N·m = {v['ratio']:.0%} of PIP 0 ({v['pip0_nm']}); limit 50%"
              + (f", baseline {b:.0%} +5" if b is not None else ""))


def compare_page(cur, base, V):
    if not cur.get("ok") or cur.get("errors"):
        V.add("FAIL", "page.errors", f"ok={cur.get('ok')} errors={cur.get('errors', [])[:5]}")
    else:
        V.add("PASS", "page.errors", "no errors")
    if "fingers" not in cur:
        return
    for k, v in cur["structure"].items():
        b = get(base, "structure", k)
        V.add("PASS" if v == b else "FAIL", f"page.structure.{k}", f"{v} (baseline {b})")
    for start, fs in cur["fingers"].items():
        for f, v in fs.items():
            n = f"page.fingers.{start}.{f}"
            b = get(base, "fingers", start, f) or {}
            V.num(f"{n}.missed", v["missed"], b.get("missed"), 1)
            V.num(f"{n}.hooks_missed", v["hooks_missed"], b.get("hooks_missed"), 0)
            if b.get("err_mean"):
                worst = max(c - p for c, p in zip(v["err_mean"], b["err_mean"]))
                V.add("FAIL" if worst > 3 else "PASS", f"{n}.err_mean", f"{v['err_mean']} deg (baseline {b['err_mean']}, tol +3)")
    for g, v in cur["gestures"].items():
        b = get(base, "gestures", g) or {}
        V.num(f"page.gesture.{g}.err_mean", v["err_mean"], b.get("err_mean"), 1.0)
        V.num(f"page.gesture.{g}.err_max", v["err_max"], b.get("err_max"), 5.0)
        lim = max(1e-6, 100 * (b.get("kkt") or 0))
        V.add("FAIL" if v["kkt"] > lim or v["iters"] >= 60 else "PASS", f"page.gesture.{g}.solver",
              f"KKT {v['kkt']} (limit {lim:.1e}), {v['iters']} iterations (limit 60)")
    for kg, v in cur["dumbbell"].items():
        b = get(base, "dumbbell", kg) or {}
        V.num(f"page.dumbbell.{kg}.lift_cm", v["lift_cm"], b.get("lift_cm"), 2.0, worse="down")
    for k, v in cur["trauma"].items():
        b = get(base, "trauma", k) or {}
        if v["nan"]:
            V.add("FAIL", f"page.trauma.{k}", "NaN in the state")
        top = ", ".join(f"{i} {r:.0%}" for i, r in v.get("top", []))
        # an outcome within 10 % of a threshold flips with small model changes (the fall did, 488-562 N against 500):
        # say so, so a CHANGED there is read as fragile rather than as a real change
        near = [f"{i} {r:.0%}" for i, r in v.get("top", []) if 0.9 <= r < 1.1]
        if v["injured"] != b.get("injured"):
            V.add("CHANGED", f"page.trauma.{k}", f"injured {v['injured']} (baseline {b.get('injured')}); {v['msg']}; highest {top}")
        elif near:
            V.add("CHANGED", f"page.trauma.{k}", f"injured {v['injured']}, but within 10 % of a threshold: {', '.join(near)} (fragile)")
        else:
            V.add("PASS", f"page.trauma.{k}", f"injured {v['injured']}; highest {top}")
    # blood network: fixed ranges (rest must not drift; refill presses must not ratchet; hyperaemia as in the literature)
    bl = cur.get("blood")
    if bl:
        r, c, h = bl["rest"], bl["crt"], bl["hyperaemia"]
        V.add("PASS" if abs(r["flow_pct"] - 100) <= 2 and r["max_dilation"] <= 1.02 else "FAIL", "page.blood.rest",
              f"flow after 2 min {r['flow_pct']}% (100 +-2), max dilation {r['max_dilation']} (<= 1.02)")
        spread = max(c["min_pct"]) - min(c["min_pct"])
        ok = spread <= 2 and all(t is not None and 0.8 <= t <= 3.5 for t in c["refill_s"]) and max(c["after_20s_pct"]) <= 160
        V.add("PASS" if ok else "FAIL", "page.blood.refill",
              f"pressed to {c['min_pct']}% (spread <= 2), refill {c['refill_s']} s (0.8-3.5), 20 s after {c['after_20s_pct']}% (<= 160)")
        b_ = h["back_within_10pct_s"]
        V.add("PASS" if 2 <= h["peak_x"] <= 4.5 and b_ is not None and 150 <= b_ <= 400 else "FAIL", "page.blood.hyperaemia",
              f"peak {h['peak_x']}x (2-4.5), back within 10% after {b_} s (150-400)")
        V.add("FAIL" if bl["nan"] else "PASS", "page.blood.nan", "NaN" if bl["nan"] else "finite")
    # muscle fatigue with blood: fixed ranges from the literature (see public/fatigue.js)
    fa = cur.get("fatigue")
    if fa:
        e50, e10 = fa["e50"], fa["e10"]
        V.add("PASS" if 50 <= e50[0] <= 150 and e50[1] >= 0.9 * e50[0] else "FAIL", "page.fatigue.endurance50",
              f"50 % of max held {e50[0]:.0f} s with flow, {e50[1]:.0f} s occluded (grip 1-2 min; same curves above 60 %, Royce 1958)")
        V.add("PASS" if e10[1] <= 0.8 * e10[0] else "FAIL", "page.fatigue.endurance10",
              f"10 % of max held {e10[0]:.0f} s with flow, {e10[1]:.0f} s occluded (flow matters at low force)")
        rc = fa["recovery"]
        V.add("PASS" if rc["flow"] >= 0.3 and rc["occluded"] <= 0.01 and rc["hyperaemia"] >= rc["flow"] else "FAIL", "page.fatigue.recovery",
              f"3 min after exhaustion: +{100 * rc['flow']:.0f} points with flow, +{100 * rc['occluded']:.1f} occluded, +{100 * rc['hyperaemia']:.0f} hyperaemic")
        V.add("PASS" if fa["rest_avail"] >= 0.98 else "FAIL", "page.fatigue.rest", f"10 min at rest: {100 * fa['rest_avail']:.1f} % available")
        nv = fa["nerve"]
        V.add("PASS" if nv["m25"] >= 0.99 and nv["m50"] <= 0.01 and nv["back10"] >= 0.9 else "FAIL", "page.fatigue.nerve",
              f"motor ceiling {100 * nv['m25']:.0f} % at 25 min of ischaemia, {100 * nv['m50']:.0f} % at 50 min, {100 * nv['back10']:.0f} % 10 min after release")
        pg = fa["page"]
        ok = max(pg["cuff"].values()) <= 0.2 and pg["released"]["forearm"] >= 1.0 and not fa["nan"]
        V.add("PASS" if ok else "FAIL", "page.fatigue.cuff",
              "muscle supply under a 250 mmHg cuff " + ", ".join(f"{k} {100 * v:.0f} %" for k, v in pg["cuff"].items()) +
              "; 8 s after release " + ", ".join(f"{k} {100 * v:.0f} %" for k, v in pg["released"].items()))
    # webcam lifecycle: absolute checks (camera released, nothing left behind), no baseline needed
    for k, v in (cur.get("webcam") or {}).items():
        V.add("PASS" if v["ok"] else "FAIL", f"page.webcam.{k}", v["detail"])


# ------------------------------------------------------------------ main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--model", default=str(PUBLIC / "model" / "myohand_r.xml"))
    ap.add_argument("--skip-model", action="store_true"); ap.add_argument("--skip-page", action="store_true")
    ap.add_argument("--update", action="store_true", help="write this run into tests/baseline.json")
    ap.add_argument("--headed", action="store_true"); ap.add_argument("--browser")
    ap.add_argument("--timeout", type=int, default=1500)
    ap.add_argument("--verbose", action="store_true", help="print PASS rows too")
    a = ap.parse_args()
    model = Path(a.model).resolve()
    if not model.exists():
        raise SystemExit(f"model not found: {model}")
    base = json.loads(BASELINE.read_text(encoding="utf-8")) if BASELINE.exists() else {}
    cur = {"model_file": rel(model)}
    V = Verdicts()
    if not a.skip_model:
        sys.path.insert(0, str(HERE))
        import regress_model
        t0 = time.time(); cur["model"] = regress_model.run(model)
        print(f"model: done in {time.time() - t0:.1f} s", flush=True)
        compare_model(cur["model"], base.get("model", {}), V)
    if not a.skip_page:
        cur["page"] = run_page(model, a.timeout, a.headed, a.browser)
        compare_page(cur["page"], base.get("page", {}), V)

    counts = {s: sum(r["status"] == s for r in V.rows) for s in ("PASS", "BETTER", "CHANGED", "FAIL")}
    for r in V.rows:
        if a.verbose or r["status"] != "PASS":
            print(f"{r['status']:8s} {r['check']:42s} {r['detail']}")
    print(f"\n{counts['PASS']} pass, {counts['BETTER']} better, {counts['CHANGED']} changed, {counts['FAIL']} FAIL"
          + ("" if base else "  (no baseline yet: run with --update)"))
    REPORT.write_text(json.dumps({"time": time.strftime("%Y-%m-%d %H:%M:%S"), "counts": counts, "verdicts": V.rows, "metrics": cur}, indent=1), encoding="utf-8")
    if a.update:
        for k in ("model", "page"):
            if k in cur:
                base[k] = cur[k]
        base["updated"] = time.strftime("%Y-%m-%d %H:%M:%S"); base["model_file"] = rel(model)
        BASELINE.write_text(json.dumps(base, indent=1), encoding="utf-8")
        print(f"baseline written: {BASELINE}")
    sys.exit(1 if counts["FAIL"] and not a.update else 0)


if __name__ == "__main__":
    main()
