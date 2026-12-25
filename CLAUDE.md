# CLAUDE.md

Real-time, physics-based digital twin of the human hand in a web page (MuJoCo 3.17 WebAssembly + three.js), built
from MyoSim's MyoHand. What it does and how to run it: `README.md`. Everything done so far, with methods, numbers and
sources: `NOTES.md` (Italian lab notebook, one section per stage or fix). Status and open items: `docs/ROADMAP.md`.
Prior-art research: `docs/research/`. Read `docs/ROADMAP.md` and the end of `NOTES.md` before substantial work.

## Working with the user

- The user is Italian: reply in Italian. Code, comments and README in English; UI text in the page and `NOTES.md` in
  Italian.
- Do not install anything (Python packages, drivers, Blender, browsers) without asking first. Downloading data or
  papers needed for the project is allowed.
- If a step fails twice with the same error, stop and report the traceback; do not loop.
- Use absolute paths in scripts. Blender (5.2, headless, only for `tools/skin_blender.py`) always runs with
  `-b --factory-startup --python-exit-code 1`.
- Ask before pushing to GitHub (public repo `Spray2/anatomical-hand`). Commits go out as "Fabrizio Venditti" with the
  GitHub noreply address (already set in this repo's local git config); never put the user's email in a commit or file.
- Licence: MIT © Fabrizio Venditti. Keep company brands and names of the user's private repositories out of the repo.

## Environment

- Python: `.venv\Scripts\python.exe` (Python 3.13, `mujoco==3.17.0`, numpy). The Python MuJoCo version must stay equal
  to the WebAssembly build in `public/vendor/mujoco` (3.17.0); MyoSim needs mujoco < 4.
- Page: `python tools/serve.py` → http://127.0.0.1:8776/ (preview config `hand-web` in `.claude/launch.json`).
  three.js and MediaPipe's JS come from cdn.jsdelivr.net.
- Rebuilding the model needs MyoSim cloned in `vendor/myo_sim` (commit in README). Do not run MyoSim's own Python:
  `tools/compose_hand.py` recomposes the hand from its XML with the mujoco package only.

## Rules that keep the model honest

- After every change to the model, the controller, injuries, blood or fatigue, run the regression:
  `.venv\Scripts\python.exe tests\regress.py` (model checks ~5 s, page scenarios 5–15 min in headless Edge/Chrome).
  Never run two regressions at once (they slow each other badly). `--update` accepts a run as the new baseline: only
  after explaining every CHANGED line. `--skip-page` for the quick half.
- Numbers come from the literature, with the source in a code comment and in `NOTES.md`; say when a value is an
  estimate. Add a `NOTES.md` section for each change (what, why, results, what is not done).
- Keep backups of replaced model files in `build/` (e.g. `myohand_r.<name>_v1.xml`).
- When editing a JS file, bump its `?v=` cache-buster where it is imported (`index.html` → `main.js`; `main.js` →
  `blood.js`, `fatigue.js`, `twin.js`, `regress.js`).

## Page internals worth knowing

- `window.__app` exposes the simulation: `run(secs)` steps without rendering, `tick(dt)`, `setGesture`,
  `startTrauma`, `startSequence(endure)`, `healAll`, `resetAll`, `INJ()`, `blood()`, `fat()`, `shellSDF`, `kkt()`.
- In the in-app browser pane: when the pane is hidden `requestAnimationFrame` stops, so drive `__app.run`/`tick`
  yourself; the pane runs JS about 4× slower than Chrome (timings and real-time factors are pessimistic); the webcam
  is blocked (test the twin in the user's Chrome); a screenshot can show the previous frame (render, wait one frame).
- Never call `.delete()` on `data.warning` (it aborts the wasm).
- Muscle limits in the controller: `m.cap` (pain inhibition) and `m.avail` (fatigue/ischaemia) both cap the QP bound.
- The model's hand meshes and muscle data derive from MyoHand, which states it derives from MoBL-ARMS (SimTK use
  agreement): see `THIRD_PARTY.md` before any commercial use (relevant for the planned game avatar).
