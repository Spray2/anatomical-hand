# Anatomical hand

A real-time, physics-based digital twin of the human hand that runs in a web page: bones, 43 muscle-tendon units,
soft fingertips, a pulsatile blood network and a skin coloured by perfusion — injured by forces, not by scripts, and
able to follow your own hand from a webcam.

Built with [MuJoCo](https://github.com/google-deepmind/mujoco) 3.17 compiled to WebAssembly and
[three.js](https://threejs.org), starting from the MyoHand model of [MyoSim](https://github.com/MyoHub/myo_sim).
No build step: a static page plus a small Python toolchain to compose the model.

> Research and learning project, not a medical device. Numbers come from the literature cited in the notes, but the
> model is not validated on individuals.

## What it does

- **Muscles that move the hand.** 23 joints, 43 Hill-type muscles (MyoHand's 39 plus four thumb intrinsics). A
  gesture becomes joint torques, then muscle activations solved exactly by a box-constrained QP. Finger and thumb
  paths are fitted to measured moment arms (Lee et al. 2015, Smutz 1998); the extensor mechanism is a pulley network
  with central slip, lateral bands and terminal-tendon slack.
- **Injuries from physics.** Fall on the outstretched hand, hammer blow, basketball. Each step reads the contact force
  on every bone, the distal radius load, the joint-stop torques (volar plates) and the muscle-tendon forces, and
  compares them with thresholds from the literature. Injuries change the model: a torn tendon stops pulling, a torn
  volar plate lets the joint hyperextend, a fracture brings pain inhibition, a cut bleeds.
  A hammer blow reddens, bruises, grazes or splits the skin, depending on the peak force.
- **Soft tissue.** Deformable fingertip pulps (MuJoCo flexcomp), calibrated on measured pulp stiffness.
- **Blood.** A 1D pulsatile network (109 nodes, 98 vessels, 18 capillary beds) with Poiseuille resistance, Starling
  collapse and gravity. Pressed skin blanches, capillary refill and the Allen test behave as measured, a cuff causes
  ischaemia and reactive hyperaemia, a cut digital artery bleeds with vasospasm and clotting.
- **Muscles need blood.** 3CC-r muscle fatigue whose recovery is fed by each muscle's blood supply: under an
  occluding cuff tired muscles do not recover, and after about 30–46 minutes the motor nerves stop conducting.
- **Skin.** One closed surface skinned to the bones, coloured by the capillary blood under it; tendons and vessels are
  drawn under it in every pose.
- **Webcam twin.** MediaPipe hand and pose landmarks → exact inverse kinematics → goals for the muscle controller.
  The simulated hand follows with its own muscles, so an injured finger cannot follow.
- **Regression suite.** Model checks in Python plus the page scenarios in a headless browser, compared with a baseline.

## Quick start

Requirements: Python 3 (no packages needed to serve the page), a recent Chrome or Edge, internet access (three.js and
MediaPipe's JavaScript load from a CDN).

```bash
python tools/serve.py
```

Open http://127.0.0.1:8776/ . The left panel has gestures, the muscle sliders, the dumbbell, the trauma scenarios and
the webcam twin; the right panel has the circulation tests (Allen, capillary refill, compressions, cuff, cut,
endurance test) and the injury list. The webcam needs `localhost`/`127.0.0.1` or HTTPS.

## Repository layout

| Path | Contents |
|---|---|
| `public/` | the page: `index.html`, `main.js` (simulation, controller, injuries, drawing), `blood.js`, `fatigue.js`, `twin.js` + `hand-worker.js` (webcam), `regress.js` |
| `public/piano/` | `/piano/`: two hands play a physical keyboard live, from built-in pieces or a MIDI file (automatic hands, fingers and practice); model from `tools/compose_piano.py`, checked with `node tests/piano_probe.mjs`, practice without the page with `node tests/piano_study.mjs`; the piano course (exercises, small network) with `node tools/piano_course.mjs` and `python tools/piano_learn.py` |
| `public/model/` | the composed model `myohand_r.xml`, its meshes, `vessels.json`, the skin (`skin.json` + `skin.bin`) |
| `public/vendor/` | MuJoCo WebAssembly build, MediaPipe models |
| `tools/` | model composition (`compose_hand.py`, `compose_vessels.py`), path fits, skin pipeline, probes, `serve.py` |
| `tests/` | `regress.py` (runner), `regress_model.py` (model checks), `baseline.json` |
| `build/` | earlier versions of the model, kept for comparison (`tests/regress.py --model build/...`) |
| `NOTES.md` | the full lab notebook, in Italian: every stage, method, number and source |
| `docs/ROADMAP.md` | roadmap, history and open items |
| `docs/research/` | prior-art research: what exists (musculoskeletal simulators, hand models, physiology engines, injury models and games, digital humans), in Italian |

## Rebuilding the model

The page ships with a ready model; rebuild only after changing the tools.

```bash
python -m venv .venv
.venv/Scripts/python -m pip install -r requirements.txt
git clone https://github.com/MyoHub/myo_sim vendor/myo_sim
git -C vendor/myo_sim checkout e18294651445c9bd3198bfa2f5660ed64fb4ac55
.venv/Scripts/python tools/compose_hand.py
.venv/Scripts/python tools/compose_vessels.py
```

(On macOS/Linux use `.venv/bin/python`.) The skin is rebuilt with `tools/skin_primitives.py` → `skin_surface.py` →
`skin_blender.py --mesh` (Blender 5.2, headless) → `skin_weights.py`; see `NOTES.md`, "Tappa 4b".

## Regression

```bash
.venv/Scripts/python tests/regress.py          # model checks + page scenarios (several minutes)
.venv/Scripts/python tests/regress.py --update # accept the current run as the new baseline
```

The page half needs Microsoft Edge or Google Chrome installed at the default Windows paths (or pass `--browser`).
Verdicts: PASS, BETTER, CHANGED, FAIL. In a normal tab, `index.html?regress` runs the same scenarios and leaves the
result in `window.__regress`.

## Credits and licence

Code and documents: MIT © 2026 Fabrizio Venditti (`LICENSE`).

Third-party parts keep their licences (`THIRD_PARTY.md`): MuJoCo and MediaPipe (Apache-2.0), three.js (MIT), MyoSim
(Apache-2.0). **The hand model derives from MyoSim's MyoHand, which states it derives from the MoBL-ARMS model
(SimTK use agreement) and 2nd-Hand; check `THIRD_PARTY.md` before any commercial reuse of the model data.**
