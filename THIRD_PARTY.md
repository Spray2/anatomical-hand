# Third-party components

The project's own code and documents are MIT licensed (see `LICENSE`). These parts come from others and keep their
own terms.

## Bundled in this repository

| What | Where | License | Source |
|---|---|---|---|
| MuJoCo 3.17.0, WebAssembly build | `public/vendor/mujoco/` | Apache-2.0 | npm `@mujoco/mujoco` 3.17.0, Google DeepMind, https://github.com/google-deepmind/mujoco |
| MediaPipe Hand Landmarker and Pose Landmarker (lite) models | `public/vendor/mediapipe/*.task` | Apache-2.0 | Google, https://ai.google.dev/edge/mediapipe |
| Bone meshes of the hand and forearm | `public/model/meshes/` | Apache-2.0 (as declared by MyoSim; copy of its license in `public/model/LICENSE-myo_sim.txt`) | MyoSim / MyoHand, https://github.com/MyoHub/myo_sim |
| Muscle and tendon data of the composed model | `public/model/myohand_r.xml`, `build/*.xml` | derived from MyoSim (Apache-2.0), modified by this project (see `NOTES.md`) | as above |

### Provenance of the hand model: read before reusing it

MyoSim's files are labelled Apache-2.0, but `models/arm/README_hand.md` in MyoSim states that MyoHand is "derived from
the MoBL upper-extremity OpenSim model and the 2nd-Hand model":

- MoBL-ARMS Upper Extremity Dynamic Model (Holzbaur et al. 2005, doi:10.1007/s10439-005-3320-7),
  https://simtk.org/projects/upexdyn/ — distributed on SimTK under its own use agreement, which may restrict
  commercial use;
- 2nd-Hand, https://simtk.org/projects/hand_muscle — distributed under an MIT use agreement.

Whether those terms carry over to MyoHand-derived data (the meshes and muscle parameters here) has not been settled.
If you plan a commercial use, check the SimTK agreements or ask the MoBL-ARMS and MyoHub authors first. The research
notes in `docs/research/similar-projects.md` (section on risks) discuss this.

## Loaded at run time from a CDN (not bundled)

| What | License | Source |
|---|---|---|
| three.js r186 | MIT | https://threejs.org, via cdn.jsdelivr.net |
| MediaPipe Tasks Vision 0.10.14 (JS + WASM) | Apache-2.0 | npm `@mediapipe/tasks-vision`, via cdn.jsdelivr.net |

## Used to rebuild, not bundled

| What | License | Source |
|---|---|---|
| MyoSim (cloned into `vendor/myo_sim`, commit `e18294651445c9bd3198bfa2f5660ed64fb4ac55`) | Apache-2.0 (see the provenance note above) | https://github.com/MyoHub/myo_sim |
| Blender 5.2 (one step of the skin pipeline) | GPL-3.0 | https://www.blender.org |
