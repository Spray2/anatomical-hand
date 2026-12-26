# Roadmap and history

Goal: a hand as anatomically and physically faithful as possible, running in real time in a web page — bones,
tendons, muscles, soft tissue and blood obeying physics — to simulate gestures and injuries, to follow the user's own
hand from a webcam, and in the long run to become a game avatar whose injuries are physical, not scripted.

The detailed method, numbers and sources for every step are in [`NOTES.md`](../NOTES.md) (in Italian), one section
per stage or fix. This file is the summary.

## The six stages (approved 2026-11-10)

| # | Stage | Status |
|---|---|---|
| 1 | Muscle-driven 3D hand | done 2026-11-11 |
| 2 | Real injuries (bone, tendon, ligament thresholds from the literature) | done 2026-11-11 |
| 3 | Soft tissue (deformable fingertip pulps) | done 2026-11-11 |
| 4 | 1D blood network, plus the visual skin coloured by perfusion (4b) | done 2026-11-12 |
| 5 | Webcam digital twin | built 2026-11-12; fingers tested on a real webcam, wrist and elbow still to be tested live |
| 6 | Game avatar | not started |

## Milestones

**2026-11-10 — stack.** MuJoCo 3.17.0 in Python and as WebAssembly in the browser (same joint angles in both; the
browser runs 21–29× faster than real time). The hand comes from MyoSim's right arm, pruned and recomposed from its XML
by `tools/compose_hand.py` (23 joints).

**Stage 1 — muscle-driven hand.** three.js page; posture goals become joint torques, then muscle activations.
Lessons: inertia-only PD gives no grip force; MyoHand lacks supinators; palm contact pads had to be added.

**Stage 2 — injuries.** Fall on the outstretched hand, hammer blow, basketball. Loads read every step: contact force
per bone, distal radius load, joint-stop torque (volar plates), muscle-tendon force. Thresholds from the literature
(volar plate values are estimates). Consequences change the model: a torn tendon transmits nothing, a torn volar plate
lets the joint hyperextend, a fracture adds pain inhibition. A stress test checked determinism, no NaN, no spurious
injuries, convergence with the time step.

**Stage 3 — soft tissue.** Five fingertip pulps as MuJoCo flexcomp, calibrated on Dallard 2018 (2 N at 1.8 mm).

**Stage 4 — blood.** `tools/compose_vessels.py` writes a network of 109 nodes, 98 vessels and 18 capillary beds;
`public/blood.js` solves a pulsatile circuit (Poiseuille resistance, Starling tube law, gravity) every 4 ms. Matches
the literature for hand flow (42 ml/min), capillary pressure, capillary refill (1.6 s) and the Allen test. Pressed
skin blanches; cuffs cause ischaemia and reactive hyperaemia; cuts bleed, with vasospasm and clotting.
**4b — skin:** one closed surface built from volumes (numpy SDF + surface nets, decimated in Blender), skinned to the
bones and coloured by the capillary beds.

**Stage 5 — webcam twin.** MediaPipe Hand Landmarker in a worker → exact inverse kinematics on the model's hinges →
goals for the muscle controller (the simulated hand follows with its own muscles, so an injury shows). Wrist from the
palm orientation; elbow and forearm twist from a second worker with Pose Landmarker; Levenberg–Marquardt contact
re-solve so touching fingers touch. Thumb intrinsic muscles added (APB, FPB, two heads of the adductor): 43 muscles.

**2026-11-12/13 — muscle paths.** Thumb paths fitted to Smutz 1998, long-finger paths to Lee et al. 2015; the
**extensor mechanism** modelled as a pulley network (central slip and lateral bands): hook postures became reachable.

**2026-11-13 — independent review and fixes.** Muscle length ranges recomputed over a joint grid (8 of 25 were wrong
in MyoSim), EDM path jump removed, the activation solver replaced by an exact box-constrained QP, lateral bands kept
dorsal, interosseous paths refitted, terminal-tendon slack, regression suite (`tests/regress.py`).

**2026-11-14.** Webcam lifecycle fixes; blood volume as a state function of pressure (no ratchets); fall threshold
case resolved (thumb posture); prior-art research ([`docs/research/similar-projects.md`](research/similar-projects.md)):
no public project combines more than two of these layers.

**2026-11-15.** Skin regenerated; tendons and vessels drawn under the skin in every pose (judged on the skin volumes,
plus the real skinned surface near the wrist); clearer trauma messages for repeated blows.

**2026-11-28 — muscles and blood.** `public/fatigue.js`: 3CC-r muscle fatigue (Frey-Law 2012, Looft 2018) with
recovery fed by each muscle's blood supply; no recovery under an occluding cuff, faster recovery in hyperaemia;
ischaemic motor nerve block after 30–46 min (Hofmeijer 2013). Endurance test in the page.

**2026-12-25 — more realistic trauma.** Distal radius threshold that follows the load's direction (2.75 kN axial, 1.45 kN
at 22.5°, Troy & Grabiner 2007), hammer up to 5 kg with a head that grows with the mass, bruises on the skin where the
hammer strikes, loads of the last blow in the injury panel. Skin colour
reworked: blood as light absorption, pallor only under the contact, blended regions, dusky bruises. Graded skin damage from the
hammer: redness, bruise, abrasion, split skin that bleeds.

**2026-12-25 — piano study (branch only).** `public/piano/`: 88 physical keys, two mirrored hands driven by their muscles,
string-and-hammer sound without samples. Plays "Ode to Joy" with both hands (78 of 78 notes, none extra) and the
opening of "Für Elise" (26 of 26, none extra). The arms have shoulder, elbow and forearm rotation (joint motors with human
strength); arm weight gives fortissimo (hammer 3.7 m/s). Open: own project or not, shoulder and elbow muscles, and
learning that generalises (a "piano course"): today every piece is practised on its own.
Later the same day the page became an application: MIDI import, automatic split between the hands and fingering
(`arrange.js`), practice in the page (`study.js`), live playback while the physics runs in a worker. Unseen pieces at first
sight: 99 % of the notes and 5-10 wrong keys; after 6-8 minutes of practice 1-3 mistakes. Then the course: endless exercises
(`exercises.js`), a small network (`course.js`, `tools/piano_course.mjs`) and simple music theory (`interpret.js`). At sight, errors
went from 19.8 to 12.2 per 100 notes, nearly all from measuring where each finger presses only its own key; the network improved rhythm
(28 to 20 ms) and loudness, not wrong keys. After practice, wrong keys are about as many as with the old hand measures. Learning from the
corrections of practice did not generalise, but looking at why they were needed did: the thumb lay across the keys. Straightened
(`HANDS[3]`): 18.5 to 12.1 errors per 100 notes at sight. Then 60 more pieces were studied (`practise` mode) and advice from piano teaching
and from measurements on pianists was tried (`HANDS[4]`: black keys near their edge when mixed with white ones, hand shaped before it lands, fingers
lifted more in fast notes): on 15 pieces never used before, 42.9 to 35.5 errors per 100 notes. Then speed (`HANDS[5]`): with the hand
still five neighbouring keys go cleanly at 8 notes a second, so the fingering now chooses the position of the hand first (`fingerByRisk`), with
the fingers' reach measured again; repeated keys are let go at once, and the notes are divided again where the two hands want the same place. On 62
passages never used before: 37.0 to 31.7 errors per 100 notes; some slow pieces got worse. Then the fingering of the method books (`HANDS[6]`, `scales.js`):
scales and arpeggios in all keys use it, with the thumb passing under; the arm takes jumps more calmly and wide chords keep the thumb closer. On 54 passages
never used before: 29.4 to 25.6 errors per 100 notes. Next: fast scales (7 a second), left-hand arpeggios, wide chords, pedal. Later: the virtual player as an assistant that teaches piano.

## Open items

- Stage 5: test wrist and elbow following on a real webcam.
- Stage 6: design the game avatar (candidate: a climbing game — grip, fingertip pressure, flexor pulley rupture,
  falls). Settle the model's licence provenance first if it is commercial (see `THIRD_PARTY.md`).
- Bruises do not change colour with time and do not swell; no fingernails (they blanch when pressed) or slow the hand.
- Skin damage: the finger bruise threshold and the split on the back of the hand are estimates; only the hammer causes it.
- Distal radius threshold between and beyond the two directions computed by Troy & Grabiner 2007 is an estimate; the
  fall always has the forearm at 50°.
- Skin that folds better at the joints (a carpal bone shows through the extended-wrist crease).
- Fingertip pulps swell too much with veins occluded (bed volume unbounded above 18 mmHg).
- Model limits: wrist range ±45°, no supinators, grip limit about 3 kg.
- Validation for a publication: activations against EMG, pressure waveforms against openBF, capillary refill on real
  video.
