# Musculoskeletal simulation platforms and muscle-control AI (landscape as of 2026-11)

Scope note: the research ran on 2026-11-14 with about 20 search and fetch calls. Facts marked **[verified]** come from pages fetched or search results returned in that session. Facts marked **[not re-verified]** come from canonical project URLs known before the session and were not re-checked then, so treat their versions and dates as needing confirmation. Where a fetched page did not show the year of a release, these notes say so.

---

## Q1. Catalogue: what exists, what it covers, muscle counts and models, real-time capability, license, maintenance

### Takeaway
The open, maintained ecosystem has settled on MuJoCo: MyoSuite/MyoSim (Apache-2.0, MyoSuite v3.1.0 released 11 Nov, the year is not shown but is most likely 2026), MS-Human-700 (700 muscle-tendon units), MuscleMimic (416 muscles) and MS-Emulator (700 muscle-tendon units on MuJoCo Warp). OpenSim (Apache-2.0) remains the offline reference for biomechanics accuracy. SCONE/Hyfydy matches EMG better than MuJoCo/MyoSim in a September 2026 benchmark. The closest hand model to ours is MyoHand: 23 DoF, 39 muscles, in MuJoCo.

### Cited findings

#### MyoSuite / MyoSim / MyoHand / MyoArm / MyoLeg (MyoHub; MuJoCo)
- MyoSim model table **[verified]**:

  | Model | DoF | Muscles | Status |
  |---|---|---|---|
  | MyoHand | 23 | 39 | Stable |
  | MyoArm | 38 | 63 | Stable |
  | MyoLeg | 29 | 80 | Stable |
  | MyoTorso (MyoBack) | 18 | 210 | Stable |
  | MyoFullBody | 123 | 416 | Stable |
  | MyoLeg26 | 18 | 26 | Beta |
  | MyoFinger | 4 | 5 | Legacy |
  | MyoElbow | 2 | 6 | Legacy |

  The models are licensed Apache 2.0. The GitHub Releases section is empty, so model versions are tracked through the myosuite pins (myo-sim 0.2.4/0.2.5). — [MyoHub/myo_sim](https://github.com/MyoHub/myo_sim)
- The latest MyoSuite release is **v3.1.0, dated 11 Nov**. The release page shows no year; given the sequence below it is most likely 2026. **[verified]**
  - It adds `myoMimic-v0`, a multi-clip full-body motion-tracking task, and a "myoSuperMimic" training project.
  - It adds DynSyn muscle synergies, inverse dynamics and static optimization, and uncertainty bands on muscle estimates.
  - It adds a Blender rendering CLI and a Blender muscle atlas for the arm, hand and multi-body models.
  - It adds ChaseTag 1v1 tasks.
  - It moves to myo-sim 0.2.4 and then 0.2.5.
  - It keeps the `[mjx]` extra pinned below MuJoCo 4.

  — [MyoSuite releases](https://github.com/MyoHub/myosuite/releases)
- **v3.0.0 (11 Oct)** added uv installation, MJX environment updates, versioned baseline checkpoints, ONNX export for vision policies, and muscle-command wrappers for **noise, fatigue, reafferentation and sarcopenia**. **v2.12.0** was released on 23 Apr. **[verified]** — [MyoSuite releases](https://github.com/MyoHub/myosuite/releases)
- The MyoSuite platform paper is Caggiano et al. 2022, "MyoSuite: A contact-rich simulation suite for musculoskeletal motor control". **[not re-verified]** — [arXiv 2205.13600](https://arxiv.org/abs/2205.13600)
- MyoDex learns a generalizable prior for dexterous manipulation with MyoHand (ICML 2023). **[not re-verified]** — [arXiv 2309.03130](https://arxiv.org/abs/2309.03130)

#### MyoChallenge (NeurIPS competitions built on MyoSuite)
- **2025** was the fourth edition and had two tracks **[verified]**:
  - Table tennis, using an upper-body model (arm, hand and trunk).
  - A soccer penalty kick with a full-body model, including a goalkeeper variant.
  - Almost 70 teams made more than 560 submissions. The playoff phase added variations to the environments.
  - The results paper, "MyoChallenge 2025: A New Benchmark for Human Athletic Intelligence", was posted to arXiv in May 2026 and appears as a NeurIPS 2026 poster.

  — [arXiv 2605.15650](https://arxiv.org/abs/2605.15650); [NeurIPS 2025 competition page](https://neurips.cc/virtual/2025/competition/127726); [NeurIPS 2026 poster](https://neurips.cc/virtual/2026/poster/138899); [UTwente news](https://www.utwente.nl/en/robotics/news-events/2025/10/616384/myochallenge-2025)
- Earlier editions **[not re-verified]**:
  - 2022: MyoHand die reorientation and Baoding balls.
  - 2023: MyoArm object relocation, plus MyoLeg chase-tag locomotion.
  - 2024: prosthesis-assisted bimanual manipulation, and locomotion with a prosthetic leg.

  — [MyoSuite site](https://sites.google.com/view/myosuite)

#### OpenSim, OpenSim Moco, OpenSim Creator
- **OpenSim** **[verified]**:
  - It is open-source musculoskeletal modeling and simulation software covering inverse kinematics, forward dynamics, muscle actuators, ligaments, compliant contact and controllers.
  - It is built on Simbody, with a C++ API, under the Apache License 2.0.
  - The project describes itself as "used by thousands of researchers ... for over 15 years".

  — [opensim.stanford.edu](https://opensim.stanford.edu/); [NMBL software page](https://nmbl.stanford.edu/software-and-models-for-the-scientific-community/)
- **OpenSimRT** is a real-time framework for OpenSim (inverse kinematics and inverse dynamics). A 2025 paper combines it with ROS and wearable sensors; it is not browser-based. **[verified, from the search snippet]** — [arXiv 2507.20049](https://arxiv.org/abs/2507.20049v1)
- **OpenSim Creator** (Computational Biomechanics Lab, TU Delft) **[verified]**:
  - The latest release is **0.8.0, dated 10 Jul**; the page does not show the year.
  - 0.8.0 adds a `warping_penalty` parameter to the mesh and model warpers, plus portable Linux `.tar.xz` builds.
  - 0.7.3 (27 Mar) improved rendering of `Scholz2015GeometryPath`.
  - 0.7.2 (19 Feb) added coordinate-line visualization and an OPynSim update.
  - The release notes do not mention a web or WASM build.

  — [opensim-creator releases](https://github.com/ComputationalBiomechanicsLab/opensim-creator/releases)
- **OpenSim Moco** is direct-collocation optimal control, part of OpenSim since 4.1. It is offline, not real-time (Dembia et al. 2020, PLoS Comput Biol). **[not re-verified]** — [opensim-org/opensim-moco](https://github.com/opensim-org/opensim-moco)
- **OpenSim hand and wrist model**: McFarland et al. 2022/2023 (IEEE TBME), "A musculoskeletal model of the hand and wrist capable of simulating functional tasks", describes **43 musculotendon actuators**, the same muscle count as our twin. **[not re-verified: the title and count are from memory; confirm the DOI before citing]** — [PubMed search](https://pubmed.ncbi.nlm.nih.gov/?term=McFarland+musculoskeletal+model+hand+wrist+functional+tasks)

#### SCONE + Hyfydy (Thomas Geijtenbeek)
- SCONE is an open-source neuromuscular modeling and optimization program. It needs a simulator backend, either OpenSim or Hyfydy. **[verified]** — [arXiv 2609.21909](https://arxiv.org/abs/2609.21909); [80.lv](https://80.lv/articles/neat-real-time-interaction-with-musculoskeletal-model)
- Hyfydy's speed **[verified]**:
  - It aims for "OpenSim's accuracy at MuJoCo's simulation speed".
  - It uses an error-controlled integrator running at about 7000 Hz.
  - A 35-DoF upper-body model with 120 muscle-tendon actuators ran at about 20x real time (secondary source).
  - A forum post claims it is "100x faster than OpenSim"; that figure is unverified.

  — [80.lv real-time interaction](https://80.lv/articles/neat-real-time-interaction-with-musculoskeletal-model); [80.lv upper body](https://80.lv/articles/full-upper-body-biomechanical-model-learned-to-reach-with-scone-hyfydy); [arXiv 2609.21909](https://arxiv.org/abs/2609.21909); [SimTK forum](https://simtk.org/plugins/phpBB/viewtopic.php?p=51951)
- **"Beyond Kinematics"** (Ahmad, Borden, Tucker; arXiv, 18 Sep 2026; submitted to ICRA 2027) compares SCONE/Hyfydy with MuJoCo/MyoSim for muscle-driven imitation learning. **[verified]**
  - The two produce similar kinematics.
  - Hyfydy's activations match EMG better: pooled RMSE 0.164 and r 0.40, against RMSE 0.344 and r 0.11 for MuJoCo.
  - The authors conclude that both need work to bring physiological realism to GPU-parallel simulation.

  — [arXiv 2609.21909](https://arxiv.org/abs/2609.21909)
- Hyfydy is commercial software and SCONE is open source. **[not re-verified]** — [hyfydy.com](https://hyfydy.com); [scone.software](https://scone.software)

#### Full-body MuJoCo models, 2023–2026
- **MS-Human-700** (Tsinghua, Sui lab; ICRA 2024) **[verified]**:
  - 90 segments, 206 joints and **700 muscle-tendon units**, with a hierarchical deep-RL locomotion controller.
  - The Hugging Face release is MuJoCo-based, under Apache-2.0. Tasks include walking, stairs, perturbation recovery and a farmer's-walk variant.
  - A manipulation variant uses **81 muscle actuators**.
  - The paper says the largest open model before it had 552 muscles.

  — [arXiv 2312.05473](https://arxiv.org/abs/2312.05473); [HF BAAI/MS-Human-700](https://huggingface.co/BAAI/MS-Human-700)
- **MuscleMimic** (Mathis lab, EPFL; arXiv 2603.25544, March 2026) **[verified]**:
  - MyoBimanualArm: fixed base, 126 muscles, 54 DoF.
  - MyoFullBody: free root, 416 muscles, 72 DoF.
  - The backend is MuJoCo Warp with JAX JIT, supporting "thousands of parallel environments"; no throughput figure is given.
  - The code is Apache-2.0. The latest news entry is from 2026-06 and adds a C3D browser viewer.
  - There is a Hugging Face Space (amathislab/musclemimic_space).

  — [GitHub amathislab/musclemimic](https://github.com/amathislab/musclemimic); [arXiv 2603.25544](https://arxiv.org/abs/2603.25544); [musclemimic_models](https://github.com/amathislab/musclemimic_models)
- **MS-Emulator** ("Scaling Whole-Body Human Musculoskeletal Behavior Emulation for Specificity and Diversity", arXiv 2603.29332, March 2026): a whole-body model with 700 muscle-tendon units, compiled into GPU kernels with MuJoCo Warp so that thousands of rollouts run in parallel on one GPU. **[verified, from the search snippet]** — [arXiv 2603.29332](https://arxiv.org/html/2603.29332)
- **MSK-Bench** (arXiv 2609.26872, 22 Sep 2026; Sui, Liu, Zhao and others) **[verified]**:
  - 22 full-body tasks covering posture, locomotion and contact-rich interaction.
  - 5 control paradigms: RL, agentic reward tuning, latent-action RL, imitation priors, and residual adaptation.
  - Physiology metrics: activation cost, joint smoothness and similarity to the EMG envelope.
  - Finding: higher task success does not imply better physiological agreement.
  - The muscle count and simulator are not stated in the abstract.

  — [arXiv 2609.26872](https://arxiv.org/abs/2609.26872)
- **KINESIS** (arXiv 2503.14637): motion imitation for musculoskeletal locomotion. **[verified: title only]** — [arXiv 2503.14637](https://arxiv.org/pdf/2503.14637)
- "Motion Control of High-Dimensional Musculoskeletal Systems with Hierarchical Model-Based Planning" (arXiv 2505.08238) is model-based planning, not RL. **[verified: title only]** — [arXiv 2505.08238](https://arxiv.org/pdf/2505.08238)
- "Learning Realistic Athletic Sprinting Without Demonstrations". **[verified: title only]** — [arXiv 2609.11083](https://arxiv.org/pdf/2609.11083)
- **KinTwin** (Northwestern / Shirley Ryan AbilityLab; arXiv 2505.13436, May 2025) **[verified]**:
  - PPO goal-conditioned imitation with torque-driven and muscle-driven whole-body models; the muscle model has 92 lower-limb muscles.
  - Trained on 34 hours of data from 467 participants, including people with movement impairments.
  - Runs on GPU via MuJoCo MJX.
  - Ground reaction forces were validated against an instrumented walkway.
  - The dataset is proprietary.

  — [arXiv 2505.13436](https://arxiv.org/abs/2505.13436)

#### SIGGRAPH line of muscle-actuated characters
- **MASS**: Lee, Park, Lee, Lee, "Scalable muscle-actuated human simulation and control", ACM TOG 2019 (SIGGRAPH). It is the base of the models used by Generative GaitNet and MuscleVAE. **[verified]** — [MuscleVAE arXiv 2312.07340](https://arxiv.org/abs/2312.07340)
- MASS code is DART-based. **[not re-verified]** — [github.com/lsw9021/MASS](https://github.com/lsw9021/MASS)
- **Generative GaitNet** (Park et al., SIGGRAPH 2022) controls a full-body model with **304 Hill-type musculotendons**. It generates healthy and pathological gaits in **real-time** physics simulation. **[verified]** — [SIGGRAPH history](https://history.siggraph.org/?p=128432)
- **MuscleVAE** (Feng, Xu, Liu, PKU; SIGGRAPH Asia 2023) is a VAE generative controller, model-based in the ControlVAE style. It adds **fatigue dynamics (the 3CC-r model)** to the Hill muscle and controls in muscle space with PD. Its model derives from MASS. **[verified]** — [arXiv 2312.07340](https://arxiv.org/abs/2312.07340); [SIGGRAPH history](https://history.siggraph.org/?p=214403)

#### RL methods for high-dimensional muscles
- **DEP-RL** (Schumacher et al., ICLR 2023) explores with differential extrinsic plasticity and uses MyoSuite and Hyfydy models. **[not re-verified]** — [arXiv 2206.00484](https://arxiv.org/abs/2206.00484); [martius-lab/depRL](https://github.com/martius-lab/depRL)
- **Lattice** (Chiappa et al., NeurIPS 2023) is latent exploration and was a MyoChallenge winner. **[not re-verified]** — [arXiv 2305.20065](https://arxiv.org/abs/2305.20065)

#### Optimal-control toolkits
- **Bioptim** is a Python optimal-control framework for biomechanics built on biorbd and CasADi, with an MIT license. It is offline, except for its moving-horizon estimation variants. **[not re-verified]** — [pyomeca/bioptim](https://github.com/pyomeca/bioptim)

#### Commercial and other platforms
- **AnyBody Modeling System** (AnyBody Technology, Denmark) is commercial. It does inverse-dynamics muscle recruitment with the AMMR body-model repository and runs offline. **[not re-verified]** — [anybodytech.com](https://www.anybodytech.com)
- **ArtiSynth** (UBC) is Java, BSD-licensed, and couples multibody dynamics with FEM soft tissue and FEM muscles. It is used for the jaw, tongue, face, airway and other regions. **[not re-verified]** — [artisynth.org](https://www.artisynth.org)
- **LifeMOD** is a biomechanics plugin for MSC Adams. Its current status was not found. **[not re-verified]** — [lifemodeler.com](http://www.lifemodeler.com)
- **Ziva VFX / Ziva Dynamics** does FEM muscle, fat and skin simulation for film characters and was acquired by Unity in 2022. Its current product status was not verified. **[not re-verified]** — [unity.com](https://unity.com)

#### SMPL-family body models with anatomical skeletons
- **SKEL** (Keller et al., SIGGRAPH Asia 2023) **[verified]**:
  - Re-rigs SMPL with a biomechanical skeleton built in OpenSim, using 46 pose parameters against SMPL's 72.
  - Femur and tibia joint errors are about 1–3 cm, against 6–9 cm for SMPL.
  - The hands are rigid.
  - It has **no muscles**.

  — [arXiv 2509.06607](https://arxiv.org/pdf/2509.06607); [skel.is.tue.mpg.de](https://skel.is.tue.mpg.de)
- **OSSO** infers a skeleton inside a body shape. It does not model forearm supination. **[verified]** — [osso.is.tue.mpg.de](https://osso.is.tue.mpg.de/)
- **SMPL2AddBiomechanics** converts SMPL motion into an OpenSim `.osim` model and `.mot` motion. **[verified]** — [GitHub](https://github.com/MarilynKeller/SMPL2AddBiomechanics)

#### Hand-specific soft-tissue models
- **PhysHand** (Pacific Graphics 2024, built on the NIMBLE hand model) is a layered skin-flesh-skeleton hand. It uses a tetrahedral flesh layer and SDF contact to reduce penetration. Real-time performance is not reported in the summaries seen. **[verified]** — [arXiv 2409.05143](https://arxiv.org/pdf/2409.05143); [EG diglib](https://diglib.eg.org/handle/10.2312/pg20241289)
- A 2025 review of finite-element finger and hand soft-tissue models (Biomech Model Mechanobiol) frames the core trade-off: visual realism under the tight time limits of real-time rendering, usually reached by simplifying the tissue layers. **[verified, from the search snippet]** — [PMC12162383 PDF](https://rcastoragev2.blob.core.windows.net/37694b0a48ab971fed406c995c8af900/10237_2025_Article_1943.PMC12162383.pdf)
- A 2025 conference paper describes a dynamic digital hand model. It combines surface models, inverse kinematics and FEM soft tissue in **Ziva VFX**, validated against motion capture, scans and sEMG. Real-time capability is not stated. **[verified, from the search snippet]** — [CMS conferences](https://openaccess-api.cms-conferences.org/articles/download/978-1-964867-86-1_25)

#### Native muscle support in general physics engines
- MuJoCo has a built-in Hill-like muscle actuator (`gaintype/biastype="muscle"`) with tendon routing via sites and wrapping. This is what MyoSim uses. **[not re-verified]** — [MuJoCo docs: Muscles](https://mujoco.readthedocs.io/en/stable/modeling.html#muscles)
- dm_control, PyBullet and Brax have no dedicated Hill-muscle library of their own. Muscle work on GPU goes through MJX or MuJoCo Warp (KinTwin uses MJX; MuscleMimic and MS-Emulator use Warp). **[verified for the projects cited above; "no dedicated library" is from search absence]**

### Inferences
- MyoSuite's latest release (v3.1.0, 11 Nov) together with v3.0.0 (11 Oct) suggests very active maintenance in late 2026. Both release pages omit the year, so the dates are inferred from their order.
- OpenSim Creator 0.8.0 (10 Jul) is most likely 2026, given the 0.7.x series in February and March. The year was not shown.
- In 2026 the field moved toward GPU-parallel training on MuJoCo Warp (MuscleMimic, MS-Emulator) and toward physiological validation (MSK-Bench, Beyond Kinematics). Real-time interactive digital twins are not the focus.
- No platform found combines a detailed hand (more than 39 muscles, extensor mechanism) with QP-based activation solving in real time.

### Gaps
- "Lernaean" and "BioMotion" (as SMPL musculoskeletal models) were not found in the time available.
- The exact muscle count of the MASS model was not verified.
- License, last release and pricing were not verified for AnyBody, ArtiSynth, LifeMOD, Hyfydy, SCONE or Bioptim.
- Ziva VFX's status after the Unity acquisition (whether it is still sold) was not verified.
- No peer-reviewed speed benchmark of Hyfydy against OpenSim against MuJoCo was found. All Hyfydy speed numbers are secondary.
- Release years for OpenSim Creator 0.8.0 and MyoSuite v3.1.0 are not shown on the release pages.

---

## Q2. Which have run in a web browser (WebAssembly / WebGL)?

### Takeaway
Only MuJoCo-based musculoskeletal models have documented browser runs, through community WASM ports: MyoHub's own `myosuite_demo`, and the mjswan and muwanx frameworks that list MyoSuite demos. No OpenSim or Simbody WebAssembly build was found.

### Cited findings
- **MyoHub/myosuite_demo** is "an interactive demonstration of the Musculoskeletal Models of the MyoSuite framework", forked from mujoco_wasm, MIT-licensed, with 72 commits. The repo page gives no live URL and no MuJoCo version, and does not show whether muscles are controlled or only displayed. **[verified]** — [GitHub MyoHub/myosuite_demo](https://github.com/MyoHub/myosuite_demo)
- **mjswan** (Apache-2.0) runs MuJoCo in the browser and lists a MyoSuite live demo. It is built on mujoco wasm, onnxruntime and three.js, so it can run ONNX policies in the page, and installs via pip or npm. **[verified]** — [mjswan docs](https://mjswan.readthedocs.io/); [PyPI mjswan](https://pypi.org/project/mjswan/0.5.7/)
- **muwanx** ("MUjoco WAsm + oNnX") also lists a MyoSuite demo, built on mujoco wasm, ONNX runtime and three.js. **[verified]** — [PyPI muwanx](https://pypi.org/project/muwanx/)
- **zalo/mujoco_wasm** is the base port providing MuJoCo in the browser via WebAssembly and JS bindings; the search summary cites MuJoCo 3.3.8. **MuJoCo WASM Play** is a static viewer in the browser that mirrors the Simulate app. **[verified, from the search snippet]** — [zalo/mujoco_wasm](https://github.com/zalo/mujoco_wasm); [MuJoCo WASM Play](https://mujoco-wasm-play.readthedocs.io)
- **MuscleMimic** ships a C3D web viewer (marker viewing, SMPL-X fitting and retargeting in the browser). This is browser tooling for motion data, not muscle simulation in the browser. **[verified]** — [GitHub amathislab/musclemimic](https://github.com/amathislab/musclemimic)
- **OpenSim**: searches for an OpenSim WebAssembly or browser build returned nothing relevant. OpenSim Creator's release notes do not mention a web build. **[verified, absence]** — [OpenSim search context](https://opensim.stanford.edu/); [opensim-creator releases](https://github.com/ComputationalBiomechanicsLab/opensim-creator/releases)
- OpenCap (Stanford) is a web and smartphone markerless capture service. It processes with OpenSim on servers and visualizes in the browser; the muscle simulation runs offline on the server. **[not re-verified]** — [opencap.ai](https://www.opencap.ai)

### Inferences
- The browser-based musculoskeletal projects found (myosuite_demo, mjswan, muwanx) are viewers or players for existing models and RL policies (ONNX). None was described as doing real-time optimization of muscle activations (such as QP static optimization), injury evaluation, or soft-tissue and blood coupling in the browser.

### Gaps
- Whether myosuite_demo has a live page, which MuJoCo version it uses, and whether it activates muscles was not visible on the repo page.
- Whether official MuJoCo releases (3.x) now ship WASM bindings was not verified in this session.
- No browser build of ArtiSynth, AnyBody, Hyfydy or Bioptim was found; none is expected, but this was not explicitly searched.

---

## Q3. Which couple muscles with soft tissue, contact injuries, or blood/physiology?

### Takeaway
Soft-tissue coupling exists in FEM-based tools: ArtiSynth, Ziva VFX, and research hand models such as PhysHand. Physiology coupling in the RL simulators is limited to muscle fatigue and sarcopenia (MyoSuite wrappers, MuscleVAE's 3CC-r). Injury modelling appears as offline predictive simulation (for example, ACL landing). No platform was found that couples muscles with a blood or vascular network.

### Cited findings
- MyoSuite v3.0.0 adds muscle-command wrappers for **fatigue** and **sarcopenia**, as well as noise and reafferentation. **[verified]** — [MyoSuite releases](https://github.com/MyoHub/myosuite/releases)
- MuscleVAE adds **fatigue dynamics (3CC-r)** to its Hill muscles. **[verified]** — [arXiv 2312.07340](https://arxiv.org/abs/2312.07340)
- Generative GaitNet generates **pathological gaits** across anatomical conditions. **[verified]** — [SIGGRAPH history](https://history.siggraph.org/?p=128432)
- KinTwin replicates impaired movement from clinical data. **[verified]** — [arXiv 2505.13436](https://arxiv.org/abs/2505.13436)
- Injury: a predictive simulation of single-leg landing for **ACL injury risk** factors exists (arXiv 2202.13749). Only the title was seen; the simulator stack was not confirmed. **[verified: title only]** — [arXiv 2202.13749](https://arxiv.org/pdf/2202.13749)
- Soft tissue:
  - PhysHand uses a tetrahedral flesh layer with SDF contact. **[verified]** — [arXiv 2409.05143](https://arxiv.org/pdf/2409.05143)
  - The Ziva VFX hand model (2025) is FEM soft tissue validated against sEMG. **[verified]** — [CMS conferences](https://openaccess-api.cms-conferences.org/articles/download/978-1-964867-86-1_25)
  - ArtiSynth couples FEM soft tissue with muscles. **[not re-verified]** — [artisynth.org](https://www.artisynth.org)
- MSK-Bench uses physiology-oriented metrics (activation cost, EMG similarity). These are evaluation metrics, not physiological coupling. **[verified]** — [arXiv 2609.26872](https://arxiv.org/abs/2609.26872)

### Inferences
- Blood flow coupled with muscles, injury thresholds applied live, and fingertip soft tissue (MuJoCo flexcomp) in one real-time browser hand appears to have no direct precedent among the platforms found. That is based on absence in these searches, not proof of absence.

### Gaps
- No source found on muscle–vascular or blood coupling in any musculoskeletal simulator. Searches were not exhaustive; a dedicated search ("muscle perfusion simulation", "hemodynamics musculoskeletal coupling") is recommended.
- Tendon-rupture and finger-injury thresholds inside simulators (as opposed to literature tables) were not found.

---

## Q4. Real-time vs offline

### Takeaway
MuJoCo-based models (MyoSuite, MS-Human-700, MuscleMimic) and Hyfydy run in real time or faster than real time; with GPUs, MuJoCo Warp and MJX run thousands of environments in parallel. OpenSim forward dynamics, Moco, AnyBody, Bioptim and FEM soft-tissue models are offline tools. OpenSimRT provides real-time inverse kinematics and inverse dynamics.

### Cited findings
- Hyfydy: about 20x real time for a 120-muscle, 35-DoF upper body (secondary source); its integrator runs at about 7000 Hz. — [80.lv](https://80.lv/articles/full-upper-body-biomechanical-model-learned-to-reach-with-scone-hyfydy); [arXiv 2609.21909](https://arxiv.org/abs/2609.21909)
- Generative GaitNet: real-time physics simulation with 304 musculotendons. — [SIGGRAPH history](https://history.siggraph.org/?p=128432)
- GPU-parallel training **[verified]**:
  - MuscleMimic: "thousands of parallel environments" on MuJoCo Warp. — [GitHub](https://github.com/amathislab/musclemimic)
  - MS-Emulator: thousands of rollouts on one GPU. — [arXiv 2603.29332](https://arxiv.org/html/2603.29332)
  - KinTwin: on MJX. — [arXiv 2505.13436](https://arxiv.org/abs/2505.13436)
- OpenSimRT: a real-time framework with ROS and wearables. — [arXiv 2507.20049](https://arxiv.org/abs/2507.20049v1)
- FEM hand soft tissue: a 2019 FEM hand model needed about 1 hour to compute 1 minute of motion. — [News-Medical 2019](https://www.news-medical.net/news/20190927/Hope-for-an-artificial-hand-with-new-simulation.aspx)
- The 2025 review states the real-time constraint forces simplified tissue models. — [PMC12162383](https://rcastoragev2.blob.core.windows.net/37694b0a48ab971fed406c995c8af900/10237_2025_Article_1943.PMC12162383.pdf)
- Browser real-time: MyoSuite models run interactively in WASM (myosuite_demo, mjswan, muwanx). No frame rates were reported. — [myosuite_demo](https://github.com/MyoHub/myosuite_demo); [mjswan](https://mjswan.readthedocs.io/)

### Inferences
- A comparison grid, compiled from the findings above:

  | Platform | Body coverage | Muscles | Real-time | Browser | License / status |
  |---|---|---|---|---|---|
  | MyoSuite/MyoSim | hand, arm, leg, torso, full body | 39 / 63 / 80 / 210 / 416 | yes (CPU), GPU via MJX | community WASM demos | Apache-2.0; v3.1.0, 11 Nov (year inferred 2026) |
  | MS-Human-700 | full body (+ manipulation variant) | 700 (81 in manipulation variant) | MuJoCo speed (figure not reported) | no | Apache-2.0 |
  | MuscleMimic | bimanual upper body; full body | 126; 416 | GPU training (Warp) | C3D viewer only | Apache-2.0; news entry 2026-06 |
  | MS-Emulator | full body | 700 | GPU (Warp) | no | arXiv March 2026 |
  | KinTwin | full body (muscle legs) | 92 in the legs | GPU (MJX) | no | preprint, proprietary data |
  | OpenSim + Moco | any (user models) | model-dependent | offline (OpenSimRT for real-time IK/ID) | no WASM found | Apache-2.0 |
  | OpenSim Creator | model editing and visualization | — | interactive GUI | no | 0.8.0, 10 Jul |
  | SCONE / Hyfydy | gait, upper body | e.g. 120 | about 20x real time | no | SCONE open source / Hyfydy commercial [not re-verified] |
  | MASS / Gen. GaitNet / MuscleVAE | full body | 304 (GaitNet) | real-time (GaitNet) | no | research code |
  | SKEL / OSSO | skeleton only | 0 | — | no | research license |
  | PhysHand / Ziva hand | hand soft tissue | — | not reported | no | research / commercial |

### Gaps
- Measured real-time factors for MyoHand, MyoArm and MyoFullBody on CPU and in WASM were not found.
- Measured speed of MS-Human-700 was not found.
