# Hand biomechanical models, hand digital twins and camera-to-musculoskeletal pipelines (state as of 2026-11-14)

Scope note: about 20 search and fetch calls. Every fact below has a URL. Items the brief named that I could not verify this pass are listed under "Gaps"; nothing about them is stated as fact. "Older" means the last activity was before 2024.

## (a) Anatomical and biomechanical hand models: what exists and what each covers

### Takeaway
The open hand models people actually use are OpenSim models (ARMS/McFarland 2021, Mirakhorlo 2018, Lee 2015 index finger) and MyoHand (MyoSuite, MuJoCo, Apache-2.0, derived from OpenSim). None of the whole-hand models includes the lateral bands of the extensor mechanism as a network. OpenSim cannot give one muscle-tendon path several insertions. The extensor mechanism is modelled in detail only in single-finger static or FE models (Valero-Cuevas lab, Dogadov 2023/2025, FE-multibody cosimulation). A May 2026 bioRxiv paper (Murray lab, with R. J. Cotton) is the closest match to our project. It found that muscle-driven tracking of video-captured hand motion fails at the IP joints unless the extensor paths are made dual-inserting.

### Cited Findings

**ARMS Lab wrist-hand model (McFarland, Binder-Markey, Nichols, Wohlman, de Bruin, Murray), OpenSim**
- 23 independent DOF: finger IP flex/ext, finger MCP flex/ext and ab/adduction, thumb MCP flex/ext, thumb CMC flex/ext and ab/adduction, coupled ring/little CMC flexion, wrist flex/ext and radial/ulnar deviation. It has passive joint properties. — [SimTK ARMS hand model](https://simtk.org/projects/arms_hand_model)
- 43 Hill-type muscle-tendon actuators covering the intrinsic and extrinsic hand muscles and the primary wrist muscles. Tutorials cover maximal grip, maximal pinch, active and passive hand opening. Grip and pinch are simulated by forward dynamics with simulated annealing (offline). — [SimTK ARMS hand model](https://simtk.org/projects/arms_hand_model)
- The SimTK page does not describe how the extensor mechanism is modelled. — [SimTK ARMS hand model](https://simtk.org/projects/arms_hand_model)
- License: a "Custom Use Agreement" (not OSI). Last updated 2021-12-30. Download is ARMS_Wrist_Hand_Model_4.3.zip. The preprint is bioRxiv 10.1101/2021.12.28.474357, later published (PMC). — [SimTK](https://simtk.org/projects/arms_hand_model); [bioRxiv](https://www.biorxiv.org/content/10.1101/2021.12.28.474357.full.pdf); [PMC10650739](https://pmc.ncbi.nlm.nih.gov/articles/PMC10650739/)
- Status: older (2021 model). It is still the base of the 2026 work below (same lab).

**Mirakhorlo et al. 2018, "A musculoskeletal model of the hand and wrist: model definition and evaluation" (TU Delft), OpenSim**
- Built from one consistent anatomical data set of a single cadaver. The motivation was Goislard de Monsabert et al. 2018, who showed that mixing data sources can produce errors of up to 180% in computed muscle forces. — [ETH AnyBody hand paper (cites both)](https://www.research-collection.ethz.ch/server/api/core/bitstreams/1d81f582-d52f-48af-9e60-4cc3e7abba93/content); [Semantic Scholar](https://www.semanticscholar.org/paper/A-musculoskeletal-model-of-the-hand-and-wrist:-and-Mirakhorlo-Beek/5d10d08f74467ddd88108aa52e435a472c615d33)
- Medial bands are modelled. Lateral bands are omitted because "the lateral bands require multiple insertions for a single muscle-tendon unit path model, which is not feasible in OpenSim". — [Tandfonline full article](https://www.tandfonline.com/doi/full/10.1080/10255842.2018.1490952); [TU Delft open-access PDF](https://pure.tudelft.nl/ws/files/47004633/A_musculoskeletal_model_of_the_hand_and_wrist_model_definition_and_evaluation.pdf)
- Status: older (2018). Open-access paper (TU Delft repository).

**Lee, Asakawa, Dennerlein, Jindrich 2015, OpenSim index finger attachments**
- Title: "Extrinsic and intrinsic index finger muscle attachments in an OpenSim upper-extremity model". I could not get the full text, so its extensor details are unverified. — [search result listing via ResearchGate/McMaster](https://prod-ms-be.lib.mcmaster.ca/server/api/core/bitstreams/0a3bf505-c00b-498d-8cc6-b7a8e113feca/content)
- A McMaster thesis added extensor mechanism components to an existing OpenSim index finger model with 4 DOF and 7 muscles. It notes that five muscles insert into the index extensor mechanism. — [McMaster thesis](https://prod-ms-be.lib.mcmaster.ca/server/api/core/bitstreams/0a3bf505-c00b-498d-8cc6-b7a8e113feca/content)
- Goislard de Monsabert's "intrinsic" index finger model has 4 DOF and 7 muscles, "with a 14 component extensor mechanism". Related work is on arXiv 2306.12842 (force-length and finger force capacity). — [McMaster thesis quoting the abstract](https://prod-ms-be.lib.mcmaster.ca/server/api/core/bitstreams/0a3bf505-c00b-498d-8cc6-b7a8e113feca/content); [arXiv 2306.12842](https://arxiv.org/pdf/2306.12842)

**MyoHand (MyoSuite / MyoSim, MuJoCo)**
- MyoSuite license is Apache-2.0. The repo mentions "MyoSuite 3", MuscleMimic full-body and bimanual policies (motion from AMASS, retargeted with GMR), and a separate `myo-sim` models package on PyPI. No MediaPipe or browser support is mentioned. — [GitHub MyoHub/myosuite](https://github.com/MyoHub/myosuite)
- MyoHand: 23 joints, 39 muscles in the original MyoSuite paper, built by adapting OpenSim models to MuJoCo. A later paper cites 38 muscles (conflicting count). — [MyoSuite paper, PMLR v168](https://proceedings.mlr.press/v168/caggiano22a/caggiano22a.pdf); [MUSIC arXiv 2604.23886](https://arxiv.org/pdf/2604.23886)
- MyoSuite release v3.1.0 is a PR in the repo. — [PR #684](https://github.com/MyoHub/myosuite/pull/684)
- An open PR adds "streaming kinematics and computed muscle control" to methods/biomech. It reports about 5.8° max joint error for the final variant, and larger errors when MuJoCo contacts replace estimated contacts. Merge status not confirmed. — [PR #644](https://github.com/MyoHub/myosuite/pull/644)
- MUSIC (2026) says MyoHand shows larger tracking errors than their enhanced model, especially at the thumb and pinky fingertips. — [MUSIC arXiv 2604.23886](https://arxiv.org/pdf/2604.23886)

**MUSIC: Learning Muscle-Driven Dexterous Hand Control (Xu, Ye, Sun, Ding, Schumann, C. K. Liu; arXiv 2026-04-26)**
- Hierarchical RL: single-hand policies output muscle-tendon activations while tracking a large reference motion dataset. These are distilled into VAE latent spaces, and high-level policies play bimanual piano from score note events. It uses "an enhanced musculoskeletal hand model with finer finger control" in MuJoCo, and compares activations with human EMG. No code repo is linked. The paper is CC BY 4.0, and the project page is pei-xu.github.io/music. — [arXiv abs](https://arxiv.org/abs/2604.23886); [HTML](https://arxiv.org/html/2604.23886)
- Offline RL training, physics in MuJoCo. Not browser.

**emg2tendon (arXiv 2508.08269, 2025)**
- Maps sEMG to tendon control in musculoskeletal hands (EMG-driven, not camera-driven). — [arXiv 2508.08269](https://arxiv.org/pdf/2508.08269)
- Related: "Neural Control and Learning of Simulated Hand Movements With an EMG-Based Closed-Loop Interface" (arXiv 2603.07364, 2026). — [arXiv 2603.07364](https://arxiv.org/html/2603.07364)

**AnyBody detailed hand model (ETH Zurich, CMBBE 2020/2021)**
- A new detailed hand model built on the skeletal hand in the AnyBody repository, for prevention and rehabilitation questions. AnyBody uses inverse dynamics. — [Tandfonline](https://www.tandfonline.com/doi/full/10.1080/10255842.2020.1851367); [ETH Research Collection PDF](https://www.research-collection.ethz.ch/server/api/core/bitstreams/1d81f582-d52f-48af-9e60-4cc3e7abba93/content)
- The authors call the finger extensor mechanism an area for improvement: its passive tension under elongation is omitted in inverse dynamics. — [ETH PDF](https://www.research-collection.ethz.ch/server/api/core/bitstreams/1d81f582-d52f-48af-9e60-4cc3e7abba93/content)
- A Leap Motion controller has been used to drive an AnyBody hand for musculoskeletal inverse-dynamics simulation (offline, commercial software). — [PMC7915795, "Hand Motion Capture from a 3D Leap Motion Controller for a Musculoskeletal Dynamic Simulation"](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC7915795/)
- Status: older (2020/2021). AnyBody is commercial.

**Sueda, Kaufman, Pai 2008, "Musculotendon Simulation for Hand Animation" (SIGGRAPH 2008, UBC)**
- Strand-based musculotendon simulation that adds secondary motion to keyframed hand animation, so animators keep their usual workflow. — [PDF, UBC](https://www.cs.ubc.ca/labs/sensorimotor/projects/hands_sig08/SuedaKaufmanPai08.pdf); [ResearchGate](https://www.researchgate.net/publication/220184356_Musculotendon_simulation_for_hand_animation)
- Status: older (2008). Graphics, offline.
- Related: Lee et al., SIGGRAPH 2018, "Dexterous manipulation and control with volumetric muscles" (cited in MUSIC's references). — [MUSIC references](https://arxiv.org/html/2604.23886)
- Related: "Differentiable Simulation of Inertial Musculotendons" (arXiv 2202.02344, 2022). — [arXiv](https://arxiv.org/pdf/2202.02344)

**"Simulation of Hand Anatomy Using Medical Imaging" (ACM ToG / SIGGRAPH Asia 2022)**
- An MRI-based simulation of hand anatomy (bones, soft tissue) in ACM Transactions on Graphics. — [ACM DL 10.1145/3550454.3555486](https://dl.acm.org/doi/10.1145/3550454.3555486)
- Status: older (2022). Authors and details not fetched (see Gaps).

**NIMBLE: A Non-rigid Hand Model with Bones and Muscles (Li et al., ShanghaiTech, ACM ToG 2022)**
- Built from the MRI-Hand dataset with annotated muscles, bones and skin. It has 20 bone meshes (triangles), 24 anatomical muscles clustered into 7 muscle groups (tetrahedral), and a tetrahedral skin mesh. It learns shape blend shapes, pose blend shapes and a joint regressor, plus a photometric skin texture and wrinkle capture. Its uses are modelling, rendering and visual inference. It is a parametric model: muscles deform with pose but produce no force, so it is not muscle-driven. — [arXiv 2202.04533](https://arxiv.org/abs/2202.04533)
- Status: older (2022). Code license not verified.

**PIANO: Parametric Hand Bone Model from MRI (arXiv 2106.10893, 2021)**
- A SMPL/MANO-style template and kinematic structure for the internal hand bones. MANO captures the outer surface, while PIANO estimates the inner structure. — [arXiv 2106.10893](https://arxiv.org/pdf/2106.10893)
- Status: older (2021).

**MS-MANO + BioPR (Xie et al., CVPR 2024)**
- Adds a musculoskeletal layer to MANO: muscle and tendon dynamics drive the skeleton and impose physiological torque constraints. Muscle data comes from MyoHand through a MyoHand-bone to MANO-joint mapping. BioPR is a simulation-in-the-loop pose refinement with an MLP, benchmarked on DexYCB and OakInk. — [arXiv 2404.10227](https://arxiv.org/abs/2404.10227); [CVF open access](https://openaccess.thecvf.com/content/CVPR2024/papers/Xie_MS-MANO_Enabling_Hand_Pose_Tracking_with_Biomechanical_Constraints_CVPR_2024_paper.pdf); [project slides](https://ms-mano.robotflow.ai/slides.pdf)
- This is the closest computer-vision precedent for "image hand tracking + MyoHand muscles". It is a pose-refinement method, not an interactive twin.

**Extensor mechanism models (Valero-Cuevas lab and successors)**
- Valero-Cuevas et al., IEEE TBME 2007 (vol. 54 no. 11): a simulation environment that coevolves extensor-network topology and parameter values. — [valerolab PDF](https://valerolab.org/Papers/Valero-Cuevas_TBME%20Model_Topology_2008.pdf)
- PLoS ONE 2014, "Biomechanical Analysis of the Human Finger Extensor Mechanism during Isometric Pressing": compares a minimal finger model with a full model with an extensor tendon network (joint contact forces, intrinsic and extrinsic muscle forces). — [PLoS ONE](https://journals.plos.org/plosone/article?id=10.1371%2Fjournal.pone.0094533); [PMC3986208](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC3986208/)
- Dogadov, Valero-Cuevas et al. ("The Bundles of Intercrossing Fibers of the Extensor Mechanism of the Fingers Greatly Influence the Transmission of Muscle Forces"): bioRxiv 2023, arXiv 2507.15389, and Int J Numer Meth Biomed Eng 2025. Allows "simulating tendinous structures with arbitrary topologies and finger postures for static force analysis". The intercrossing fibre bundles change force transmission significantly, depending on posture. — [Wiley IJNMBE 2025](https://onlinelibrary.wiley.com/doi/10.1002/cnm.70068); [arXiv 2507.15389](https://arxiv.org/pdf/2507.15389); [valerolab PDF](https://valerolab.org/Papers/2023_dogadov_bundles_of_fibers.pdf)
- J Biomech 2017, "The biomechanical model of the long finger extensor mechanism and its parametric identification". Its review cites Sachdeva et al. 2015 among models that treat ligaments as separate elements or constraints. Sachdeva 2015 itself was not fetched. — [ScienceDirect](https://www.sciencedirect.com/science/article/abs/pii/S0021929017302439)
- "Cosimulation of the Index Finger Extensor Apparatus with Finite Element and Musculoskeletal Models" (2023): an FE extensor apparatus coupled to a multibody musculoskeletal model. It keeps the multi-insertion behaviour while staying efficient enough for dynamics. — [PMC10528231](https://pmc.ncbi.nlm.nih.gov/articles/PMC10528231/)
- Neuromuscular stochastic optimal control of a tendon-driven index finger model (Theodorou, Valero-Cuevas, ACC 2011). — [valerolab PDF](https://valerolab.org/Papers/EvangelosACC11.pdf)

**Muscle-driven hand simulations emphasize the critical role of the extensor mechanism (Carvajal, Firouzabadi, Rizzoglio, Darbhe, Cotton, Miller, Murray; bioRxiv 2026-05-14)**
- 23-DOF musculoskeletal hand model, with muscle-driven tracking by direct collocation (offline). Data: 7 participants performing ASL gestures, captured with a "computer vision-based motion capture approach". — [bioRxiv 10.64898/2026.05.11.723556](https://www.biorxiv.org/content/10.64898/2026.05.11.723556v1)
- Findings: proximal joints tracked accurately. IP joints tracked significantly worse, with a consistent flexion bias. Making the extensor paths "dual-inserting" improved distal accuracy and lowered predicted middle-finger EDC activation, validated against EMG in a single participant. — [bioRxiv full PDF](https://www.biorxiv.org/content/10.64898/2026.05.11.723556v1.full.pdf)
- The full text says they modified "a popular open-source musculoskeletal hand model", but the page does not name it. — [bioRxiv PDF](https://www.biorxiv.org/content/10.64898/2026.05.11.723556v1.full.pdf)

**Hand digital-twin projects 2025–2026**
- Zhao, Lu, Zhu, Li, Yi, "Multi-Rigid-Body Approximation of Human Hands with Application to Digital Twin" (arXiv 2512.07359, Dec 2025, ICBSR'25). A personalized MANO model from optical mocap is converted to a URDF with anatomically consistent joint axes, for "real-time physics simulation". RL policies replay human demos. No muscles. Paper CC BY 4.0, no code link. — [arXiv 2512.07359](https://arxiv.org/abs/2512.07359)
- "Framework of a multiscale data-driven digital twin of the musculoskeletal system" (arXiv 2506.11821, June 2025): mocap + ultrasound + EMG + imaging. Real-time demos are mainly spine, not hand. — [arXiv 2506.11821](https://arxiv.org/abs/2506.11821)
- Review: "Digital twin systems for musculoskeletal applications: A current concepts review" (KSSTA 2025). Its examples are mostly lower limb and spine. — [orbilu PDF](https://orbilu.uni.lu/bitstream/10993/67699/1/ArticleDinizGrimmGarciaetalKSSTA2025Digitaltwinsformusculoskeletalapplications.pdf)
- Thumb muscle groups for lateral pinch and surgical restoration of grasp after neurologic impairment (tendon-transfer motivation; bioRxiv 2024). — [bioRxiv 2024.09.04.611328](https://www.biorxiv.org/content/10.1101/2024.09.04.611328.full.pdf)
- Tendon transfer surgery simulation is a standard OpenSim tutorial (upper extremity, not a dedicated hand surgery simulator). — [SimTK Tutorial 2 PDF](https://simtk.org/docman/view.php/325/996/Tutorial2.pdf); [OpenSim Orthopaedics docs](https://opensimconfluence.atlassian.net/wiki/spaces/OpenSim/pages/99614726/Orthopaedics)
- Robotics tendon-driven hands (not anatomical): Aero Hand Open, MuJoCo, 16 hinge joints, 20 spatial tendons, 7 actuators (arXiv 2608.28578, 2026). — [arXiv 2608.28578](https://arxiv.org/abs/2608.28578)

### Inferences
- ARMS and our model both have 43 muscles, but ARMS's 43 includes wrist muscles, while ours is MyoHand's 39 plus 4 thumb intrinsics. The two sets are probably not the same and should be compared muscle by muscle.
- What sets our project apart, as far as these sources show, is a whole-hand, real-time, muscle-driven extensor pulley network with lateral bands and terminal tendon slack. Whole-hand OpenSim and AnyBody models omit or simplify the lateral bands. Detailed extensor networks exist only as single-finger static or FE models. The May 2026 Murray/Cotton preprint independently reaches the conclusion we encountered: muscle-driven IP tracking needs multi-insertion extensors.
- NIMBLE, PIANO and MS-MANO are vision and graphics hand models. NIMBLE's muscles are geometric. MS-MANO borrows MyoHand dynamics for pose refinement. None includes injuries, soft pulps or perfusion.
- I found no hand model that combines musculoskeletal dynamics with a blood or perfusion network or perfusion-coloured skin.

### Gaps
- Not verified this pass, so nothing is stated about them: Holzbaur 2005 and Saul 2015 OpenSim upper-extremity models; Tsang, Singh, Fiume 2005 "Helping hand"; a Wang et al. paper titled "Dexterous manipulation with muscle-driven hands" (I found only Lee et al. SIGGRAPH 2018, "volumetric muscles"); Sachdeva et al. 2015 winged tendon (only seen cited); ArtiSynth hand model (the search returned only an ArtiSynth spine model and a mention of hand muscle wrapping); Harih FE hand and fingertip FE models; BioHand; dedicated hand-surgery tendon-transfer planners.
- Authors of the ACM 2022 "Simulation of Hand Anatomy Using Medical Imaging" paper were not fetched. The NIMBLE code license was not checked.
- The hand model used in the May 2026 bioRxiv paper is unnamed on the abstract page. It is likely ARMS (same lab), but that is unconfirmed.
- MyoSuite latest release date and commit dates were not visible on the GitHub page.

## (b) Pipelines that drive musculoskeletal models from cameras, and whether anyone has combined hand tracking, IK and muscle-driven physics in real time, especially in a browser

### Takeaway
Camera-to-musculoskeletal pipelines are mature for the body (OpenCap, Pose2Sim) but have no articulated hand. Pose2Sim still lists "add articulated OpenSim hand" as not done. Hand-specific camera-to-muscle work is offline: direct collocation (Murray/Cotton 2026), simulation-in-the-loop pose refinement (MS-MANO 2024), RL tracking (MUSIC 2026), or glove and Leap Motion replay (hand-motion repo, AnyBody + Leap). Browser MuJoCo WASM frameworks exist (mjswan, mujoco_wasm), and one body project pairs browser PoseNet with an offline MuJoCo muscle model. I found no published project that runs webcam hand tracking, IK and muscle-driven hand physics in real time in a browser.

### Cited Findings

**OpenCap / Pose2Sim (body-level markerless to OpenSim)**
- Pose2Sim (perfanalytics) runs from 2D pose estimation to 3D OpenSim motion. Current versions support RTMPose. "Whole_body_wrist" adds 2 hand keypoints, and there is a "Hand" pose model. The roadmap item "Track hands and face, and add articulated OpenSim hand" is unchecked. Pose2Sim can use the OpenCap LSTM marker augmenter. — [GitHub pose2sim](https://github.com/perfanalytics/pose2sim)
- In the original Pose2Sim (OpenPose-based), hand movements were locked, and the accuracy paper reports no capture of wrist deviation, pronation/supination, or any hand or finger movement. — [JOSS Pose2Sim](https://joss.theoj.org/papers/10.21105/joss.04362.pdf); [MDPI Sensors 2022 Part 2](https://www.mdpi.com/1424-8220/22/7/2712)
- Single-camera markerless capture with OpenSim IK for upper-limb ADLs has been validated (arm-level, not fingers). — [PMC12416023](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC12416023/)
- Monocular markerless capture for upper-extremity reachable workspace (arXiv 2602.13176, 2026). — [arXiv 2602.13176](https://arxiv.org/pdf/2602.13176)
- A 2026 PRISMA-ScR scoping review of video-based markerless capture for clinical and rehabilitation biomechanics. — [arXiv 2609.18667](https://arxiv.org/pdf/2609.18667)
- An OpenSim hand paper mentions MediaPipe Hands as a markerless alternative but uses marker-based IK itself. — [PMC10650739 (ARMS paper)](https://pmc.ncbi.nlm.nih.gov/articles/PMC10650739/)

**Hand camera or tracker to musculoskeletal (offline)**
- Murray/Cotton 2026: computer-vision mocap of ASL gestures fed to muscle-driven direct collocation on a 23-DOF hand. — [bioRxiv](https://www.biorxiv.org/content/10.64898/2026.05.11.723556v1)
- MS-MANO/BioPR (CVPR 2024): image-based hand pose refined through MyoHand-derived muscle dynamics. — [arXiv 2404.10227](https://arxiv.org/abs/2404.10227)
- ch00vy/hand-motion (GitHub): maps Rokoko glove bones to 23 MyoHand qpos. The MuJoCo viewer follows the glove in real time (kinematic replay), and muscle control references are estimated offline. It is a personal research tool. — [GitHub ch00vy/hand-motion](https://github.com/ch00vy/hand-motion)
- Santiago23florido/Musculoskeletal-Hand-Simulation (GitHub): a musculoskeletal hand simulation repo found in the same search. Details not fetched. — [GitHub](https://github.com/Santiago23florido/Musculoskeletal-Hand-Simulation)
- MyoSuite PR #644: streaming kinematics with computed muscle control (CMC), merge status unconfirmed. — [PR #644](https://github.com/MyoHub/myosuite/pull/644)
- Leap Motion to AnyBody hand inverse dynamics. — [PMC7915795](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC7915795/)

**VR headset hand tracking**
- The Quest 2 estimates hand pose on-device with a proprietary multi-stage pipeline, and keypoints feed a hand IK model. A framework exists to validate it against optical ground truth. — [PMC10830632](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC10830632/); [bioRxiv](https://www.biorxiv.org/content/10.1101/2022.02.18.481001v1.full)
- Quest hand tracking paired with EMG for ML pose classification, with no musculoskeletal model. — [PMC11082314](https://pmc.ncbi.nlm.nih.gov/articles/PMC11082314/)
- Holo-Dex reports the Quest 2 hand pose estimator streaming at 72 Hz (robot teleoperation). — [arXiv 2210.06463](https://arxiv.org/pdf/2210.06463)
- XRoboToolkit: a cross-platform XR teleoperation framework (robots, not musculoskeletal). — [arXiv 2508.00097](https://arxiv.org/pdf/2508.00097)
- I found no paper that drives a musculoskeletal hand from Quest hand tracking (see Gaps).

**Browser / WASM**
- mjswan: MuJoCo on WebAssembly with neural-network policies (onnxruntime) and three.js, all in the browser with no server. Its news list says it was adopted for the "MuscleMimic live demo". — [GitHub ttktjmt/mjswan](https://github.com/ttktjmt/mjswan); [site](https://ttktjmt.github.io/mjswan/)
- hpssjellis/Musculoskeletal-PoseNet-Visualizer: browser PoseNet capture combined with a 700-actuator MuJoCo human (MS-Human-700). The MuJoCo part runs in Python offline, not in the browser. — [GitHub](https://github.com/hpssjellis/Musculoskeletal-PoseNet-Visualizer)
- Generic MuJoCo WASM viewers with no muscles or webcam: danieldugas/mujoco_wasm (MuJoCo 2.3.1), jurmy24/mjcf-viewer. — [mujoco_wasm](https://github.com/danieldugas/mujoco_wasm); [mjcf-viewer](https://github.com/jurmy24/mjcf-viewer)

### Inferences
- From these sources, our pipeline (MediaPipe Hand + Pose in browser, IK, box-QP muscle activations, MuJoCo WASM forward dynamics, three.js) has no published end-to-end equivalent. The nearest pieces are mjswan (browser MuJoCo plus policies; its "MuscleMimic live demo" is body-level), MS-MANO (vision plus MyoHand muscles, offline), the MyoSuite CMC PR (streaming kinematics to muscles, Python), and Murray/Cotton 2026 (video to muscle-driven hand, offline collocation).
- A real-time per-frame QP for activations, as opposed to offline CMC or collocation, appears to be uncommon in published hand work. This is inferred from the absence of results, not proven.

### Gaps
- OpenCap: I did not verify whether OpenCap added any hand or finger tracking by 2026-11 (only body-level results were seen).
- I did not find a source for "real-time muscle activation from video" for the hand, or for "EMG-free muscle estimation from hand tracking" beyond MS-MANO, MyoSuite CMC and the 2026 bioRxiv paper.
- The "MuscleMimic live demo" on mjswan was not opened, so whether it includes hands or webcam input is unknown.
- Meta Quest to MyoSuite or OpenSim hand: no source found in this pass.
