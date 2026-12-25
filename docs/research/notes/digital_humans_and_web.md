# Integrated virtual human / digital human body platforms and browser-based anatomical simulators (state as of 2026-11)

Scope note: about 19 tool calls (web search plus page fetches) on 2026-11-14. Every fact below has a URL. Where search returned only secondary coverage, the note says so. Items asked about but not verified are listed under Gaps instead of being filled in from memory.

## Multi-layer virtual human platforms: what they integrate, body coverage, real-time, browser, license, maturity

### Takeaway
No platform found integrates biomechanics, soft tissue, physiology, injury and live tracking in one real-time model. The big programmes each cover one or two layers in depth, for an organ or a population, and are offline or desktop tools. EDITH/VHT is a roadmap, not software. Dassault Living Heart is organ-level FEM. Sim4Life/ViP is anatomy plus EM/thermal/neuro physics. MyoSuite and MS-Human-700 are muscle-driven MuJoCo models for RL. NVIDIA's medical framework targets surgical robotics. Siemens Healthineers says itself that a whole-person twin "is not yet a reality".

### Cited Findings

**EU Virtual Human Twin (VHT) / EDITH (VPH Institute)**
- EDITH was a Coordination and Support Action (CSA) under the Digital Europe programme, grant 101083771, about EUR 5 M, led by the VPH Institute. Its output is a European Virtual Human Twin roadmap. Deliverable 3.2 (final draft) was published January 2025 and the "Roadmap for the European Virtual Human Twin" in October 2025 (doi 10.5281/zenodo.14769224). — [Zenodo D3.2](https://zenodo.org/records/14645647); [Zenodo roadmap](https://zenodo.org/records/14769224); [VPH Institute news](https://vph-institute.org/news/edith-csa-is-wrapping-up-the-virtual-human-twin-roadmap.html)
- The roadmap ends with 30 recommendations for stakeholders. In March 2026 the work was presented (L. Geris) as recently concluded. — [Indico talk listing, Mar 2026](https://indico.global/event/16174/contributions/145164)
- A Virtual Human Twins portal/community exists (OpenAIRE-hosted). — [dth.openaire.eu](https://dth.openaire.eu)
- In their 2024 IEEE JBHI position paper (Viceconti, De Vos, Mellone, Geris), the authors frame the VHT as a "moon-shot" and admit that digital twins in healthcare have reached clinical use in only a limited number of cases. — [Position paper PDF](https://orbi.uliege.be/bitstream/2268/313720/1/Position_Paper_From_the_Digital_Twins_in_Healthcare_to_the_Virtual_Human_Twin_A_Moon-Shot_Project_for_Digital_Health_Research.pdf)
- Maturity: a policy and roadmap document plus a community and repository infrastructure. It is not an integrated simulator. No 2026 software release was found. — sources above

**IT'IS Foundation / ZMT: Sim4Life + Virtual Population (ViP)**
- ViP V3/V4 is described as the largest library of high-resolution anatomical human models. It varies by age, sex and BMI, has more than 300 identified tissues and organs, and is supported natively in Sim4Life. — [Sim4Life Virtual Population page](https://sim4life.swiss/dive-deep-virtual-population)
- The ViP V4.0 "neuro-functionalized" models are Yoon-sun (female, 2018) and Jeduk (male, July 2019), meaning models with nerve trajectories for neurostimulation simulation. — [ZMT: Jeduk V4.0](https://zmt.swiss/news-and-events/news/sim4life/jeduk-v4-0-released); [ZMT: Yoon-sun V4.0](https://zmt.swiss/news-and-events/news/sim4life/sim4life-is-ready-for-yoon-sun-v4-0)
- Licensing: V1 models are given to academics on request. V2 are simplified CAD models with 22 tissue groups. V3 models (over 300 features) are "exclusively integrated with the Sim4Life multiphysics simulation platform". The models can be used for academic and commercial purposes under separate license agreements. — [IT'IS ViP FAQ](https://itis.swiss/virtual-population/virtual-population/faq/)
- The Sim4Life "Poser" tool reposes and morphs ViP models (V3.0 and later) with physics-based solvers. — [Sim4Life personalized anatomy](https://sim4life.swiss/personalized-anatomy)
- Layers: whole-body anatomy plus multiphysics solvers (the pages above stress EM, thermal and neuro-functionalized simulation). It is commercial desktop software, offline (not real-time), not browser-based, and the ViP models are tied to the platform. — sources above

**Dassault Systèmes: Living Heart / virtual twin of the human**
- In February 2025 (3DEXPERIENCE World, Houston) Dassault announced a beta of the next-generation Living Heart model. It can be configured for individual patients or populations, tissue properties and structure are adjustable, and it can generate "thousands of virtual patient twins" as training data for generative AI. — [3DS press release](https://www.3ds.com/newsroom/press-releases/dassault-systemes-enters-next-phase-its-living-heart-project-ai-powered-virtual-twins); [CIMdata summary](https://www.cimdata.com/en/industry-summary-articles/item/27048-dassault-systemes-enters-the-next-phase-of-its-living-heart-project-with-ai-powered-virtual-twins)
- Dassault says it is "exploring" models for liver, lungs, kidneys, joints and eyes. That is a stated intent, not a shipped product. It also published the "ENRICHMENT Playbook" on using virtual twins in medical-device trials. — [3DS press release](https://www.3ds.com/newsroom/press-releases/dassault-systemes-enters-next-phase-its-living-heart-project-ai-powered-virtual-twins)
- Fast Company named Living Heart and the ENRICHMENT Playbook among its 2025 "World Changing Ideas". — [3DS blog](https://blog.3ds.com/industries/life-sciences-healthcare/fast-company-honors-healthcare-innovation/)
- Trade press describes Dassault's long-range goal as a virtual twin of the whole human body. The heart is the most advanced piece. — [Silicon.eu](https://silicon.eu/dassault-systemes-next-big-leap-virtual-human-twins-16945.html)
- Layers: organ-level electro-mechanics and FEM (heart). It is commercial (3DEXPERIENCE/SIMULIA), offline, desktop or cloud HPC, not a real-time browser simulator. — sources above

**Siemens Healthineers: Digital Health Twin**
- Siemens Healthineers' white paper defines a health digital twin as one or more computational models built to give decision support for defined clinical questions. It states that a comprehensive digital model of an entire person is not yet a reality, though partial organ and disease models exist. — [Siemens Healthineers Digital Health Twin white paper (PDF)](https://corporate.webassets.siemens-healthineers.com/1800000007411877/eb1aa48394ff/Siemens-Healthineers-Digital-Health-Twin-Whitepaper_1800000007411877.pdf)
- Its earlier public example is a patient-specific heart twin ("John's heart"). — [Siemens Healthineers: patient twin](https://www.siemens-healthineers.com/deu/perspectives/patient-twin-johns-heart)
- The Siemens–NVIDIA collaboration that was found is industrial (Omniverse, GTC 2024), not a human-body twin. — [Siemens press release GTC24](https://news.siemens.com/en-us/siemens-nvidia-gtc24/)

**NVIDIA Isaac for Healthcare: Medical Physics Simulation (July 2026)**
- In July 2026 NVIDIA released an open-source, GPU-accelerated Medical Physics Simulation framework inside Isaac for Healthcare. The Endoluminal Simulation Module is generally available. The Surgical Simulation Module is in early access. — [NVIDIA developer blog](https://developer.nvidia.com/blog/developing-healthcare-robotics-with-gpu-native-medical-physics-simulation/); [The Next Web, 23 Jul 2026](https://thenextweb.com/news/nvidia-isaac-medical-physics-simulation-surgical-robots)
- Soft tissue uses tetrahedral meshes with position-based dynamics (distance and volume constraints). Haptic-rate simulation runs above 30 fps on one consumer GPU. Classical physics runs on Warp/Newton. A generative model, "Cosmos-H Dreams", predicts soft-tissue deformation. — [NVIDIA developer blog](https://developer.nvidia.com/blog/developing-healthcare-robotics-with-gpu-native-medical-physics-simulation/); [The Next Web](https://thenextweb.com/news/nvidia-isaac-medical-physics-simulation-surgical-robots)
- Named users and partners include CMR Surgical, Cambridge Consultants (Capgemini), J&J MedTech, Asensus (Karl Storz), Moon Surgical, Virtual Incision, Neptune Surgical and Stereotaxis. — [The Next Web](https://thenextweb.com/news/nvidia-isaac-medical-physics-simulation-surgical-robots)
- Layers: soft tissue, contact and haptics for organs and devices. It is aimed at surgical robotics, not musculoskeletal or physiological humans. No browser target was found. — sources above

**Meta: MyoSuite (musculoskeletal ML platform on MuJoCo)**
- MyoSuite (Meta AI with the University of Twente, 2022) offers physiologically accurate musculoskeletal models and tasks for ML. Meta tied it publicly to "more realistic avatars for the metaverse" (Zuckerberg quote). At launch it covered arm and hand and was reported as up to 4000x faster than other simulators. — [IEEE Spectrum](https://spectrum.ieee.org/meta-ai-biomechanics); [80.lv](https://80.lv/articles/meta-s-ai-platform-myosuite-could-help-develop-better-prosthetics)
- MyoSuite 2.0 added legs (with McGill, Northeastern and Twente). One reported demo has 80 muscles across 16 joints. — [IEEE Spectrum](https://spectrum.ieee.org/meta-ai-biomechanics)
- Secondary press (2025) says Meta's "muscle AI could power next-gen avatars". No Reality Labs avatar product with muscles was confirmed. — [Mixed News](https://mixed-news.com/en/metas-new-muscle-ai-could-power-next-gen-avatars/); [The Decoder](https://the-decoder.com/metas-new-muscle-ai-could-power-next-gen-avatars/)

**China: MS-Human-700 (Tsinghua / BAAI)**
- MS-Human-700 is a full-body musculoskeletal model with 90 rigid segments, 206 joints and 700 muscle-tendon units. It comes with hierarchical low-dimensional DRL locomotion control (Zuo, He, Shao, Sui; ICRA 2024). — [arXiv 2312.05473](https://arxiv.org/abs/2312.05473)
- Code and models are Apache-2.0. Variants include walking, farmer-walk with dumbbells, and a manipulation model with 81 muscle actuators. Project page: lnsgroup.cc/research/MS-Human-700. — [Hugging Face BAAI/MS-Human-700](https://huggingface.co/BAAI/MS-Human-700)
- Layers: bones and Hill-type muscles only (no soft tissue, physiology or injury). It runs offline or in RL training, not in a browser. — sources above

**Game and graphics research on muscle-driven characters**
- MuscleVAE (arXiv 2312.07340, CC BY 4.0) builds model-based controllers for muscle-actuated characters with VAE latent policies and simulates muscle fatigue. Authors and affiliations were not confirmed in the results. — [arXiv 2312.07340](https://arxiv.org/html/2312.07340v1)
- Ubisoft La Forge's DReCon is DRL control of physics-based characters with joint actuators, not muscles. — [Ubisoft La Forge DReCon](https://montreal.ubisoft.com/en/drecon-data-driven-responsive-control-of-physics-based-characters/)
- EA SEED's 10-year retrospective lists facial animation (Voice2Face) and other work. Muscle simulation is not mentioned. — [EA SEED 10 years](https://careers.ea.com/ea-play/news/seed-10-year-anniversary)
- MUSIC (Xu, Ye, Sun, Ding, Schumann, C. K. Liu; arXiv April 2026) builds an "enhanced musculoskeletal hand model" with RL and VAE muscle-activation policies for bimanual piano playing. Its activations are reported to align with human EMG. The paper is CC BY 4.0. Model and code license were not stated on the arXiv page. — [arXiv 2604.23886](https://arxiv.org/abs/2604.23886)

### Inferences
- The industrial "human twin" programmes (Dassault, Siemens Healthineers, Sim4Life) are organ-level or clinical-question-level, run offline at high fidelity, and are commercial. They are not real-time, not interactive and not browser-based. They do not combine musculoskeletal dynamics with perfusion and injury in one loop.
- The muscle-driven side (MyoSuite, MS-Human-700, MuscleVAE, MUSIC) is all MuJoCo- or RL-centric and covers only bones, muscles and tendons. None of them adds soft tissue, blood/physiology or injury, and none targets the browser.
- EDITH/VHT's stated vision of composable, multiscale models matches the layered architecture of the hand twin conceptually. But EDITH delivered a roadmap, not an integrated runtime.

### Gaps
- Dassault "Living Brain" and any 2026 Living Heart general-availability release were not checked in this pass.
- Meta "Codec Avatars" with muscles, or any Reality Labs musculoskeletal avatar paper at SIGGRAPH 2025/2026: none was found.
- NVIDIA Clara for human body models: none was found. Only Isaac for Healthcare (surgical and endoluminal) was confirmed.
- A Chinese "virtual human project" beyond MS-Human-700 (for example national "digital human" initiatives): not searched in enough depth.
- Twin Health / Hippocratic-type products: not researched. They are likely irrelevant (metabolic AI twins and LLM agents), but that is unverified.
- EA SEED or Ubisoft La Forge publications that use Hill-type muscles: none was found.
- Academic "full-body digital twin" projects from 2023 to 2026 beyond those above: not covered.

## Browser (WebGL/WebGPU/WASM) anatomy and biomechanics simulators: simulate or only visualise?

### Takeaway
Commercial web anatomy atlases (BioDigital Human, Zygote Body, Complete Anatomy) visualise, and at most play canned animations. "Muscle Motion" in Complete Anatomy is animation, not muscle physics. In-browser physics for biomechanics now rests on DeepMind's official MuJoCo WASM bindings (npm, canonical). zalo/mujoco_wasm has become a demo suite on top of them. OpenSim has no shipped web runtime. Only visualizers exist (OpenCap Visualizer, three.js), and a web app is planned. Browser soft-tissue surgical simulation is limited to hobby or student demos.

### Cited Findings

**MuJoCo in the browser**
- DeepMind maintains the official JavaScript/TypeScript bindings compiled to WebAssembly (npm `@mujoco/mujoco`). They ship as ESM with the .wasm, JS bindings and .d.ts. The repo has a three.js demo (`npm run dev:demo --prefix ./wasm`). The README notes development mainly on Linux/Chrome, with Windows "experimental as of November 2025". — [MuJoCo wasm README (GitHub)](https://raw.githubusercontent.com/google-deepmind/mujoco/main/wasm/README.md); [npm README @mujoco/mujoco 3.9.0 (jsDelivr)](https://cdn.jsdelivr.net/npm/@mujoco/mujoco@3.9.0/README.md); older package [mujoco@3.1.16 README](https://cdn.jsdelivr.net/npm/mujoco@3.1.16/README.md)
  - Note: the npm package-version numbering seen (3.1.16 under `mujoco`, 3.9.0 under `@mujoco/mujoco`) does not obviously match MuJoCo engine versions (3.12 cited by zalo). The exact mapping to engine 3.17 was not verified.
- zalo/mujoco_wasm (MIT, 498 stars, 55 forks, 172 commits) used to be the community WASM build. Its README now says it is "just a small demo suite" that loads MuJoCo 3.12.0 models with the official bindings. Demo: https://zalo.github.io/mujoco_wasm/. — [GitHub zalo/mujoco_wasm](https://github.com/zalo/mujoco_wasm)
- Other community layers: mjswan / muwanx (MuJoCo WASM + onnxruntime + three.js, for running policies in the browser), a React Three Fiber wrapper "mujoco-react", and MuJoCo-GS-Web (Gaussian-splat rendering, World Labs showcase). — [mjswan on PyPI](https://pypi.org/project/mjswan/0.0.10/); [muwanx docs](https://muwanx.readthedocs.io/); [three.js forum: mujoco-react](https://discourse.threejs.org/t/mujoco-react-a-react-three-fiber-wrapper-around-mujoco-js-wasm-bindings/89991); [World Labs showcase](https://www.worldlabs.ai/labs/showcase/mujoco-gs-web)

**OpenSim and the web**
- OpenSim Creator is a free, Apache-2.0 desktop GUI to build, edit and simulate OpenSim models (JOSS paper, 9 Jan 2026). — [JOSS 10.21105/joss.08284](https://joss.theoj.org/papers/10.21105/joss.08284); [opensimcreator.com](https://opensimcreator.com)
- OpenSim documentation says the team "will work on making OpenSim accessible via a web app" with tighter integration with OpenCap and AddBiomechanics. This is a plan, not shipped. — [OpenSim documentation (Confluence)](https://opensimconfluence.atlassian.net/wiki/x/iAAqAw)
- OpenCap Visualizer (Vue.js + three.js) plays back .osim models, .mot/.json kinematics, .trc markers and force .mot files in the browser. Live at visualizer.opencap.ai. It visualises; it does not simulate. — [opencap-visualizer repo mirror](https://gh.r-mj.com/Seeeeeyo/opencap-visualizer)

**Commercial web anatomy platforms**
- BioDigital Human runs in the browser with more than 14,000 anatomical structures. Physiology, pathology and procedure content is animated. Select "3D interactives" on physiology may enter the base platform. Other content is proprietary to clients. No physics simulation is documented. — [BioDigital content standards](https://www.biodigital.com/p/content-standards-and-development-process); [BioDigital Human product](https://www.biodigital.com/product/the-biodigital-human)
- Zygote Body (formerly Google Body, which shut down in 2011) is a WebGL anatomy viewer with no plug-ins. It visualises only. — [Education World review](https://www.educationworld.com/a_tech/site-review/zygote-body.shtml)
- Complete Anatomy (Elsevier/3D4Medical) has dissectible male and female models. "Muscle Motion" is described as letting users "set the body moving" for orthopaedics, which is animated motion with no documented muscle physics. A web version exists (Complete Anatomy for Web flyer, June 2026). — [Elsevier product page](https://www.elsevier.com/products/complete-anatomy); [3D4Medical upgrade guide](https://3d4medical.com/zh-hans/support/complete-anatomy/upgrade-guide-ea5); [Complete Anatomy for Web flyer (PDF)](https://facultyhub.elsevier.com/en/wp-content/uploads/sites/29/2026/06/Complete-Anatomy-for-Web-Flyer.pdf)

**WebGPU and browser soft tissue / surgical**
- A hobby demo (April 2025) runs real-time tetrahedral FEM soft bodies in the browser with three.js's WebGPU renderer and compute shaders. The author notes WebGPU is not yet enabled by default everywhere. — [r/GraphicsProgramming thread (mirror)](https://redlib.hackliberty.org/r/GraphicsProgramming/comments/1kbe2ar/realtime_softbody_simulation_in_the_browser_with)
- arXiv 2605.19737 (May 2026) is a client-side WebGPU architecture for interactive MRI "digital twins" (volume rendering, time to first pixel under 920 ms). It does not deform tissue. — [arXiv 2605.19737](https://arxiv.org/abs/2605.19737)
- A student Babylon.js (WebGL2) surgical-practice web app has organ models and collision detection. Soft-tissue physics is not described. — [Mintlify docs page](https://www.mintlify.com/No-Country-simulation/S02-26-Equipo-24-Web-App-Development/features/simulation)

### Inferences
- The browser-physics stack the hand twin uses (official MuJoCo WASM + three.js, no build step) is the current mainstream route. It is the same base as zalo's demos, mjswan and clonehand. No WebGL/WebGPU anatomy product was found that runs musculoskeletal dynamics with soft tissue and physiology.
- The commercial anatomy leaders are visualisation and education tools. Their "physiology" consists of authored animations, not computed physics.

### Gaps
- Visible Body and Primal Pictures were not verified in this pass (search returned nothing specific about simulation in either).
- Whether the OpenSim web app has shipped in 2026: not verified beyond the documentation's statement of intent.
- Exact MuJoCo engine version shipped in the current `@mujoco/mujoco` npm package: not verified.
- Babylon.js biomechanics demos: not searched specifically.

## Is there any public project functionally close to ours (anatomical hand or limb, muscle-driven physics, injuries, blood, in-browser, webcam)?

### Takeaway
The closest public project found is clonehand. It runs MyoHand with 44 actuators in MuJoCo WASM + three.js in the browser, but with manual per-muscle sliders, no skin or soft tissue, and no injuries, blood or webcam. BioHand-Twin is MyoHand in MuJoCo with a Godot playback viewer, not in-browser. Webcam-to-musculoskeletal hand work exists only as offline research (MS-MANO). Generic webcam + browser physics demos are rigid-body only. No public project combines muscle-driven hand physics with injuries, perfusion/blood, soft pulps and webcam tracking in a browser.

### Cited Findings
- **clonehand** (Yuxiang-Ma): an interactive right hand and wrist. MyoHand with 29 bones, 23 DoF and 44 muscle actuators (39 MyoHand plus 5 from the MUSIC model). Excitation per muscle is set from 0 to 1 in a browser GUI. Bellies are drawn at measured volume and length, and tendons as cords (non-stretching). The README says there is "no skin". Built with MuJoCo WASM + TypeScript + three.js. Live demo https://yuxiang-ma.github.io/clonehand/. 0 stars, 14 commits, © 2026. Project license not stated; vendored MyoHand files are Apache-2.0. The MUSIC parts have no license (local use only). — [GitHub Yuxiang-Ma/clonehand](https://github.com/Yuxiang-Ma/clonehand)
- **BioHand-Twin** (salmand-dev): hand, wrist and forearm in MuJoCo (pinned MyoHand plus 5 patches, 23 joints, 44 actuators). Outputs activations, forces, tendon lengths, joint angles and contact forces. The viewer is Godot 4 playback of recorded runs with no physics in the viewer. It needs a local build and bone geometry is not included. Code is MIT, but the model derives from MoBL-ARMS (non-commercial only). v0.1.0 pre-release, 4 stars. "Not a medical device." — [GitHub salmand-dev/BioHand-Twin](https://github.com/salmand-dev/BioHand-Twin)
- **MS-MANO** (CVPR 2024) adds MyoHand-derived muscle-tendon biomechanical constraints to hand pose tracking. It is an offline research pipeline, not a browser demo. — [MS-MANO CVPR 2024 paper](https://openaccess.thecvf.com/content/CVPR2024/papers/Xie_MS-MANO_Enabling_Hand_Pose_Tracking_with_Biomechanical_Constraints_CVPR_2024_paper.pdf)
- **HandMouse**: webcam hand tracking (MediaPipe Hand Landmarker) drives a three.js + cannon-es rigid-body sandbox. There is no muscle model. — [GitHub phanxne/HandMouse](https://github.com/phanxne/HandMouse)
- A 2021 study fed Leap Motion hand capture into an AnyBody inverse-dynamics musculoskeletal model. It runs offline, with no webcam or browser. — [PMC7915795](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC7915795/)
- emg2tendon (arXiv 2508.08269) maps sEMG to tendon control in musculoskeletal hands. It is research, not browser-based. — [arXiv 2508.08269](https://arxiv.org/pdf/2508.08269)
- Musculoskeletal-Hand-Simulation (Santiago23florido) is another hand-simulation repo that appeared in search. Details were not fetched. — [GitHub](https://github.com/Santiago23florido/Musculoskeletal-Hand-Simulation)
- License caveat that applies to every MyoHand-derived project: MyoHand derives from MoBL-ARMS, which is non-commercial only (per BioHand-Twin's README). — [GitHub salmand-dev/BioHand-Twin](https://github.com/salmand-dev/BioHand-Twin)

### Inferences
- Comparison with ours: clonehand covers about one of the hand twin's layers (muscle-driven MuJoCo hand in the browser), plus a stylised muscle and tendon visualisation. It lacks the extensor mechanism/pulley network, soft pulps, injury computation, blood network and perfusion skin, webcam control, and any controller (excitations are manual sliders).
- Comparison by layer: no public project found has more than two of the layers biomechanics, soft tissue, physiology, injury and live tracking together in one running system. This holds for the hand or any other body part, and for browser or desktop. The industrial platforms go deeper on single organs (Living Heart) or single physics (Sim4Life EM/thermal), but they are offline and closed.
- Because the hand twin is "composed from XML" on top of MyoSim/MyoHand (per project context), it shares the MoBL-ARMS non-commercial constraint that BioHand-Twin flags. This matters for the planned game avatar if it is commercial.

### Gaps
- GitHub-wide search beyond what web search surfaced (for example the topics "mujoco-wasm", "myosuite", "hand twin") was not done. Small repos with near-zero stars may exist unseen.
- Browser projects that compute injury (tendon or ligament rupture, fracture) from physics: none found, but there was no dedicated search.
- Real-time 1D blood-flow or perfusion models in a browser (any body part): not searched specifically in this pass.
- MUSIC hand model: code and model release status and license unverified (check pei-xu.github.io/music).
