# Physiology and hemodynamics simulators relevant to a browser hand digital twin (state as of 2026-11-14)

Scope reminder: our twin = MuJoCo WASM + three.js hand, muscles, injuries, 1D pulsatile network (109 nodes / 98 vessels / 18 capillary beds, Poiseuille + Starling resistor, gravity, implicit 4 ms step), contact-pressure blanching, capillary refill 1.6 s, Allen test, cuff ischemia + reactive hyperaemia, cuts with bleeding, vasospasm, clotting, perfusion-coloured skin.

Research budget note: about 19 search/fetch calls. Several named items (Nektar1D, VPH Institute, Vrpatients, Laerdal, CAE, TC3, Oxford Medical Simulation, current HumMod status, current Living Heart status) could not be verified with a primary source in this pass and are listed as gaps rather than described from memory.

## 1. Whole-body physiology engines (Pulse, BioGears, HumMod, Physiolibrary, CircAdapt, CVSim, Bodylight.js)

### Takeaway
Whole-body engines exist and are open source (Pulse, BioGears: Apache 2.0), but they are lumped-compartment (0D circuit) models: limbs are at most one or two compartments, haemorrhage is a flow source or resistance path, and tourniquet support is coarse (BioGears) or absent from the docs (Pulse). None of them has a 1D vessel network down to the digits, contact-pressure blanching or capillary refill. Pulse is the only one with an active release cadence in 2026 (4.4.0, August 2026) and official Unity/Unreal integrations.

### Cited Findings
**Pulse Physiology Engine (Kitware)**
- Release history: 4.4.0 (August 2026), 4.3.1 (January 2025), 4.3.0 (September 2024), 4.2.0 (October 2023), 4.1.0 (March 2022), 4.0.0 (September 2021); first release 1.0.0 September 2017. Actively maintained. — [Pulse version history](https://pulse.kitware.com/version.html)
- License: Apache License 2.0. — [Pulse version history](https://pulse.kitware.com/version.html)
- Pulse is a fork of BioGears 6.1.1. — [Pulse FAQ](https://pulse.kitware.com/_f_a_q.html)
- Haemorrhage history: v2.0.0 external haemorrhage from specific compartments (previously only vena cava); v3.1.0 added a "Severity/Resistance Hemorrhage model"; v3.2.0 exposed flows per haemorrhage and total flow; v4.2.0 severity resistance computed from compartment inflow average; v4.4.0 moved haemorrhage validation into an automated module. — [Pulse version history](https://pulse.kitware.com/version.html)
- Haemorrhage methodology: two methods. (a) Flow rate: constant negative flow source on a cardiovascular compartment (can become invalid as volume falls). (b) Severity 0..1: a resistance path added to the circuit so flow follows circuit dynamics (1.0 ~ 100% of available flow). Internal haemorrhage into abdominal cavity raises cavity pressure applied to the aorta. Validation cases name femoral and brachial arteries as sources. — [Pulse Hemorrhage methodology](https://pulse.kitware.com/md__hemorrhage.html)
- The Pulse haemorrhage methodology page does not mention tourniquets or coagulation/clotting. Compensation is via baroreceptors (higher SVR, heart rate, lower venous compliance). Validated against Guyton et al. dog data and shock classes; documented limitation: cannot reverse decline once MAP falls to roughly 40-45 mmHg. — [Pulse Hemorrhage methodology](https://pulse.kitware.com/md__hemorrhage.html)
- 2025 MHSRS paper "Improved Hemorrhage and Resuscitation Simulations Validated with Swine Data". — [Kitware PDF](https://www.kitware.com/main/wp-content/uploads/2025/08/Improved-Hemorrhage-and-Resuscitation-Simulations-Validated-with-Swine-Data.pdf); listed in [Pulse publications](https://pulse.kitware.com/published.html)
- Pulse 4.3 added convenience modes generating preprogrammed TCCC injuries; also plasma osmolality, extrinsic PEEP, "Advance To Stable" action. — [Kitware: Pulse 4.3 release](https://www.kitware.com/pulse-4-3-release/)
- Army ITM casualty files in the Pulse docs pair a tourniquet intervention with a visible leg haemorrhage (scenario level, not a documented tourniquet physiology model). — [Pulse ITM example casualty](https://pulse.kitware.com/itm/md_itm_army_example_itm_army_example_casualty_90.html)
- Game-engine integrations: Unity support from v2.0.0 — [Pulse version history](https://pulse.kitware.com/version.html); free Pulse Unity Asset 1.0 on the Unity Asset Store (Windows, Linux, macOS) — [Kitware](https://www.kitware.com/pulse-is-now-available-on-the-unity-asset-store/); example scenes include haemorrhage, needle decompression, airway obstruction — [Nexus listing](https://www.nexusgamesoft.com/index.php?product=Pulse+Physiology+Engine); free Apache 2.0 Unreal plugin by Kitware and Lumeto, Epic MegaGrant funded, UE 4.26 / 5.0, Blueprint Actor Component — [Kitware/Lumeto](https://www.kitware.com/kitware-and-lumeto-develop-pulse-unreal-plugin-for-medical-simulation-and-training-on-unreal-engine/); plugin ships a prebuilt Pulse binary that must be rebuilt for engine changes (community thread ~3 years old) — [Kitware Discourse](https://discourse.kitware.com/t/compiling-the-source-code-to-use-with-unreal-plugin/1189)
- Pulse used to drive VR immersive learning patients (InciteVR). — [InciteVR blog](https://www.incitevr.com/blog/using-the-pulse-engine-to-bring-patients-to-life-for-immersive-learning)
- Pulse used in an immersive VR autonomous trauma training simulator with scenarios for haemorrhage, tension pneumothorax and airway obstruction. — [ResearchGate: Immersive VR Medical Simulation: Autonomous Trauma Training Simulator](https://www.researchgate.net/publication/341314577_Immersive_Virtual_Reality_Medical_Simulation_Autonomous_Trauma_Training_Simulator)

**BioGears (Applied Research Associates)**
- Apache 2.0, open source. — [BioGears - ARA](https://www.ara.com/biogears/); [biogearsengine.com](https://www.biogearsengine.com/)
- Original repo BioGearsEngine/Engine archived January 25, 2024; successor repo BioGearsEngine/core. — [GitHub BioGearsEngine/Engine](https://github.com/BioGearsEngine/Engine)
- Releases in BioGearsEngine/core: latest 8.2.0 ("12 Dec", year not shown on the page), 8.1.0, 8.0.0, 7.6.0, 7.5.0 (SWIG C# bindings). 7.3.0 (January 2020) and 7.3.2 added a tourniquet action "for body regions, which reduces hemorrhage downstream", integrated an inflammation model into haemorrhage, and Unreal Engine compatibility updates; 7.2.1 added a burn model. — [GitHub BioGearsEngine/core releases](https://github.com/BioGearsEngine/core/releases)
- JOSS paper on BioGears core. — [JOSS PDF](https://joss.theoj.org/papers/10.21105/joss.02645.pdf)

**HumMod / Physiolibrary**
- HumMod: Windows-based integrative model from University of Mississippi Medical Center, ~5000 variables covering cardiovascular, respiratory, renal, neural, endocrine, skeletal muscle and metabolic physiology; XML model definitions, C++ executable. — [Hester et al. 2011, Frontiers in Physiology](https://www.frontiersin.org/journals/physiology/articles/10.3389/fphys.2011.00012/full)
- Physiolibrary: free open-source Modelica library originating from HumMod Golem Edition; release 3.0.0 October 2023. — [GitHub modelica-3rdparty/Physiolibrary](https://www.github.com/modelica-3rdparty/Physiolibrary)

**CircAdapt (Maastricht)**
- Matlab source code plus a stand-alone CircAdapt Simulator for teaching, free for research and education (freeware); no web app found; exact license text not found. — [InterNICHE alternatives database](https://interniche.org/en/alternatives/circadapt)

**CVSim (MIT/Harvard)**
- Lumped-parameter model of the human cardiovascular system used since 1984 at MIT and Harvard Medical School; old versions ran as Java applets (a delivery path browsers no longer support). — [PhysioNet CVSim](https://www.physionet.org/content/cvsim/)

**Bodylight.js (Charles University, Prague, Kofránek group)** — the closest existing "physiology in the browser" toolchain
- Modelica model -> FMU -> C compiled to WebAssembly with Emscripten -> standalone HTML/JS; Composer tool binds GUI to model variables; 2.0 packages models as web components; demos include Circulation and Pressure-Volume Loop simulators; GPL 3.0. — [JMIR 2019;21(7):e14160](https://www.jmir.org/2019/7/e14160); [Modelica conference paper](https://ecp.ep.liu.se/index.php/modelica/article/download/954/862)
- A 2024 browser-based (JavaScript) Guyton venous-return teaching simulator on a closed-loop lumped model. — [J Physiol Sci 2024](https://jps.biomedcentral.com/counter/pdf/10.1186/s12576-024-00912-9.pdf)

### Inferences
- For our twin, Pulse/BioGears would be a candidate "systemic boundary condition" (heart rate, MAP, blood volume, baroreflex response to blood loss) that drives the inlet of our local 1D arm/hand network, rather than a replacement for it: their limb resolution is a compartment, ours is per-digital-artery.
- Neither Pulse nor BioGears publishes a WebAssembly build in the sources found; Bodylight.js demonstrates that lumped physiology models compile to WASM for the browser, which is the same delivery path we already use for MuJoCo.
- BioGears' "tourniquet reduces hemorrhage downstream" is conceptually what our cuff does, but at body-region granularity and without reactive hyperaemia in the found release notes.

### Gaps
- No primary source found for a Pulse or BioGears WebAssembly/browser build.
- BioGears 8.x release years and current maintenance level not shown on the releases page (archived old repo suggests reduced activity; not confirmed).
- HumMod current download/license/maintenance status not found (hummod.org not verified).
- CircAdapt current license text and any recent (2024-2026) web version not found.
- Whether Pulse 4.4 has an explicit tourniquet or coagulation model beyond scenario-level tags: not found in the docs fetched.

## 2. Regional / 1D / 3D vessel solvers and research frameworks (openBF, SimVascular, Physiome/CellML, Living Heart, digital-twin projects)

### Takeaway
1D arterial network solvers (openBF, svOneDSolver) and 0D solvers (svZeroDSolver) are open source and validated, but they are offline research tools for central/systemic arteries with Windkessel outlets, not interactive engines; none found models finger-level vessels, external contact pressure, bleeding or clotting. 3D frameworks (SimVascular svMultiPhysics, Living Heart) are far from real-time.

### Cited Findings
- openBF: Julia, MUSCL finite-volume 1D viscoelastic arterial network with 0D Windkessel outlets; Apache 2.0; original release 2017; fully rewritten, multiple inlets currently unsupported (use v1.5.1 for that). — [GitHub INSIGNEO/openBF](https://www.github.com/INSIGNEO/openBF)
- openBF paper (Benemerito et al., Physiol. Meas. 45 125002, 2024): validated from single arteries to a virtual population; reports low computational times. — [White Rose eprint](https://eprints.whiterose.ac.uk/id/eprint/220365/1/Benemerito_2024_Physiol._Meas._45_125002.pdf)
- svZeroDSolver: fast lumped-parameter hemodynamics; JOSS paper May 23, 2025 (Menon, Richter, Marsden); v2.0 moved into the SimVascular org, Python code removed, installer added. — [JOSS](https://joss.theoj.org/papers/10.21105/joss.07595); [ecosyste.ms releases](https://science.ecosyste.ms/projects/166/releases)
- svVascularize v0.1.0 (April 4, 2025) with beta installation of 0D, 1D and 3D solvers; separate installers for svZeroDSolver, svOneDSolver, svMultiPhysics. — [Zenodo](https://zenodo.org/records/15151168)
- svOneDSolver: C++ solver for flow and pressure in deformable 1D networks (source release announced on the SimVascular list; date not given). — [SimTK mailing list](https://lists.simtk.org/archives/list/simvascular-news@lists.simtk.org/message/FBLCQJFW5YBQEGZZ47N2B7RWA3JTXMEY/attachment/2/attachment.html)
- Physiome / CellML / OpenCOR: Physiome Model Repository online — [models.physiomeproject.org](https://models.physiomeproject.org); 18th International CellML Workshop 13-14 October 2025 included a PMR development update and a session on the future of PMR and [lib]OpenCOR — [CellML workshop 2025 programme](https://www.cellml.org/community/events/workshop/2025/draft-programme). No 2025-2026 OpenCOR release announcement found — [CellML software news](https://www.cellml.org/tools/software_news)
- Living Heart Project (Dassault Systèmes): first commercial release 2015, cloud availability 2017, FDA contract renewed 2019 with in-silico trial and ~130 participating organisations; no 2024-2026 status found. — [Dassault press release](https://www.3ds.com/newsroom/press-releases/dassault-systemes-living-heart-project-reaches-next-milestones-mission-improve-patient-care); [Outsourcing-Pharma 2019](https://outsourcing-pharma.com/Article/2019/07/24/The-Living-Heart-FDA-renews-contract-with-Dassault-to-evaluate-3D-simulation-virtual-patients)

### Inferences
- Our 1D network (98 vessels with Starling resistors and gravity, implicit 4 ms step) is architecturally between openBF (wave propagation, explicit FV) and svZeroD (lumped); openBF/svOneDSolver could serve as offline reference solvers to check our pulse waveforms in the radial/ulnar arteries.
- No found 1D solver includes collapsible-tube (Starling resistor) behaviour driven by external tissue contact pressure; this coupling appears to be a differentiator of our twin (absence of evidence, not proof).

### Gaps
- Nektar1D, other 1D solvers (e.g. pulse-wave databases), VPH Institute current projects, and any "cardiovascular digital twin" consortium (EU-funded) were not checked in this pass.
- Upper-limb / hand-specific 1D arterial models (palmar arches, digital arteries) were not searched specifically.

## 3. Medical / trauma training simulators with bleeding and tourniquets: what physiology they compute

### Takeaway
Commercial virtual-patient vendors (Body Interact, SimX) claim "real-time physiology engines" but do not publish their models; the documented open pipeline is Pulse or BioGears inside Unity/Unreal. VR tourniquet trainers studied in the literature evaluate procedural skill; the papers found do not state which physiology engine (if any) drives the patient.

### Cited Findings
- Body Interact (Take the Wind) markets "virtual patient simulation with real-time physiology" where every decision and delay changes patient condition; vendor claim, model not disclosed. — [Body Interact](https://bodyinteract.com/virtual-patient-simulator/)
- SimX VR platform described as backed by "a robust physiology engine"; no model details found. — [XR Today](https://www.xrtoday.com/?p=44639)
- Kman et al. 2025, VR assessment of haemorrhage control and SALT triage (Prehosp Disaster Med 40(4):191-198); EMS clinicians more efficient at haemorrhage control than trainees; physiology engine not stated. — [PubMed 40916379](https://pubmed.ncbi.nlm.nih.gov/40916379/)
- VR tourniquet trainer pilot with EMT students: 9/21 (43%) VR group vs 7/19 (37%) controls failed correct application; VR group failed more from improper tightening. — [PMC9971574](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC9971574/)
- Systematic review: no significant difference in initial correct tourniquet skill between VR and control. — [PMC11615643](https://pmc.ncbi.nlm.nih.gov/articles/PMC11615643/)
- AR extremity haemorrhage training usability study exists. — [ResearchGate](https://www.researchgate.net/publication/387758726_Augmented_Reality_for_extremity_hemorrhage_training_a_usability_study)
- Surgical simulators: bleeding is mostly visual (particles/SPH/surface wave equations) with simplified hemodynamic inputs; one cardiac-intervention simulator used a Windkessel model with particles; a laparoscopic simulator's flow model reflects haemorrhage volume and blood pressure. — [Real-time smoke and bleeding in virtual surgery](https://www.researchgate.net/publication/6430541_Real-Time_Smoke_and_Bleeding_Simulation_in_Virtual_Surgery); [data-driven blood-vessel coupling, arXiv 1901.08397](https://arxiv.org/pdf/1901.08397); [Chalmers thesis](https://www.cse.chalmers.se/~uffe/xjobb/blood.pdf)

### Inferences
- Trauma trainers computing systemic response (Pulse/BioGears) and trainers rendering local bleeding are usually separate layers; a physically coupled local network (cut vessel -> pressure-dependent bleed rate -> vasospasm/clot -> distal perfusion -> skin colour) was not found in any product description.

### Gaps
- Laerdal, CAE (Apollo/Lucina/LearningSpace), TC3/TCCC-specific simulators, Vrpatients, Oxford Medical Simulation: no primary source describing their physiology computation was retrieved in this pass.
- No source found confirming a tourniquet-specific physiology model in any commercial VR trainer.

## 4. Fingertip/skin perfusion, capillary refill and blanching in simulation or graphics

### Takeaway
Graphics has real-time hemoglobin/melanin skin appearance models (Jimenez et al. 2010) and artist-painted blood-flow maps, but they are driven by expressions or textures, not by a hemodynamic simulation. Capillary refill is measured (green-channel exponential recovery, compression devices) but no simulation/graphics model of pressure-driven blanching and refill was found; a 2023 university project explicitly states no commercial capillary refill simulator exists.

### Cited Findings
- Jimenez et al., "A Practical Appearance Model for Dynamic Facial Color", SIGGRAPH Asia 2010 (ACM TOG 29, DOI 10.1145/1882261.1866167): real-time skin appearance from in-vivo melanin and hemoglobin measurements, a "skin appearance rig" coupled to facial animation, negligible overhead. — [Project page (UCL)](https://reality.cs.ucl.ac.uk/projects/skinperf/skinperf.html); [iryoku.com](https://www.iryoku.com/skincolor/); [SIGGRAPH history](https://history.siggraph.org/?p=197268)
- Citation details differ across bibliographies (issue 5 vs 6; pages 141:1-8 vs 1-10). — [FAU project](https://reality.tf.fau.de/projects/skinperf/skinperf.html); [FAU CRIS](https://cris.fau.de/publications/278825107)
- Disney Research "Practical Dynamic Facial Appearance Modeling and Acquisition" captures time-varying blood-flow albedo. — [Disney Research PDF](https://studios.disneyresearch.com/wp-content/uploads/2019/03/Practical-Dynamic-Facial-Appearance-Modeling-and-Acquisition-Paper1.pdf)
- Vieira 2016: blushing/exertion flushing via artist-painted blood-flow textures for dynamic skin shaders; notes exertion is commonly animated without flushing. — [Eurographics diglib](https://diglib7.eg.org/bitstream/handle/10.2312/exp20161061/033-038.pdf)
- SCAMPS synthetic data: skin colour and subsurface scattering radius modulated by a synthesized pulse waveform. — [arXiv 2206.04197](https://arxiv.org/pdf/2206.04197)
- Capillary refill measurement modelled as exponential recovery of green-channel intensity after release; time constant = refill time; ~20% of measurements discarded by cutoff. — [arXiv 2102.13611](https://arxiv.org/abs/2102.13611)
- University of Wisconsin BME design project (spring 2023): portable capillary refill simulator; states LED attempts looked unrealistic and no commercial capillary refill simulator exists for training. — [UW BME design](https://bmedesign.engr.wisc.edu/projects/s23/capillary_refill_simulation)
- CRT standardisation pilot used consistent fingertip pressure for 5 s starting at 0.5 N. — [Penn SUNFEST paper](https://sunfest.seas.upenn.edu/wp-content/uploads/2023/08/Alexander_Steele_SUNFEST_Final_Paper.pdf)
- Electromagnetic compression device with pressure sensing + PPG for automated CRT (Sensors 2025, 25(2):330). — [DOAJ](https://doaj.org/article/54468db6a2914054b3d88854c5c8cb21)
- Tonometric multi-wavelength PPG of the fingertip with Monte Carlo photon model separates signals from deep arteries to superficial capillaries under controlled compression. — [AMiner record](https://www.aminer.org/pub/64cc9f083fda6d7f06d7ed90/tonometric-multi-wavelength-photoplethysmography-for-studying-the-cutaneous-microvasculature-of-the-fingertip)
- Patents describe camera-based CRT: timer from force release to optical return near baseline; time-varying intensity model with fitted time constant. — [USPTO 12226198](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/12226198)

### Inferences
- Our 1.6 s refill emerges from network dynamics rather than an imposed exponential; the arXiv exponential-fit method could be used to validate our rendered fingertip colour curve (fit a time constant to our own green channel).
- Coupling a Jimenez-style hemoglobin map to simulated per-bed perfusion (as we do) was not found in the literature searched.

### Gaps
- No mathematical (lumped or poroelastic) model of skin perfusion under external load was retrieved; "pressure-induced vasodilation" and "tissue loading ischemia (pressure ulcer) models" literature not searched.
- No game-engine (Unreal MetaHuman, Unity HDRP) built-in physiology-driven skin colour feature confirmed.

## 5. Coupling a physiology engine with a muscle-driven or physically simulated body

### Takeaway
No project was found that couples a hemodynamic/physiology engine to a musculoskeletal (OpenSim/MuJoCo/MyoSuite) model so that ischemia or occlusion reduces muscle force. Fatigue in musculoskeletal models is implemented with phenomenological fatigue factors/compartment models, without blood flow.

### Cited Findings
- 2026 arXiv preprint: localized fatigue simulated by scaling muscle gains with a "fatigue factor" in musculoskeletal simulation. — [arXiv 2605.26151](https://arxiv.org/html/2605.26151)
- Patent: musculoskeletal simulator loop where muscle/tendon fatigue and recovery data reduce strength each task cycle; no blood-flow component. — [USPTO 9610036](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/9610036)
- Muscle fatigue in OpenSim (arXiv 2017) and dynamic-motion fatigue model (arXiv 2012). — [arXiv 1705.05570](https://arxiv.org/pdf/1705.05570); [arXiv 1204.1756](https://arxiv.org/pdf/1204.1756)
- Regensburg dissertation on muscle fatigue in musculoskeletal numerical models. — [Gross, Uni Regensburg](https://epub.uni-regensburg.de/41465/1/Muscle_Fatigue_in_Musculoskeletal_Numerical_Models-Simon_Gross.pdf)
- Editorial: fatigue model distinguishing short-term (metabolic inhibition) from long-term fatigue. — [PMC11338933](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC11338933/)
- MyoSim: fast physiologically realistic MuJoCo musculoskeletal models (our muscle basis); no circulation component. — [Wang et al. 2022](https://ris.utwente.nl/ws/portalfiles/portal/285110831/Wang_2022_Myosim_fast_and_physiologically_rea.pdf)
- HumMod includes skeletal-muscle and metabolic physiology at the lumped level, but no link to a 3D biomechanical body was found. — [Hester et al. 2011](https://www.frontiersin.org/journals/physiology/articles/10.3389/fphys.2011.00012/full)
- Pulse and BioGears are coupled to game engines (Unity, Unreal) for visualization/vitals, not to a musculoskeletal dynamics model, in the sources found. — [Kitware Unity asset](https://www.kitware.com/pulse-is-now-available-on-the-unity-asset-store/); [Kitware/Lumeto Unreal plugin](https://www.kitware.com/kitware-and-lumeto-develop-pulse-unreal-plugin-for-medical-simulation-and-training-on-unreal-engine/)

### Inferences
- A perfusion -> muscle activation ceiling coupling (e.g. cuff ischemia lowering available force in MyoSim actuators) would be novel relative to what was found; a three-compartment fatigue model with recovery gated by local perfusion is the natural bridge given the literature above.

### Gaps
- Searches did not retrieve literature on intramuscular pressure / blood flow occlusion (BFR training) models coupled to force; "Windkessel skeletal muscle perfusion" and "intramuscular pressure fatigue model" queries remain to be run.
- No real-time 1D blood network inside a game or VR experience was found (absence in this search, not proof of non-existence).
