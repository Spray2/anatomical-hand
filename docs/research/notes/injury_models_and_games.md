# Injury biomechanics human body models and games/simulations with physically simulated injuries (state as of 2026-11)

Context for the report writer: the comparison target is a real-time browser hand digital twin (MuJoCo WASM + three.js) in which injuries come from simulated physics checked against literature thresholds: fracture from contact force per bone, distal radius load, tendon rupture from muscle-tendon force, volar plate rupture from joint-stop torque, and contusion. The injuries then change the model: a torn tendon loses force, a ruptured plate widens the joint limit, a fracture adds pain inhibition, and cuts bleed into a blood network. Research method: about 35 web searches and fetches on 2026-11-14. Two Dwarf Fortress wiki fetches returned HTTP 429 and a Springer fetch was paywalled, so some details rest on search-engine summaries of those pages. This is flagged where it applies.

## (a) Crash/injury human body models (HBMs): what exists, licensing, how injury is decided, and whether any are real-time, hand-specific, or active

### Takeaway
The validated HBMs (THUMS, GHBMC, VIVA+, SAFER HBM, MADYMO AHM, CHARM-10, PIPER child model) are offline explicit-FE or multibody models for LS-DYNA, PAM-CRASH or MADYMO. Injury is decided after the run from element stress/strain or injury criteria, and one run takes hours. None is real-time or game-ready. THUMS is free (not formally open source), VIVA+ is truly open (LGPL v3), GHBMC has a free academic licence through Elemance, and MADYMO is commercial. The upper extremity, wrist and hand are covered only by sub-models and specialised research FE models. Reduced-order and ML surrogates exist, but they predict scalar injury metrics for parametrised crash scenarios, not per-tissue state.

### Cited Findings

**THUMS (Toyota Total HUman Model for Safety)**
- Toyota announced in June 2020 that THUMS would be free from January 2021. It had previously been sold through JSOL and ESI Group, and those sales ended in 2020 — [Toyota pressroom](https://pressroom.toyota.com/?p=60989); [Autocar Pro](https://www.autocarpro.in/news-international/toyota-gives-vehicle-safety-a-boost-makes-thums-software-freely-available-56583?amp=1)
- Versions 4, 5 and 6 were the ones offered free in 2021. Toyota said it hoped users would improve the models and share their changes — [Toyota Canada](https://media.toyota.ca/releases/toyota-offers-free-access-to-thums-virtual-human-body-model-software)
- THUMS Version 7 (February 2023) targets reclined occupants for automated driving: it was built to predict the pelvis/lap-belt interaction of a reclining occupant, and comes in AF05, AM50 and AM95 sizes — [Toyota Europe 2023](https://www.toyota-europe.com/news/2023/total-human-model); [27th ESV paper](https://index.mirasmart.com/27esv/PDFfiles/27ESV-000030.pdf)
- Licensing caveat: the sources say "free access". None of them shows an OSI open-source licence. The exact licence text was not retrieved — [Toyota pressroom](https://pressroom.toyota.com/?p=60989)
- Upper-extremity use: Brewer et al. (2024) used THUMS AM50 for airbag-level impacts on all four forearm surfaces. The posterior forearm was weakest, the distal third was not the most vulnerable site, and fracture risk correlated with bone cross-sectional area, area moment of inertia and soft-tissue depth — [McMaster Experts](https://experts.mcmaster.ca/display/publication3408883)
- Hand: according to a search summary, a group took the THUMS v3.0 hand, combined it with v5.03 musculature and removed interphalangeal ligaments to improve finger mobility, in order to study "jersey finger" (FDP avulsion) in sport. The summary also says GHBMC and THUMS are the main validated LS-DYNA occupant models. This is attributed to [Frontiers Bioeng. Biotechnol. 2023, 10.3389/fbioe.2023.1293705](https://www.frontiersin.org/articles/10.3389/fbioe.2023.1293705/full) (full text not fetched, so verify before quoting).

**GHBMC (Global Human Body Models Consortium)**
- Elemance LLC is GHBMC's sole licensing source for academic and commercial licences. GHBMC states that a free academic licence is available to qualified academic institutions — [GHBMC home](https://www.ghbmc.com/); [Elemance models](https://www.elemance.com/models/)
- A 2018 GHBMC slide deck says academic licences are free but improvements must be returned to GHBMC, and Elemance may charge for updates and support. These terms may be outdated — [GHBMC HMS 2018 slides](http://www.ghbmc.com/wp-content/uploads/2019/05/HMS18-18_Combest_Nissan-and-GHBMC.pdf)
- Elemance also offers some MIT-licensed open models, for example the GHBMC M50-O shoe model — [Elemance free download](https://www.elemance.com/open-source-models/ghbmc-m50-o-shoe-model/)
- Detailed and computationally efficient ("simplified") 50th-percentile female models have been developed and preliminarily validated — [PubMed 37390749](https://pubmed.ncbi.nlm.nih.gov/37390749/)

**VIVA+ (open source)**
- VIVA+ is a line-up of LS-DYNA FE models: a seated average female (50F, the baseline), a seated average male (50M), and standing female and male. It is released under GNU LGPL v3 and hosted on OpenVT (openvt.eu/fem/viva/vivaplus). The validation set-ups are Apache-2.0 and the documentation is CC-BY-4.0 — [VIVA+ docs](https://vivaplus.readthedocs.io/); [Validation catalog](https://vivaplus-validation.readthedocs.io/)
- It came out of the EU VIRTUAL project, which reported that no state-of-the-art average-female HBM existed before. The reference paper is John, Klug, Kranjec, Svenning and Iraeus, Frontiers 2022 — [CORDIS VIRTUAL](https://cordis.europa.eu/project/id/768960/reporting); [Chalmers 531502](https://research.chalmers.se/en/publication/531502)

**SAFER HBM (active)**
- The SAFER A-HBM is an LS-DYNA FE model based on the THUMS mid-size male, with active muscles for the spine and extremities. It simulates emergency braking before a frontal crash — [Chalmers report](https://publications.lib.chalmers.se/records/fulltext/244015/local_244015.pdf)
- The Vinnova "step 5" project (April 2021 to August 2023) refined the active muscle control and produced an average-female version. The partners were Volvo Cars, AB Volvo, Autoliv, Chalmers and others — [Vinnova](https://www.vinnova.se/en/p/active-human-body-model-for-virtual-occupant-response-step-5); [Chalmers project 10239](https://research.chalmers.se/en/project/10239); [SAFER 2017](https://www.saferresearch.com/sites/default/files/2017-06/safer-13.pdf)
- Licensing and distribution terms: not found (see Gaps).

**Simcenter MADYMO Active Human Model (Siemens, commercial)**
- This is a multibody active HBM for pre-crash muscle-driven motion. The head and neck are driven by 136 muscle elements in 32 groups, the spine by torque actuators, and the control strategy can be customised through a MATLAB coupling. Contact uses an FE shell outer surface — [arXiv 2302.14750 overview of dynamic HBMs](https://arxiv.org/pdf/2302.14750); [Kempter et al., IOS Press](https://ebooks.iospress.nl/pdf/doi/10.3233/ATDE200029)
- Joint and muscle control can be switched off to emulate post-mortem human subjects — [Siemens AHM guidelines](https://support.sw.siemens.com/en-US/okba/KB000069471_EN_US/Simcenter-Madymo-Active-Human-Model-AHM-handling-guidelines/media/h_act50fc_Guidelines.pdf)
- A 2019 release added active shoulder control, strength scaling, and drowsiness/sleep/unconsciousness modelling — [CARHS news](https://www.carhs.de/en/news/items/Simcenter_MADYMO_improves_Active_Human_Model_for_enhanced_Vehicle_Safety_Simulations_11169.html); [Develop3D](https://develop3d.com/develop3d-blog/simcenter-madymo-improves-active-human-model-for-enhanced-safety-simulation/)
- Older MADYMO work includes an FE-based arm model correlated with PMHS tests, used to study driver-airbag effects on forearm bone injury (Mihm et al., SAE 2004, paywalled) — [SAE 2004-01-2147](https://doi.org/10.4271/2004-01-2147)

**PIPER (EU, open-source framework)**
- PIPER is a GPL-2 open-source framework (Windows/Linux) for positioning and personalising HBMs, plus an open child model covering ages 1.5 to 6 with an age-scaling module. It was first released on 25 April 2017. Website: piper-project.org — [CORDIS PIPER final report](https://cordis.europa.eu/project/id/605544/reporting)
- An open adult full-body model for seating comfort was announced for publication within the PIPER open-source project — [Frontiers 2023, fbioe.2023.1170768](https://www.frontiersin.org/journals/bioengineering-and-biotechnology/articles/10.3389/fbioe.2023.1170768/epub)

**CHARM-10 (paediatric)**
- CHARM-10 is a Wayne State 10-year-old FE model (1.40 m, 35 kg) in standing (pedestrian) and seated (occupant) postures. It is "preliminarily validated" and its authors say it needs further work before safety applications — [wbldb abstract](https://wbldb.lievers.net/10141799.html)
- An updated CHARM-10 with growth plates was used to study pelvis and femur injury risk in an SUV-to-pedestrian impact (LS-DYNA conference 2016) — [Dynalook](https://www.dynalook.com/conferences/14th-international-ls-dyna-conference/occupantsafety/finite-element-investigation-of-injury-risks-of-immature-pelvis-and-femur-in-pedestrian-impact)

**Upper extremity, wrist and hand FE injury models (FOOSH and distal radius)**
- Troy & Grabiner (J Biomech 2007) built an FE model of radius, scaphoid and lunate from CT, with the wrist at 57 degrees flexion and 7 degrees ulnar deviation. A 3000 N ramp was applied through the scaphoid (1800 N) and lunate (1200 N). Failure was decided by a Coulomb-Mohr criterion per element, with a crack declared once a contiguous failed volume exceeded 350 mm³. Predicted fracture load was 2.75 kN axial and 1.45 kN off-axis (dorsal and lateral components). The authors state off-axis loading "resulted in a 47% decrease in fracture strength". Across ±2–4% BMD variants the range was 1.32 to 2.96 kN — [PMC4254763](https://pmc.ncbi.nlm.nih.gov/articles/PMC4254763)
- The same paper cites standing-height falls onto the hands producing peak forces of about 2.5–4.0 kN (Chiu & Robinovitch 1998), wrist extension of about 46 ± 11 degrees at peak force, and cadaveric fracture loads of about 1.6–3.4 kN — [PMC4254763](https://pmc.ncbi.nlm.nih.gov/articles/PMC4254763)
- In HR-pQCT-based FE, distal radius section failure estimates explained 89–90% of the variance in measured forearm fracture load — [PMC3818502](https://pmc.ncbi.nlm.nih.gov/articles/PMC3818502)
- Other FOOSH FE work:
  - An impact FE model of the distal radius validated for cracking (McMaster 2014) — [McMaster](https://experts.mcmaster.ca/display/publication1414067)
  - A specimen-specific strain-validated fall model (CMBBE 2020) — [Taylor & Francis](https://informahealthcare.com/doi/abs/10.1080/10255842.2020.1714992)
  - An off-axis HR-pQCT thesis (USask 2020) — [thesis PDF](https://harvest.usask.ca/bitstream/10388/12907/1/BUNYAMIN-THESIS-2020.pdf)
- Airbag and upper-extremity work:
  - van Rooij et al. (Stapp/SAE 2003) built an upper-extremity FE model validated against cadaver three-point bending and airbag-forearm tests, coupled to an efficient whole-body model. Fracture risk rose with proximity to the airbag and with airbag aggressiveness, and forearm supination was protective — [SAE 2003-22-0004](https://saemobilus.sae.org/content/2003-22-0004)
  - An elderly upper-limb FE model for airbag-position injury risk (2020) — [record](https://bvbvf1.bib-bvb.de/vufind/PrimoRecord/cdi_proquest_journals_2190863103)
- Finger: Kamiya, Pramudita and Choi built a CT-based finger FE model in PAM-CRASH with the EWK rupture model, calibrated on long-bone fracture patterns, and predicted fracture patterns from impact position and direction. Only the conference abstract was found — [CiNii](https://cir.nii.ac.jp/crid/1390282680866271616)
- Metacarpal: Liu et al. (Frontiers 2024) used FE to compare fixation of oblique fourth-metacarpal fractures during finger motion. This is post-fracture mechanics, not injury prediction — [Frontiers 2024](https://www.frontiersin.org/articles/10.3389/fbioe.2024.1457871/full)

**Real-time, reduced-order and ML surrogates of HBMs**
- An FE HBM crash run can take about 20 h on 10 CPUs for about 180 ms of event time, and a passenger-motion model can take 3 h for 3 s. This cost motivates surrogates — [Frontiers Appl. Math. Stat. 2023](https://www.frontiersin.org/journals/applied-mathematics-and-statistics/articles/10.3389/fams.2023.1156785/pdf)
- A Gaussian-process surrogate trained on parametric GHBMC crash simulations gives continuous injury predictions with uncertainty from only 27 FE runs — [arXiv 2504.01530](https://arxiv.org/pdf/2504.01530)
- A Chalmers MSc thesis compared linear, tree-based and GP surrogates for SAFER HBM and Hybrid III injury metrics, including learning curves — [Chalmers ODR](https://odr.chalmers.se/items/116d3def-4709-42d8-a4c4-16814763ac63)
- Kneifl, Fehr et al. (Stuttgart) built a real-time occupant-response predictor through non-intrusive model reduction for restraint control units, and a smartphone surrogate for posture and injury-risk feedback — [SimTech 2023 abstract](https://www.simtech2023.uni-stuttgart.de/documents/Theme-2/Kneifl-Jonas.pdf)
- A pedestrian kinematic-model surrogate calibrated against field injury data was published in Stapp 2023 — [Stapp SC23-04](https://stapp.org/wp-content/uploads/SC23-04.pdf)

### Inferences
- These models share the same injury logic as the hand twin: tissue-level mechanical quantities (stress, strain, force) compared with experimentally derived tolerances. They differ in purpose and timescale. They are offline FE solvers that report injury risk after a crash event. They do not feed injury back into the body's later behaviour (no "torn tendon then reduced force" loop), because the simulation ends at about 100–300 ms.
- The Troy & Grabiner numbers (about 1.45–2.8 kN, strongly dependent on load direction) suggest a single scalar distal-radius threshold in the twin is a simplification. A direction-dependent threshold (axial versus dorsal/lateral component) would be closer to the FE literature. This is an inference from one study.
- The surrogate literature (GP from 27 runs) is the closest bridge between rigorous HBMs and real time. A plausible path for the twin is to calibrate its per-bone thresholds against THUMS or VIVA+ hand/forearm runs and fit a surrogate. VIVA+ (LGPL) and THUMS (free) are the licensable options for that.
- MADYMO AHM and SAFER A-HBM show that "active HBM" in the crash world means pre-crash posture and bracing control. It does not mean post-injury functional change.

### Gaps
- THUMS: the exact current licence text, whether v7 is free on the same terms as v4–v6, and whether the THUMS hand has injury criteria (tendon or ligament rupture) were not verified.
- SAFER HBM licensing and distribution, and whether its active controller is publicly available, were not found.
- GHBMC: current (2026) academic and commercial licence terms and prices, and any GHBMC-specific wrist or hand injury sub-model, were not found.
- No validated whole-hand FE injury model was found that covers tendons, pulleys and volar plates with rupture criteria. Only finger-bone fracture (abstract only) and radius/carpal FE were found.
- I did not search: IRCOBI hand/wrist papers, pedestrian upper-extremity HBM work, an MSK-to-FE coupling for FOOSH, and any 2025–2026 THUMS updates.

## (b) Games and simulators with physically simulated (not scripted) injuries

### Takeaway
Most "physics-based injury" in games means physics-driven reactions (Euphoria, Exanima, Half Sword, Blade & Sorcery, Bonelab) with damage computed from momentum or collisions. The resulting injuries are per-zone hit points, bleeding, or dismemberment, not tissue-tolerance models. Dwarf Fortress is the documented exception. It resolves each hit through layered tissues using material yield and fracture values, momentum and contact area, and severed tendons, ligaments or motor nerves disable limbs (nerve damage is permanent), but it is an abstract tile-based simulation, not a 3D rigid-body one. Toribash applies force thresholds per joint (fracture and dismemberment), and a fractured joint loses its motor control. Academic work exists on injury assessment for physics-based characters (Geijtenbeek 2011, Laclé & Pronost 2012) and on musculoskeletal pathology changing motion (MASS, SIGGRAPH 2019). I found nothing that combines force against literature tissue thresholds with a lasting biomechanical change such as tendon force loss in a real-time 3D character.

### Cited Findings

**Dwarf Fortress (Bay 12 / Kitfox; commercial; 2D tile simulation)**
- Combat uses momentum-based physics. Stress equals force divided by contact area, so a concentrated strike does more damage. A larger contact area can do more damage but has a harder time getting through armour — [DF wiki: Material science](https://dwarffortresswiki.org/Material_science)
- Edged attacks use the materials' SHEAR_YIELD and SHEAR_FRACTURE values. Blunt attacks use impact yield and fracture. Low strain-at-yield (rigid) layers shatter under impact, and when a hit leaves no fragments it continues as blunt force (bruising) instead of tearing the parts underneath. Tissue templates (skin, fat, muscle, sinew, nerve) have strain at yield of 50000 — [DF wiki: Material science](https://dwarffortresswiki.org/Material_science); [DF wiki: Strain at yield](https://dwarffortresswiki.org/Strain_at_yield)
- The wiki itself cautions that not all properties are used, they may not follow real-world physics, and only impact strain at yield has been verified to have an effect — [DF wiki: Material science](https://dwarffortresswiki.org/Material_science)
- Functional consequences: a limb becomes unusable when a tendon, ligament or motor nerve is severed, or when the limb reaches BROKEN. Nerves cannot heal, a severed motor nerve paralyses the limb, and nerve damage and limb loss are permanent — [DF wiki: Wound](https://dwarffortresswiki.org/index.php/Wound); [DF2014: Organ](https://www.dwarffortresswiki.org/index.php/DF2014:Organ); [v0.34 Wound](https://dwarffortresswiki.org/index.php/v0.34:Wound)
- A bug-tracker entry notes that tendons and ligaments are a special case, not treated like other body parts. I found no source saying severed tendons are permanent — [DF bug tracker](https://dwarffortressbugtracker.com/view.php?id=1534)
- Caveat: the wiki pages could not be fetched directly (HTTP 429). These points come from search-engine summaries of the pages and span versions 0.31 to v50.

**Toribash (Nabi Studios; free-to-play, Steam)**
- This turn-based ragdoll fighting game has adjustable fracture and dismemberment thresholds. At extreme settings, just moving a joint can fracture or tear it off — [TV Tropes](https://tvtropes.org/pmwiki/pmwiki.php/VideoGame/ToriBash)
- A damaged joint cannot change modes, so the player loses motor control of it. A dismembered joint detaches from the body — [Toribash fandom wiki](https://toribash.fandom.com/wiki/Shoulder); [Steam](https://store.steampowered.com/app/248570)
- The default threshold values and the exact quantity tested (joint constraint force or impulse) were not found.

**NaturalMotion Euphoria (GTA IV/V, Red Dead Redemption 1/2)**
- Euphoria is the real-time version of NaturalMotion's Dynamic Motion Synthesis (DMS) from Endorphin. It "uses the CPU to simulate the brain and body" of characters, and a white paper lists a library of behaviours (stagger, arms-protect-head, and others) — [Game Developer press release](https://gamedeveloper.com/press-release/naturalmotion-announces-euphoria-run-time-technology-for-next-generation-game-platforms); [Euphoria white paper (Scribd)](https://www.scribd.com/doc/36401342/Euphoria-3D-White-Paper-Dms); [Wikipedia](https://en.wikipedia.com/wiki/Euphoria_(software))
- NaturalMotion announced in 2017 that it would stop licensing Euphoria and its other technology — [Wikipedia](https://en.wikipedia.com/wiki/Euphoria_(software))
- Rockstar's Phil Hooker said they "use Euphoria specifically to enhance the physics-based reactions" in RDR2. His examples were riders thrown, dragged, or trapped under a shot horse — [Wccftech](https://wccftech.com/rockstar-euphoria-evolved-rdr2/)
- Bodies are divided into zones (arms, legs, torso, head), each with its own set of damage reactions, and characters show self-preservation (softening falls, blocking). This is press and secondary description, not a technical specification — [GiantBomb](https://giantbomb.com/euphoria-engine/3015-704/)
- Comparison: Euphoria decides how the body reacts to a hit. Injury itself comes from game damage logic per zone, so tissue failure is not computed. This is an inference from the sources above.

**Exanima (Bare Mettle; commercial, early access)**
- The developer describes a "truly physics based combat system" and an "advanced damage model with accurate collisions and locational protection". Armour protects only the body part it covers — [RAWG](https://rawg.io/games/exanima); [Vaporlens](https://vaporlens.app/app/362490/exanima.md)
- The Quickstart Guide distinguishes piercing (thick, dense armour protects best) from crushing (rigid armour protects best). The force a weapon delivers influences the other damage types — [Exanima Quickstart Guide PDF](https://cdn.akamai.steamstatic.com/steam/apps/362490/manuals/Exanima_Quickstart_Guide.pdf)
- Patch 0.8.4 (July 2022) reworked weapon mechanics, the damage system and the core physics. Players report HP being chipped off by random physics collisions and by falls — [GOGDB release notes](https://www.gogdb.org/product/1470768488/releasenotes); [Steam thread](https://steamcommunity.com/app/362490/discussions/0/6993585599483557763)
- No published formula from momentum to injury was found.

**Half Sword (Half Sword Games; Unreal; Steam playtest/early access)**
- It is marketed as a "physics-based medieval combat simulator" with dismemberment and exposed bones and organs. A playtest physics overhaul rebalanced the weapons — [Steam package](https://store.steampowered.com/sub/862497); [PCGamesN](https://www.pcgamesn.com/half-sword/physics-update)
- Players report that bone breaking is hard to trigger even with the setting at maximum. The developer replied that one suggested injury feature is "VERY difficult given our physics system". No official account of the fracture model was found — [itch.io comments](https://knives-frank.itch.io/halfsword/comments?before=112)

**Blade & Sorcery (WarpFrog; VR; Unity) and Boneworks/Bonelab (Stress Level Zero; VR)**
- Blade & Sorcery is marketed as a "realistic physics driven interaction and combat system". Players describe blade damage that depends on draw-cut motion. No official damage-model documentation was found — [Vaporlens](https://vaporlens.app/app/629730/blade_and_sorcery.md); [Steam thread](https://steamcommunity.com/app/629730/discussions/1/1814296273133353033)
- Bonelab is built on SLZ's "Marrow1" VR physics foundation from Boneworks. In it, enemies must actually attack to deal damage, so contact alone does not hurt — [Road to VR](https://roadtovr.com/bonelab-review-quest-2-oculus-steam/)

**Kenshi and RimWorld (body-part hit points; scripted)**
- RimWorld: scars are random. The chance grows with HP lost in one injury and is capped at about 2% for non-delicate parts. Brain damage always scars, and a scar permanently reduces the part's efficiency — [RimWorld wiki: Injuries](https://rimworldwiki.com/wiki/Injuries); [Scar](https://mail.rimworldwiki.com/wiki/Scar)
- Kenshi: a limb below -100% can be lost. On the default setting this needs an actual attack, and robotic limbs accumulate permanent wear — [Kenshi wiki: Damage](https://kenshi.fandom.com/wiki/Damage); [Guide to Health](https://kenshi.fandom.com/wiki/Guide_to_Health)

**Mods and other systems**
- Skyrim "Limb Integrity Framework" (Seb263, announced on Patreon): it tracks per-limb integrity degraded by damage type, with bleeding at low integrity and helmets knocked off by violent head hits. It replaces dismemberment by hit location plus random chance with an integrity check. It is a damage-type rate model, not physics — [Patreon](https://www.patreon.com/Seb263/posts/limb-integrity-162747192)

**Engines and character-physics tools**
- Unreal Chaos Flesh is a tetrahedral FE soft body "designed primarily" for muscle deformation during skeletal animation. It runs in real time or cached, with muscle tutorials for UE 5.5 and 5.6. It has no injury or tissue-failure model; it deforms flesh only — [Epic docs](https://dev.epicgames.com/documentation/unreal-engine/chaos-flesh-overview); [5.6 tutorial](https://forums.unrealengine.com/t/tutorial-chaos-flesh-muscle-simulation-tutorial-5-6/2605859)
- Ziva (Ziva VFX, Ziva Real-Time, Face Trainer): Unity stopped selling and supporting them on 2 April 2024. DNEG received an exclusive perpetual licence to the IP — [Unity blog](https://unity.com/blog/news/update-about-ziva); [CG Channel](https://www.cgchannel.com/2024/04/unity-discontinues-the-ziva-products/)
- Ragdoll Dynamics (Imbalance, Marcus Ottosson) offers real-time character physics for animators in Maya (3.0, 2022) and Blender (1.0, March 2024). The Blender plugin is MIT, but the Ragdoll Core solver is commercial. It is an animation tool with no injury model — [CG Channel 2024](https://www.cgchannel.com/?p=155600); [Animation Magazine](https://animationmagazine.net/2022/11/ragdoll-dynamics-3-0-adds-real-time-character-physics-animators-can-steer-like-a-puppeteer)

**Academic work on injury for virtual characters**
- Geijtenbeek, Vasilescu and Egges, "Injury Assessment for Physics-Based Characters" (Motion in Games 2011, LNCS, pp. 74–85). It maps human injury-response research (for example, Mertz's NHTSA injury values) onto parameters of physics-based animation (accelerations, forces). In a user study on falls, model output correlated with perceived injury at 0.603, against 0.466 for fall height. It assesses injury without feeding it back into motion — [Springer](https://rd.springer.com/chapter/10.1007/978-3-642-25090-3_7); [Utrecht repository](https://dspace.library.uu.nl/handle/1874/233927); [ResearchGate](https://www.researchgate.net/publication/221252029_Injury_Assessment_for_Physics-Based_Characters)
- Laclé and Pronost, "Real-Time Musculoskeletal Model for Injury Simulation on 3D Human Characters" (MIG 2012 poster, Utrecht). It covers localised injury across bone, muscle and fat layers, with projectile injuries planned for validation against ballistics data. No thresholds or functional effects are given on the page — [project page](https://perso.liris.cnrs.fr/nicolas.pronost/Papers/Real-Time%20Musculoskeletal%20Model%20for%20Injury%20Simulation%20on%203D%20Human%20Characters%20MIG2012.html)
- Lee, Park, Lee and Lee, "Scalable Muscle-actuated Human Simulation and Control" (SIGGRAPH 2019, TOG). It uses 346 muscles and a two-level deep-RL controller, and simulates bone deformity, muscle weakness, contracture and prostheses to predict pathological and post-surgical gait. Code is open: GitHub lsw9021/MASS (DART + PyTorch). It is the clearest example of an impairment that really changes musculoskeletal function, but impairments are set by the user, not caused by simulated injury — [project page](https://mrl.snu.ac.kr/research/ProjectScalable/Page.htm); [GitHub MASS](https://github.com/lsw9021/MASS)
- Manal and Buchanan (2005) used an EMG-driven elbow model to study how a simulated neuromuscular injury changes muscle activation (biomechanics, not games) — [PubMed 16286862](https://pubmed.ncbi.nlm.nih.gov/16286862/)
- US patent 11113862, "Simulating motion of computer simulation characters to account for simulated injuries...": it states that game engines typically use separately authored injury animations, and proposes applying injury to the same motion model by altering joint constraints and link properties. This is conceptually close to the twin's "ruptured plate widens joint limit". The assignee was not verified — [USPTO PDF](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/11113862)

### Inferences
- Compared with the hand twin, by how injury is decided:
  - Scripted hit zones or per-part HP: RimWorld, Kenshi, Euphoria titles (via game logic), and the Skyrim mods.
  - Physics-computed impact energy or momentum mapped to HP or abstract damage: Exanima, Half Sword, Blade & Sorcery, Bonelab.
  - Material-property tolerances per tissue layer: Dwarf Fortress. Its thresholds are game-tuned and partly unverified rather than literature-calibrated, and the simulation is not continuous 3D rigid-body physics.
  - Joint-force thresholds: Toribash. These are user-tunable, not literature-based.
- Lasting functional consequences that change the mechanics, not just a stat: only Dwarf Fortress (a limb disabled by a severed tendon, ligament or motor nerve) and Toribash (a fractured joint loses motor control) document this. MASS shows the musculoskeletal version (muscle weakness or contracture changes gait), but not caused by injury. The USPTO patent describes altering joint constraints after injury in the abstract.
- On the evidence found, the twin's combination appears unique: a muscle-driven MuJoCo model, literature tissue thresholds per structure (bone force, tendon force, volar plate torque), and consequences fed back into the same physics model in real time in a browser. The closest conceptual relatives are Dwarf Fortress (tissue layers plus functional loss), Geijtenbeek 2011 (literature injury criteria on physics characters), and MASS (pathology changes musculoskeletal control).

### Gaps
- No documented technical details (beyond marketing and player reports) were found for Exanima, Half Sword, Blade & Sorcery or Bonelab damage formulas. GDC talks for these titles were not located.
- Not researched or not found with sources: Gang Beasts, Human Fall Flat, Teardown-style destruction of bodies, Surgeon Simulator, Fallout VATS locational damage, Arma ACE medical, Escape from Tarkov limb HP, Project Zomboid, Overgrowth, Sumotori Dreams, and Unity physical animation packages. These are omitted rather than characterised.
- Toribash default threshold values and the exact physical quantity tested were not found.
- The full texts of Geijtenbeek 2011 (which criteria and thresholds, for example HIC or acceleration limits) and Laclé & Pronost 2012 (thresholds, functional effects) were not accessible.
- Whether Dwarf Fortress tendon or ligament damage is permanent or heals in v50 is unclear in the sources.
- I found no game or simulator that implements tendon rupture from computed muscle-tendon force with a matching loss of force. This absence is based on the searches above, not on an exhaustive survey.
