// Mano anatomica: MyoHand (MyoSim, Apache-2.0; derived from MoBL-ARMS, SimTK use agreement, and 2nd-Hand) simulated with MuJoCo 3.17 (WebAssembly) and drawn with three.js r186.
// model/myohand_r.xml comes from tools/compose_hand.py: forearm + hand, 23 joints, 39 Hill-type muscles whose tendons
// wrap over the bones, an arm root with mass on a vertical slide (driven by the "arm_lift" position actuator, released
// for a fall), a table, a dumbbell, and a hammer and a ball for the trauma scenarios.
// Two ways to drive it:
//  - Postura: a gesture is a set of joint angles. Every 10 ms a controller turns the angle error into the joint torques
//    needed (PD on the mass matrix + gravity/Coriolis + passive forces) and finds the muscle activations that make
//    those torques: min |R(a) - tau|^2 + lambda |a|^2 with 0 <= a <= max, where R(a) = sum_i moment_i (gain_i a_i +
//    bias_i) uses each muscle's force-length-velocity gain at that instant. So the muscles that fire are the ones that
//    can, with their real moment arms and strengths, and contacts (the dumbbell) are felt as a torque error.
//  - Muscoli: the activations come from the sliders.
// URL: ?mode=muscle  ?gesture=fist  ?lower=0..100  ?debug  ?regress (regression run, see regress.js)
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import loadMujoco from './vendor/mujoco/mujoco.js';
import { Blood } from './blood.js?v=5';
import { Fatigue, supplyGroup } from './fatigue.js?v=1';
import { HandIK, Twin } from './twin.js?v=15';

const $ = (id) => document.getElementById(id);
const params = new URLSearchParams(location.search);
const D2R = Math.PI / 180;
const num = (v, d = 1) => v.toFixed(d).replace('.', ',');
const CTRL_PERIOD = 0.01;                    // controller period (s), whatever the time step
const RAISE_MAX = 0.12;                      // how far the demo lifts the arm above its start (m)

// ------------------------------------------------------------------ anatomy: names and groups (Italian UI)
const DIGIT = { 2: 'indice', 3: 'medio', 4: 'anulare', 5: 'mignolo' };
const GROUPS = [['polso', 'Polso e avambraccio'], ['fles', 'Flessori delle dita'], ['est', 'Estensori delle dita'],
                ['pollice', 'Pollice'], ['intr', 'Intrinseci (lombricali, interossei)']];
const NAMED = {
  ECRL: ['Estensore radiale lungo del carpo', 'polso'], ECRB: ['Estensore radiale breve del carpo', 'polso'],
  ECU: ['Estensore ulnare del carpo', 'polso'], FCR: ['Flessore radiale del carpo', 'polso'],
  FCU: ['Flessore ulnare del carpo', 'polso'], PL: ['Palmare lungo', 'polso'], PT: ['Pronatore rotondo', 'polso'],
  PQ: ['Pronatore quadrato', 'polso'], EDM: ['Estensore del mignolo', 'est'], EIP: ["Estensore proprio dell'indice", 'est'],
  EPL: ['Estensore lungo del pollice', 'pollice'], EPB: ['Estensore breve del pollice', 'pollice'],
  FPL: ['Flessore lungo del pollice', 'pollice'], APL: ['Abduttore lungo del pollice', 'pollice'], OP: ['Opponente del pollice', 'pollice'],
  // added by tools/compose_hand.py (MyoHand lacks them, so the thumb could not pinch)
  APB: ['Abduttore breve del pollice', 'pollice'], FPB: ['Flessore breve del pollice', 'pollice'],
  ADPo: ['Adduttore del pollice, capo obliquo', 'pollice'], ADPt: ['Adduttore del pollice, capo trasverso', 'pollice'],
};
const SERIES = { FDS: ['Flessore superficiale', 'fles'], FDP: ['Flessore profondo', 'fles'], EDC: ['Estensore comune', 'est'],
                 RI: ['Interosseo radiale', 'intr'], LU_RB: ['Lombricale', 'intr'], UI_UB: ['Interosseo ulnare', 'intr'] };
function muscleInfo(n) {
  if (NAMED[n]) return { it: NAMED[n][0], group: NAMED[n][1] };
  const m = n.match(/^(FDS|FDP|EDC|RI|LU_RB|UI_UB)(\d)$/);
  if (m) return { it: `${SERIES[m[1]][0]} · ${DIGIT[m[2]]}`, group: SERIES[m[1]][1] };
  return { it: n, group: 'polso' };
}

// gestures = joint angles in degrees (model conventions, measured with tools/muscle_map.py: wrist flexion +,
// pronation +, radial deviation +; thumb flexion is negative at CMC, MP and IP)
const finger = (n, mcp, pip, dip, abd = 0) => ({ [`mcp${n}_flexion`]: mcp, [`pm${n}_flexion`]: pip, [`md${n}_flexion`]: dip, [`mcp${n}_abduction`]: abd });
const fingers = (mcp, pip, dip) => Object.assign({}, ...[2, 3, 4, 5].map((n) => finger(n, mcp, pip, dip)));
const thumb = (cf, ca, mp, ip) => ({ cmc_flexion: cf, cmc_abduction: ca, mp_flexion: mp, ip_flexion: ip });
const wrist = (fl = 0, dev = 0, ps = 0) => ({ flexion: fl, deviation: dev, pro_sup: ps });
// relaxed hand = the rest posture of the passive joint springs (tools/compose_hand.py): MCP cascade 40-55 deg
const RELAX = { ...wrist(), ...finger(2, 40, 15, 5), ...finger(3, 45, 15, 5), ...finger(4, 50, 15, 5), ...finger(5, 55, 15, 5), ...thumb(0, 15, -10, -5) };
const GESTURES = {
  relax: ['Rilassata', RELAX],
  open: ['Aperta', { ...wrist(), ...finger(2, 0, 0, 0, 10), ...finger(3, 0, 0, 0), ...finger(4, 0, 0, 0, -10), ...finger(5, 0, 0, 0, -12), ...thumb(25, 30, 10, 5) }],
  fist: ['Pugno', { ...wrist(), ...fingers(85, 90, 70), ...thumb(-25, 30, -35, -45) }, { grip: true }],
  pinch: ['Pinza', { ...wrist(), ...finger(2, 45, 50, 30), ...finger(3, 35, 45, 25), ...finger(4, 35, 45, 25), ...finger(5, 35, 45, 25), ...thumb(-35, 40, -20, -20) }],
  point: ['Indica', { ...wrist(), ...finger(2, 0, 0, 0), ...finger(3, 85, 90, 70), ...finger(4, 85, 90, 70), ...finger(5, 85, 90, 70), ...thumb(-30, 35, -35, -40) }],
  thumbup: ['Pollice su', { ...wrist(), ...fingers(85, 90, 70), ...thumb(25, 10, 10, 5) }],
  grasp: ['Presa', { ...wrist(), ...fingers(80, 85, 70), ...thumb(-40, 40, -35, -40) }, { grip: true }],
  // bracing for a fall. The thumb is tucked a little (MP -25, IP -35): stretched out (20, 35, 5, 5) its tip lay in the
  // plane of the palm, and since the palm pads are soft (1-2 cm of fat) and the thumb pulp is not, it took ~40 % of the
  // impulse: the default 10 cm fall broke its distal phalanx at 488-562 N against 500, flipping with every small change
  // to the fingers, and the 20 cm / 14.7 kg fall broke both thumb phalanges along with the radius. Now: 10 cm 46 %
  // (radius 46 %), 20 cm / 14.7 kg the radius alone (NOTES.md, "Soglia della caduta")
  catch: ['Parata', { ...wrist(-40, 0, 0), ...fingers(10, 10, 5), ...thumb(5, 20, -25, -35) }],
  wflex: ['Polso flesso', { ...RELAX, ...wrist(40, 0, 0) }],
  wext: ['Polso esteso', { ...RELAX, ...wrist(-40, 0, 0) }],
};
const PRESETS = {                               // muscle mode: groups switched on at once
  zero: ['Tutti a zero', {}],
  flex: ['Flessori dita', { FDS2: 0.6, FDS3: 0.6, FDS4: 0.6, FDS5: 0.6, FDP2: 0.6, FDP3: 0.6, FDP4: 0.6, FDP5: 0.6 }],
  ext: ['Estensori dita', { EDC2: 0.7, EDC3: 0.7, EDC4: 0.7, EDC5: 0.7, EIP: 0.7, EDM: 0.7 }],
  wristf: ['Flessori polso', { FCR: 0.6, FCU: 0.6, PL: 0.6 }],
  wriste: ['Estensori polso', { ECRL: 0.6, ECRB: 0.6, ECU: 0.6 }],
  thumbop: ['Opposizione', { OP: 0.8, FPL: 0.3 }],
};

// ------------------------------------------------------------------ renderer, scene
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
renderer.toneMapping = THREE.AgXToneMapping;
renderer.toneMappingExposure = 1.1;
renderer.shadowMap.enabled = true; renderer.shadowMap.type = THREE.PCFShadowMap;
$('app').appendChild(renderer.domElement);
const scene = new THREE.Scene();
scene.background = new THREE.Color(0x14171c);
const camera = new THREE.PerspectiveCamera(32, 16 / 9, 0.01, 50);
const timer = new THREE.Timer(); timer.connect(document);
const mjRoot = new THREE.Group(); mjRoot.rotation.x = -Math.PI / 2; scene.add(mjRoot);   // MuJoCo Z-up -> three Y-up
let controls;

// ------------------------------------------------------------------ state
let mj, model, data, mulBuf;
const st = { mode: params.get('mode') === 'muscle' ? 'muscle' : 'pose', running: true, speed: 1, simAcc: 0, steps: 0,
             gesture: params.get('gesture') ?? 'relax', amax: 1, lower: 0, lowerGoal: -Number(params.get('height') ?? 0) / 100,
             grip: 0, obj0: null, objLift: 0, objOnTable: true, objMass: 1, seq: null, rtf: 0, seqDepth: 0.065, seqHold: 0.8, armSpeed: 0.15, gripEffort: 0.8, armFree: false,
             trauma: null, traumaMsg: '', pitch: 0, pitchGoal: 0, fallHeight: 0.10, fallMass: 3, hammerSpeed: 5, hammerMass: 0.6, ballSpeed: 8, wristForce: 0,
             // circulation (stage 4): cuff pressures (mmHg), wrist height above the heart at the start pose (m)
             cuff: { radial: 0, ulnar: 0, tourniquet: 0 }, heartH: 0, woundPress: false, examPress: null, circ: null, bloodMsg: '' };
const ids = {};                               // names -> ids
let hand = [];                                // hand joints: {name, qadr, dof, lo, hi}
let mus = [];                                 // muscles: {name, it, group, ten, actadr, F0, r, lr, prm, bprm, acc0}
let goal, cur;                                // target joint angles (rad): requested and smoothed
let act = null, manual = null;                // controller activations, slider activations
const geomNodes = [];                         // {i, node, kind}
let tendonMesh, segOwner = [], hoverMuscle = -1;

// ------------------------------------------------------------------ load
async function loadModel() {
  mj = await loadMujoco();
  const xml = await fetch('./model/myohand_r.xml', { cache: 'no-cache' }).then((r) => r.text());   // revalidate: the model is regenerated by tools/compose_hand.py
  const files = [...new Set([...xml.matchAll(/file="([^"]+)"/g)].map((m) => m[1]))];
  mj.FS.mkdir('/model'); mj.FS.mkdir('/model/meshes');
  await Promise.all(files.map(async (f) => mj.FS.writeFile(`/model/${f}`, new Uint8Array(await fetch(`./model/${f}`).then((r) => r.arrayBuffer())))));
  mj.FS.writeFile('/model/myohand_r.xml', xml);
  model = mj.MjModel.from_xml_path('/model/myohand_r.xml');
  data = new mj.MjData(model);
  mulBuf = new mj.DoubleBuffer(model.nv);
  st.net = await fetch('./model/vessels.json', { cache: 'no-cache' }).then((r) => r.json());   // tools/compose_vessels.py
  // skin: tools/skin_primitives.py -> skin_surface.py -> skin_blender.py -> skin_weights.py
  st.skinHdr = await fetch('./model/skin.json', { cache: 'no-cache' }).then((r) => r.json());
  st.skinBin = await fetch('./model/skin.bin', { cache: 'no-cache' }).then((r) => r.arrayBuffer());
}
const OBJ = (k) => mj.mjtObj[k].value;
const name2id = (k, n) => mj.mj_name2id(model, OBJ(k), n);
const id2name = (k, i) => mj.mj_id2name(model, OBJ(k), i);
function jointId(n) {                         // MyoSim names are not consistent about the _r suffix
  for (const c of [n, `${n}_r`, n.replace(/_r$/, '')]) { const j = name2id('mjOBJ_JOINT', c); if (j >= 0) return j; }
  throw new Error(`articolazione mancante: ${n}`);
}

function indexModel() {
  const jtype = model.jnt_type, qadr = model.jnt_qposadr, dadr = model.jnt_dofadr, range = model.jnt_range;
  hand = [];
  ids.free = {};                                          // free joints of the objects: qpos/dof addresses by body name
  for (let j = 0; j < model.njnt; j++) {
    const name = id2name('mjOBJ_JOINT', j);
    if (jtype[j] === 0) { ids.free[id2name('mjOBJ_BODY', model.jnt_bodyid[j])] = { q: qadr[j], dof: dadr[j] }; continue; }
    if (name === 'arm_z') { ids.armQ = qadr[j]; ids.armDof = dadr[j]; continue; }   // slide: the arm root
    if (jtype[j] === 2) continue;                          // the other slides move the nodes of the soft pulps
    if (name === 'arm_pitch') { ids.pitchQ = qadr[j]; ids.pitchDof = dadr[j]; continue; }   // forearm tilt about the elbow
    const kt = /^(flexion|deviation)/.test(name) ? 8 : /^pro_sup/.test(name) ? 4 : /^(cmc|mp_|ip_)/.test(name) ? 1.2 : 1.0;   // N·m/rad
    // grip torque per joint at 100% (N·m, sign = flexion): finger MCP/PIP/DIP, thumb flexes negative
    const grip = /^mcp\d_flexion/.test(name) ? 0.8 : /^pm\d/.test(name) ? 0.5 : /^md\d/.test(name) ? 0.25
      : /^cmc_flexion/.test(name) ? -0.6 : /^(mp_|ip_)flexion/.test(name) ? -0.3 : 0;
    hand.push({ name, j, qadr: qadr[j], dof: dadr[j], lo: range[2 * j], hi: range[2 * j + 1], kt, grip });
  }
  const trn = model.actuator_trnid, actadr = model.actuator_actadr, gp = model.actuator_gainprm, bp = model.actuator_biasprm;
  const lr = model.actuator_lengthrange, acc0 = model.actuator_acc0;
  mus = [];
  ids.armAct = name2id('mjOBJ_ACTUATOR', 'arm_lift'); ids.tiltAct = name2id('mjOBJ_ACTUATOR', 'arm_tilt');
  for (let i = 0; i < model.nu; i++) {
    if (i === ids.armAct || i === ids.tiltAct) continue;   // the arm actuators are not muscles
    const n = id2name('mjOBJ_ACTUATOR', i), info = muscleInfo(n), F0 = gp[10 * i + 2];
    mus.push({ i, name: n, ...info, ten: trn[2 * i], actadr: actadr[i], F0, r: 0.0007 + 0.00013 * Math.sqrt(F0),
               lr: [lr[2 * i], lr[2 * i + 1]], prm: Array.from(gp.slice(10 * i, 10 * i + 10)),
               bprm: Array.from(bp.slice(10 * i, 10 * i + 10)), acc0: acc0[i] });
  }
  ids.root = name2id('mjOBJ_BODY', 'myoarm_r_root');
  ids.table = name2id('mjOBJ_BODY', 'table');
  ids.obj = name2id('mjOBJ_BODY', 'dumbbell');
  ids.hammer = name2id('mjOBJ_BODY', 'hammer'); ids.ball = name2id('mjOBJ_BODY', 'ball');
  if (ids.obj < 0 || ids.table < 0 || ids.armAct < 0 || ids.tiltAct < 0 || ids.hammer < 0 || ids.ball < 0 || ids.armQ === undefined || ids.pitchQ === undefined)
    throw new Error('modello vecchio (manca braccio, manubrio, martello o palla): rigenerarlo con tools/compose_hand.py');
  ids.objQ = ids.free.dumbbell.q; ids.objDof = ids.free.dumbbell.dof;
  ids.armGain = [model.actuator_gainprm[10 * ids.armAct], model.actuator_biasprm[10 * ids.armAct + 1], model.actuator_biasprm[10 * ids.armAct + 2]];
  ids.armMass0 = model.body_mass[ids.root];
  ids.radiusBody = name2id('mjOBJ_BODY', 'radius_r');
  ids.radiusAxis = name2id('mjOBJ_GEOM', 'radius_coll_2_r');       // capsule along the shaft: its z axis is the bone's long axis
  ids.hammerHead = name2id('mjOBJ_GEOM', 'hammer_head'); ids.hammerSize0 = Array.from(model.geom_size.slice(3 * ids.hammerHead, 3 * ids.hammerHead + 3));
  ids.hammerMass0 = model.body_mass[ids.hammer]; ids.hammerInertia0 = Array.from(model.body_inertia.slice(3 * ids.hammer, 3 * ids.hammer + 3));
  ids.armBodies = []; for (let b = 1; b < model.nbody; b++) if (model.body_rootid[b] === ids.root) ids.armBodies.push(b);
  ids.objGeoms = new Set(); for (let g = 0; g < model.ngeom; g++) if (model.geom_bodyid[g] === ids.obj) ids.objGeoms.add(g);
  // soft pulps (flex): each belongs to the distal phalanx that carries it (its holder body's parent)
  ids.flexBody = []; ids.flexName = [];
  for (let f = 0; f < model.nflex; f++) {
    const n = id2name('mjOBJ_FLEX', f), bone = n.replace(/^pulp_/, '');
    ids.flexName.push(n); ids.flexBody.push(name2id('mjOBJ_BODY', bone));
  }
  ids.objMass0 = model.body_mass[ids.obj]; ids.objInertia0 = Array.from(model.body_inertia.slice(3 * ids.obj, 3 * ids.obj + 3));
  if (mus.some((m, k) => m.i !== k)) throw new Error('gli attuatori muscolari devono venire prima di arm_lift');
  act = new Float64Array(mus.length); manual = new Float64Array(mus.length);
  goal = new Float64Array(hand.length); cur = new Float64Array(hand.length);
}

// ------------------------------------------------------------------ visuals built from the compiled model
const boneMat = new THREE.MeshStandardMaterial({ color: 0xe8dcc4, roughness: 0.55 });
const volMat = new THREE.MeshStandardMaterial({ color: 0xd9a38a, roughness: 0.7, transparent: true, opacity: 0.16, depthWrite: false });
const wrapMat = new THREE.MeshStandardMaterial({ color: 0x5ab0ff, roughness: 0.4, transparent: true, opacity: 0.35, depthWrite: false });
const meshCache = new Map();
function meshGeometry(m) {
  if (meshCache.has(m)) return meshCache.get(m);
  const va = model.mesh_vertadr[m], vn = model.mesh_vertnum[m], fa = model.mesh_faceadr[m], fn = model.mesh_facenum[m];
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(model.mesh_vert.slice(3 * va, 3 * (va + vn))), 3));
  g.setIndex(new THREE.BufferAttribute(Uint32Array.from(model.mesh_face.slice(3 * fa, 3 * (fa + fn))), 1));
  g.computeVertexNormals();
  meshCache.set(m, g);
  return g;
}
function geomGeometry(i) {
  const t = model.geom_type[i], s = model.geom_size.slice(3 * i, 3 * i + 3);
  let g;
  if (t === 2) g = new THREE.SphereGeometry(s[0], 24, 16);
  else if (t === 3) { g = new THREE.CapsuleGeometry(s[0], 2 * s[1], 6, 14); g.rotateX(Math.PI / 2); }
  else if (t === 4) { g = new THREE.SphereGeometry(1, 20, 14); g.scale(s[0], s[1], s[2]); }
  else if (t === 5) { g = new THREE.CylinderGeometry(s[0], s[0], 2 * s[1], 20); g.rotateX(Math.PI / 2); }
  else if (t === 6) g = new THREE.BoxGeometry(2 * s[0], 2 * s[1], 2 * s[2]);
  else if (t === 7) g = meshGeometry(model.geom_dataid[i]);
  return g;
}
function buildVisuals() {
  const group = model.geom_group, rgba = model.geom_rgba;
  for (let i = 0; i < model.ngeom; i++) {
    const n = id2name('mjOBJ_GEOM', i) ?? '', body = id2name('mjOBJ_BODY', model.geom_bodyid[i]);
    if (/clavicle|scapula/.test(n)) continue;                 // no torso in this model: hide the shoulder girdle
    let kind, mat;
    if (n === 'table_top' || [ids.obj, ids.hammer, ids.ball].includes(model.geom_bodyid[i])) {
      kind = 'prop';
      const metal = /^(handle|plate_|hammer_head)/.test(n);
      mat = new THREE.MeshStandardMaterial({ roughness: metal ? 0.35 : n === 'ball_geom' ? 0.6 : 0.85, metalness: metal ? 0.7 : 0 });
      mat.color.setRGB(rgba[4 * i], rgba[4 * i + 1], rgba[4 * i + 2], THREE.SRGBColorSpace);
    } else if (group[i] === 0 && model.geom_type[i] === 7) { kind = body === 'humerus_r' ? 'humerus' : 'bone'; mat = boneMat.clone(); }
    else if (group[i] === 4) { kind = 'volume'; mat = volMat.clone(); }        // own materials: injuries tint one bone
    else if (group[i] === 3) { kind = 'wrap'; mat = wrapMat; }
    else continue;
    const g = geomGeometry(i); if (!g) continue;
    const node = new THREE.Mesh(g, mat);
    node.matrixAutoUpdate = false;
    node.castShadow = kind === 'bone' || kind === 'prop' || kind === 'humerus';
    node.receiveShadow = kind === 'prop' || kind === 'bone';
    node.renderOrder = kind === 'volume' ? 2 : kind === 'wrap' ? 3 : 0;
    node.userData = { geom: i, kind };
    mjRoot.add(node);
    geomNodes.push({ i, node, kind, body: model.geom_bodyid[i] });
  }
  // soft pulps: the flex's boundary triangles, vertices moved every frame from flexvert_xpos (they deform on contact)
  const shell = model.flex_shell, sAdr = model.flex_shelldataadr, sNum = model.flex_shellnum, vAdr = model.flex_vertadr, vNum = model.flex_vertnum;
  for (let f = 0; f < model.nflex; f++) {
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(3 * vNum[f]), 3).setUsage(THREE.DynamicDrawUsage));
    g.setIndex(Array.from(shell.slice(sAdr[f], sAdr[f] + 3 * sNum[f])));
    const mat = new THREE.MeshStandardMaterial({ color: 0xd99a84, roughness: 0.6, transparent: true, opacity: 0.45, depthWrite: false, side: THREE.DoubleSide });
    const node = new THREE.Mesh(g, mat); node.renderOrder = 2; node.frustumCulled = false;
    mjRoot.add(node);
    geomNodes.push({ i: -1, flex: f, node, kind: 'volume', body: ids.flexBody[f], baseOpacity: 0.45 });
  }
  // muscle-tendon paths: one instanced cylinder per path segment, coloured by activation (plus room for the 4 mm
  // pieces of the stretches drawn under the skin, see drawUnderSkin)
  const maxSeg = 2 * model.nwrap + 4000;
  tendonMesh = new THREE.InstancedMesh(new THREE.CylinderGeometry(1, 1, 1, 8, 1), new THREE.MeshStandardMaterial({ roughness: 0.45 }), maxSeg);
  tendonMesh.instanceMatrix.setUsage(THREE.DynamicDrawUsage);
  tendonMesh.setColorAt(0, new THREE.Color());
  tendonMesh.frustumCulled = false; tendonMesh.castShadow = true;
  mjRoot.add(tendonMesh);
  segOwner = new Int16Array(maxSeg);
}
const _m = new THREE.Matrix4(), _p = new THREE.Vector3(), _q = new THREE.Vector3(), _d = new THREE.Vector3(), _s = new THREE.Vector3(), _sc = new THREE.Vector3();
const _quat = new THREE.Quaternion(), YAX = new THREE.Vector3(0, 1, 0), ZAX = new THREE.Vector3(0, 0, 1), _c = new THREE.Color();
const RELAXED = new THREE.Color(0x8a5450), ACTIVE = new THREE.Color(0xff3a16), HOVER = new THREE.Color(0xffd34a), TIRED = new THREE.Color(0x4f5b8c);
function syncVisuals() {
  const xp = data.geom_xpos, xm = data.geom_xmat, fv = data.flexvert_xpos, vAdr = model.flex_vertadr, vNum = model.flex_vertnum;
  for (const { i, flex, node } of geomNodes) {
    if (!node.visible) continue;
    if (flex !== undefined) {                                     // soft pulp: copy its vertices
      const a = 3 * vAdr[flex], pos = node.geometry.attributes.position;
      pos.array.set(fv.subarray ? fv.subarray(a, a + 3 * vNum[flex]) : fv.slice(a, a + 3 * vNum[flex]));
      pos.needsUpdate = true; node.geometry.computeVertexNormals();
      continue;
    }
    const o = 9 * i, p = 3 * i;
    node.matrix.set(xm[o], xm[o + 1], xm[o + 2], xp[p], xm[o + 3], xm[o + 4], xm[o + 5], xp[p + 1], xm[o + 6], xm[o + 7], xm[o + 8], xp[p + 2], 0, 0, 0, 1);
    node.matrixWorldNeedsUpdate = true;
  }
  if (markers.length) {
    const xa = data.xanchor, xx = data.xaxis;
    for (const mk of markers) {
      const j = mk.joint; mk.mesh.position.set(xa[3 * j], xa[3 * j + 1], xa[3 * j + 2]);
      mk.mesh.quaternion.setFromUnitVectors(ZAX, _d.set(xx[3 * j], xx[3 * j + 1], xx[3 * j + 2]));
    }
  }
  syncSkin(); updateShell();                                      // the shell first: vessels and tendons stay under it
  if (blood) { syncVessels(); tintPerfusion(); }
  if (!tendonMesh.visible) return;
  const wx = data.wrap_xpos, wo = data.wrap_obj, wadr = data.ten_wrapadr, wnum = data.ten_wrapnum, a = data.act;
  const cap = tendonMesh.instanceMatrix.count;
  let n = 0;
  const put = (p, q, r) => {                                      // one cylinder from p to q
    _d.subVectors(q, p); const len = _d.length(); if (len < 1e-5 || n >= cap) return;
    _quat.setFromUnitVectors(YAX, _d.divideScalar(len));
    _m.compose(_s.addVectors(p, q).multiplyScalar(0.5), _quat, _sc.set(r, len, r));
    tendonMesh.setMatrixAt(n, _m); tendonMesh.setColorAt(n, _c); segOwner[n] = curMuscle; n++;
  };
  let curMuscle = -1;
  for (const m of mus) {
    const adr = wadr[m.ten], cnt = wnum[m.ten];
    const level = Math.min(1, a[m.actadr]);
    _c.copy(RELAXED).lerp(ACTIVE, Math.pow(level, 0.6));
    if ((m.avail ?? 1) < 0.98) _c.lerp(TIRED, Math.min(1, (1 - m.avail) * 1.5));   // fatigue / ischaemia: toward slate
    if (m.torn) _c.copy(TORN);
    if (m.i === hoverMuscle) _c.copy(HOVER);
    curMuscle = m.i;
    for (let k = adr; k < adr + cnt - 1; k++) {
      if (wo[k] === -2 || wo[k + 1] === -2) continue;           // a pulley splits the path
      _p.set(wx[3 * k], wx[3 * k + 1], wx[3 * k + 2]); _q.set(wx[3 * k + 3], wx[3 * k + 4], wx[3 * k + 5]);
      drawUnderSkin(_p, _q, m.r + 0.0006, m.r, put, k);           // key: the wrap point index
    }
  }
  tendonMesh.count = n;
  tendonMesh.instanceMatrix.needsUpdate = true; tendonMesh.instanceColor.needsUpdate = true;
}

// ------------------------------------------------------------------ control: gesture -> joint torques -> muscle activations
function setGesture(key) {
  const q = GESTURES[key]?.[1]; if (!q) return;
  if (twinOn()) {                                           // a gesture (or a reset, a demo, a trauma) ends the webcam control
    twin.stop();
    if (st.twinParked) { resetObject(); st.twinParked = false; }
    syncTwinUI();
  }
  st.gesture = key;
  for (let h = 0; h < hand.length; h++) {
    const base = hand[h].name.replace(/_r$/, '');
    const deg = q[base] ?? RELAX[base] ?? 0;
    goal[h] = THREE.MathUtils.clamp(deg * D2R, hand[h].lo, hand[h].hi);
  }
  document.querySelectorAll('#gestures button').forEach((b) => b.setAttribute('aria-pressed', String(b.dataset.g === key)));
}
let Hm, fv, cols, accBuf, dofRow, qpHi, qpG, qpD, qpXn, qpL, qpIdx;
// activation solver (13/11, after an independent review): the 43-muscle problem is solved exactly (box-QP below)
// instead of 30 projected Gauss-Seidel sweeps, which stopped up to 0.35 activation units from the optimum, so some
// postures depended on the sweep count. With the exact solution the penalty can be 10x lower (lamRel 2e-4, was 2e-3):
// the 64-posture finger test misses 5 instead of 11 from the relaxed hand and 7 instead of 11 from a fist, every
// gesture is as good or better, and the solve is cheaper (0.12 vs 0.20 ms). Weighting the joint rows by 1/kt helped
// the fingers as much but let the wrist give way under the dumbbell (45 deg of flexion): not used.
// Exposed on __app: lamRel, and the last solve's iterations and time.
const SOLVER = { lamRel: 2e-4, iters: 0, solveMs: 0 };
// min 0.5 x'Hx - f'x with 0 <= x <= hi (H positive definite): projected Newton (Bertsekas 1982). Each iteration fixes
// the variables on a bound whose gradient points outward, takes the Newton step on the others (Cholesky) and
// backtracks along the projected path (Armijo). Exact to 1e-9 in a few iterations for these 43 variables.
function boxQP(H, f, x, hi, n) {
  const obj = (v) => { let s = 0; for (let i = 0; i < n; i++) { let r = 0; for (let j = 0; j < n; j++) r += H[i * n + j] * v[j]; s += v[i] * (0.5 * r - f[i]); } return s; };
  let it = 0;
  for (; it < 60; it++) {
    let nf = 0;
    for (let i = 0; i < n; i++) {
      let r = -f[i]; for (let j = 0; j < n; j++) r += H[i * n + j] * x[j]; qpG[i] = r;
      const atLo = x[i] <= 1e-12 && r > 0, atHi = x[i] >= hi[i] - 1e-12 && r < 0;
      if (!atLo && !atHi) qpIdx[nf++] = i;
    }
    if (!nf) break;
    // Cholesky of H[free, free] (row-major, lower), then L L' d = -g
    for (let a = 0; a < nf; a++) {
      for (let b = 0; b <= a; b++) {
        let s = H[qpIdx[a] * n + qpIdx[b]];
        for (let k = 0; k < b; k++) s -= qpL[a * n + k] * qpL[b * n + k];
        qpL[a * n + b] = a === b ? Math.sqrt(Math.max(s, 1e-18)) : s / qpL[b * n + b];
      }
    }
    for (let a = 0; a < nf; a++) { let s = -qpG[qpIdx[a]]; for (let k = 0; k < a; k++) s -= qpL[a * n + k] * qpD[k]; qpD[a] = s / qpL[a * n + a]; }
    for (let a = nf - 1; a >= 0; a--) { let s = qpD[a]; for (let k = a + 1; k < nf; k++) s -= qpL[k * n + a] * qpD[k]; qpD[a] = s / qpL[a * n + a]; }
    const f0 = obj(x); let t = 1, delta = 0;
    for (let ls = 0; ls < 30; ls++, t *= 0.5) {
      qpXn.set(x); let gd = 0;
      for (let a = 0; a < nf; a++) { const i = qpIdx[a]; qpXn[i] = Math.min(Math.max(x[i] + t * qpD[a], 0), hi[i]); gd += qpG[i] * (qpXn[i] - x[i]); }
      if (obj(qpXn) <= f0 + 1e-4 * gd) break;
    }
    for (let i = 0; i < n; i++) delta = Math.max(delta, Math.abs(qpXn[i] - x[i]));
    x.set(qpXn);
    if (delta < 1e-9) break;
  }
  return it;
}
// Terminal tendon slack (compose_hand.py, 2f). The pulley network gives EDC's lateral bands half the tension whatever
// the posture; in the hand they go slack as the PIP flexes and the DIP loses its extension (Elson's test). Per finger:
// s = how much shorter the bands' branch got than the central slip's since the straight finger (passive tendons
// EXT_LB_F, EXT_CS_F); bands' share w = 0.5 (1 + tanh(min(s, 0) / W)); the tension they lose stays on the hood. So each
// extensor of that finger (EDC, plus EIP / EDM) has its moment row changed by (w - 0.5) J_lb: applied to the physics
// as qfrc_applied (with the previous step's muscle force) and to the controller's columns
let slack = null;
function buildSlack() {
  const k = name2id('mjOBJ_NUMERIC', 'terminal_slack_w');
  if (k < 0) { slack = null; return; }                       // an older model without the branch tendons
  const d0 = new mj.MjData(model); mj.mj_forward(model, d0); const L0 = Float64Array.from(d0.ten_length); d0.delete();
  const fingers = [2, 3, 4, 5].map((F) => {
    const cs = name2id('mjOBJ_TENDON', `EXT_CS_${F}`), lb = name2id('mjOBJ_TENDON', `EXT_LB_${F}`);
    const acts = (F === 2 ? ['EDC2', 'EIP'] : F === 5 ? ['EDC5', 'EDM'] : [`EDC${F}`]).map((n) => name2id('mjOBJ_ACTUATOR', n));
    return { F, cs, lb, cs0: L0[cs], lb0: L0[lb], acts, w: 0.5, dJ: [] };
  });
  slack = { W: model.numeric_data[model.numeric_adr[k]], fingers, ofAct: new Map(), touched: new Set() };
  for (const f of fingers) for (const a of f.acts) slack.ofAct.set(a, f);
}
function updateSlack() {                                      // shares and moment changes from the current pose
  if (!slack) return;
  const L = data.ten_length, J = data.ten_J, adr = model.ten_J_rowadr, nnz = model.ten_J_rownnz, col = model.ten_J_colind;
  for (const f of slack.fingers) {
    const s = (L[f.lb] - f.lb0) - (L[f.cs] - f.cs0);
    f.w = 0.5 * (1 + Math.tanh(Math.min(s, 0) / slack.W));
    f.dJ.length = 0;
    for (let k = adr[f.lb]; k < adr[f.lb] + nnz[f.lb]; k++) f.dJ.push(col[k], (f.w - 0.5) * J[k]);   // pairs dof, value
  }
}
function applySlack() {
  if (!slack) return;
  const qa = data.qfrc_applied, fa = data.actuator_force;
  for (const dof of slack.touched) qa[dof] = 0;
  for (const f of slack.fingers) for (const a of f.acts) {
    const F = fa[a];
    for (let k = 0; k < f.dJ.length; k += 2) { qa[f.dJ[k]] += F * f.dJ[k + 1]; slack.touched.add(f.dJ[k]); }
  }
}
function control(dt) {
  const nu = mus.length, nh = hand.length;              // muscles are actuators 0..nu-1 (the arm actuator comes last)
  // smoothed target: joints move toward the gesture at most 3 rad/s (following the webcam: faster, see TWIN_SLEW)
  const twinning = st.gesture === 'twin';
  if (twinning) applyTwin();
  const slew = twinning ? TWIN_SLEW : 3;
  for (let h = 0; h < nh; h++) cur[h] += THREE.MathUtils.clamp(goal[h] - cur[h], -slew * dt, slew * dt);
  const q = data.qpos, qd = data.qvel, nv = model.nv;
  const kp = 400, kd = 2 * 0.9 * Math.sqrt(kp);
  if (!accBuf) {
    accBuf = new Array(nv).fill(0); dofRow = new Int16Array(nv).fill(-1); hand.forEach((J, h) => (dofRow[J.dof] = h));
    cols = Array.from({ length: nu }, () => new Float64Array(nh)); Hm = new Float64Array(nu * nu); fv = new Float64Array(nu);
    qpHi = new Float64Array(nu); qpG = new Float64Array(nu); qpD = new Float64Array(nu);
    qpXn = new Float64Array(nu); qpL = new Float64Array(nu * nu); qpIdx = new Int32Array(nu);
  }
  const acc = accBuf;
  for (let h = 0; h < nh; h++) { const J = hand[h]; acc[J.dof] = kp * (cur[h] - q[J.qadr]) - kd * qd[J.dof]; }
  mj.mj_mulM(model, data, mulBuf, acc);
  const Macc = mulBuf.GetView(), bias = data.qfrc_bias, pas = data.qfrc_passive;
  const tau = new Float64Array(nh);
  // inertia-scaled PD moves a free finger; against an object it gives almost nothing (a finger weighs ~10 g), so a
  // stiffness in N·m/rad adds the effort a blocked joint asks for: the grip grows with how far the fingers are from
  // the gesture, and the muscles' own limits cap it
  // grip: in the grasping gestures every flexion joint also asks for a flexion torque (N·m at 100%), so the squeeze is
  // shared by all the flexors according to their moment arms and strength, instead of following the posture error
  const g = twinning ? twinGrip() : GESTURES[st.gesture]?.[2]?.grip ? st.gripEffort : 0;
  for (let h = 0; h < nh; h++) {
    const J = hand[h], d = J.dof, e = cur[h] - q[J.qadr];
    tau[h] = Macc[d] + bias[d] - pas[d] + J.kt * e - 0.03 * J.kt * qd[d] + g * J.grip;
  }
  if (twinning) twinPinchTorque(tau);
  // muscle columns: moment arm x force per unit activation, minus the passive (bias) muscle force
  const len = data.actuator_length, vel = data.actuator_velocity, mom = data.actuator_moment;
  const rnz = data.moment_rownnz, radr = data.moment_rowadr, cind = data.moment_colind;
  for (let i = 0; i < nu; i++) {
    const m = mus[i], c = cols[i]; c.fill(0);
    const g = mj.mju_muscleGain(len[i], vel[i], m.lr, m.acc0, m.prm), b = mj.mju_muscleBias(len[i], m.lr, m.acc0, m.bprm);
    for (let k = radr[i]; k < radr[i] + rnz[i]; k++) {
      const h = dofRow[cind[k]]; if (h < 0) continue;
      c[h] = mom[k] * g; tau[h] -= mom[k] * b;
    }
    const sf = slack?.ofAct.get(i);                      // an extensor whose lateral bands may be slack
    if (sf) for (let k = 0; k < sf.dJ.length; k += 2) { const h = dofRow[sf.dJ[k]]; if (h >= 0) { c[h] += sf.dJ[k + 1] * g; tau[h] -= sf.dJ[k + 1] * b; } }
  }
  // H = C'C + lambda I, f = C' tau, solved exactly within [0, amax] (warm start: the previous activations)
  const t0 = performance.now();
  let trace = 0;
  for (let i = 0; i < nu; i++) {
    for (let j = i; j < nu; j++) { let s = 0; const ci = cols[i], cj = cols[j]; for (let h = 0; h < nh; h++) s += ci[h] * cj[h]; Hm[i * nu + j] = Hm[j * nu + i] = s; }
    let f = 0; for (let h = 0; h < nh; h++) f += cols[i][h] * tau[h]; fv[i] = f; trace += Hm[i * nu + i];
  }
  const lambda = SOLVER.lamRel * trace / nu, amax = st.amax;
  for (let i = 0; i < nu; i++) {
    qpHi[i] = Math.min(amax, mus[i].cap ?? 1, mus[i].avail ?? 1);                      // cap: pain inhibition; avail: fatigue, ischaemia
    Hm[i * nu + i] += lambda; act[i] = Math.min(Math.max(act[i], 0), qpHi[i]);
  }
  SOLVER.iters = boxQP(Hm, fv, act, qpHi, nu);
  SOLVER.solveMs = performance.now() - t0;
  const ctrl = data.ctrl; for (let i = 0; i < nu; i++) ctrl[i] = act[i];
}

// ------------------------------------------------------------------ simulation step and measures
function stepSim() {
  // arm root: move toward the requested height at most 0.15 m/s
  const dt = model.opt.timestep;
  st.lower += THREE.MathUtils.clamp(st.lowerGoal - st.lower, -st.armSpeed * dt, st.armSpeed * dt);
  // arm actuator: target height plus the static sag its weight would cause (kp in N/m), unless released for a fall
  if (!st.armFree) data.ctrl[ids.armAct] = -st.lower + armMass() * 9.81 / ids.armGain[0];
  st.pitch += THREE.MathUtils.clamp(st.pitchGoal - st.pitch, -1.0 * dt, 1.0 * dt);   // forearm tilt, at most 1 rad/s
  data.ctrl[ids.tiltAct] = st.pitch;
  const every = Math.max(1, Math.round(CTRL_PERIOD / dt));
  updateSlack();
  if (st.steps % every === 0) {
    if (st.mode === 'pose') control(dt * every);
    else { const c = data.ctrl; for (let i = 0; i < mus.length; i++) c[i] = Math.min(manual[i], mus[i].cap ?? 1, mus[i].avail ?? 1); }
  }
  applySlack();
  mj.mj_step(model, data);
  st.steps++;
  if (!st.noInjuries) checkInjuries();
  if (blood && st.steps % 2 === 0) { if (st.noInjuries) computeLoads(); stepBlood(2 * dt); }
  runSequence();
  runTrauma();
}
// ------------------------------------------------------------------ injuries (stage 2)
// Each monitored tissue has a load read from the physics and a failure load from the literature (TH, see NOTES.md).
// Loads, every step: external contact force on each bone (crush or impact by an object, the table, the floor), the
// force the radius receives from the carpus (cfrc_int of its children after mj_rnePostConstraint), the torque at the
// extension stop of each joint (joint-limit constraint force: what the volar plate and the collateral ligaments
// carry), and each muscle-tendon force. A 4 ms average smooths single-step spikes of the contact solver.
// Consequences: a torn tendon transmits nothing; a torn volar plate lets the joint go 60° past its stop; a fracture
// turns the bone red and pain inhibits the muscles of that ray (capped at 20 %; the whole hand at 30 % for the wrist);
// a contusion tints the soft tissue: the whole pulp, or a graded damage of the skin where the hammer struck.
const TH = {                                    // failure loads (N, or N·m for torques), sources in NOTES.md
  // distal radius: the strength depends on the load's direction (Troy & Grabiner 2007, J Biomech 40:1670, finite elements
  // of one radius): 2752 N along the axis, 1448 N for a load [-0.139, 0.356, -0.924] (medial, dorsal, axial), i.e. 22.5°
  // off it. Linear between the two and constant beyond are ESTIMATES (only two directions were computed), and so is
  // using the same drop for every side (the paper's load is dorsal and lateral). Cadavers: 2.27 ± 0.88 kN (Chiu & Robinovitch 1998)
  radius: 2752, radiusOff: 1448, radiusOffDeg: 22.5,
  metacarpal: 800,     // metacarpal shaft, 3-point bending: 440-1150 N in two cadaver series (mean of the two)
  phalanx: 500,        // finger crushed dorsal-palmar: fractures at 500 N closing force (Hohendorff 2012); 1485 N mean, 467 N lowest (2013)
  volarPlatePIP: 0.7,  // ESTIMATE: no intact value found; ~140 N (PIP collateral 80-180 N) at ~5 mm from the joint axis
  volarPlateMCP: 1.0,  // ESTIMATE: ~170 N (thumb MCP collaterals 170-187 N) at ~6 mm
  fdpInsertion: 400,   // FDP insertion avulsion (jersey finger): 263-548 N (Felder 2013)
  pulpContusion: 300,  // finger crush: 300 N gave skin contusion and superficial lesions (Hohendorff 2012)
  // Skin struck by the hammer, peak force (N): redness, bruise, abrasion, split.
  // Finger: 78 N = first subcutaneous bleeding in a finite-element finger (10 mm indenter, Results Eng 2025, conservative);
  // 300 N = superficial skin lesions, 16 of 20 cadaver fingers injured, and 500 N = open crush injuries (Hohendorff 2012).
  // Bruise 141 N: 25th percentile of a log-logistic with 80 % at 300 N and the shape measured on the back of the hand (3.29).
  // Back of the hand: bruise 249 N = 25th percentile in volunteers, 14 mm flat face (Behrens 2023, J Biomech 151:111517);
  // the other three values there are ESTIMATES (no open wounds up to ~900 N on the forearm in the same tests)
  skinFinger: [78, 141, 300, 500], skinBack: [140, 249, 500, 1000],
};
// 0 nothing, 1 redness, 2 bruise, 3 abrasion, 4 split skin
const skinGrade = (x) => { let k = 0; while (k < 4 && x.peak >= x.grades[k]) k++; return k; };
const radiusLimit = (deg) => TH.radius + (TH.radiusOff - TH.radius) * Math.min(1, deg / TH.radiusOffDeg);
const RAYS = { 2: ['second', 'indice'], 3: ['third', 'medio'], 4: ['fourth', 'anulare'], 5: ['fifth', 'mignolo'] };
let INJ = [], extF = null, limT = null, injLog = [], pulpF = null, pulpN = null, hitF = null;
function buildInjuries() {
  const B = (n) => { const b = name2id('mjOBJ_BODY', n); if (b < 0) throw new Error(`corpo mancante: ${n}`); return b; };
  const A = (n) => mus.find((m) => m.name === n);
  const bone = (body, label, limit, ray) => ({ id: body, label, kind: 'fracture', body: B(body), limit, ray, unit: 'N', read: () => extF[B(body)] });
  INJ = [];
  // the skin where the hammer struck: its force on that bone (not the table's). The ball is left out: these thresholds are
  // for small hard faces, and a 40 mm convex body needs about 2.5 times the force (Behrens 2023)
  const bruise = (body, name, ray, back = false) => { const g = back ? TH.skinBack : TH.skinFinger;
    return { id: `br_${body}`, get label() { return `${['Pelle', 'Pelle', 'Livido', 'Livido ed escoriazione', 'Pelle spaccata'][skinGrade(this)]} · ${name}`; },
      kind: 'contusion', site: B(body), grades: g, limit: g[1], ray, unit: 'N', read: () => hitF[B(body)] }; };
  INJ.push({ id: 'radius', label: 'Radio distale (polso)', kind: 'fracture', body: B('radius_r'), limit: TH.radius, ray: 'wrist', unit: 'N', read: () => st.wristForce, tilt: () => st.wristTilt });
  INJ.push(bone('firstmc_r', '1° metacarpo (pollice)', TH.metacarpal, 1));
  INJ.push(bone('proximal_thumb_r', 'Falange prossimale del pollice', TH.phalanx, 1));
  INJ.push(bone('distal_thumb_r', 'Falange distale del pollice', TH.phalanx, 1));
  INJ.push(bruise('firstmc_r', '1° metacarpo', 1, true), bruise('proximal_thumb_r', 'falange prossimale del pollice', 1));
  for (const n of [2, 3, 4, 5]) {
    const [en, it] = RAYS[n];
    INJ.push(bruise(`${en}mc_r`, `dorso, ${n}° metacarpo`, n, true), bruise(`${n}proxph_r`, `falange prossimale, ${it}`, n), bruise(`midph${n}_r`, `falange media, ${it}`, n));
    INJ.push(bone(`${en}mc_r`, `${n}° metacarpo (${it})`, TH.metacarpal, n));
    INJ.push(bone(`${n}proxph_r`, `Falange prossimale · ${it}`, TH.phalanx, n));
    INJ.push(bone(`midph${n}_r`, `Falange media · ${it}`, TH.phalanx, n));
    INJ.push(bone(`distph${n}_r`, `Falange distale · ${it}`, TH.phalanx, n));
    const pip = jointId(`pm${n}_flexion`), mcp = jointId(`mcp${n}_flexion`);
    // "(stima)": estimated threshold, and a load that depends on the unknown stiffness of the joint stop (stress test)
    INJ.push({ id: `vp_pip${n}`, label: `Placca volare IFP · ${it} (stima)`, kind: 'ligament', joint: pip, limit: TH.volarPlatePIP, ray: n, unit: 'N·m', read: () => limT[pip] });
    INJ.push({ id: `vp_mcp${n}`, label: `Placca volare MCF · ${it} (stima)`, kind: 'ligament', joint: mcp, limit: TH.volarPlateMCP, ray: n, unit: 'N·m', read: () => limT[mcp] });
    const fdp = A(`FDP${n}`);
    INJ.push({ id: `fdp${n}`, label: `Inserzione del flessore profondo · ${it}`, kind: 'tendon', muscle: fdp, limit: TH.fdpInsertion, ray: n, unit: 'N', read: () => Math.max(0, -data.actuator_force[fdp.i]) });
    INJ.push({ id: `pulp${n}`, label: `Polpastrello · ${it}`, kind: 'contusion', body: B(`distph${n}_r`), limit: TH.pulpContusion, ray: n, unit: 'N', read: () => extF[B(`distph${n}_r`)] });
  }
  for (const x of INJ) Object.assign(x, { peak: 0, tpeak: 0, limit0: x.limit, tlimit: x.limit, buf: [], injured: false, t: null });
  hitF = new Float64Array(model.nbody);
  extF = new Float64Array(model.nbody); limT = new Float64Array(model.njnt);
  pulpF = new Float64Array(model.nbody); pulpN = new Int16Array(model.nbody);
  ids.radiusKids = []; for (let b = 1; b < model.nbody; b++) if (model.body_parentid[b] === ids.radiusBody) ids.radiusKids.push(b);
  for (const j of hand) j.lo0 = model.jnt_range[2 * j.j];
}
function computeLoads() {
  extF.fill(0); limT.fill(0); pulpF.fill(0); pulpN.fill(0); hitF.fill(0); st.hitForce = 0;
  const n = data.ncon, root = model.body_rootid;
  if (n > 0) {
    const cv = data.contact, f = _f6();
    for (let k = 0; k < n; k++) {
      const c = cv.get(k), [b1, b2, soft] = contactBodies(c), hit = [b1, b2].some((b) => b === ids.hammer || b === ids.ball); c.delete();
      const h1 = root[b1] === ids.root, h2 = root[b2] === ids.root;
      if (h1 === h2) continue;                                       // hand-hand or object-object
      mj.mj_contactForce(model, data, k, f);
      const fn = Math.abs(f.GetView()[0]), b = h1 ? b1 : b2;
      extF[b] += fn;
      if (hit) { st.hitForce += fn; if (b1 === ids.hammer || b2 === ids.hammer) hitF[b] += fn; }
      if (soft) { pulpF[b] += fn; pulpN[b]++; }                        // through the soft pulp: one contact per vertex
    }
    cv.delete();
  }
  mj.mj_rnePostConstraint(model, data);                              // cfrc_int: force each body gets from its parent
  const ci = data.cfrc_int; let fx = 0, fy = 0, fz = 0;
  for (const b of ids.radiusKids) { fx += ci[6 * b + 3]; fy += ci[6 * b + 4]; fz += ci[6 * b + 5]; }
  st.wristForce = Math.hypot(fx, fy, fz);
  const ax = data.geom_xmat, g = 9 * ids.radiusAxis, along = Math.abs(fx * ax[g + 2] + fy * ax[g + 5] + fz * ax[g + 8]);
  st.wristTilt = Math.acos(Math.min(1, along / Math.max(st.wristForce, 1e-9))) / D2R;     // degrees off the radius's long axis
  // torque at the extension stop, minus what the hand's own muscles push into it: without the intrinsic extensor
  // mechanism EDC presses the interphalangeal joints on their stops whenever the MCP is straightened, a model artefact
  // that must not tear tissue; external loads (a blow, a jam) remain
  const ne = data.nefc, et = data.efc_type, eid = data.efc_id, ef = data.efc_force, q = data.qpos, rg = model.jnt_range, qa = model.jnt_qposadr;
  const qfa = data.qfrc_actuator, da = model.jnt_dofadr;
  for (let r = 0; r < ne; r++) {
    if (et[r] !== 3) continue;                                       // mjCNSTR_LIMIT_JOINT
    const j = eid[r];
    if (q[qa[j]] >= 0.5 * (rg[2 * j] + rg[2 * j + 1])) continue;     // the lower (extension) stop only
    const own = Math.max(0, -qfa[da[j]]);                            // muscle torque toward extension
    limT[j] = Math.max(limT[j], ef[r] - own);
  }
}
function checkInjuries() {
  computeLoads();
  // average over 4 ms (10 ms for the ligaments, whose stop torque is impulsive: with 4 ms it changed 20-44 % when the
  // time step was halved), whatever the time step
  const n4 = Math.max(1, Math.round(0.004 / model.opt.timestep)), n10 = Math.max(1, Math.round(0.010 / model.opt.timestep));
  for (const x of INJ) {
    const n = x.kind === 'ligament' ? n10 : n4;
    const buf = (x.buf ??= []); buf.push(x.read()); if (buf.length > n) buf.shift();
    if (buf.length > n) buf.length = n;
    const avg = buf.reduce((s, v) => s + v, 0) / buf.length;
    let lim = x.limit0;                                             // the radius's threshold follows the load's direction
    if (x.tilt) {
      const tb = (x.tbuf ??= []); tb.push(x.tilt()); while (tb.length > n) tb.shift();
      x.deg = tb.reduce((s, v) => s + v, 0) / tb.length; lim = radiusLimit(x.deg);
    }
    // peaks = the step closest to (or furthest past) the threshold, kept with the threshold it had
    if (avg / lim > x.peak / x.limit) {                              // the peak keeps counting after an injury
      x.peak = avg; x.limit = lim; x.peakDeg = x.deg;
      if (x.kind === 'contusion' && avg > 0.5 * lim) x.at = strikePoint(x.site ?? x.body, x.site !== undefined) ?? x.at;
    }
    if (avg / lim > x.tpeak / x.tlimit) { x.tpeak = avg; x.tlimit = lim; x.tDeg = x.deg; }   // peak of the current trauma (reset by startTrauma)
    if (!x.injured && avg >= lim) injure(x);
    if (x.grades && !x.wound && avg >= x.grades[3]) splitSkin(x);
  }
}
// calls fn(body of the hand, position, normal force, object is the hammer) for every contact with an object
function eachTouch(fn) {
  const n = data.ncon, root = model.body_rootid; if (!n) return;
  const cv = data.contact, f = _f6();
  for (let k = 0; k < n; k++) {
    const c = cv.get(k), [b1, b2] = contactBodies(c), h1 = root[b1] === ids.root, h2 = root[b2] === ids.root;
    const p = h1 !== h2 ? Array.from(c.pos) : null; c.delete();
    if (!p) continue;
    mj.mj_contactForce(model, data, k, f); const o = h1 ? b2 : b1;
    fn(h1 ? b1 : b2, p, Math.abs(f.GetView()[0]), o === ids.hammer);
  }
  cv.delete();
}
// a world point on body b, in the frame of the skin bone that carries b (the metacarpals are welded to the carpus)
function onSkinBone(b, w) {
  if (!skin) return null;
  let s = b; while (s > 0 && !skin.rest.has(id2name('mjOBJ_BODY', s))) s = model.body_parentid[s];
  if (s <= 0) return null;
  const R = data.xmat, X = data.xpos, d = [0, 1, 2].map((i) => w[i] - X[3 * s + i]);
  return { body: id2name('mjOBJ_BODY', s), p: [0, 1, 2].map((j) => R[9 * s + j] * d[0] + R[9 * s + 3 + j] * d[1] + R[9 * s + 6 + j] * d[2]) };
}
function skinPoint(at) {                                              // back to the world
  const b = name2id('mjOBJ_BODY', at.body), R = data.xmat, X = data.xpos, p = at.p;
  return [0, 1, 2].map((i) => X[3 * b + i] + R[9 * b + 3 * i] * p[0] + R[9 * b + 3 * i + 1] * p[1] + R[9 * b + 3 * i + 2] * p[2]);
}
function strikePoint(b, onlyHit) {                                    // force-weighted centre of the contacts on b
  const w = [0, 0, 0]; let f = 0;
  eachTouch((h, p, fn, hit) => { if (h === b && (hit || !onlyHit)) { f += fn; for (let i = 0; i < 3; i++) w[i] += fn * p[i]; } });
  return f > 0 ? onSkinBone(b, w.map((v) => v / f)) : null;
}
// split skin bleeds from the small veins of that region (no artery is cut)
function splitSkin(x) {
  const bd = blood?.beds.find((b) => (x.ray > 1 && x.grades === TH.skinBack ? b.region === 'dorsum' : b.bodies.includes(x.site))); if (!bd) return;
  x.wound = blood.split(bd.k, x.label);
}
function injure(x) {
  x.injured = true; x.t = data.time;
  injLog.push(`${num(data.time, 2)} s · ${x.label}: ${x.kind === 'fracture' ? 'frattura' : x.kind === 'ligament' ? 'rottura' : x.kind === 'tendon' ? 'rottura' : 'contusione'} (${fmtLoad(x, x.peak)})`);
  if (x.kind === 'tendon') {                                          // the muscle no longer pulls on the bone
    const m = x.muscle, gp = model.actuator_gainprm, bp = model.actuator_biasprm;
    m.F0save ??= gp[10 * m.i + 2]; gp[10 * m.i + 2] = 0; bp[10 * m.i + 2] = 0; m.prm[2] = 0; m.bprm[2] = 0; m.torn = true;
  } else if (x.kind === 'ligament') {                                 // the joint loses its extension stop
    model.jnt_range[2 * x.joint] = -60 * D2R;
  } else if (x.kind === 'fracture') {
    // pain inhibition (a choice, not a measurement): with 30 % for the wrist the hand still lifted 1 kg with a broken
    // radius (stress test); 10 % leaves gentle movements but no load
    for (const m of mus) if (x.ray === 'wrist' || rayOf(m.name) === x.ray) m.cap = Math.min(m.cap ?? 1, 0.1);
  }
  paintInjuries();
}
function rayOf(name) {                                                // which ray a muscle serves (1 = thumb)
  const d = name.match(/(\d)$/); if (d) return Number(d[1]);
  if (name === 'EIP') return 2; if (name === 'EDM') return 5;
  if (['FPL', 'EPL', 'EPB', 'APL', 'OP', 'APB', 'FPB', 'ADPo', 'ADPt'].includes(name)) return 1;
  return 'wrist';
}
function healAll() {
  for (const x of INJ) {
    if (x.injured && x.kind === 'tendon') { const m = x.muscle; model.actuator_gainprm[10 * m.i + 2] = m.F0save; model.actuator_biasprm[10 * m.i + 2] = m.F0save; m.prm[2] = m.F0save; m.bprm[2] = m.F0save; m.torn = false; }
    if (x.injured && x.kind === 'ligament') model.jnt_range[2 * x.joint] = hand.find((j) => j.j === x.joint).lo0;
    Object.assign(x, { peak: 0, tpeak: 0, limit: x.limit0 ?? x.limit, tlimit: x.limit0 ?? x.limit, buf: [], tbuf: [], at: null, wound: x.kind === 'laceration' ? x.wound : null, injured: false, t: null });
  }
  for (const m of mus) { m.cap = 1; m.avail = 1; }
  fat?.reset();
  injLog = []; st.last = null;
  INJ = INJ.filter((x) => x.kind !== 'laceration');
  skin?.wound.fill(0);
  if (blood) { blood.heal(); drops.length = 0; if (puddle) puddle.visible = false; st.woundPress = false; $('b-press')?.setAttribute('aria-pressed', 'false'); }
  paintInjuries();
}
const FRACTURED = new THREE.Color(0xd8331f), BRUISE = new THREE.Color(0x8d5f68), TORN = new THREE.Color(0x4a4d55);
let pulpVis = null;                                  // set with the controls: hides pulps and rings under an opaque skin
const markers = [];                                  // red rings at the joints whose volar plate tore
function paintInjuries() {
  const frac = new Set(INJ.filter((x) => x.injured && x.kind === 'fracture').map((x) => x.body));
  const bruised = new Set(INJ.filter((x) => x.injured && x.kind === 'contusion').map((x) => x.site ?? x.body));
  for (const g of geomNodes) {
    const mt = g.node.material;
    if (g.kind === 'bone') { mt.color.copy(frac.has(g.body) ? FRACTURED : boneMat.color); mt.emissive.setRGB(frac.has(g.body) ? 0.25 : 0, 0, 0); }
    if (g.kind === 'volume') {
      if (g.baseColor === undefined) g.baseColor = mt.color.clone();
      g.bruised = bruised.has(g.body);                    // a bruise wins over the perfusion tint
      mt.color.copy(g.bruised ? BRUISE : g.baseColor); mt.opacity = g.bruised ? 0.65 : (g.baseOpacity ?? volMat.opacity);
    }
  }
  paintBruises();
  for (const mk of markers) mjRoot.remove(mk.mesh);
  markers.length = 0;
  for (const x of INJ) if (x.injured && x.kind === 'ligament') {
    const mesh = new THREE.Mesh(new THREE.TorusGeometry(0.011, 0.0022, 8, 24), new THREE.MeshBasicMaterial({ color: 0xff3b1f }));
    mesh.renderOrder = 5; mjRoot.add(mesh); markers.push({ mesh, joint: x.joint });
  }
  pulpVis?.();
  renderInjuries();
}
const fmtLoad = (x, v) => (x.unit === 'N·m' ? `${num(v, 2)} N·m` : v >= 1000 ? `${num(v / 1000, 2)} kN` : `${Math.round(v)} N`);
function setArmFree(free) {                   // free: the arm actuator lets go and the arm falls under its weight
  st.armFree = free;
  const g = model.actuator_gainprm, b = model.actuator_biasprm, o = 10 * ids.armAct;
  g[o] = free ? 0 : ids.armGain[0]; b[o + 1] = free ? 0 : ids.armGain[1]; b[o + 2] = free ? 0 : ids.armGain[2];
}
// the two bodies of a contact: a geom's body, or for a soft pulp (flex) the phalanx that carries it; and whether the
// contact involves a pulp. The contact vector and its items are copies: deleted by the caller / here.
function contactBodies(c) {
  const gb = model.geom_bodyid, g = c.geom, f = c.flex;
  const b1 = g[0] >= 0 ? gb[g[0]] : ids.flexBody[f[0]], b2 = g[1] >= 0 ? gb[g[1]] : ids.flexBody[f[1]];
  return [b1, b2, f[0] >= 0 || f[1] >= 0];
}
function armMass() { let s = 0; const bm = model.body_mass; for (const b of ids.armBodies) s += bm[b]; return s; }   // kg on the slide
const _f6 = () => (st.f6 ??= new mj.DoubleBuffer(6));
function measure() {                         // grip = normal force of the hand on the dumbbell, summed over contacts
  let grip = 0, onTable = false;
  const n = data.ncon;
  if (n > 0) {
    const cv = data.contact;
    for (let k = 0; k < n; k++) {
      const c = cv.get(k), [b1, b2] = contactBodies(c); c.delete();
      const other = b1 === ids.obj ? b2 : b2 === ids.obj ? b1 : -1;
      if (other < 0 || other === ids.obj) continue;
      if (other === ids.table || other === 0) { onTable = true; continue; }
      if (model.body_rootid[other] !== ids.root) continue;               // only the hand counts as grip
      const f = _f6(); mj.mj_contactForce(model, data, k, f); grip += Math.abs(f.GetView()[0]);
    }
    cv.delete();
  }
  st.grip = grip; st.objLift = data.qpos[ids.objQ + 2] - st.obj0[2]; st.objOnTable = onTable;
}
function setObjectMass(kg) {                  // same shape, inertia scaled with the mass
  const k = kg / ids.objMass0, bm = model.body_mass, bi = model.body_inertia;
  bm[ids.obj] = kg; for (let a = 0; a < 3; a++) bi[3 * ids.obj + a] = ids.objInertia0[a] * k;
  st.objMass = kg;
}

// scripted demo: get ready (posture mode, arm back at the start, hand open, dumbbell in place unless already held),
// lower, grasp, lift, then say how it went
// endure: after the lift keep holding until the dumbbell slips (endurance test: fatigue, and with the cuff ischaemia)
function startSequence(endure = false) {
  if (st.mode !== 'pose') $('m-pose').click();             // the sequence drives gestures: the controller must be on
  st.trauma = null; setArmFree(false); parkAll();           // hammer and ball off the table
  st.seq = { t: 0, phase: 0, endure };
  setGesture('open'); st.lowerGoal = 0; syncLower();
  st.seqMsg = 'mi preparo';
  $('seq').setAttribute('aria-pressed', 'true');
}
function runSequence() {
  const s = st.seq; if (!s) return;
  s.t += model.opt.timestep;
  if (s.phase === 0) {                                     // wait for the arm to be back up and the open hand to be still
    s.still = handSpeed() < 0.05 ? (s.still ?? 0) + model.opt.timestep : 0;
    const ready = s.t > 0.6 && Math.abs(st.lower) < 0.002 && handError() < 6 * D2R && s.still > 0.3;
    if (ready || s.t > 3) {
      resetObject();                                       // whatever happened before (dropped, pushed), it starts in its place
      st.lowerGoal = st.seqDepth; s.phase = 1; s.t = 0; st.seqMsg = 'abbasso il braccio'; syncLower();
    }
  } else if (s.phase === 1 && s.t > 0.6) { setGesture('grasp'); s.phase = 2; s.t = 0; st.seqMsg = 'afferro'; }
  else if (s.phase === 2 && s.t > st.seqHold) { st.lowerGoal = -RAISE_MAX; s.phase = 3; s.t = 0; st.seqMsg = 'sollevo'; syncLower(); }
  else if (s.phase === 3 && s.endure && s.t > 2.1) {
    if ((s.nextCheck ?? 0) > s.t) return;                  // look every 0.2 s
    s.nextCheck = s.t + 0.2; measure();
    const up = st.objLift > 0.05 && !st.objOnTable, hand = Math.round(100 * availMean((m) => /^(FDS|FDP|FPL)/.test(m.name)));
    if (up && s.t < 900) { st.seqMsg = `tengo ${num(st.objMass, 1)} kg da ${num(s.t, 0)} s · forza dei flessori ${hand} %`; return; }
    const cuff = st.cuff.tourniquet > 0 ? `, laccio a ${st.cuff.tourniquet} mmHg` : '';
    st.seqMsg = up ? `tenuto ${num(st.objMass, 1)} kg per 15 minuti${cuff}: interrotto`
      : s.t < 2.5 ? `${num(st.objMass, 1)} kg: non riesco a sollevarlo${cuff} (flessori al ${hand} %; sollevare chiede più forza che tenere)`
      : `${num(st.objMass, 1)} kg scivolato dopo ${num(s.t, 0)} s${cuff} (flessori al ${hand} %)`;
    st.bloodMsg = `Resistenza: ${st.seqMsg}`;
    st.seq = null; $('seq').setAttribute('aria-pressed', 'false'); $('b-endure')?.setAttribute('aria-pressed', 'false');
  }
  else if (s.phase === 3 && !s.endure && s.t > 2.1) {
    measure();
    const pain = INJ.some((x) => x.injured && x.kind === 'fracture');
    st.seqMsg = st.objLift > 0.05 && !st.objOnTable ? `sollevato di ${num(st.objLift * 100, 0)} cm`
      : pain ? 'scivolato: con una frattura il dolore limita i muscoli e la presa non regge'
      : st.objMass > 3 ?`scivolato: ${num(st.objMass, 1)} kg sono oltre ciò che questo modello regge (circa 3 kg)`
      : `scivolato: con ${num(st.objMass, 1)} kg la presa non basta${st.gripEffort < 1 ? ' (prova ad alzare la forza di presa)' : ''}`;
    st.seq = null; $('seq').setAttribute('aria-pressed', 'false');
  }
}
// ------------------------------------------------------------------ trauma scenarios
// fall: the braced hand (wrist extended) is raised, the arm actuator lets go and the arm (forearm + hand + the extra
// mass standing for the share of body weight) falls on the palm; hammer: the open hand rests on the table and a hammer
// falls on the middle phalanx of the index; ball: a basketball hits the pulp of the extended index from below-front
const PARK = { dumbbell: [0.95, -0.15, 0.035], hammer: [1.1, 0.45, 0.02], ball: [1.1, -0.45, 0.12] };
function placeBody(name, pos, quat = [1, 0, 0, 0], vel = [0, 0, 0]) {
  const f = ids.free[name], q = data.qpos, v = data.qvel;
  q[f.q] = pos[0]; q[f.q + 1] = pos[1]; q[f.q + 2] = pos[2]; for (let k = 0; k < 4; k++) q[f.q + 3 + k] = quat[k];
  for (let k = 0; k < 6; k++) v[f.dof + k] = k < 3 ? vel[k] : 0;
}
function parkAll() { for (const [n, p] of Object.entries(PARK)) placeBody(n, p); mj.mj_forward(model, data); }
function handTableForce() {                          // normal force between the hand and the table (N)
  let s = 0; const n = data.ncon;
  if (!n) return 0;
  const cv = data.contact, f = _f6();
  for (let k = 0; k < n; k++) {
    const c = cv.get(k), [b1, b2] = contactBodies(c); c.delete();
    const h = model.body_rootid[b1] === ids.root ? b2 : model.body_rootid[b2] === ids.root ? b1 : -1;
    if (h !== ids.table) continue;
    mj.mj_contactForce(model, data, k, f); s += Math.abs(f.GetView()[0]);
  }
  cv.delete();
  return s;
}
const geomPos = (name) => { const g = name2id('mjOBJ_GEOM', name), p = data.geom_xpos; return [p[3 * g], p[3 * g + 1], p[3 * g + 2]]; };
function startTrauma(kind) {
  if (st.mode !== 'pose') $('m-pose').click();
  st.seq = null; st.trauma = { kind, phase: 0, t: 0, hit: null, peakV: 0, peakF: 0, t0: data.time };
  for (const x of INJ) { x.tpeak = 0; x.tlimit = x.limit0 ?? x.limit; }  // the summary reports what this trauma did, see finishTrauma
  setHammerMass(st.hammerMass);                             // now, not at the blow: the last blow's hammer lay on the table while the hand got ready
  setArmFree(false); parkAll();
  // hammer: the relaxed hand resting on the table (fingers gently curled, as on a workbench). With the open hand only
  // the fingertips touched and the finger bridged between knuckle and tip: the blow bent it backwards
  setGesture(kind === 'fall' ? 'catch' : kind === 'hammer' ? 'relax' : 'point');
  st.lowerGoal = kind === 'fall' ? -0.35 : kind === 'ball' ? -0.06 : 0; syncLower();   // fall: up before tilting; ball: clear the table
  st.pitchGoal = kind === 'fall' ? 50 * D2R : 0;          // positive pitch tilts the hand down
  st.traumaMsg = 'mi preparo';
  document.querySelectorAll('#traumas button').forEach((b) => b.setAttribute('aria-pressed', String(b.dataset.k === kind)));
}
function runTrauma() {
  if (st.after) {                                         // after a fall: up, forearm level again, back to the start
    if (Math.abs(st.lower - st.lowerGoal) < 0.002 && st.lowerGoal < -0.3) st.pitchGoal = 0;
    if (st.pitchGoal === 0 && Math.abs(st.pitch) < 0.01 && st.lowerGoal < -0.3) { st.lowerGoal = 0; st.after = null; syncLower(); }
  }
  const s = st.trauma; if (!s) return;
  const dt = model.opt.timestep; s.t += dt;
  s.peakF = Math.max(s.peakF, s.kind === 'fall' ? (s.hit === null ? 0 : handTableForce()) : st.hitForce ?? 0);
  const ready = () => { s.still = handSpeed() < 0.05 ? (s.still ?? 0) + dt : 0; return s.t > 0.6 && Math.abs(st.lower - st.lowerGoal) < 0.002 && s.still > 0.3; };
  if (s.kind === 'fall') {
    // 0: forearm tilted 50° down, wrist extended, arm raised; 1: lower until the palm touches (that height is the
    // ground); 2: raise by the fall height; 3: let go (gravity, the arm's mass and the muscles only); then impact
    if (s.phase === 0 && Math.abs(st.pitch - st.pitchGoal) < 0.01 && (ready() || s.t > 4)) { s.phase = 10; s.t = 0; st.traumaMsg = 'cerco il tavolo'; }
    else if (s.phase === 10) {
      if (handTableForce() > 2 || st.lowerGoal > 0.24) { s.qc = data.qpos[ids.armQ]; st.lowerGoal = -(s.qc + st.fallHeight); s.phase = 11; s.t = 0; st.traumaMsg = 'mi preparo a cadere'; }
      else st.lowerGoal += 0.12 * dt;
    } else if (s.phase === 11 && s.t > 0.3 && (ready() || s.t > 3)) {
      model.body_mass[ids.root] = st.fallMass; setArmFree(true); s.phase = 1; s.t = 0; s.q0 = data.qpos[ids.armQ]; st.traumaMsg = 'caduta';
    } else if (s.phase === 1) {
      const v = -data.qvel[ids.armDof]; if (s.hit === null) s.peakV = Math.max(s.peakV, v);
      if (s.hit === null && handTableForce() > 20) { s.hit = data.time; s.drop = s.q0 - data.qpos[ids.armQ]; st.traumaMsg = `impatto a ${num(s.peakV, 1)} m/s`; }
      if ((s.hit !== null && data.time - s.hit > 0.6) || s.t > 2)
        finishTrauma(`caduta di ${num((s.drop ?? 0) * 100, 0)} cm con ${num(armMass(), 1)} kg sul braccio, impatto a ${num(s.peakV, 1)} m/s`);
    }
  } else if (s.kind === 'hammer') {
    if (s.phase === 0 && ready()) { s.phase = 1; s.t = 0; st.traumaMsg = 'appoggio la mano sul tavolo'; }
    else if (s.phase === 1) {                                   // lower 4 cm/s until the hand rests on the table
      // rest the hand with a light touch (about 10 N, a relaxed hand's weight on the table)
      if (handTableForce() > 10 || st.lowerGoal > 0.2) { st.lowerGoal = st.lower; s.phase = 2; s.t = 0; syncLower(); }
      else st.lowerGoal += 0.04 * dt;
    } else if (s.phase === 2 && s.t > 0.5) {                     // hammer head 3 cm over the middle phalanx of the index, moving down
      const p = geomPos('midph2_coll_r'), q = geomPos('midph3_coll_r');
      setHammerMass(st.hammerMass);
      // the 3.2 cm face must clear the middle finger (radius 8 mm + half face 16 mm): with the hand resting on the soft
      // pulps the middle finger's PIP knuckle sits higher than the index and took the blow instead
      const side = Math.sign(p[1] - q[1]) || 1, y = q[1] + side * Math.max(Math.abs(p[1] - q[1]), 0.0255);
      // head upright (its long axis to world z) so the 3.2 x 3.2 cm striking face comes down, handle horizontal
      placeBody('hammer', [p[0] - 0.005, y, p[2] + model.geom_size[3 * ids.hammerHead + 1] + 0.025], [0.70710678, 0.70710678, 0, 0], [0, 0, -st.hammerSpeed]);
      mj.mj_forward(model, data);
      s.phase = 3; s.t = 0; st.traumaMsg = 'colpo di martello';
    } else if (s.phase === 3) {
      const vz = -data.qvel[ids.free.hammer.dof + 2]; s.peakV = Math.max(s.peakV, vz);
      if (s.t > 1.2) finishTrauma(`martello di ${num(st.hammerMass, 2)} kg a ${num(st.hammerSpeed, 1)} m/s (${num(0.5 * st.hammerMass * st.hammerSpeed ** 2, 1)} J)`);
    }
  } else if (s.kind === 'ball') {
    if (s.phase === 0 && ready()) {                             // launch at the pulp of the extended index, from front and slightly below
      const p = geomPos('distph2_coll_r'), L = Math.hypot(1, 0.25), dir = [-1 / L, 0, 0.25 / L], start = 0.12 + 0.3;
      placeBody('ball', [p[0] - dir[0] * start, p[1] - dir[1] * start, p[2] - dir[2] * start - 0.006], [1, 0, 0, 0], dir.map((c) => c * st.ballSpeed));
      mj.mj_forward(model, data);
      s.phase = 1; s.t = 0; st.traumaMsg = 'pallone in arrivo';
    } else if (s.phase === 1 && s.t > 1.0) finishTrauma(`pallone da 0,6 kg a ${num(st.ballSpeed, 0)} m/s (${num(st.ballSpeed * 3.6, 0)} km/h)`);
  }
}
function finishTrauma(what) {
  const s = st.trauma;
  if (s.kind === 'fall') {                                // hold where it landed, then straighten up and go back
    st.lower = -data.qpos[ids.armQ]; st.lowerGoal = -0.35; setArmFree(false); model.body_mass[ids.root] = ids.armMass0;
    st.after = { t: 0 }; syncLower();
  }
  // what this trauma did: new injuries; tissues already injured that it loaded past their threshold again (repeated
  // blows without "Guarisci" used to read "nessuna lesione"); otherwise how close the nearest tissue came
  const lab = (xs) => xs.map((x) => x.label.toLowerCase()).join(', ');
  const hurt = INJ.filter((x) => x.injured && x.t >= s.t0);
  const again = INJ.filter((x) => x.injured && x.t < s.t0 && x.tpeak > 0 && x.tpeak >= x.tlimit);
  const near = INJ.filter((x) => !x.injured && x.tpeak > 0).sort((p, q) => q.tpeak / q.tlimit - p.tpeak / p.tlimit)[0];
  st.traumaMsg = `${what}: ` + (hurt.length ? lab(hurt) : again.length ? 'nessuna lesione nuova' : 'nessuna lesione') +
    (again.length ? `; già lesionati e colpiti di nuovo oltre la soglia: ${lab(again)}` : '') +
    (!hurt.length && !again.length && near ? ` (la più vicina: ${near.label.toLowerCase()} al ${Math.round(100 * near.tpeak / near.tlimit)}% della soglia)` : '');
  // the loads of this blow alone (the list above keeps the highest since "Guarisci")
  st.last = { what, force: s.peakF, rows: INJ.filter((x) => x.tpeak >= 0.05 * x.tlimit).sort((p, q) => q.tpeak / q.tlimit - p.tpeak / p.tlimit)
    .filter((x, i, a) => !x.grades || a.slice(0, i).filter((y) => y.grades).length < 2).slice(0, 5)   // at most two skin rows
    .map((x) => ({ label: x.label, unit: x.unit, load: x.tpeak, limit: x.tlimit, deg: x.tilt ? x.tDeg : null })) };
  st.trauma = null;
  document.querySelectorAll('#traumas button').forEach((b) => b.setAttribute('aria-pressed', 'false'));
  paintBruises();                                         // centred on the peak of the blow, not on the first crossing
  renderInjuries();
}
// Heavier than the model's 0.6 kg the steel head also grows, same shape and density: 5 kg = a 6.5 x 6.5 x 22 cm
// sledgehammer head. The handle keeps its size; the inertia scales as mass x length^2.
function setHammerMass(kg) {
  const k = kg / ids.hammerMass0, z = Math.max(1, Math.cbrt(k)), h = ids.hammerHead, sz = ids.hammerSize0.map((v) => v * z);
  model.body_mass[ids.hammer] = kg;
  for (let a = 0; a < 3; a++) model.body_inertia[3 * ids.hammer + a] = ids.hammerInertia0[a] * k * z * z;
  if (Math.abs(model.geom_size[3 * h] - sz[0]) < 1e-9) return;
  for (let a = 0; a < 3; a++) { model.geom_size[3 * h + a] = sz[a]; model.geom_aabb[6 * h + 3 + a] = sz[a]; }
  model.geom_rbound[h] = Math.hypot(...sz);
  // the body's collision tree holds fixed boxes: make every box of the hammer as large as the whole grown hammer
  ids.hammerBvh0 ??= Array.from(model.bvh_aabb.slice(6 * model.body_bvhadr[ids.hammer], 6 * (model.body_bvhadr[ids.hammer] + model.body_bvhnum[ids.hammer])));
  for (let i = 0; i < ids.hammerBvh0.length; i += 6) for (let a = 0; a < 3; a++) model.bvh_aabb[6 * model.body_bvhadr[ids.hammer] + i + 3 + a] = ids.hammerBvh0[i + 3 + a] * z + (z > 1 ? 0.2 : 0);
  const node = geomNodes.find((g) => g.i === h)?.node;
  if (node) { node.geometry.dispose(); node.geometry = geomGeometry(h); }
}
function renderInjuries() {
  const box = $('injlist'); if (!box) return;
  const rows = [...INJ].sort((a, b) => (b.injured - a.injured) || (b.peak / b.limit - a.peak / a.limit)).slice(0, 10);
  box.innerHTML = rows.map((x) => {
    const r = x.injured ? 1 : Math.min(1, x.peak / x.limit), col = r >= 1 ? 'var(--bad)' : r >= 0.6 ? 'var(--warn)' : 'var(--ok)';
    const v = x.kind === 'laceration' ? `sanguina ${num(blood.leakFlow(x.wound.node) * 60, 1)} ml/min` : `${fmtLoad(x, x.peak)} / ${fmtLoad(x, x.limit)}${x.tilt && x.peak > 0 ? ` a ${Math.round(x.peakDeg)}°` : ''}${x.wound ? ` · sanguina ${num(blood.leakFlow(x.wound.node) * 60, 1)} ml/min` : ''}`;
    return `<div class="irow${x.injured ? ' hurt' : ''}"><span class="n">${x.injured ? '✕ ' : ''}${x.label}</span>` +
      `<span class="bar"><i style="width:${Math.round(r * 100)}%;background:${col}"></i></span><span class="v">${v}</span></div>`;
  }).join('');
  const n = INJ.filter((x) => x.injured).length;
  $('sum-inj').textContent = n ? `· ${n === 1 ? '1 lesione' : `${n} lesioni`}` : '· nessuna';
  $('sum-inj').className = `sum${n ? ' bad' : ''}`;
  $('trauma-msg').textContent = st.traumaMsg ?? '';
  const last = $('lastblow'), L = st.last; if (!last) return;
  last.hidden = !L;
  if (L) last.innerHTML = `<h3>Ultimo colpo</h3><p class="note">${L.what}. Forza massima sulla mano: ${fmtLoad({ unit: 'N' }, L.force)}.</p>` + L.rows.map((x) => {
    const r = x.load / x.limit, col = r >= 1 ? 'var(--bad)' : r >= 0.6 ? 'var(--warn)' : 'var(--ok)';
    return `<div class="irow"><span class="n">${x.label}</span><span class="bar"><i style="width:${Math.round(100 * Math.min(1, r))}%;background:${col}"></i></span>` +
      `<span class="v">${fmtLoad(x, x.load)} · ${Math.round(100 * r)}%${x.deg !== null ? ` a ${Math.round(x.deg)}°` : ''}</span></div>`;
  }).join('');
}
function handSpeed() {                                    // mean joint speed of the hand (rad/s)
  let v = 0; const qd = data.qvel;
  for (let h = 0; h < hand.length; h++) v += Math.abs(qd[hand[h].dof]);
  return v / hand.length;
}
function handError() {                                    // mean distance of the joints from the gesture (rad)
  let e = 0; const q = data.qpos;
  for (let h = 0; h < hand.length; h++) e += Math.abs(goal[h] - q[hand[h].qadr]);
  return e / hand.length;
}
function resetObject() {
  const q = data.qpos, v = data.qvel;
  for (let k = 0; k < 7; k++) q[ids.objQ + k] = st.obj0[k];
  for (let k = 0; k < 6; k++) v[ids.objDof + k] = 0;
  mj.mj_forward(model, data);
}
function resetAll() {
  mj.mj_resetData(model, data);
  st.lower = st.lowerGoal = 0; st.pitch = st.pitchGoal = 0; st.seq = null; st.trauma = null; st.after = null; st.steps = 0; st.simAcc = 0;
  act.fill(0); manual.fill(0);
  fat?.reset(); for (const m of mus) m.avail = 1;            // a fresh start: rested muscles (injuries stay until "Guarisci")
  setArmFree(false); mj.mj_forward(model, data);
  for (let h = 0; h < hand.length; h++) cur[h] = data.qpos[hand[h].qadr];
  setGesture('relax');
  syncLower(); refreshMuscleInputs();
}

// ------------------------------------------------------------------ circulation (stage 4)
// The blood network (blood.js) is advanced every 4 ms. It reads from the mechanics: where the nodes are (gravity),
// how hard each skin region is pressed (contact force / contact area -> pressure on its capillary bed), and the cuffs.
// It gives back: tissue blood volume and flow per region (colour of the soft tissue), pulse, bleeding.
let blood = null, vesselMesh = null, vesselOwner = [], dropMesh = null, puddle = null;
const drops = [];
// contact area (m^2) that turns a force on a region into a pressure on its capillaries. Pulp: Delhaye 2014 on glass,
// 124-151 mm^2 at 1 N, area ~ F^0.36-0.52 (measured 0.5-2 N, extrapolated outside); the others are estimates
const contactArea = (region, F) => region.startsWith('pulp') ? THREE.MathUtils.clamp(1.4e-4 * Math.pow(Math.max(F, 1e-3), 0.45), 3e-5, 2.5e-4)
  : /^(mid|prox)/.test(region) ? 1.5e-4 : 4e-4;
const BED_BODIES = { thenar: ['trapezium_r', 'firstmc_r'], hypothenar: ['hamate_r', 'fifthmc_r'], palm: ['capitate_r', 'thirdmc_r', 'secondmc_r', 'fourthmc_r'], dorsum: [] };
function buildBlood() {
  const net = st.net, nidx = (n) => net.nodes.findIndex((x) => x.name === n);
  ids.vesselBody = Int32Array.from(net.nodes.map((n) => name2id('mjOBJ_BODY', n.body)));
  blood = new Blood(net);
  blood.setPositions(data.xpos, data.xmat, ids.vesselBody);
  ids.wristNode = nidx('ra2'); st.zWrist0 = blood.pos[3 * ids.wristNode + 2];
  blood.zHeart = st.zWrist0 - st.heartH;
  blood.init();
  const link = (a, b) => blood.links.findIndex((L) => L.edge !== undefined && ((L.a === nidx(a) && L.b === nidx(b)) || (L.a === nidx(b) && L.b === nidx(a))));
  ids.cuff = { radial: [link('ra1', 'ra2')], ulnar: [link('ua1', 'ua2')], tourniquet: [link('ra0', 'ra1'), link('ua0', 'ua1'), link('ce0', 'ce1'), link('ba0', 'ba1')] };
  ids.cutLink = {};
  for (const n of [2, 3, 4, 5]) for (const s of ['r', 'u']) ids.cutLink[`${n}${s}`] = link(`pd${n}${s}0`, `pd${n}${s}1`);
  ids.digNode = nidx('pd2r1');
  for (const bd of blood.beds) {
    const own = ids.vesselBody[bd.node];
    bd.bodies = BED_BODIES[bd.region] ? BED_BODIES[bd.region].map((n) => name2id('mjOBJ_BODY', n)) : [own];
  }
  ids.bedOfBody = new Map(); for (const bd of blood.beds) if (bd.region !== 'dorsum') ids.bedOfBody.set(ids.vesselBody[bd.node], bd.k);
  for (let k = 0; k < 750; k++) blood.step(0.004);       // 3 s: the pulse settles
  // reference ("100 %"): mean bed volume and flow over one beat in the pulsatile regime at the start pose
  const nb = Math.round(60 / blood.P.hr / 0.004), Vs = new Float64Array(blood.beds.length), Qs = new Float64Array(blood.beds.length);
  let Qt = 0;                                              // arterial flow through the cuff level (radial + ulnar)
  for (let k = 0; k < nb; k++) { blood.step(0.004); for (const bd of blood.beds) { Vs[bd.k] += bd.V / nb; Qs[bd.k] += bd.q / nb; } Qt += cuffArterialFlow() / nb; }
  for (const bd of blood.beds) { bd.Vrest = Vs[bd.k]; bd.Q0 = Qs[bd.k]; }
  ids.Qt0 = Qt;
  st.beat = { t0: 0, hi: [0, 0], lo: [1e9, 1e9], last: [[0, 0], [0, 0]] }; st.flowAvg = blood.handFlow();
}
function stepBlood(dt) {
  blood.setPositions(data.xpos, data.xmat, ids.vesselBody);
  blood.zHeart = st.zWrist0 - st.heartH;
  for (const bd of blood.beds) {                            // skin pressed by contacts
    let F = 0; for (const b of bd.bodies) F += extF[b];
    const P = F > 0.01 ? F / contactArea(bd.region, F) / 133.322 : 0;
    blood.pext[bd.node] = P + (st.examPress?.bed === bd.k ? st.examPress.p : 0);
  }
  for (const L of blood.links) if (L.edge !== undefined) L.pext = 0;
  for (const [k, list] of Object.entries(ids.cuff)) for (const li of list) blood.links[li].pext = Math.max(blood.links[li].pext, st.cuff[k]);
  for (const w of blood.wounds) {                          // firm direct pressure on the wound: 150 mmHg
    blood.leakP[w.node] = st.woundPress ? 150 : 0;
    if (st.woundPress && w.edge >= 0) blood.links[w.edge].pext = Math.max(blood.links[w.edge].pext, 150);
  }
  blood.step(dt);
  updateFatigue(dt);
  // pulse readouts: systolic/diastolic over the last beat at the wrist and in the index digital artery
  const b = st.beat, pr = [blood.p[ids.wristNode], blood.p[ids.digNode]];
  for (let k = 0; k < 2; k++) { b.hi[k] = Math.max(b.hi[k], pr[k]); b.lo[k] = Math.min(b.lo[k], pr[k]); }
  if (blood.t - b.t0 > 60 / blood.P.hr) { b.last = [[b.hi[0], b.lo[0]], [b.hi[1], b.lo[1]]]; b.hi = [-1e9, -1e9]; b.lo = [1e9, 1e9]; b.t0 = blood.t; }
  st.flowAvg += (blood.handFlow() - st.flowAvg) * Math.min(1, dt / 1.0);
  // once the relaxed hand has settled (2.5 s), its beat-averaged bed volumes and flows become the "100 %" reference
  // A bed pressed by a contact at any moment of that beat keeps the start-pose reference (computed with no contacts).
  // Checking only the beat's last instant let the thumb pulp, resting on the table, into the average whenever its
  // contact flickered off at that instant: its "100 %" became the blood of a pressed pulp (pressure-equivalent 6 mmHg
  // instead of ~20), and once the wrist flexed and lifted it off the table it read 420 % and turned purple (user)
  const nb = blood.beds.length;
  const ref = (st.bloodRef ??= { t: 0, V: new Float64Array(nb), Q: new Float64Array(nb), pmax: new Float64Array(nb), done: false });
  if (!ref.done && data.time > 2.5 && !st.circ && !blood.wounds.length) {
    ref.t += dt;
    for (const bd of blood.beds) { ref.V[bd.k] += bd.V * dt; ref.Q[bd.k] += bd.q * dt; ref.pmax[bd.k] = Math.max(ref.pmax[bd.k], blood.pext[bd.node]); }
    if (ref.t >= 60 / blood.P.hr) {
      for (const bd of blood.beds) if (ref.pmax[bd.k] < 1) { bd.Vrest = ref.V[bd.k] / ref.t; bd.Q0 = ref.Q[bd.k] / ref.t; }
      ref.done = true;
    }
  }
  runCirc(dt);
}
const pulpBeds = () => blood.beds.filter((bd) => bd.region.startsWith('pulp'));
// ------------------------------------------------------------------ muscle fatigue and blood (fatigue.js)
// Each muscle's available force (1 - fatigued fraction, times the motor nerve ceiling) caps its activation in the
// controller, like pain inhibition does: a tired or ischaemic muscle is helped by the others while they can. Blood
// supply per muscle, smoothed over 2 s: forearm muscles = arterial flow through the cuff level (radial + ulnar) over
// its value at rest; thenar muscles = thenar bed flow; adductor, interossei, lumbricals = palm bed flow (pressing the
// palm on an object lowers it too). The radial/ulnar compressions act at the wrist, below the forearm muscles.
const cuffArterialFlow = () => Math.abs(blood.links[ids.cuff.tourniquet[0]].q) + Math.abs(blood.links[ids.cuff.tourniquet[1]].q);
let fat = null;
function buildFatigue() {
  fat = new Fatigue(mus.length);
  for (const m of mus) m.sgroup = supplyGroup(m.name);
  st.fatTL = new Float64Array(mus.length); st.fatS = new Float64Array(mus.length);
  st.sup = { forearm: 1, thenar: 1, palm: 1 };
  ids.supBed = { thenar: blood.beds.find((b) => b.region === 'thenar'), palm: blood.beds.find((b) => b.region === 'palm') };
}
function updateFatigue(dt) {
  if (!fat) return;
  const a = Math.min(1, dt / 2), S = st.sup;
  S.forearm += (cuffArterialFlow() / ids.Qt0 - S.forearm) * a;
  for (const g of ['thenar', 'palm']) { const bd = ids.supBed[g]; S[g] += (bd.q / bd.Q0 - S[g]) * a; }
  for (const m of mus) { st.fatTL[m.i] = data.act[m.actadr]; st.fatS[m.i] = S[m.sgroup]; }
  fat.step(st.fatTL, st.fatS, S.forearm, dt);
  for (const m of mus) m.avail = fat.avail(m.i);
}
// force available, mean over a group of muscles weighted by their maximum force
function availMean(pred) {
  let s = 0, w = 0; for (const m of mus) if (pred(m)) { s += (m.avail ?? 1) * m.F0; w += m.F0; }
  return w ? s / w : 1;
}
// clinical tests, run on the simulation clock
function startAllen() {
  st.circ = { kind: 'allen', phase: 0, t: 0 }; st.cuff.radial = st.cuff.ulnar = 250; st.bloodMsg = 'Allen: comprimo arteria radiale e ulnare al polso';
  syncCuffButtons();
}
function startCRT() {
  const bd = blood.beds.find((x) => x.region === 'pulp2');
  st.circ = { kind: 'crt', phase: 0, t: 0, bed: bd.k }; st.examPress = { bed: bd.k, p: 150 }; st.bloodMsg = 'riempimento capillare: premo il polpastrello dell\'indice per 5 s';
}
function runCirc(dt) {
  const c = st.circ; if (!c) return;
  c.t += dt;
  const minPulp = () => Math.min(...pulpBeds().filter((bd) => blood.pext[bd.node] < 5).map((bd) => bd.V / bd.Vrest));   // a pulp resting on an object stays pale anyway
  if (c.kind === 'allen') {
    if (c.phase === 0 && c.t > 8) { c.phase = 1; c.t = 0; c.v0 = minPulp(); st.cuff.ulnar = 0; syncCuffButtons(); st.bloodMsg = `Allen: mano pallida (polpastrelli al ${Math.round(c.v0 * 100)}%), rilascio l'ulnare`; }
    else if (c.phase === 1 && minPulp() >= 0.9) { st.bloodMsg = `Allen: riperfusione di tutte le dita in ${num(c.t, 1)} s con la sola arteria ulnare`; c.phase = 2; c.t = 0; }
    else if (c.phase === 1 && c.t > 15) { st.bloodMsg = 'Allen: riperfusione incompleta dopo 15 s'; c.phase = 2; c.t = 0; }
    else if (c.phase === 2 && c.t > 2) { st.cuff.radial = 0; syncCuffButtons(); st.circ = null; }
  } else if (c.kind === 'crt') {
    const bd = blood.beds[c.bed], v = bd.V / bd.Vrest;
    if (c.phase === 0 && c.t > 5) { c.phase = 1; c.t = 0; c.v0 = v; st.examPress = null; }
    else if (c.phase === 1 && v >= 0.9) { st.bloodMsg = `riempimento capillare in ${num(c.t, 1)} s (polpastrello schiacciato al ${Math.round(c.v0 * 100)}% del sangue)`; st.circ = null; }
    else if (c.phase === 1 && c.t > 10) { st.bloodMsg = 'riempimento capillare oltre 10 s'; st.circ = null; }
  }
}
function cutVessel(key) {
  const li = ids.cutLink[key]; if (li === undefined || li < 0) return;
  if (blood.wounds.some((w) => w.edge === li)) return;
  const n = Number(key[0]), side = key[1] === 'r' ? 'radiale' : 'ulnare';
  const w = blood.cut(li, `Arteria digitale propria · ${DIGIT[n]} (${side})`);
  markWound(blood.links[li]);
  INJ.push({ id: `cut${key}`, label: `Taglio: arteria digitale propria · ${DIGIT[n]}, lato ${side}`, kind: 'laceration', limit: 1, peak: 1, injured: true, t: data.time, wound: w, unit: 'ml', read: () => 0, buf: [] });
  injLog.push({ id: `cut${key}`, t: data.time });
  st.bloodMsg = `taglio dell'arteria digitale propria (${DIGIT[n]}, lato ${side}) all'altezza della falange prossimale`;
  renderInjuries();
}
function syncCuffButtons() {
  for (const [id, k] of [['b-rad', 'radial'], ['b-uln', 'ulnar']]) $(id)?.setAttribute('aria-pressed', String(st.cuff[k] > 0));
}
// visuals: vessels as instanced cylinders, blood drops falling on the table and a puddle
const ART = new THREE.Color(0xb01828), ART_HI = new THREE.Color(0xff3a48), VEIN = new THREE.Color(0x34408f), VEIN_HI = new THREE.Color(0x6a4fb0);
// Colour of a tissue from its capillary blood, as light absorption (Beer-Lambert): colour = colour at rest x
// exp(-k (v - 1)), v = blood volume relative to rest, k per channel (linear RGB). K_OX comes from the difference between
// the resting skin tone (CIELAB 73.5, 17, 21) and the same skin without blood (77.5, 8, 21: lighter and much less red,
// still yellowish from melanin and dermis, NOT white). K_DE is the extra absorption of blood that stagnates and loses
// its oxygen, mostly in the red. The bloodless colour and K_DE are ESTIMATES: no measured values found for the hand
const K_OX = [-0.033, 0.212, 0.150], K_DE = [0.35, 0.20, 0];
const stagnant = (fl) => Math.min(1, Math.max(0, (0.3 - fl) / 0.3));      // 0 with flow, 1 without (a rule, not a saturation)
const bloodTint = (ch, v, de) => Math.exp(-K_OX[ch] * (v - 1) - K_DE[ch] * v * de);
function buildVesselVisuals() {
  const ne = blood.net.edges.length;
  vesselMesh = new THREE.InstancedMesh(new THREE.CylinderGeometry(1, 1, 1, 8, 1), new THREE.MeshStandardMaterial({ roughness: 0.35 }), ne + 2000);
  vesselOwner = new Array(ne + 2000);                       // instance -> link (several 4 mm pieces under the skin)
  vesselMesh.instanceMatrix.setUsage(THREE.DynamicDrawUsage); vesselMesh.setColorAt(0, new THREE.Color());
  vesselMesh.frustumCulled = false; vesselMesh.renderOrder = 1;
  mjRoot.add(vesselMesh);
  dropMesh = new THREE.InstancedMesh(new THREE.SphereGeometry(0.0022, 8, 6), new THREE.MeshStandardMaterial({ color: 0x8a0a12, roughness: 0.2 }), 160);
  dropMesh.count = 0; dropMesh.frustumCulled = false; mjRoot.add(dropMesh);
  puddle = new THREE.Mesh(new THREE.CircleGeometry(1, 40), new THREE.MeshStandardMaterial({ color: 0x6a0610, roughness: 0.15, metalness: 0.1 }));
  puddle.visible = false; mjRoot.add(puddle);
  const tg = name2id('mjOBJ_GEOM', 'table_top');
  ids.tableTop = tg >= 0 ? data.geom_xpos[3 * tg + 2] + model.geom_size[3 * tg + 2] : 1.0;
}
function syncVessels() {
  if (!vesselMesh.visible) return;
  const pos = blood.pos, p = blood.p, scale = blood.P.visScale, cap = vesselMesh.instanceMatrix.count;
  let n = 0, cur = null;
  const put = (a, b, r) => {                                      // one cylinder from a to b
    _d.subVectors(b, a); const len = _d.length(); if (len < 1e-5 || n >= cap) return;
    _quat.setFromUnitVectors(YAX, _d.divideScalar(len));
    _m.compose(_s.addVectors(a, b).multiplyScalar(0.5), _quat, _sc.set(r, len, r));
    vesselMesh.setMatrixAt(n, _m); vesselMesh.setColorAt(n, _c); vesselOwner[n] = cur; n++;
  };
  for (const L of blood.links) {
    if (L.edge === undefined) continue;
    _p.set(pos[3 * L.a], pos[3 * L.a + 1], pos[3 * L.a + 2]); _q.set(pos[3 * L.b], pos[3 * L.b + 1], pos[3 * L.b + 2]);
    const r = Math.max(0.0006, L.r * scale * Math.sqrt(Math.max(0.05, L.f)));
    const pm = 0.5 * (p[L.a] + p[L.b]);
    if (L.type === 'a') _c.copy(ART).lerp(ART_HI, THREE.MathUtils.clamp((pm - 75) / 45, 0, 1));
    else _c.copy(VEIN).lerp(VEIN_HI, THREE.MathUtils.clamp((pm - 10) / 40, 0, 1));
    if (blood.wounds.some((w) => w.edge === L.edge)) _c.setRGB(1, 0.85, 0.2);
    cur = L; drawUnderSkin(_p, _q, r + 0.0006, r, put, -1 - L.edge);   // negative keys: vessels
  }
  vesselMesh.count = n; vesselMesh.instanceMatrix.needsUpdate = true; vesselMesh.instanceColor.needsUpdate = true;
}
// soft tissue colour from its capillary blood: blanched when pressed or without inflow, dusky when congested
function tintPerfusion() {
  if (!blood) return;
  for (const g of geomNodes) {
    if (g.kind !== 'volume' || g.bruised) continue;
    const k = ids.bedOfBody.get(g.body); if (k === undefined) continue;
    const bd = blood.beds[k], v = bd.V / bd.Vrest, fl = bd.q / bd.Q0, mt = g.node.material;
    if (g.baseColor === undefined) g.baseColor = mt.color.clone();
    const V = Math.min(v, 3), de = stagnant(fl), b0 = g.baseColor;
    _c.setRGB(b0.r * bloodTint(0, V, de), b0.g * bloodTint(1, V, de), b0.b * bloodTint(2, V, de), THREE.LinearSRGBColorSpace);
    mt.color.copy(_c);
  }
}
function updateDrops(dt) {
  if (!blood || !dropMesh) return;
  // one drop per 0.05 ml (a drop of blood), from the wound
  for (const w of blood.wounds) {
    w.acc = (w.acc ?? 0) + blood.leakFlow(w.node) * dt * st.speed;
    while (w.acc > 0.05 && drops.length < 160) {
      w.acc -= 0.05; const i = w.node, x = INJ.find((q) => q.wound === w && q.at), o = x ? skinPoint(x.at) : [0, 1, 2].map((k) => blood.pos[3 * i + k]);
      drops.push({ x: o[0], y: o[1], z: o[2] - 0.004, v: 0 });
      if (!puddle.visible) { puddle.visible = true; puddle.position.set(o[0], o[1], ids.tableTop + 0.0004); }
    }
  }
  let n = 0;
  for (let k = drops.length - 1; k >= 0; k--) {
    const d = drops[k]; d.v -= 9.81 * dt * st.speed; d.z += d.v * dt * st.speed;
    if (d.z <= ids.tableTop) { drops.splice(k, 1); continue; }
  }
  for (const d of drops) { _m.makeTranslation(d.x, d.y, d.z); dropMesh.setMatrixAt(n++, _m); }
  dropMesh.count = n; dropMesh.instanceMatrix.needsUpdate = true;
  if (puddle.visible) { const r = Math.sqrt(Math.max(blood.lost, 0.01) * 1e-6 / (Math.PI * 0.0015)); puddle.scale.set(r, r, 1); }
}
function renderBlood() {
  if (!blood || !$('bloodread')) return;
  const b = st.beat.last, f = (x) => Math.round(x);
  const pulps = [1, 2, 3, 4, 5].map((n) => { const bd = blood.beds.find((x) => x.region === `pulp${n}`); return `${Math.round(100 * bd.V / bd.Vrest)}`; });
  const rows = [['Polso radiale', `${f(b[0][0])}/${f(b[0][1])} mmHg`], ['Arteria digitale (indice)', `${f(b[1][0])}/${f(b[1][1])} mmHg`],
    ['Flusso alla mano', `${num(st.flowAvg * 60, 0)} ml/min`], ['Sangue nei polpastrelli (P·I·M·A·m)', `${pulps.join(' · ')} %`]];
  if (blood.wounds.length || blood.lost > 0) rows.push(['Sanguinamento', `${num(blood.leakQ * 60, 1)} ml/min · perso ${num(blood.lost, 1)} ml`]);
  if (fat) {
    const S = st.sup, pc = (x) => Math.round(100 * x);
    rows.push(['Sangue ai muscoli (avambraccio · tenar · palmo)', `${pc(S.forearm)} · ${pc(S.thenar)} · ${pc(S.palm)} %`]);
    rows.push(['Forza disponibile (avambraccio · mano)', `${pc(availMean((m) => m.sgroup === 'forearm'))} · ${pc(availMean((m) => m.sgroup !== 'forearm'))} %`]);
    if (fat.isch > 60) rows.push(['Nervi sotto il laccio', `${num(fat.isch / 60, 0)} min di ischemia · comando motorio ${pc(fat.nerve)} %`]);
  }
  $('bloodread').innerHTML = rows.map(([a, v]) => `<span>${a}</span><span>${v}</span>`).join('');
  $('blood-msg').textContent = st.bloodMsg;
  const free = pulpBeds().filter((bd) => blood.pext[bd.node] < 5);       // a pulp resting on an object is pale anyway
  const minP = free.length ? Math.min(...free.map((bd) => bd.V / bd.Vrest)) : 1;
  $('sum-blood').textContent = blood.leakQ > 1e-4 ? `· sanguina ${num(blood.leakQ * 60, 1)} ml/min` : minP < 0.6 ? '· ischemia' : `· ${num(st.flowAvg * 60, 0)} ml/min`;
  $('sum-blood').className = `sum${blood.leakQ > 1e-4 || minP < 0.6 ? ' bad' : ''}`;
}

// ------------------------------------------------------------------ skin (stage 4b)
// One closed surface (model/skin.bin) bound to the bones: a SkinnedMesh whose bones take their world matrices straight
// from MuJoCo (pose(t) · rest⁻¹ on the GPU). Its colour follows the capillary blood of the region under each vertex.
let skin = null;
const SKIN_TONE = new THREE.Color().setRGB(0.88, 0.66, 0.56, THREE.SRGBColorSpace), WOUND = new THREE.Color(0x4a070c);
function buildSkin() {
  const hdr = st.skinHdr, buf = st.skinBin, n = hdr.nverts, f = hdr.nfaces;
  let o = 0;
  const pos = new Float32Array(buf, o, 3 * n); o += 12 * n;
  const index = new Uint32Array(buf, o, 3 * f); o += 12 * f;
  const si = new Uint16Array(buf, o, 4 * n); o += 8 * n;
  const sw = new Float32Array(buf, o, 4 * n); o += 16 * n;
  const region = new Uint8Array(buf, o, n);
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(pos, 3));
  g.setIndex(new THREE.BufferAttribute(index, 1));
  g.setAttribute('skinIndex', new THREE.Uint16BufferAttribute(si, 4));
  g.setAttribute('skinWeight', new THREE.BufferAttribute(sw, 4));
  const col = new Float32Array(3 * n);
  g.setAttribute('color', new THREE.BufferAttribute(col, 3).setUsage(THREE.DynamicDrawUsage));
  g.computeVertexNormals();
  const bones = [], inverses = [], bodies = [];
  const rest = new Map();
  for (const b of hdr.bones) {
    const bone = new THREE.Bone(); bone.matrixAutoUpdate = false; bones.push(bone);
    const m = b.mat, p = b.pos, M = new THREE.Matrix4().set(m[0], m[1], m[2], p[0], m[3], m[4], m[5], p[1], m[6], m[7], m[8], p[2], 0, 0, 0, 1);
    rest.set(b.body, M); inverses.push(M.clone().invert());
    const id = name2id('mjOBJ_BODY', b.body); if (id < 0) throw new Error(`osso della pelle mancante: ${b.body}`);
    bodies.push(id);
  }
  const mat = new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.6, transparent: true, opacity: 0.4, depthWrite: false });
  const mesh = new THREE.SkinnedMesh(g, mat);
  mesh.bindMode = THREE.DetachedBindMode;                   // bones live in MuJoCo coordinates, the mesh under mjRoot
  mesh.bind(new THREE.Skeleton(bones, inverses), new THREE.Matrix4());
  mesh.frustumCulled = false; mesh.renderOrder = 4;
  mjRoot.add(mesh);
  // regions -> capillary bed
  const bedOf = hdr.regions.map((r) => (blood ? blood.beds.findIndex((bd) => bd.region === r) : -1));
  skin = { mesh, bones, bodies, region, col, pos, bedOf, rest, si, sw, boneNames: hdr.bones.map((b) => b.body), wound: new Uint8Array(n), bruise: new Float32Array(n), red: new Float32Array(n), raw: new Float32Array(n), slit: new Uint8Array(n), ...blendRegions(region, index, hdr.regions.length),
           mask: new Float32Array(n), free: hdr.regions.map(() => 1), held: hdr.regions.map(() => false), tPress: 0, verts: hdr.regions.map((_, r) => Uint32Array.from(region.keys()).filter((i) => region[i] === r)) };
  syncSkin();
}
// Regions meet in a gradient, not along an edge: the region of each vertex is averaged over its neighbours 12 times
// (about 5 mm). Keeps the three strongest regions per vertex
function blendRegions(region, index, nr) {
  const n = region.length, deg = new Float32Array(n).fill(1); let w = new Float32Array(n * nr);
  for (let i = 0; i < n; i++) w[i * nr + region[i]] = 1;
  for (const i of index) deg[i] += 2;                       // each triangle gives a vertex two neighbours (inner edges twice)
  for (let it = 0; it < 12; it++) {
    const o = w.slice();
    for (let f = 0; f < index.length; f += 3) for (let k = 0; k < 3; k++) {
      const a = index[f + k] * nr, b = index[f + (k + 1) % 3] * nr;
      for (let r = 0; r < nr; r++) { o[a + r] += w[b + r]; o[b + r] += w[a + r]; }
    }
    for (let i = 0; i < n; i++) for (let r = 0; r < nr; r++) o[i * nr + r] /= deg[i];
    w = o;
  }
  const rId = new Uint8Array(3 * n), rW = new Float32Array(3 * n);
  for (let i = 0; i < n; i++) {
    const top = [...w.subarray(i * nr, (i + 1) * nr)].map((x, r) => [x, r]).sort((p, q) => q[0] - p[0]).slice(0, 3), s = top.reduce((t, x) => t + x[0], 0);
    top.forEach(([x, r], q) => { rId[3 * i + q] = r; rW[3 * i + q] = x / s; });
  }
  return { rId, rW };
}
// Where the skin is pressed. The network has one blood volume per region, so a fingertip resting on a table used to
// turn pale all over, back included. Only the skin under the contact loses its blood: `mask` marks it (0..1), and the
// rest of the region keeps the volume it would hold with nothing pressing on it (`free`: the pressure between its artery
// and its vein, through the same bed law, reached with the bed's time constant). On release the mask stays until the
// bed has refilled, so capillary refill shows as a pale patch that fades.
function updatePress() {
  if (!blood) return;
  const dt = data.time - skin.tPress; skin.tPress = data.time;
  if (dt < 0) { skin.mask.fill(0); skin.held.fill(false); skin.free.fill(1); }
  const touch = new Map();                                   // region -> contact points on the rest skin
  if (data.ncon) eachTouch((b, p, fn) => {
    if (fn < 0.01) return;
    const bd = blood.beds.find((x) => x.bodies.includes(b)); if (!bd) return;
    const a = onSkinBone(b, p); if (!a) return;
    const r = skin.bedOf.indexOf(bd.k); if (!touch.has(r)) touch.set(r, { F: 0, pts: [] });
    const t = touch.get(r); t.F += fn; t.pts.push(new THREE.Vector3(...a.p).applyMatrix4(skin.rest.get(a.body)));
  });
  skin.bedOf.forEach((k, r) => {
    if (k < 0) return;
    const bd = blood.beds[k], v = bd.V / bd.Vrest, pressed = blood.pext[bd.node] > 0, vs = skin.verts[r], m = skin.mask;
    if (!pressed && !skin.held[r]) { skin.free[r] = v; return; }
    const target = blood.freeVolume(bd) / bd.Vrest;
    skin.free[r] += (target - skin.free[r]) * (1 - Math.exp(-Math.max(0, dt) / blood.P.tauBed));
    skin.held[r] = pressed || v < 0.95 * skin.free[r];
    if (!skin.held[r]) { for (const i of vs) m[i] = 0; return; }
    const t = touch.get(r), P = skin.pos;
    if (st.examPress?.bed === k) { for (const i of vs) m[i] = 1; return; }      // capillary refill test: the whole pulp is squeezed
    if (!t || !(dt >= 0)) return;
    // patch: the contact area as a disc around the contacts (the soft pulp touches at several points: a smaller disc on
    // each), measured along the skin (the contact lies on the collision shape, up to a few mm off the drawn skin)
    const R0 = Math.sqrt(contactArea(bd.region, t.F) / Math.PI), R1 = Math.max(0.003, R0 / Math.sqrt(Math.min(t.pts.length, 4)));
    const near = new Float32Array(vs.length).fill(1);
    for (const q of t.pts) {
      let d0 = 1e9; const d = near.map(() => 0);
      for (let i = 0; i < vs.length; i++) { const j = 3 * vs[i]; d[i] = (P[j] - q.x) ** 2 + (P[j + 1] - q.y) ** 2 + (P[j + 2] - q.z) ** 2; if (d[i] < d0) d0 = d[i]; }
      for (let i = 0; i < vs.length; i++) near[i] = Math.min(near[i], Math.sqrt(d[i] - d0));
    }
    const up = 1 - Math.exp(-dt / 0.1), down = 1 - Math.exp(-dt / blood.P.tauBed);
    for (let i = 0; i < vs.length; i++) {
      const x = Math.min(1, Math.max(0, (1.4 * R1 - near[i]) / (0.8 * R1))), w = x * x * (3 - 2 * x), j = vs[i];
      m[j] += (w - m[j]) * (w > m[j] ? up : down);
    }
  });
}
function syncSkin() {
  if (!skin || !skin.mesh.visible) return;
  const xp = data.xpos, xm = data.xmat;
  for (let k = 0; k < skin.bones.length; k++) {
    const b = skin.bodies[k], o = 9 * b;
    skin.bones[k].matrixWorld.set(xm[o], xm[o + 1], xm[o + 2], xp[3 * b], xm[o + 3], xm[o + 4], xm[o + 5], xp[3 * b + 1], xm[o + 6], xm[o + 7], xm[o + 8], xp[3 * b + 2], 0, 0, 0, 1);
  }
  updatePress();
  // colour per vertex: blood of its region (blended with the neighbours), split into the pressed patch and the rest
  const nr = skin.bedOf.length, vP = new Float64Array(nr).fill(1), de = new Float64Array(nr);
  skin.bedOf.forEach((k, r) => { if (k >= 0) { const bd = blood.beds[k]; vP[r] = bd.V / bd.Vrest; de[r] = stagnant(bd.q / bd.Q0); } });
  const col = skin.col, wd = skin.wound, br = skin.bruise, vF = skin.free, { rId, rW, mask } = skin, T = [SKIN_TONE.r, SKIN_TONE.g, SKIN_TONE.b];
  for (let i = 0; i < wd.length; i++) {
    if (wd[i] || skin.slit[i]) { col[3 * i] = WOUND.r; col[3 * i + 1] = WOUND.g; col[3 * i + 2] = WOUND.b; continue; }
    let v = 0, d = 0;
    for (let q = 0; q < 3; q++) {
      const r = rId[3 * i + q], w = rW[3 * i + q]; if (!w) continue;
      v += w * (vF[r] + mask[i] * (vP[r] - vF[r])); d += w * de[r] * (skin.held[r] ? mask[i] : 1);
    }
    v = Math.min(v + 1.3 * skin.red[i], 3.5);           // redness after a blow: dilated capillaries
    // a bruise is blood outside the vessels: pressing does not blanch it
    const b = br[i];
    for (let c = 0; c < 3; c++) col[3 * i + c] = T[c] * bloodTint(c, v, d) * (b > 0 ? Math.exp(-K_BRUISE[c] * b) : 1);
    if (skin.raw[i] > 0) for (let c = 0; c < 3; c++) col[3 * i + c] += (RAW[c] - col[3 * i + c]) * skin.raw[i];
  }
  skin.mesh.geometry.attributes.color.needsUpdate = true;
}
// Drawing under the skin. The skin is a rest-pose envelope that follows the bones, while the model's tendon paths have
// no retinacula or pulleys (they bowstring across the palm and over the knuckles when the fingers flex: up to 15 mm
// outside the skin in a fist) and cross the wrist wider than a real wrist (ECU, APL, EPL 7-10 mm out even with the
// hand open); some vessels follow bones that the skin rounds over. With the skin shown, the stretches that would stick
// out are drawn in 4 mm pieces just under it. Visual only: the physics keeps its paths, and with the skin hidden the
// true paths are drawn. "Under the skin" is judged on the volumes the skin was built from (skin.json "shell", each
// fixed to its bone, blended as in tools/skin_sdf.py), not on the skinned surface: in a fist the surface of a folded
// finger dips into the palm, and its nearest vertex would call a point inside the palm "outside".
const SKIN_CUT = 0.435;                          // world x of the skin's open edge on the forearm (0.42) plus a margin
const shell = { on: false, byBone: null, groups: 0, R: null, T: null, gv: null, gg: null, k: 0.004, kj: 0.004, kp: 0.008 };
function updateShell() {
  const sh = st.skinHdr?.shell;
  shell.on = !!skin && !!sh && skin.mesh.visible && (tendonMesh.visible || !!vesselMesh?.visible);
  if (!shell.on) return;
  if (!shell.byBone) {                            // once: the volumes grouped by bone, groups numbered (palm = 0)
    const gid = new Map([['palm', 0]]);
    shell.byBone = skin.bodies.map(() => []);
    for (const p of sh.prims) {
      if (!gid.has(p.g)) gid.set(p.g, gid.size);
      shell.byBone[p.b].push({ ...p, gi: gid.get(p.g) });
    }
    shell.groups = gid.size; shell.k = sh.k; shell.kj = sh.kj; shell.kp = sh.kp;
    // per bone: a sphere (local frame) around its volumes, to skip far bones in the quick inside test
    shell.sph = shell.byBone.map((L) => {
      if (!L.length) return null;
      const pts = L.flatMap((p) => (p.t === 'c' ? [[...p.p0, p.r], [...p.p1, p.r]] : [[...p.c, Math.max(...p.radii)]]));
      const c = [0, 1, 2].map((i) => pts.reduce((s, q) => s + q[i], 0) / pts.length);
      return [...c, Math.max(...pts.map((q) => Math.hypot(q[0] - c[0], q[1] - c[1], q[2] - c[2]) + q[3]))];
    });
    shell.order = shell.byBone.map((_, k) => k).filter((k) => shell.byBone[k].length);
    shell.R = new Float64Array(9 * skin.bodies.length); shell.T = new Float64Array(3 * skin.bodies.length);
    shell.gv = new Float64Array(shell.groups); shell.gg = new Float64Array(3 * shell.groups);
    // the wrist: the skin vertices within 40 mm of it that belong to the forearm, carpus or palm (no finger dips in
    // there). Bent, the skinned surface sinks into the crease below the volumes, so near the wrist it is checked too
    const names = st.skinHdr.bones.map((b) => b.name), WR = new Set(['forearm', 'carpus', 'mc2', 'mc3', 'mc4', 'mc5', 'th_mc']);
    const kc = names.indexOf('carpus'), c0 = st.skinHdr.bones[kc].pos, g = skin.mesh.geometry;
    const si = g.attributes.skinIndex.array, sw = g.attributes.skinWeight.array, rp = skin.pos, sel = [];
    for (let i = 0; i < rp.length / 3; i++) {
      let j = 0; for (let t = 1; t < 4; t++) if (sw[4 * i + t] > sw[4 * i + j]) j = t;
      if (WR.has(names[si[4 * i + j]]) && hyp3(rp[3 * i] - c0[0], rp[3 * i + 1] - c0[1], rp[3 * i + 2] - c0[2]) < 0.04) sel.push(i);
    }
    shell.wv = Int32Array.from(sel); shell.wP = new Float32Array(3 * sel.length); shell.wN = new Float32Array(3 * sel.length);
    shell.wBody = skin.bodies[kc]; shell.wc = [0, 0, 0];
  }
  const xm = data.xmat, xp = data.xpos;
  skin.bodies.forEach((b, k) => { for (let i = 0; i < 9; i++) shell.R[9 * k + i] = xm[9 * b + i]; for (let i = 0; i < 3; i++) shell.T[3 * k + i] = xp[3 * b + i]; });
  // the wrist vertices, skinned on the CPU (bones set by syncSkin), and the wrist centre
  for (let i = 0; i < 3; i++) shell.wc[i] = xp[3 * shell.wBody + i];
  skin.mesh.skeleton.update();
  const M = skin.mesh.skeleton.boneMatrices, g = skin.mesh.geometry, rp = g.attributes.position.array, rn = g.attributes.normal.array;
  const si = g.attributes.skinIndex.array, sw = g.attributes.skinWeight.array, WV = shell.wv, P = shell.wP, N = shell.wN;
  for (let n = 0; n < WV.length; n++) {
    const i = WV[n], x = rp[3 * i], y = rp[3 * i + 1], z = rp[3 * i + 2], nx = rn[3 * i], ny = rn[3 * i + 1], nz = rn[3 * i + 2];
    let px = 0, py = 0, pz = 0, qx = 0, qy = 0, qz = 0;
    for (let j = 0; j < 4; j++) {
      const w = sw[4 * i + j]; if (!w) continue;
      const o = 16 * si[4 * i + j];
      px += w * (M[o] * x + M[o + 4] * y + M[o + 8] * z + M[o + 12]); py += w * (M[o + 1] * x + M[o + 5] * y + M[o + 9] * z + M[o + 13]); pz += w * (M[o + 2] * x + M[o + 6] * y + M[o + 10] * z + M[o + 14]);
      qx += w * (M[o] * nx + M[o + 4] * ny + M[o + 8] * nz); qy += w * (M[o + 1] * nx + M[o + 5] * ny + M[o + 9] * nz); qz += w * (M[o + 2] * nx + M[o + 6] * ny + M[o + 10] * nz);
    }
    const l = hyp3(qx, qy, qz) || 1;
    P[3 * n] = px; P[3 * n + 1] = py; P[3 * n + 2] = pz; N[3 * n] = qx / l; N[3 * n + 1] = qy / l; N[3 * n + 2] = qz / l;
  }
}
const inWrist = (v) => hyp3(v.x - shell.wc[0], v.y - shell.wc[1], v.z - shell.wc[2]) < 0.035;
// near the wrist: keep v `depth` (+0.5 mm, the crease is sharp) under the skinned surface too (nearest wrist vertex
// and its normal)
function wristPush(v, depth) {
  const P = shell.wP, N = shell.wN, n = shell.wv.length;
  depth += 0.0005;
  for (let it = 0; it < 4; it++) {
    let best = -1, bd = 1.44e-4;                                  // within 12 mm
    for (let k = 0; k < n; k++) {
      const dx = v.x - P[3 * k], dy = v.y - P[3 * k + 1], dz = v.z - P[3 * k + 2], d = dx * dx + dy * dy + dz * dz;
      if (d < bd) { bd = d; best = k; }
    }
    if (best < 0) return;
    const d = (v.x - P[3 * best]) * N[3 * best] + (v.y - P[3 * best + 1]) * N[3 * best + 1] + (v.z - P[3 * best + 2]) * N[3 * best + 2];
    if (d <= -depth + 2e-4) return;
    const k = d + depth; v.x -= k * N[3 * best]; v.y -= k * N[3 * best + 1]; v.z -= k * N[3 * best + 2];
  }
}
const hyp3 = (x, y, z) => Math.sqrt(x * x + y * y + z * z);      // Math.hypot is several times slower
// signed distance (m, negative inside) of one volume at local point (lx, ly, lz); its local unit gradient in _pu
const _pu = new Float64Array(3);
function primSDF(p, lx, ly, lz) {
  if (p.t === 'c') {
    const ax = p.p0[0], ay = p.p0[1], az = p.p0[2], bx = p.p1[0] - ax, by = p.p1[1] - ay, bz = p.p1[2] - az;
    const t = Math.min(1, Math.max(0, ((lx - ax) * bx + (ly - ay) * by + (lz - az) * bz) / (bx * bx + by * by + bz * bz)));
    const ex = lx - ax - t * bx, ey = ly - ay - t * by, ez = lz - az - t * bz, e = hyp3(ex, ey, ez) || 1e-9;
    _pu[0] = ex / e; _pu[1] = ey / e; _pu[2] = ez / e;
    return e - p.r;
  }
  const E = p.R, rr = p.radii, cx = lx - p.c[0], cy = ly - p.c[1], cz = lz - p.c[2];
  const q0 = cx * E[0] + cy * E[3] + cz * E[6], q1 = cx * E[1] + cy * E[4] + cz * E[7], q2 = cx * E[2] + cy * E[5] + cz * E[8];
  const k0 = hyp3(q0 / rr[0], q1 / rr[1], q2 / rr[2]), w0 = q0 / (rr[0] * rr[0]), w1 = q1 / (rr[1] * rr[1]), w2 = q2 / (rr[2] * rr[2]);
  const k1 = hyp3(w0, w1, w2) || 1e-9;
  _pu[0] = (E[0] * w0 + E[1] * w1 + E[2] * w2) / k1; _pu[1] = (E[3] * w0 + E[4] * w1 + E[5] * w2) / k1; _pu[2] = (E[6] * w0 + E[7] * w1 + E[8] * w2) / k1;
  return k0 * (k0 - 1) / k1;
}
// quick test: is v at least `depth` inside some volume? (the blended skin is never thinner than its volumes)
let _lastBone = 0;
function deepInside(v, depth) {
  const R = shell.R, T = shell.T, ord = shell.order;
  for (let n = -1; n < ord.length; n++) {
    const k = n < 0 ? _lastBone : ord[n]; if (n >= 0 && k === _lastBone) continue;
    const L = shell.byBone[k]; if (!L.length) continue;
    const o = 9 * k, dx = v.x - T[3 * k], dy = v.y - T[3 * k + 1], dz = v.z - T[3 * k + 2];
    const lx = R[o] * dx + R[o + 3] * dy + R[o + 6] * dz, ly = R[o + 1] * dx + R[o + 4] * dy + R[o + 7] * dz, lz = R[o + 2] * dx + R[o + 5] * dy + R[o + 8] * dz;
    const S = shell.sph[k]; if (hyp3(lx - S[0], ly - S[1], lz - S[2]) > S[3]) continue;
    for (const p of L) if (primSDF(p, lx, ly, lz) <= -depth) { _lastBone = k; return true; }
  }
  return false;
}
// signed distance (m, negative inside) of the skin volumes at v in this pose; the outward unit gradient goes to g
const _sg = new Float64Array(3);
function shellBlend(gi, s, wx, wy, wz, kk) {      // smooth min of a group's value with s; the gradients blend with h
  const gv = shell.gv, gg = shell.gg;
  if (gv[gi] === Infinity) { gv[gi] = s; gg[3 * gi] = wx; gg[3 * gi + 1] = wy; gg[3 * gi + 2] = wz; return; }
  const b = gv[gi], h = Math.min(1, Math.max(0, 0.5 + 0.5 * (b - s) / kk));
  gv[gi] = b * (1 - h) + s * h - kk * h * (1 - h);
  gg[3 * gi] = h * wx + (1 - h) * gg[3 * gi]; gg[3 * gi + 1] = h * wy + (1 - h) * gg[3 * gi + 1]; gg[3 * gi + 2] = h * wz + (1 - h) * gg[3 * gi + 2];
}
function shellSDF(v, g) {
  const gv = shell.gv, gg = shell.gg, R = shell.R, T = shell.T, ng = shell.groups;
  gv.fill(Infinity);
  for (let k = 0; k < shell.byBone.length; k++) {
    const L = shell.byBone[k]; if (!L.length) continue;
    const o = 9 * k, dx = v.x - T[3 * k], dy = v.y - T[3 * k + 1], dz = v.z - T[3 * k + 2];
    const lx = R[o] * dx + R[o + 3] * dy + R[o + 6] * dz, ly = R[o + 1] * dx + R[o + 4] * dy + R[o + 7] * dz, lz = R[o + 2] * dx + R[o + 5] * dy + R[o + 8] * dz;
    const S = shell.sph[k]; if (hyp3(lx - S[0], ly - S[1], lz - S[2]) > S[3] + 0.025) continue;   // > 25 mm away: no say in the blend
    for (const p of L) {
      const s = primSDF(p, lx, ly, lz), ux = _pu[0], uy = _pu[1], uz = _pu[2];
      shellBlend(p.gi, s, R[o] * ux + R[o + 1] * uy + R[o + 2] * uz, R[o + 3] * ux + R[o + 4] * uy + R[o + 5] * uz, R[o + 6] * ux + R[o + 7] * uy + R[o + 8] * uz, p.gi === 0 ? shell.kp : shell.k);
    }
  }
  // the palm with each finger (smooth), the fingers among themselves (hard min)
  let D = gv[0]; _sg[0] = gg[0]; _sg[1] = gg[1]; _sg[2] = gg[2];
  for (let gi = 1; gi < ng; gi++) {
    if (gv[gi] === Infinity) continue;
    if (gv[0] === Infinity) {                                     // the palm skipped (far): the finger alone
      if (gv[gi] < D) { D = gv[gi]; for (let i = 0; i < 3; i++) _sg[i] = gg[3 * gi + i]; }
      continue;
    }
    const a = gv[gi], b = gv[0], kk = shell.kj, h = Math.min(1, Math.max(0, 0.5 + 0.5 * (b - a) / kk));
    const c = b * (1 - h) + a * h - kk * h * (1 - h);
    if (c < D) { D = c; for (let i = 0; i < 3; i++) _sg[i] = h * gg[3 * gi + i] + (1 - h) * gg[i]; }
  }
  const n = hyp3(_sg[0], _sg[1], _sg[2]) || 1;
  g[0] = _sg[0] / n; g[1] = _sg[1] / n; g[2] = _sg[2] / n;
  return D;
}
// moves v (a Vector3, in place) to `depth` under the skin when it is outside or shallower than that
const _gn = [0, 0, 0];
function pushUnder(v, depth) {
  const wrist = inWrist(v);
  if (!deepInside(v, depth)) {
    for (let it = 0; it < 3; it++) {
      const s = shellSDF(v, _gn);
      if (!(s > -depth + 2e-4) || s > 0.03) break;               // inside enough, or far from the hand (none near)
      const k = s + depth; v.x -= k * _gn[0]; v.y -= k * _gn[1]; v.z -= k * _gn[2];
    }
  }
  if (wrist) wristPush(v, depth);
}
// draws the stretch p-q with put(a, b, radius): straight, or in pieces kept `depth` under the skin. `key` names the
// stretch: while its ends stay within 0.2 mm of the last computation (a still hand) the result is reused
const _ua = new THREE.Vector3(), _ub = new THREE.Vector3(), underCache = new Map();
function drawUnderSkin(p, q, depth, r, put, key) {
  if (!shell.on || !shell.byBone || Math.max(p.x, q.x) < SKIN_CUT) { put(p, q, r); return; }
  let c = underCache.get(key);
  if (!c || Math.abs(c.p[0] - p.x) + Math.abs(c.p[1] - p.y) + Math.abs(c.p[2] - p.z) + Math.abs(c.q[0] - q.x) + Math.abs(c.q[1] - q.y) + Math.abs(c.q[2] - q.z) > 2e-4) {
    c = { p: [p.x, p.y, p.z], q: [q.x, q.y, q.z], pts: null };
    // a stretch whose ends and quarter points are all well inside is drawn straight (most of them)
    let inside = true;
    for (let s = 0; s <= 4 && inside; s++) { _ub.lerpVectors(p, q, s / 4); inside = _ub.x < SKIN_CUT || (!inWrist(_ub) && deepInside(_ub, depth + 0.001)); }
    if (!inside) {
      const ns = Math.max(1, Math.ceil(p.distanceTo(q) / 0.004)), pts = new Float32Array(3 * (ns + 1));
      for (let s = 0; s <= ns; s++) {
        _ub.lerpVectors(p, q, s / ns); if (_ub.x >= SKIN_CUT) pushUnder(_ub, depth);
        pts[3 * s] = _ub.x; pts[3 * s + 1] = _ub.y; pts[3 * s + 2] = _ub.z;
      }
      c.pts = pts;
    }
    underCache.set(key, c);
  }
  if (!c.pts) { put(p, q, r); return; }
  const P = c.pts; _ua.set(P[0], P[1], P[2]);
  for (let s = 3; s < P.length; s += 3) { _ub.set(P[s], P[s + 1], P[s + 2]); put(_ua, _ub, r); _ua.copy(_ub); }
}
// a cut marks the skin over the middle of the cut vessel (vertices within 6 mm, rest pose)
// Bruises at the struck points: blood outside the vessels, drawn as extra absorption over the skin (K_BRUISE: from the
// resting tone to CIELAB 45, 24, 6, a dusky red-purple; ESTIMATE). It fades out by 8-9 mm with an uneven edge: the
// haemoglobin of a 10 mm pool spreads from 5 to 8 mm in the first hours (Stam 2010, Med Biol Eng Comput 48).
// Drawn at once: the page runs seconds, not hours
const RAW = [0.36, 0.045, 0.035];                          // scraped skin: raw dermis (linear RGB, a choice)
const BRUISE_OUT = 0.009, K_BRUISE = [0.94, 1.33, 0.82];
function paintBruises() {
  if (!skin) return;
  for (const k of ['bruise', 'red', 'raw', 'slit']) skin[k].fill(0);
  for (const x of INJ) {
    const grade = x.grades ? skinGrade(x) : x.injured ? 2 : 0;
    if (!x.at || !grade) continue;
    // the bruise darkens and widens from its threshold to that of the abrasion
    const sev = x.grades ? Math.min(1, Math.max(0, (x.peak - x.grades[1]) / (x.grades[2] - x.grades[1]))) : 1, wide = 0.75 + 0.45 * sev;
    const c = new THREE.Vector3(...x.at.p).applyMatrix4(skin.rest.get(x.at.body)), own = skin.boneNames.map((n) => n === x.at.body), P = skin.pos;
    // the contact point lies on the collision capsule, a few mm from the drawn skin: centre on the nearest vertex of that bone
    let best = -1, bd = 0.02 ** 2;
    const on = (i) => { let w = 0; for (let k = 0; k < 4; k++) if (own[skin.si[4 * i + k]]) w += skin.sw[4 * i + k]; return w > 0.3; };
    const d2 = (i, x, y, z) => (P[3 * i] - x) ** 2 + (P[3 * i + 1] - y) ** 2 + (P[3 * i + 2] - z) ** 2;
    for (let i = 0; i < skin.bruise.length; i++) { const d = d2(i, c.x, c.y, c.z); if (d < bd && on(i)) { bd = d; best = i; } }
    if (best < 0) continue;
    const o = [P[3 * best], P[3 * best + 1], P[3 * best + 2]], ax = new THREE.Vector3(0, 1, 0).transformDirection(skin.rest.get(x.at.body));   // y = the bone's long axis
    for (let i = 0; i < skin.bruise.length; i++) {
      const d = Math.sqrt(d2(i, ...o)); if (d >= 0.02) continue;
      const wob = 1 + 0.18 * Math.sin(900 * P[3 * i] + 5e3 * c.x) + 0.18 * Math.sin(1100 * P[3 * i + 1] + 700 * P[3 * i + 2]);
      const soft = (r) => { const q = Math.min(1, Math.max(0, (1 - d / (r * wob)) / 0.55)); return q * q * (3 - 2 * q); };   // full within ~45 % of the radius
      if (x.grades) skin.red[i] = Math.max(skin.red[i], soft(0.014));
      if (grade >= 2) skin.bruise[i] = Math.max(skin.bruise[i], (0.5 + 0.5 * sev) * soft(BRUISE_OUT * wide));
      if (grade >= 3) skin.raw[i] = Math.max(skin.raw[i], 0.75 * soft(0.006) * (0.6 + 0.4 * Math.sin(2300 * P[3 * i] + 1900 * P[3 * i + 1])));
      if (grade >= 4) {                                     // the split runs along the bone: 14 x 3 mm (a choice)
        const e = ax.x * (P[3 * i] - o[0]) + ax.y * (P[3 * i + 1] - o[1]) + ax.z * (P[3 * i + 2] - o[2]), side = Math.sqrt(Math.max(0, d * d - e * e));
        if (Math.abs(e) < 0.007 && side < 0.0015 + 0.0006 * wob) skin.slit[i] = 1;
      }
    }
  }
}
function markWound(link) {
  if (!skin) return;
  const restOf = (i) => { const nd = blood.net.nodes[i], R = skin.rest.get(nd.body); return R ? new THREE.Vector3(...nd.p).applyMatrix4(R) : null; };
  const a = restOf(link.a), b = restOf(link.b); if (!a || !b) return;
  const c = a.add(b).multiplyScalar(0.5), p = skin.pos;
  for (let i = 0; i < skin.wound.length; i++) {
    const dx = p[3 * i] - c.x, dy = p[3 * i + 1] - c.y, dz = p[3 * i + 2] - c.z;
    if (dx * dx + dy * dy + dz * dz < 0.006 ** 2) skin.wound[i] = 1;
  }
}

// ------------------------------------------------------------------ stage 5: webcam digital twin (twin.js, hand-worker.js)
// The 21 points of the user's hand -> joint angles (exact IK on the model's hinges) -> posture goal of the muscle
// controller. The simulated hand follows with its own muscles: a torn tendon or a fracture shows as a finger that
// cannot follow. The wrist follows the palm's rotation relative to the camera, the forearm assumed still (twin.js).
let ik = null, twin = null, twinH = null, twinFlexH = [];
const TWIN_SLEW = 12;            // rad/s: a real fist closes in ~0.2 s; the muscles, not this limit, should set the pace
function buildTwin() {
  ik = new HandIK(mj, model, jointId); twin = new Twin(ik);
  twin.onfail = (msg) => twinFailed(msg);
  twinH = new Map(hand.map((J, h) => [J.j, h]));
  twinFlexH = hand.map((J, h) => (/^(mcp\d_flexion|pm\d)/.test(J.name) ? h : -1)).filter((h) => h >= 0);
}
const twinOn = () => !!twin && (twin.state === 'starting' || twin.state === 'loading' || twin.state === 'on');
async function startTwin(src = 'camera') {
  if (st.mode !== 'pose') $('m-pose').click();
  st.seq = null; st.gesture = 'twin';
  document.querySelectorAll('#gestures button').forEach((b) => b.setAttribute('aria-pressed', 'false'));
  for (let h = 0; h < hand.length; h++) if (/^(flexion|deviation|pro_sup)/.test(hand[h].name)) goal[h] = 0;   // wrist neutral
  // the user's hand is in the air: the model's too. At the start height the dumbbell lies under the fingers, and with
  // the wrist followed the fingers hit it and the table (user's test: fingertips turning blue from the pressure,
  // fingers pushed apart, 1.17 kN read at the radius with no trauma). Arm raised 12 cm, dumbbell parked on the floor
  st.trauma = null; st.after = null; setArmFree(false);
  st.lowerGoal = -RAISE_MAX; syncLower();
  placeBody('dumbbell', PARK.dumbbell); mj.mj_forward(model, data); st.twinParked = true;
  ik.reset();
  syncTwinUI();
  // false: stopped while waiting for the camera (stopTwin, a gesture or a reset already put the page back)
  try { await twin.start(src); } catch (e) { twinFailed(webcamError(e)); }
  syncTwinUI();
}
function stopTwin() {
  twin.stop(); setGesture('relax');
  if (st.twinParked) { resetObject(); st.twinParked = false; }   // the dumbbell back under the hand
  syncTwinUI();
}
// the webcam could not start, or failed later (worker error, camera unplugged: twin.onfail). twin.js has already closed
// camera and workers; here the page goes back as after a stop, keeping the message
function twinFailed(msg) {
  twin.stop(); twin.state = 'error'; twin.msg = msg;
  setGesture('relax');
  if (st.twinParked) { resetObject(); st.twinParked = false; }
  syncTwinUI();
}
function webcamError(e) {
  if (e?.name === 'NotAllowedError') return 'webcam non consentita. Il pannello del browser di Claude la blocca: apri http://localhost:8776 in Chrome o Edge.';
  if (e?.name === 'NotFoundError') return 'nessuna webcam trovata';
  return `webcam non disponibile: ${e?.message ?? e}`;
}
function applyTwin() {           // the controller asks for the latest tracked angles; with no hand in view the pose holds
  if (!twinOn() || !twin.present) return;
  for (const [j, a] of twin.angles) { const h = twinH.get(j); if (h !== undefined) goal[h] = THREE.MathUtils.clamp(a, hand[h].lo, hand[h].hi); }
}
// Pinch: the angles of a touching thumb and finger are not always a posture the muscles can hold (the IK knows bones,
// not muscles), so while the twin sees a pinch the two fingertips are also pulled together: a spring between them
// (N/m), turned into joint torques through J^T on the model's own chains (HandIK.fk on the current angles, palm
// frame), plus a squeeze once they meet. The muscles then do what they can to close the gap.
// Only for the last centimetre: pulling from 2-3 cm (up to 9 N) followed the shortest way, which bent the thumb MP
// backwards (+40 deg) and made the thumb oscillate; the posture angles alone bring the tips to ~14 mm.
const PINCH_K = 150, PINCH_SQUEEZE = 1.5, PINCH_NEAR = [0.01, 0.02];   // N/m, N, full below / none above (m)
function twinPinchTorque(tau) {
  if (!twinOn() || !twin.present || !ik.active) return;
  for (const x of ik.active) {
    if (x.kind !== 'pinch' || x.w < 0.3) continue;
    const chains = [x.a, x.b], th = chains.map((c) => Float64Array.from(c.ids, (j) => data.qpos[model.jnt_qposadr[j]]));
    const tipOf = (k, t) => ik.fk(chains[k], t)[3];
    const pa = tipOf(0, th[0]), pb = tipOf(1, th[1]), dv = pb.map((v, i) => v - pa[i]), L = Math.hypot(...dv) || 1e-9;
    const near = THREE.MathUtils.smoothstep(PINCH_NEAR[1] - L, 0, PINCH_NEAR[1] - PINCH_NEAR[0]);
    if (near <= 0) continue;
    const mag = x.w * near * (PINCH_K * Math.max(0, L - 0.006) + PINCH_SQUEEZE);          // N, along a -> b
    const F = dv.map((v) => (v / L) * mag);
    chains.forEach((c, k) => {
      const sign = k === 0 ? 1 : -1;                                                          // b is pulled toward a
      c.ids.forEach((j, n) => {
        const t = Float64Array.from(th[k]); t[n] += 1e-4;
        const p1 = tipOf(k, t), p0 = k === 0 ? pa : pb;
        const tq = sign * ((p1[0] - p0[0]) * F[0] + (p1[1] - p0[1]) * F[1] + (p1[2] - p0[2]) * F[2]) / 1e-4;
        const h = twinH.get(j); if (h !== undefined) tau[h] += tq;
      });
    });
  }
}
function twinGrip() {            // no gesture says "grip" here: squeeze as the fingers close (MCP+PIP mean 55 -> 80 deg)
  let s = 0; for (const h of twinFlexH) s += cur[h];
  return st.gripEffort * THREE.MathUtils.clamp((s / twinFlexH.length / D2R - 55) / 25, 0, 1);
}
// joints the open/fist calibration rescales. The thumb was tried and left out: on the synthetic hand the fist (thumb
// lying over the fingers) is read more flexed than it is, so its gain hit the floor and the thumb tip error grew from
// 21 to 25 mm; an open-hand offset alone gave 19 -> 20 mm. MediaPipe's thumb is the limit, not a scale
const CAL_RE = /^(mcp\d_flexion|pm\d|md\d)/;
const TWIN_NAMES = { th: 'pollice', f2: 'indice', f3: 'medio', f4: 'anulare', f5: 'mignolo' };
function twinContacts() {        // the touching points the IK is holding together (twin.js, contacts)
  const seen = new Set();
  for (const x of ik.active ?? []) if (x.w > 0.5) seen.add(`${TWIN_NAMES[x.a.key]}-${TWIN_NAMES[x.b.key]}`);
  return seen.size ? ` · contatto: ${[...seen].join(', ')}` : '';
}
function syncTwinUI() {
  if (!twin) return;
  const on = twinOn();
  $('tw-start').setAttribute('aria-pressed', String(on)); $('tw-start').textContent = on ? 'Ferma webcam' : 'Avvia webcam';
  $('tw-view').hidden = !on; $('tw-cal').disabled = !on; $('tw-fist').disabled = !on;
  const side = twin.handIsLeft === undefined ? '' : twin.handIsLeft ? 'sinistra (specchiata)' : 'destra';
  const es = twin.elbowStatus(), arm = twin.arm;
  const elbow = !twin.followWrist || es === 'off' ? ' · avambraccio supposto fermo'
    : es === 'loading' ? ' · carico il modello del corpo…'
    : es === 'error' ? ` · modello del corpo non disponibile (${twin.poseMsg})`
    : es === 'unseen' ? ' · gomito non visto: avambraccio supposto fermo'
    : es === 'noref' ? ' · gomito visto: premi «Calibra aperta» per usarlo'
    : ` · gomito piegato ${num(arm.bend / D2R, 0)}°${arm.n ? '' : ' (spalla non vista: senza rotazione dell\'avambraccio)'}, ${num(twin.poseFps, 0)}/s`;
  const wr = !twin.followWrist ? '' : (twin.wristRef ? (twin.wristAuto ? ' · polso: riferimento automatico, premi «Calibra aperta» col polso dritto' : ' · polso calibrato') : '') + elbow;
  $('tw-msg').textContent = twin.state === 'error' ? twin.msg : !on ? 'La mano simulata segue la tua con i suoi muscoli. Tieni fermo l\'avambraccio: il polso segue la rotazione della mano.'
    : twin.state !== 'on' ? twin.msg
    : !twin.present ? `nessuna mano inquadrata · ${num(twin.fps, 0)} analisi/s`
    : `mano ${side} · ${num(twin.fps, 0)} analisi/s, ${num(twin.ms, 0)} ms · scarto ${num((twin.err ?? 0) / D2R, 0)}°${wr}${twinContacts()}`;
}
// tests (the in-app browser pane blocks the webcam): the skin alone, opaque, at the angles qmap (deg), seen the way a
// webcam sees a hand, fingers up. Returns a 640x480 canvas; the simulation state is restored afterwards
let synthRT = null;
// fixedCam: the camera is placed from the pose with the wrist straight, so wrist angles turn the hand in the image
// (a webcam in front of a still forearm); shift [x, y] (m) moves the camera sideways, putting the hand off-centre
function synthHand(qmap, { view = 'palm', dist = 0.36, tilt = 0, bg = 0x8f969e, fixedCam = false, shift = [0, 0] } = {}) {
  const was = st.running, q0 = Float64Array.from(data.qpos);
  st.running = false;
  const isWrist = (n) => /^(flexion|deviation|pro_sup)/.test(n);
  for (const J of hand) data.qpos[J.qadr] = fixedCam && isWrist(J.name) ? 0 : (qmap[J.name.replace(/_r$/, '')] ?? 0) * D2R;
  mj.mj_forward(model, data);
  const sk0 = skin.mesh.visible; skin.mesh.visible = true; syncSkin();
  const hidden = []; scene.traverse((o) => { if ((o.isMesh || o.isInstancedMesh) && o !== skin.mesh && o.visible) { o.visible = false; hidden.push(o); } });
  const m0 = skin.mesh.material, bg0 = scene.background;
  skin.mesh.material = new THREE.MeshStandardMaterial({ color: SKIN_TONE, roughness: 0.6 });
  scene.background = new THREE.Color(bg);
  // palm frame of the current pose (MuJoCo): y to the middle finger, x to the thumb side, z = x × y (palmar)
  const A = (n) => { const j = jointId(n); return new THREE.Vector3(data.xanchor[3 * j], data.xanchor[3 * j + 1], data.xanchor[3 * j + 2]); };
  const W = A('flexion'), M = A('mcp3_flexion'), y = M.clone().sub(W).normalize();
  const x = A('mcp2_flexion').sub(A('mcp5_flexion')); x.addScaledVector(y, -x.dot(y)).normalize();
  const z = new THREE.Vector3().crossVectors(x, y);
  const c = W.clone().lerp(M, 0.75);
  const n = (view === 'back' ? z.clone().negate() : z.clone()).applyAxisAngle(y, tilt * D2R);
  const toThree = (v) => mjRoot.localToWorld(v.clone());
  const cam = new THREE.PerspectiveCamera(50, 4 / 3, 0.01, 5);
  cam.position.copy(toThree(c.clone().addScaledVector(n, dist)));
  cam.up.copy(toThree(y).sub(toThree(new THREE.Vector3())));
  cam.lookAt(toThree(c));
  if (shift[0] || shift[1]) { cam.updateMatrixWorld(); cam.translateX(shift[0]); cam.translateY(shift[1]); }
  if (fixedCam) { for (const J of hand) data.qpos[J.qadr] = (qmap[J.name.replace(/_r$/, '')] ?? 0) * D2R; mj.mj_forward(model, data); syncSkin(); }
  synthRT ??= new THREE.WebGLRenderTarget(640, 480);
  renderer.setRenderTarget(synthRT); renderer.render(scene, cam); renderer.setRenderTarget(null);
  const px = new Uint8Array(640 * 480 * 4); renderer.readRenderTargetPixels(synthRT, 0, 0, 640, 480, px);
  // restore
  skin.mesh.material.dispose(); skin.mesh.material = m0; scene.background = bg0; skin.mesh.visible = sk0;
  for (const o of hidden) o.visible = true;
  data.qpos.set(q0); mj.mj_forward(model, data); syncVisuals(); st.running = was;
  // render targets are linear: encode to sRGB, flip rows
  const cv = document.createElement('canvas'); cv.width = 640; cv.height = 480;
  const ctx = cv.getContext('2d'), img = ctx.createImageData(640, 480);
  const enc = (v) => { v /= 255; return 255 * (v <= 0.0031308 ? 12.92 * v : 1.055 * v ** (1 / 2.4) - 0.055); };
  for (let r = 0; r < 480; r++) for (let k = 0; k < 640 * 4; k += 4) {
    const s = (479 - r) * 640 * 4 + k, t = r * 640 * 4 + k;
    img.data[t] = enc(px[s]); img.data[t + 1] = enc(px[s + 1]); img.data[t + 2] = enc(px[s + 2]); img.data[t + 3] = 255;
  }
  ctx.putImageData(img, 0, 0);
  return cv;
}

// ------------------------------------------------------------------ UI
function buildUI() {
  const gbox = $('gestures');
  for (const [k, [label]] of Object.entries(GESTURES)) {
    const b = document.createElement('button'); b.textContent = label; b.dataset.g = k;
    b.onclick = () => { st.seq = null; setGesture(k); };
    gbox.appendChild(b);
  }
  const pbox = $('presets');
  for (const [k, [label, a]] of Object.entries(PRESETS)) {
    const b = document.createElement('button'); b.textContent = label;
    b.onclick = () => { manual.fill(0); for (const [n, v] of Object.entries(a)) manual[mus.find((m) => m.name === n).i] = v; refreshMuscleInputs(); };
    pbox.appendChild(b);
  }
  const list = $('mlist');
  for (const [g, title] of GROUPS) {
    const box = document.createElement('div'); box.className = 'mgroup';
    box.innerHTML = `<h3>${title}</h3>`;
    for (const m of mus.filter((x) => x.group === g)) {
      const row = document.createElement('div'); row.className = 'mrow'; row.dataset.i = m.i;
      row.innerHTML = `<span class="n" title="${m.it} (${m.name}), forza massima ${Math.round(m.F0)} N"><b>${m.name}</b>${m.it}</span>` +
        `<input type="range" min="0" max="100" value="0" aria-label="${m.it}"><span class="f">0 N</span>`;
      const inp = row.querySelector('input');
      inp.oninput = () => { manual[m.i] = Number(inp.value) / 100; };
      row.onmouseenter = () => (hoverMuscle = m.i); row.onmouseleave = () => (hoverMuscle = -1);
      m.row = row; m.inp = inp; m.fEl = row.querySelector('.f');
      box.appendChild(row);
    }
    list.appendChild(box);
  }
  const setMode = (mode) => {
    st.mode = mode;
    $('m-pose').setAttribute('aria-pressed', String(mode === 'pose')); $('m-muscle').setAttribute('aria-pressed', String(mode === 'muscle'));
    $('pose-box').hidden = mode !== 'pose'; $('muscle-box').hidden = mode !== 'muscle';
    $('sum-mode').textContent = mode === 'pose' ? '· postura' : '· muscoli';
    if (mode === 'muscle') { for (let i = 0; i < mus.length; i++) manual[i] = act[i]; }
    else for (let h = 0; h < hand.length; h++) cur[h] = data.qpos[hand[h].qadr];
    for (const m of mus) m.inp.disabled = mode === 'pose';
    refreshMuscleInputs();
  };
  $('m-pose').onclick = () => setMode('pose'); $('m-muscle').onclick = () => setMode('muscle');
  $('grip').oninput = (e) => { st.gripEffort = Number(e.target.value) / 100; $('grip-v').textContent = `${e.target.value}%`; };
  $('amax').oninput = (e) => { st.amax = Number(e.target.value) / 100; $('amax-v').textContent = `${e.target.value}%`; };
  $('lower').oninput = (e) => { st.seq = null; st.lowerGoal = -Number(e.target.value) / 1000; syncLower(); };
  $('seq').onclick = () => startSequence();
  document.querySelectorAll('#traumas button').forEach((b) => (b.onclick = () => startTrauma(b.dataset.k)));
  $('heal').onclick = () => { healAll(); st.traumaMsg = 'lesioni annullate'; renderInjuries(); };
  $('tw-start').onclick = () => (twinOn() ? stopTwin() : startTwin(params.get('twin') ?? 'camera'));   // ?twin=video.mp4 for tests
  $('tw-cal').onclick = () => {
    if (!twin.present) { $('tw-msg').textContent = 'nessuna mano inquadrata: mostra la mano aperta e piatta, poi premi'; return; }
    twin.calibrateOpen(new Map(hand.filter((J) => CAL_RE.test(J.name)).map((J) => [J.j, 0])));   // open hand: finger flexions 0
    $('tw-msg').textContent = 'mano aperta registrata: ora chiudi il pugno e premi «Calibra pugno»';
  };
  $('tw-fist').onclick = () => {
    if (!twin.present) { $('tw-msg').textContent = 'nessuna mano inquadrata: chiudi il pugno davanti alla webcam, poi premi'; return; }
    const fist = GESTURES.fist[1], cal = hand.filter((J) => CAL_RE.test(J.name));
    twin.calibrateFist(new Map(cal.map((J) => [J.j, (fist[J.name.replace(/_r$/, '')] ?? 0) * D2R])));
    $('tw-msg').textContent = `pugno registrato: ${twin.gain.size} articolazioni ricalibrate`;
  };
  $('tw-side').onchange = (e) => { twin.side = e.target.value; };
  $('tw-elbow').onclick = () => { const on = !twin.useElbow; twin.setUseElbow(on); $('tw-elbow').setAttribute('aria-pressed', String(on)); syncTwinUI(); };
  $('tw-wrist').onclick = () => {
    const on = !twin.followWrist; twin.setFollowWrist(on); $('tw-wrist').setAttribute('aria-pressed', String(on));
    if (!on) for (let h = 0; h < hand.length; h++) if (/^(flexion|deviation|pro_sup)/.test(hand[h].name)) goal[h] = 0;
  };
  syncTwinUI();
  const slider = (id, fmt, set) => { const el = $(id), out = $(`${id}-v`); const up = () => { set(Number(el.value)); out.textContent = fmt(Number(el.value)); }; el.oninput = up; up(); };
  slider('fall-h', (v) => `${v} cm`, (v) => (st.fallHeight = v / 100));
  slider('fall-m', (v) => `${v} kg`, (v) => (st.fallMass = v));
  slider('ham-v', (v) => `${v} m/s`, (v) => (st.hammerSpeed = v));
  slider('ham-m', (v) => `${num(v / 10, 1)} kg`, (v) => (st.hammerMass = v / 10));
  slider('ball-v', (v) => `${v} m/s`, (v) => (st.ballSpeed = v));
  $('obj-reset').onclick = () => resetObject();
  $('mass').onchange = (e) => setObjectMass(Number(e.target.value));
  $('reset').onclick = () => { healAll(); st.traumaMsg = ''; resetAll(); };
  $('play').onclick = () => { st.running = !st.running; $('play').textContent = st.running ? '⏸ Pausa' : '▶ Riprendi'; $('play').setAttribute('aria-pressed', String(!st.running)); };
  $('speed').onchange = (e) => (st.speed = Number(e.target.value));
  const toggle = (id, fn) => { $(id).onclick = () => { const on = $(id).getAttribute('aria-pressed') !== 'true'; $(id).setAttribute('aria-pressed', String(on)); fn(on); }; };
  // the soft pulps stay visible with the skin: "Volumi" switches the model's capsules only
  const kindVis = (kind, on) => geomNodes.forEach((g) => { if (g.kind === kind && g.flex === undefined) g.node.visible = on; });
  // under an opaque skin the soft pulps are hidden: pressed, they bulge out of it as patches of another colour
  pulpVis = () => { const on = !(skin.mesh.visible && skin.mesh.material.opacity >= 1); for (const g of geomNodes) if (g.flex !== undefined) g.node.visible = on; for (const k of markers) k.mesh.visible = on; };
  toggle('t-tendons', (on) => (tendonMesh.visible = on));
  toggle('t-volume', (on) => kindVis('volume', on));
  toggle('t-wrap', (on) => kindVis('wrap', on));
  toggle('t-arm', (on) => kindVis('humerus', on));
  toggle('t-skin', (on) => { skin.mesh.visible = on; pulpVis(); syncSkin(); });
  slider('skin-op', (v) => `${v}%`, (v) => { skin.mesh.material.opacity = v / 100; skin.mesh.material.depthWrite = v >= 100; skin.mesh.material.transparent = v < 100; skin.mesh.material.needsUpdate = true; pulpVis(); });
  kindVis('wrap', false); kindVis('humerus', false); kindVis('volume', false);
  // circulation
  toggle('t-vessels', (on) => (vesselMesh.visible = on));
  toggle('b-rad', (on) => { st.cuff.radial = on ? 250 : 0; st.circ = null; });
  toggle('b-uln', (on) => { st.cuff.ulnar = on ? 250 : 0; st.circ = null; });
  toggle('b-press', (on) => { st.woundPress = on; st.bloodMsg = on ? 'premo forte sulla ferita (150 mmHg)' : 'rilascio la ferita'; });
  slider('cuff', (v) => `${v} mmHg`, (v) => (st.cuff.tourniquet = v));
  slider('heart', (v) => `${v > 0 ? '+' : ''}${v} cm`, (v) => (st.heartH = v / 100));
  $('b-allen').onclick = () => startAllen();
  $('b-crt').onclick = () => startCRT();
  $('b-endure').onclick = () => { startSequence(true); $('b-endure').setAttribute('aria-pressed', 'true'); st.bloodMsg = 'Resistenza: sollevo il manubrio e lo tengo finché scivola'; };
  $('b-cut').onclick = () => cutVessel($('cut-f').value);
  setMode(st.mode);
  if (innerWidth <= 760) { $('muscles').open = false; }
  // hover on a muscle in the 3D view
  const ray = new THREE.Raycaster(), ndc = new THREE.Vector2();
  renderer.domElement.addEventListener('pointermove', (e) => {
    ndc.set(e.clientX / innerWidth * 2 - 1, -e.clientY / innerHeight * 2 + 1);
    ray.setFromCamera(ndc, camera);
    const hit = tendonMesh.visible ? ray.intersectObject(tendonMesh)[0] : null;
    const tip = $('tip'); let vh;
    if (hit && hit.instanceId < tendonMesh.count) {
      const m = mus[segOwner[hit.instanceId]];
      hoverMuscle = m.i;
      tip.style.display = 'block'; tip.style.left = `${e.clientX + 14}px`; tip.style.top = `${e.clientY + 10}px`;
      tip.textContent = `${m.it} (${m.name}) · attivazione ${Math.round(data.act[m.actadr] * 100)}% · ${Math.round(-data.actuator_force[m.i])} N · forza disponibile ${Math.round((m.avail ?? 1) * 100)}%`;
      mus.forEach((x) => x.row.classList.toggle('hl', x === m));
    } else if (vesselMesh?.visible && (vh = ray.intersectObject(vesselMesh)[0]) && vh.instanceId < vesselMesh.count) {
      const L = vesselOwner[vh.instanceId], pm = 0.5 * (blood.p[L.a] + blood.p[L.b]);
      tip.style.display = 'block'; tip.style.left = `${e.clientX + 14}px`; tip.style.top = `${e.clientY + 10}px`;
      tip.textContent = `${L.label} · ${Math.round(pm)} mmHg · ${num(Math.abs(L.q) * 60, 1)} ml/min · Ø ${num(2 * L.r * 1000 * Math.sqrt(L.f), 1)} mm`;
    } else if (tip.style.display === 'block') {
      tip.style.display = 'none'; hoverMuscle = -1; mus.forEach((x) => x.row.classList.remove('hl'));
    }
  });
}
function syncLower() {                         // the slider shows the height of the arm over its start (mm), + = up
  const h = -st.lowerGoal;
  $('lower').value = String(Math.round(h * 1000)); $('lower-v').textContent = `${h > 0 ? '+' : ''}${num(h * 100, 1)} cm`;
}
function refreshMuscleInputs() {
  const a = data.act, F = data.actuator_force;
  let total = 0, active = 0;
  for (const m of mus) {
    const level = st.mode === 'pose' ? a[m.actadr] : manual[m.i];
    if (st.mode === 'pose' || document.activeElement !== m.inp) m.inp.value = String(Math.round(level * 100));
    m.fEl.textContent = `${Math.round(Math.max(0, -F[m.i]))} N`;
    total += Math.max(0, -F[m.i]); if (a[m.actadr] > 0.05) active++;
  }
  const tired = mus.filter((m) => (m.avail ?? 1) < 0.8).length;
  $('sum-mus').textContent = `· ${active} attivi${tired ? ` · ${tired} affaticati` : ''}`;
}
const JREAD = [['Polso (flessione)', 'flexion_r'], ['Polso (deviazione radiale)', 'deviation_r'], ['Pronazione', 'pro_sup_r'],
               ['Indice MCP / PIP / DIP', ['mcp2_flexion_r', 'pm2_flexion_r', 'md2_flexion_r']],
               ['Medio MCP / PIP / DIP', ['mcp3_flexion_r', 'pm3_flexion_r', 'md3_flexion']],
               ['Pollice CMC / MP / IP', ['cmc_flexion', 'mp_flexion_r', 'ip_flexion_r']]];
function updateReadout() {
  const q = data.qpos, deg = (n) => Math.round(q[model.jnt_qposadr[jointId(n)]] / D2R);
  const rows = JREAD.map(([label, j]) => [label, Array.isArray(j) ? j.map(deg).join(' / ') + '°' : `${deg(j)}°`]);
  rows.push(['Forza della mano sul manubrio', `${num(st.grip, 1)} N`]);
  rows.push([`Manubrio (${num(st.objMass, 1)} kg)`, st.objLift > 0.01 && !st.objOnTable ? `sollevato di ${num(st.objLift * 100, 1)} cm` : 'sul tavolo']);
  if (st.seqMsg) rows.push(['Solleva il manubrio', st.seqMsg]);
  rows.push(['Velocità di calcolo', `${num(st.rtf, 0)}× tempo reale`]);
  $('readout').innerHTML = rows.map(([a, b]) => `<span>${a}</span><span>${b}</span>`).join('');
}

// ------------------------------------------------------------------ loop
let uiClock = 0, rtfWin = { sim: 0, wall: 0 };
function tick(dt) {
  if (st.running) {
    st.simAcc += dt * st.speed;
    const h = model.opt.timestep, t0 = performance.now();
    let n = 0;
    while (st.simAcc >= h && n < 200) { stepSim(); st.simAcc -= h; n++; }
    if (n === 200) st.simAcc = 0;
    rtfWin.sim += n * h; rtfWin.wall += (performance.now() - t0) / 1000;
    if (n) { syncVisuals(); measure(); }
    updateDrops(dt);
  }
  if (twinOn()) { twin.step(); twin.draw($('tw-view')); }
  uiClock += dt;
  if (uiClock > 0.1) {
    uiClock = 0; refreshMuscleInputs(); updateReadout(); renderInjuries(); renderBlood();
    if (twin && twin.state !== 'off') syncTwinUI();
    if (rtfWin.wall > 0) { st.rtf = rtfWin.sim / rtfWin.wall; rtfWin = { sim: 0, wall: 0 }; }
    $('time').textContent = `${num(data.time, 2)} s`;
  }
  controls.update();
  renderer.render(scene, camera);
}
function resize() {
  renderer.setSize(innerWidth, innerHeight);
  camera.aspect = innerWidth / Math.max(1, innerHeight); camera.updateProjectionMatrix();
}

async function main() {
  await loadModel();
  indexModel();
  buildVisuals();
  // look
  const pmrem = new THREE.PMREMGenerator(renderer);
  scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture; scene.environmentIntensity = 0.7;
  const sun = new THREE.DirectionalLight(0xfff2e0, 2.2);
  sun.position.set(0.9, 2.4, 1.2); sun.target.position.set(0.58, 1.1, 0);
  sun.castShadow = true; sun.shadow.mapSize.set(2048, 2048);
  Object.assign(sun.shadow.camera, { left: -0.35, right: 0.35, top: 0.35, bottom: -0.35, near: 0.5, far: 4 });
  sun.shadow.bias = -0.0003; sun.shadow.normalBias = 0.004; sun.shadow.radius = 2;
  scene.add(sun, sun.target, new THREE.HemisphereLight(0xc8d8ff, 0x302c28, 0.35));
  const floor = new THREE.Mesh(new THREE.CircleGeometry(4, 48), new THREE.MeshStandardMaterial({ color: 0x1d2128, roughness: 1 }));
  floor.rotation.x = -Math.PI / 2; floor.receiveShadow = true; scene.add(floor);
  // the table stands on a leg
  const leg = new THREE.Mesh(new THREE.CylinderGeometry(0.02, 0.03, 1.015, 16), new THREE.MeshStandardMaterial({ color: 0x2a2e35, roughness: 0.6 }));
  leg.position.set(0.62, 1.015 / 2, 0); leg.castShadow = true; scene.add(leg);
  camera.position.set(0.86, 1.42, 0.34);
  if (innerWidth / Math.max(1, innerHeight) < 1) camera.position.set(1.02, 1.62, 0.62);   // portrait: step back, the hand sits under the card
  controls = new OrbitControls(camera, renderer.domElement);
  controls.target.set(0.6, 1.15, 0.0); controls.enableDamping = true; controls.minDistance = 0.12; controls.maxDistance = 3;
  resize(); addEventListener('resize', resize);
  // initial state (the -25° forearm roll that levels the knuckles is built into the model by compose_hand.py)
  setArmFree(false); mj.mj_forward(model, data);
  st.obj0 = Array.from(data.qpos.slice(ids.objQ, ids.objQ + 7));
  st.objMass = ids.objMass0;
  for (let h = 0; h < hand.length; h++) cur[h] = data.qpos[hand[h].qadr];
  buildInjuries();
  buildSlack(); buildBlood(); buildFatigue(); buildVesselVisuals(); buildSkin(); buildTwin();
  buildUI();
  setGesture(GESTURES[st.gesture] ? st.gesture : 'relax');
  syncLower();
  syncVisuals();
  renderer.setAnimationLoop((t) => { timer.update(t); tick(Math.min(timer.getDelta(), 0.05)); });
  $('status').textContent = `three r${THREE.REVISION} · MuJoCo ${mj.mj_versionString?.() ?? '3.17'} · ${hand.length} articolazioni, ${mus.length} muscoli, ${model.ntendon - (slack ? 2 * slack.fingers.length : 0)} tendini`;
  window.__app = {
    THREE, mj, model, data, scene, camera, controls, renderer, st, hand, mus, GESTURES, SOLVER, act: () => act, tick,
    // largest KKT violation of the last activation solve (0 = exact optimum; Hm includes lambda on the diagonal)
    kkt() { const n = mus.length; let v = 0; for (let i = 0; i < n; i++) { let g = -fv[i]; for (let j = 0; j < n; j++) g += Hm[i * n + j] * act[i === j ? i : j];
      v = Math.max(v, act[i] <= 1e-12 ? Math.max(0, -g) : act[i] >= qpHi[i] - 1e-12 ? Math.max(0, g) : Math.abs(g)); } return v; }, setGesture, control, resetAll, resetObject, setObjectMass, startSequence, ids, INJ: () => INJ, TH, startTrauma, healAll, injure: (id) => injure(INJ.find((x) => x.id === id)), injLog: () => injLog,
    blood: () => blood, startAllen, startCRT, cutVessel, fat: () => fat,
    twin: () => twin, ik: () => ik, startTwin, stopTwin, synthHand, jointId, syncVisuals, slack: () => slack,
    shellSDF: (x, y, z) => { updateShell(); return shell.on ? shellSDF(new THREE.Vector3(x, y, z), [0, 0, 0]) : null; },
    // run the simulation for `secs` of simulated time without rendering, return a summary
    run(secs) { const n = Math.round(secs / model.opt.timestep); const t0 = performance.now(); for (let k = 0; k < n; k++) stepSim(); syncVisuals(); measure(); updateReadout(); refreshMuscleInputs();
      return { wall_ms: Math.round(performance.now() - t0), ...this.report() }; },
    report() {
      const q = data.qpos, deg = (n) => +(q[model.jnt_qposadr[jointId(n)]] / D2R).toFixed(1);
      const err = hand.map((J, h) => Math.abs(q[J.qadr] - goal[h]) / D2R);
      return { t: +data.time.toFixed(3), gesture: st.gesture, mode: st.mode, grip_N: +st.grip.toFixed(1), lift_cm: +(st.objLift * 100).toFixed(1), on_table: st.objOnTable, mass_kg: st.objMass,
               err_mean_deg: +(err.reduce((s, x) => s + x, 0) / err.length).toFixed(1), err_max_deg: +Math.max(...err).toFixed(1),
               worst: hand[err.indexOf(Math.max(...err))].name,
               active: mus.filter((m) => data.act[m.actadr] > 0.05).map((m) => `${m.name}:${Math.round(data.act[m.actadr] * 100)}`),
               angles: { wrist: deg('flexion_r'), mcp2: deg('mcp2_flexion_r'), pip2: deg('pm2_flexion_r'), dip2: deg('md2_flexion_r'), cmc: deg('cmc_flexion'), ip: deg('ip_flexion_r') } };
    },
  };
  document.body.dataset.ready = '1';
  // regression run (tests/regress.py opens ?regress=post headless and receives the result)
  if (params.has('regress')) import('./regress.js?v=9').then((r) => r.run({ report: params.get('regress') === 'post' ? '/__regress' : null }));
}
main().catch((e) => { console.error(e); $('status').textContent = 'Errore: ' + (e.message || e); document.body.dataset.ready = 'error'; });
