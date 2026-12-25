// A MediaPipe landmarker off the main thread (same pattern as an earlier webcam test bench): the page keeps simulating and
// drawing while a frame is analysed. One worker per task: the hand, and the body for the elbow. On that bench's machine
// (integrated GPU) landmarker workers on CPU were faster overall than on GPU, because the GPU is busy drawing.
//
// in:  {type: "init", task: "hand" | "pose", model, delegate}   {type: "frame", bitmap, ts}   (one frame in flight)
// out: {type: "ready", delegate}   {type: "result", ts, ms, hand | pose}   {type: "error", msg}
//      hand: null | {image, world, side, score}: 21 points; image normalised to the frame (x right, y down), world in
//            metres around the hand centre; side is MediaPipe's "Left"/"Right" label
//      pose: null | {image, world}: 33 points [x, y, z, visibility]; world in metres around the hips

const BASE = "https://cdn.jsdelivr.net/npm/@mediapipe/tasks-vision@0.10.14";
let lib = null, files = null, landmarker = null, task = "hand";

async function tasks() {
  if (!lib) {
    // jsDelivr serves the .cjs bundle as application/node, which importScripts refuses: load it through a blob
    const code = await (await fetch(`${BASE}/vision_bundle.cjs`)).text();
    self.module = { exports: {} };
    self.exports = self.module.exports;
    importScripts(URL.createObjectURL(new Blob([code], { type: "text/javascript" })));
    lib = self.module.exports;
    files = await lib.FilesetResolver.forVisionTasks(`${BASE}/wasm`);
  }
  return lib;
}

const OPTIONS = {
  hand: { numHands: 1, minHandDetectionConfidence: 0.5, minHandPresenceConfidence: 0.5, minTrackingConfidence: 0.5 },
  pose: { numPoses: 1, minPoseDetectionConfidence: 0.5, minTrackingConfidence: 0.5 },
};

async function init(m) {
  const { HandLandmarker, PoseLandmarker } = await tasks();
  landmarker?.close();
  landmarker = null;
  task = m.task ?? "hand";
  const Task = task === "pose" ? PoseLandmarker : HandLandmarker;
  const make = (d) => Task.createFromOptions(files, {
    baseOptions: { modelAssetPath: m.model, delegate: d }, runningMode: "VIDEO", ...OPTIONS[task] });
  let used = m.delegate;
  try { landmarker = await make(m.delegate); } catch { used = "CPU"; landmarker = await make("CPU"); }
  postMessage({ type: "ready", delegate: used });
}

function frame({ bitmap, ts }) {
  if (!landmarker) { bitmap.close(); postMessage({ type: "result", ts, ms: 0, hand: null, pose: null }); return; }
  const t0 = performance.now();
  const r = landmarker.detectForVideo(bitmap, ts);     // timestamps must increase, or the graph breaks
  bitmap.close();
  const ms = performance.now() - t0;
  if (task === "pose") {
    const pose = r.landmarks?.length ? {
      image: r.landmarks[0].map((p) => [p.x, p.y, p.z, p.visibility ?? 0]),
      world: r.worldLandmarks[0].map((p) => [p.x, p.y, p.z, p.visibility ?? 0]) } : null;
    postMessage({ type: "result", ts, ms, pose });
    return;
  }
  const hand = r.landmarks?.length ? {
    image: r.landmarks[0].map((p) => [p.x, p.y, p.z]),
    world: r.worldLandmarks[0].map((p) => [p.x, p.y, p.z]),
    side: r.handedness?.[0]?.[0]?.categoryName ?? "", score: r.handedness?.[0]?.[0]?.score ?? 0 } : null;
  postMessage({ type: "result", ts, ms, hand });
}

onmessage = async (e) => {
  try {
    if (e.data.type === "init") await init(e.data);
    else if (e.data.type === "frame") frame(e.data);
  } catch (err) {
    e.data.bitmap?.close();
    postMessage({ type: "error", msg: String(err?.message ?? err) });
  }
};
