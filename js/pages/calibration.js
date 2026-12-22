// Camera-to-robot calibration with no markers.
// The robot knows exactly where its gripper is, from its joint angles and its
// own 3D model. The camera sees the gripper as points. Line the two up over a
// few arm poses and you know where the camera is.
import { stage, css, cameraGlyph, lookingAt, reduced } from "../lib/stage.js";
import { gauss, tablePoints, pointCloud } from "../lib/cell.js";
import { arm, HAND } from "../lib/robot.js";
import { trim, align, meanGap, iterate } from "../lib/fit.js";
import { ease } from "../lib/motion.js";
import { $ } from "../lib/ui.js";

const T = window.THREE;

const NOISE = 0.002; // depth noise, metres
const OPEN = 0.12; // the fingers stay this far apart during calibration
const GOOD_START = 3; // poses to collect before the first solve is worth it

// A real robot's idea of where its hand is is never perfect: joint readings and
// link lengths are off by a little, so at each pose the hand is really a
// millimetre or two away from where the robot says. One pose bakes that error
// into the answer. More poses average it out.
const HAND_ERROR = { mm: 1.5, deg: 0.3 };
const POSES = [
  { p: [0.12, 0.2, 0.02], yaw: 0.3 },
  { p: [-0.16, 0.26, 0.1], yaw: -0.7 },
  { p: [0.22, 0.16, -0.08], yaw: 1.2 },
  { p: [-0.04, 0.32, -0.12], yaw: 0.9 },
  { p: [0.02, 0.17, 0.16], yaw: -1.1 },
  { p: [0.24, 0.28, 0.12], yaw: 0.15 },
];

// Where the camera really is. The page never uses this to solve, only to
// simulate what the camera sees and to score the answer.
const TRUTH = lookingAt(new T.Vector3(0.42, 0.52, 0.42), new T.Vector3(0, 0.08, 0));
const TO_CAMERA = TRUTH.clone().invert();
const CAMERA_AT = new T.Vector3().setFromMatrixPosition(TRUTH);

// A first guess like one from a tape measure or a CAD drawing: about 3 cm
// and 2 to 3 degrees away from the truth
function firstGuess() {
  const axis = new T.Vector3(gauss(), gauss(), gauss()).normalize();
  const M = TRUTH.clone().multiply(new T.Matrix4().makeRotationAxis(axis, ((2 + Math.random()) * Math.PI) / 180));
  const offset = new T.Vector3(gauss(), gauss(), gauss()).normalize().multiplyScalar(0.025 + Math.random() * 0.01);
  M.elements[12] += offset.x;
  M.elements[13] += offset.y;
  M.elements[14] += offset.z;
  return M;
}

/* Scene -------------------------------------------------------------------- */

// Framed so both the robot and the camera being calibrated are in view
const st = stage($("story-canvas"), { eye: [-0.75, 0.95, 1.3], target: [0.18, 0.22, 0.14] });
const metal = new T.MeshStandardMaterial({ roughness: 0.5, metalness: 0.2 });
const robot = arm(st.scene, new T.Vector3(0, 0, -0.42), metal, metal);

const guessMat = new T.LineBasicMaterial();
const guessGlyph = cameraGlyph(guessMat, 2.5);
const truthMat = new T.LineBasicMaterial({ transparent: true, opacity: 0.4 });
const truthGlyph = cameraGlyph(truthMat, 2.5);
truthGlyph.matrix.copy(TRUTH);
st.scene.add(guessGlyph, truthGlyph);

const cloud = pointCloud(6000);
st.scene.add(cloud);

// The robot's own 3D model of its hand: a few boxes, in the hand's frame
const FINGER_X = OPEN / 2 + HAND.finger[0] / 2;
const HAND_PARTS = [
  { at: [0, 0, 0], size: HAND.palm },
  { at: [-FINGER_X, HAND.fingerY, 0], size: HAND.finger },
  { at: [FINGER_X, HAND.fingerY, 0], size: HAND.finger },
  { at: [0, 0.05, 0], size: [0.05, 0.08, 0.05] }, // wrist
  HAND.connector, // on one side, so the hand doesn't look the same turned around
];

// Random points on the hand's surface, with normals. Used only to simulate
// what the camera sees.
function sampleHand(n) {
  const area = HAND_PARTS.map(({ size: [a, b, c] }) => 2 * (a * b + b * c + a * c));
  const total = area.reduce((s, a) => s + a, 0);
  const out = [];
  for (let i = 0; i < n; i++) {
    let u = Math.random() * total;
    let k = 0;
    while (u > area[k]) {
      u -= area[k];
      k++;
    }
    const { at, size } = HAND_PARTS[k];
    const axis = Math.floor(Math.random() * 3);
    const side = Math.random() < 0.5 ? -1 : 1;
    const p = size.map((s) => (Math.random() - 0.5) * s);
    p[axis] = (side * size[axis]) / 2;
    const normal = [0, 0, 0];
    normal[axis] = side;
    out.push({ p: new T.Vector3(p[0] + at[0], p[1] + at[1], p[2] + at[2]), n: new T.Vector3(...normal) });
  }
  return out;
}
const HAND_SAMPLES = sampleHand(1600);

// The exact closest point on the hand's surface to p (both in the hand's frame).
// For each box: clamp p into the box, and if p was inside, push it out through
// the nearest face. Then keep the closest of all the boxes.
function closestOnHand(p) {
  let best = null;
  let bestD = Infinity;
  for (const { at, size } of HAND_PARTS) {
    const local = [p.x - at[0], p.y - at[1], p.z - at[2]];
    const half = size.map((s) => s / 2);
    const q = local.map((v, i) => Math.min(half[i], Math.max(-half[i], v)));
    const inside = local.every((v, i) => Math.abs(v) < half[i]);
    if (inside) {
      const gaps = local.map((v, i) => half[i] - Math.abs(v));
      const i = gaps.indexOf(Math.min(...gaps));
      q[i] = Math.sign(local[i] || 1) * half[i];
    }
    const point = new T.Vector3(q[0] + at[0], q[1] + at[1], q[2] + at[2]);
    const d = point.distanceTo(p);
    if (d < bestD) { bestD = d; best = point; }
  }
  return best;
}

// A small random move of the hand, the size of HAND_ERROR
function handError() {
  const axis = new T.Vector3(gauss(), gauss(), gauss()).normalize();
  const M = new T.Matrix4().makeRotationAxis(axis, (gauss() * HAND_ERROR.deg * Math.PI) / 180);
  return M.setPosition(gauss() * HAND_ERROR.mm / 1000, gauss() * HAND_ERROR.mm / 1000, gauss() * HAND_ERROR.mm / 1000);
}

// Arm pose k. `said` is where the robot says its hand is. `seen` is what the
// camera sees of the real hand (slightly elsewhere), kept in the camera's own frame.
function capture(k) {
  const { p, yaw } = POSES[k];
  robot.set(new T.Vector3(...p), yaw, OPEN);
  robot.root.updateMatrixWorld(true);
  const said = robot.hand.matrixWorld.clone();
  const real = said.clone().multiply(handError());
  const R = new T.Matrix3().setFromMatrix4(real);
  const seen = [];
  HAND_SAMPLES.forEach((s) => {
    const p = s.p.clone().applyMatrix4(real);
    const toCam = CAMERA_AT.clone().sub(p).normalize();
    if (s.n.clone().applyMatrix3(R).dot(toCam) < 0.15) return;
    seen.push(p.addScaledVector(toCam, gauss() * NOISE).applyMatrix4(TO_CAMERA));
  });
  return { said, toHand: said.clone().invert(), seen };
}

// The table as the camera sees it, also in the camera's frame
const tableSeen = tablePoints(0.02, 0).map((w) => {
  const toCam = CAMERA_AT.clone().sub(w).normalize();
  return w.addScaledVector(toCam, gauss() * NOISE).applyMatrix4(TO_CAMERA);
});

/* State -------------------------------------------------------------------- */

let start = firstGuess(); // the wrong guess every solve starts from
let guess = start.clone(); // where we think the camera is right now
let captures = [];
let results = []; // { poses, mm, deg } for each solve
let solvedWith = 0; // how many poses the latest solve used
let status = "";
let stopSolve = () => {};
let moving = null; // { t, from, to, k } while the arm moves

let colours = {};
st.onTheme(() => {
  colours = { table: new T.Color(css("--cloud-dim")), hand: new T.Color(css("--marker")) };
  metal.color.set(css("--metal"));
  guessMat.color.copy(colours.hand);
  truthMat.color.set(css("--muted"));
  draw();
});

// Everything the camera sees is drawn through the current guess, so a wrong
// guess shows up as a tilted table and a hand cloud that misses the hand.
function draw() {
  if (!colours.table) return;
  guessGlyph.matrix.copy(guess);
  const latest = captures[captures.length - 1];
  const list = tableSeen.map((v) => ({ p: v.clone().applyMatrix4(guess), c: colours.table }));
  if (latest && !moving) latest.seen.forEach((v) => list.push({ p: v.clone().applyMatrix4(guess), c: colours.hand }));
  cloud.userData.set(list);
}

// How wrong the guess is where it matters: take points across the work area
// as the camera sees them, and see how far the guess puts each one from where
// it really is. Returns the average in mm, and the guess's angle error.
const WORK_AREA = [];
for (let x = -0.4; x <= 0.4; x += 0.1) {
  for (let z = -0.25; z <= 0.25; z += 0.1) {
    for (const y of [0, 0.15, 0.3]) WORK_AREA.push(new T.Vector3(x, y, z).applyMatrix4(TO_CAMERA));
  }
}
function cameraError() {
  const mm = (WORK_AREA.reduce((s, p) => s + p.clone().applyMatrix4(guess).distanceTo(p.clone().applyMatrix4(TRUTH)), 0) / WORK_AREA.length) * 1000;
  const qa = new T.Quaternion().setFromRotationMatrix(guess);
  const qb = new T.Quaternion().setFromRotationMatrix(TRUTH);
  return { mm, deg: (2 * Math.acos(Math.min(1, Math.abs(qa.dot(qb)))) * 180) / Math.PI };
}

// Which step comes next: collect more poses, or solve
function nextStep() {
  const n = captures.length;
  if (n < GOOD_START) return "collect";
  if (solvedWith !== n) return "solve";
  return n < POSES.length ? "collect" : "done";
}

const HINTS = {
  collect: (n) => (n < GOOD_START ? `Collect at least ${GOOD_START} poses, so the camera sees the gripper from different sides.` : "Collect more poses, then solve again to see the answer improve."),
  solve: () => "Now solve: line up every view of the gripper with the robot's model of it, all at once.",
  done: () => "All poses used. Compare the results below, or start over with a new wrong guess.",
};

function readout() {
  const n = captures.length;
  const e = cameraError();
  const next = nextStep();
  const busy = !!moving;
  $("readout").innerHTML = (status ? status + " · " : "") + `points land <b>${e.mm.toFixed(1)} mm</b> off on average`;
  $("count").textContent = `${n} of ${POSES.length} poses`;
  $("pips").innerHTML = POSES.map((_, i) => `<span class="pip${i < n ? " on" : ""}"></span>`).join("");
  $("step-collect").classList.toggle("current", next === "collect");
  $("step-solve").classList.toggle("current", next === "solve");
  $("more").classList.toggle("primary", next === "collect");
  $("solve").classList.toggle("primary", next === "solve");
  $("more").disabled = busy || n >= POSES.length;
  $("solve").disabled = busy || solvedWith === n;
  $("solve").textContent = `Solve from ${n} pose${n > 1 ? "s" : ""}`;
  $("next-hint").textContent = HINTS[next](n);
  $("results").innerHTML = results.length
    ? results.map((r) => `<li><span class="mono">${r.poses} pose${r.poses > 1 ? "s" : ""}</span><span>points land <b>${r.mm.toFixed(1)} mm</b> off</span></li>`).join("")
    : '<li class="empty">No solves yet.</li>';
}

/* Collecting poses --------------------------------------------------------- */

function collectNext() {
  const k = captures.length;
  if (k >= POSES.length) return;
  stopSolve();
  moving = { t: reduced ? 1 : 0, from: POSES[k - 1], to: POSES[k], k };
  status = `moving to pose ${k + 1}`;
  draw();
  readout();
}

st.onTick((dt) => {
  if (!moving) return;
  moving.t = Math.min(1, moving.t + dt / 1.1);
  const e = ease(moving.t);
  const p = new T.Vector3(...moving.from.p).lerp(new T.Vector3(...moving.to.p), e);
  robot.set(p, moving.from.yaw + (moving.to.yaw - moving.from.yaw) * e, OPEN);
  if (moving.t < 1) return;
  const k = moving.k;
  moving = null;
  captures.push(capture(k));
  status = `pose ${k + 1} collected`;
  draw();
  readout();
});

/* Solving ------------------------------------------------------------------ */

// One round: put every seen point in the world through the guess, match it to
// the closest spot on the hand model at that pose, then move the guess to close
// the gaps, using every pose at once.
function solveRound() {
  const pairs = captures.flatMap((c) => c.seen.map((v) => {
    const p = v.clone().applyMatrix4(guess);
    const q = closestOnHand(p.clone().applyMatrix4(c.toHand)).applyMatrix4(c.said);
    return { p, q, d: p.distanceTo(q) };
  }));
  // Every seen point comes from the hand, so keep them all (within 6 cm)
  const matches = trim(pairs, { maxDist: 0.06, spread: Infinity });
  if (matches.length < 3) return Infinity;
  guess.premultiply(align(matches.map((m) => m.p), matches.map((m) => m.q)));
  draw();
  return meanGap(matches);
}

// Every solve starts from the same wrong guess, so results from different
// numbers of poses can be compared fairly
function solve() {
  stopSolve();
  guess = start.clone();
  stopSolve = iterate(solveRound, {
    rounds: 200,
    delay: reduced ? 0 : 15,
    onRound: (n, gap) => {
      status = `iteration <b>${n}</b> · average gap <b>${(gap * 1000).toFixed(2)} mm</b>`;
      readout();
    },
    onDone: () => {
      const e = cameraError();
      solvedWith = captures.length;
      results.push({ poses: solvedWith, ...e });
      status = `<b>solved</b> from ${solvedWith} pose${solvedWith > 1 ? "s" : ""}`;
      truthGlyph.visible = true;
      readout();
    },
  });
}

function reset() {
  stopSolve();
  moving = null;
  start = firstGuess();
  guess = start.clone();
  truthGlyph.visible = false;
  results = [];
  solvedWith = 0;
  captures = [capture(0)];
  status = "pose 1 collected";
  draw();
  readout();
}

$("more").addEventListener("click", collectNext);
$("solve").addEventListener("click", solve);
$("reset").addEventListener("click", reset);
reset();
