// Camera-to-robot calibration with no markers.
// The robot knows exactly where its gripper is, from its joint angles and its
// own 3D model. The camera sees the gripper as points. Line the two up over a
// few arm poses and you know where the camera is.
import { stage, css, cameraGlyph, lookingAt, reduced } from "../lib/stage.js";
import { gauss, tablePoints, pointCloud } from "../lib/cell.js";
import { arm, HAND } from "../lib/robot.js";
import { match, align, meanGap, iterate } from "../lib/fit.js";
import { ease } from "../lib/motion.js";
import { $ } from "../lib/ui.js";

const T = window.THREE;

const NOISE = 0.002; // depth noise, metres
const OPEN = 0.12; // the fingers stay this far apart during calibration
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

// A first guess a few centimetres and degrees away from the truth
function firstGuess() {
  const axis = new T.Vector3(Math.random() - 0.5, Math.random() - 0.5, Math.random() - 0.5).normalize();
  const M = TRUTH.clone().multiply(new T.Matrix4().makeRotationAxis(axis, ((3 + Math.random() * 2) * Math.PI) / 180));
  M.elements[12] += 0.03 + Math.random() * 0.02;
  M.elements[13] -= 0.02 + Math.random() * 0.02;
  M.elements[14] += 0.02 + Math.random() * 0.02;
  return M;
}

/* Scene -------------------------------------------------------------------- */

const st = stage($("story-canvas"), { eye: [0.75, 0.55, 0.55] });
const metal = new T.MeshStandardMaterial({ roughness: 0.5, metalness: 0.2 });
const robot = arm(st.scene, new T.Vector3(0, 0, -0.42), metal, metal);

const guessMat = new T.LineBasicMaterial();
const guessGlyph = cameraGlyph(guessMat);
const truthMat = new T.LineBasicMaterial({ transparent: true, opacity: 0.4 });
const truthGlyph = cameraGlyph(truthMat);
truthGlyph.matrix.copy(TRUTH);
st.scene.add(guessGlyph, truthGlyph);

const cloud = pointCloud(6000);
st.scene.add(cloud);

// Points on the gripper in its own frame (palm, two fingers, wrist), with normals.
// This is the robot's own 3D model of its hand.
function handModel(n) {
  const fingerX = OPEN / 2 + HAND.finger[0] / 2;
  const parts = [
    { at: [0, 0, 0], size: HAND.palm },
    { at: [-fingerX, HAND.fingerY, 0], size: HAND.finger },
    { at: [fingerX, HAND.fingerY, 0], size: HAND.finger },
    { at: [0, 0.05, 0], size: [0.05, 0.08, 0.05] },
  ];
  const area = parts.map(({ size: [a, b, c] }) => 2 * (a * b + b * c + a * c));
  const total = area.reduce((s, a) => s + a, 0);
  const out = [];
  for (let i = 0; i < n; i++) {
    let u = Math.random() * total;
    let k = 0;
    while (u > area[k]) {
      u -= area[k];
      k++;
    }
    const { at, size } = parts[k];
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
const HAND_MODEL = handModel(1600);

// Arm pose k: the hand model placed where the robot says it is, and the noisy
// points the camera sees of it, kept in the camera's own frame
function capture(k) {
  const { p, yaw } = POSES[k];
  robot.set(new T.Vector3(...p), yaw, OPEN);
  robot.root.updateMatrixWorld(true);
  const M = robot.hand.matrixWorld.clone();
  const R = new T.Matrix3().setFromMatrix4(M);
  const model = HAND_MODEL.map((s) => s.p.clone().applyMatrix4(M));
  const seen = [];
  HAND_MODEL.forEach((s, i) => {
    const toCam = CAMERA_AT.clone().sub(model[i]).normalize();
    if (s.n.clone().applyMatrix3(R).dot(toCam) < 0.15) return;
    seen.push(model[i].clone().addScaledVector(toCam, gauss() * NOISE).applyMatrix4(TO_CAMERA));
  });
  return { model, seen };
}

// The table as the camera sees it, also in the camera's frame
const tableSeen = tablePoints(0.02, 0).map((w) => {
  const toCam = CAMERA_AT.clone().sub(w).normalize();
  return w.addScaledVector(toCam, gauss() * NOISE).applyMatrix4(TO_CAMERA);
});

/* State -------------------------------------------------------------------- */

let guess = firstGuess(); // where we think the camera is
let captures = [];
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

function cameraError() {
  const position = new T.Vector3().setFromMatrixPosition(guess).distanceTo(CAMERA_AT);
  const qa = new T.Quaternion().setFromRotationMatrix(guess);
  const qb = new T.Quaternion().setFromRotationMatrix(TRUTH);
  return { mm: position * 1000, deg: (2 * Math.acos(Math.min(1, Math.abs(qa.dot(qb)))) * 180) / Math.PI };
}

function readout() {
  const e = cameraError();
  $("readout").innerHTML = (status ? status + " · " : "") + `camera off by <b>${e.mm.toFixed(1)} mm</b> and <b>${e.deg.toFixed(2)}°</b>`;
  $("count").textContent = `${captures.length} of ${POSES.length} arm poses`;
  $("pips").innerHTML = POSES.map((_, i) => `<span class="pip${i < captures.length ? " on" : ""}"></span>`).join("");
  $("more").disabled = captures.length >= POSES.length || !!moving;
  $("solve").disabled = !captures.length || !!moving;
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
// the hand model of the same pose, then move the guess to close the gaps.
function solveRound() {
  const matches = captures.flatMap((c) => match(c.seen.map((v) => v.clone().applyMatrix4(guess)), c.model, { maxDist: 0.04 }));
  if (matches.length < 3) return Infinity;
  guess.premultiply(align(matches.map((m) => m.p), matches.map((m) => m.q)));
  draw();
  return meanGap(matches);
}

function solve() {
  stopSolve();
  stopSolve = iterate(solveRound, {
    rounds: 30,
    delay: reduced ? 0 : 80,
    onRound: (n, gap) => {
      status = `iteration <b>${n}</b> · average gap <b>${(gap * 1000).toFixed(2)} mm</b>`;
      readout();
    },
    onDone: () => {
      status = `<b>solved</b> from ${captures.length} pose${captures.length > 1 ? "s" : ""}`;
      truthGlyph.visible = true;
      readout();
    },
  });
}

function reset() {
  stopSolve();
  moving = null;
  guess = firstGuess();
  truthGlyph.visible = false;
  captures = [capture(0)];
  status = "pose 1 collected";
  draw();
  readout();
}

$("more").addEventListener("click", collectNext);
$("solve").addEventListener("click", solve);
$("reset").addEventListener("click", reset);
reset();
