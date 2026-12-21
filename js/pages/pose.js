// Pose estimation, step by step: scene, depth, segment, fit, grasp.
// The fit is real point-to-point ICP, running in the browser on simulated data.
import { stage, css, axes, toRobot, reduced } from "../lib/stage.js";
import { OBJECTS, CAMS, observe, pointCloud, truePose, geometry, sample, gripWidth } from "../lib/cell.js";
import { gripper, graspHeight } from "../lib/robot.js";
import { matchAndAlign, iterate } from "../lib/fit.js";
import { ease } from "../lib/motion.js";
import { $, press, onPick } from "../lib/ui.js";

const T = window.THREE;

const STEPS = [
  { name: "scene", title: "The robot needs a pose", text: "Before a robot arm can pick something up, it needs the object's pose: where it is and which way it's facing. That's six numbers, three for position and three for rotation. Here, two depth cameras look down at a box, a tub and a soft bag." },
  { name: "depth", title: "What the cameras actually see", text: "A depth camera measures distance for every pixel, which gives a cloud of 3D points. It's noisy, each camera only sees the sides facing it, and nothing says which points belong to which object. Try turning up the noise." },
  { name: "segment", title: "Pick out one object", text: "A segmentation model finds which pixels belong to which object. Those pixels map straight to points, so each object gets its own small, partial cloud. Pick an object to follow." },
  { name: "fit", title: "Fit the 3D model", text: "We already have a 3D model of each product. Start from a rough guess, match every camera point to the closest spot on the model, then move the model to shrink those gaps. Repeat until it stops moving. This is called ICP, short for iterative closest point." },
  { name: "grasp", title: "Hand it to the robot", text: "The fitted pose becomes the gripper's target. The robot never sees the true position, only this estimate, so a bad fit means a missed grasp." },
];
const SCENE = 0, DEPTH = 1, SEGMENT = 2, FIT = 3, GRASP = 4;

const NOTES = {
  box: "A box looks the same turned halfway around, so the closest matching orientation counts.",
  tub: "A tub looks the same from every side, so only its upright axis is scored.",
  bag: "The bag sags and bulges, so it never matches its model exactly. Its error comes out higher.",
};

const state = { step: SCENE, obj: 1, noise: 1.0 };

/* Scene -------------------------------------------------------------------- */

const st = stage($("story-canvas"), { eye: [0.32, 0.6, 0.78], cams: CAMS });

const solids = OBJECTS.map((o) => {
  const m = new T.Mesh(geometry(o, o.kind === "bag"), new T.MeshStandardMaterial({ color: o.color, roughness: 0.85 }));
  m.matrixAutoUpdate = false;
  st.scene.add(m);
  return m;
});

let points = observe(state.noise);
const cloud = pointCloud(6000);
st.scene.add(cloud);

// The model being fitted: a see-through solid with its edges drawn
const models = OBJECTS.map((o) => sample(o, 1500).map((s) => s.p));
const ghost = new T.Group();
ghost.matrixAutoUpdate = false;
const ghostFill = new T.MeshBasicMaterial({ transparent: true, opacity: 0.22, depthWrite: false });
const ghostEdge = new T.LineBasicMaterial();
st.scene.add(ghost);
function showModel(o) {
  ghost.clear();
  const g = geometry(o);
  ghost.add(new T.Mesh(g, ghostFill), new T.LineSegments(new T.EdgesGeometry(g, 25), ghostEdge));
}

const frame = axes(0.08);
st.scene.add(frame);

const metal = new T.MeshStandardMaterial({ roughness: 0.5, metalness: 0.2 });
const finger = new T.MeshStandardMaterial({ roughness: 0.6 });
const hand = gripper(metal, finger);
st.scene.add(hand);
const HOME = new T.Vector3(0, 0.34, 0.06);

let colours = {};
st.onTheme(() => {
  colours = {
    table: new T.Color(css("--cloud-dim")),
    cloud: new T.Color(css("--cloud")),
    marker: new T.Color(css("--marker")),
    panel: new T.Color(css("--panel")),
    objects: OBJECTS.map((o) => new T.Color(o.color)),
  };
  ghostFill.color.copy(colours.marker);
  ghostEdge.color.copy(colours.marker);
  metal.color.set(css("--metal"));
  finger.color.copy(colours.marker);
  frame.userData.recolor();
  paintCloud();
});

// Before segmentation every point looks the same. After it, each object has its
// own colour and the one we follow stands out.
function paintCloud() {
  const faded = colours.objects.map((c) => c.clone().lerp(colours.panel, 0.7));
  cloud.userData.set(points.map(({ p, owner }) => {
    let c = colours.table;
    if (owner >= 0) c = state.step < SEGMENT ? colours.cloud : owner === state.obj ? colours.objects[owner] : faded[owner];
    return { p, c };
  }));
}

const pointsOf = (i) => points.filter((pt) => pt.owner === i).map((pt) => pt.p);

/* Fitting ------------------------------------------------------------------- */

let estimate = new T.Matrix4();
let fitFor = -1; // which object the estimate belongs to
let converged = false;
let stopFit = () => {};
let status = "";

// A rough first guess: a few centimetres off, turned 15 to 30 degrees
function roughGuess(o) {
  const yaw = ((15 + Math.random() * 15) * (Math.random() < 0.5 ? -1 : 1) * Math.PI) / 180;
  const tilt = ((Math.random() - 0.5) * 8 * Math.PI) / 180;
  const M = truePose(o).multiply(new T.Matrix4().makeRotationFromEuler(new T.Euler(tilt, yaw, tilt / 2)));
  M.elements[12] += (Math.random() - 0.5) * 0.05;
  M.elements[13] += 0.015 + Math.random() * 0.015;
  M.elements[14] += (Math.random() - 0.5) * 0.05;
  return M;
}

// One ICP round. Match the camera points to the model where we think it is,
// then move the model by the inverse of the move that lines them up.
function fitRound() {
  const model = models[state.obj].map((p) => p.clone().applyMatrix4(estimate));
  const { move, gap } = matchAndAlign(pointsOf(state.obj), model);
  estimate.premultiply(move.invert());
  ghost.matrix.copy(estimate);
  return gap;
}

// How far the estimate is from the truth. Symmetric objects count their
// look-alike orientations as correct.
function fitError() {
  const o = OBJECTS[state.obj];
  const truth = truePose(o);
  const position = new T.Vector3().setFromMatrixPosition(estimate).distanceTo(new T.Vector3().setFromMatrixPosition(truth));
  const qe = new T.Quaternion().setFromRotationMatrix(estimate);
  const qt = new T.Quaternion().setFromRotationMatrix(truth);
  let angle;
  if (o.kind === "cyl") {
    const up = (q) => new T.Vector3(0, 1, 0).applyQuaternion(q);
    angle = Math.acos(Math.min(1, Math.abs(up(qe).dot(up(qt)))));
  } else {
    const halfTurns = [[0, 0, 0], [Math.PI, 0, 0], [0, Math.PI, 0], [0, 0, Math.PI]];
    angle = Math.min(...halfTurns.map((e) => {
      const q = qt.clone().multiply(new T.Quaternion().setFromEuler(new T.Euler(...e)));
      return 2 * Math.acos(Math.min(1, Math.abs(qe.dot(q))));
    }));
  }
  return { mm: position * 1000, deg: (angle * 180) / Math.PI };
}

function startFit({ animate }) {
  stopFit();
  estimate = roughGuess(OBJECTS[state.obj]);
  fitFor = state.obj;
  converged = false;
  showModel(OBJECTS[state.obj]);
  ghost.matrix.copy(estimate);
  frame.visible = false;
  status = "starting from a rough guess";
  readout();
  stopFit = iterate(fitRound, {
    delay: animate && !reduced ? 90 : 0,
    onRound: (n, gap) => {
      status = `iteration <b>${n}</b> · average gap <b>${(gap * 1000).toFixed(2)} mm</b>`;
      readout();
    },
    onDone: (n) => {
      converged = true;
      const e = fitError();
      status = `<b>done</b> in ${n} iterations · position error <b>${e.mm.toFixed(1)} mm</b> · angle error <b>${e.deg.toFixed(1)}°</b>`;
      frame.matrix.copy(estimate);
      frame.visible = state.step >= FIT;
      readout();
    },
  });
}

/* Grasping ------------------------------------------------------------------ */

let grasp = null; // { t, plan } while the animation runs

function planGrasp() {
  const o = OBJECTS[state.obj];
  const centre = new T.Vector3().setFromMatrixPosition(estimate);
  const across = new T.Vector3(1, 0, 0).transformDirection(estimate);
  return {
    centre,
    yaw: Math.atan2(-across.z, across.x) + Math.PI / 2, // fingers close across the object's depth
    width: gripWidth(o),
    palmY: graspHeight(centre.y, o.h),
    squeeze: o.kind === "bag" ? 0.012 : 0.003,
  };
}

// t from 0 to 1: reach above, go down, close, lift
function poseHand(t, g) {
  const above = new T.Vector3(g.centre.x, g.palmY + 0.12, g.centre.z);
  const at = new T.Vector3(g.centre.x, g.palmY, g.centre.z);
  const open = g.width + 0.04;
  let lift = 0;
  if (t < 0.35) {
    const k = ease(t / 0.35);
    hand.position.lerpVectors(HOME, above, k);
    hand.rotation.set(0, g.yaw * k, 0);
    hand.userData.open(0.13 + (open - 0.13) * k);
  } else if (t < 0.6) {
    hand.position.lerpVectors(above, at, ease((t - 0.35) / 0.25));
    hand.userData.open(open);
  } else if (t < 0.75) {
    hand.position.copy(at);
    hand.userData.open(open - (0.04 + g.squeeze) * ease((t - 0.6) / 0.15));
  } else {
    lift = 0.08 * ease((t - 0.75) / 0.25);
    hand.position.set(at.x, at.y + lift, at.z);
    hand.userData.open(g.width - g.squeeze);
  }
  const held = solids[state.obj];
  held.matrix.copy(estimate);
  held.matrix.elements[13] += lift;
  frame.matrix.copy(held.matrix);
}

function startGrasp() {
  const plan = planGrasp();
  grasp = { t: reduced ? 1 : 0, plan };
  poseHand(grasp.t, plan);
  const p = toRobot(plan.centre);
  status = `grasp target · x ${p.x.toFixed(3)} y ${p.y.toFixed(3)} z ${p.z.toFixed(3)} m · width ${(plan.width * 1000).toFixed(0)} mm`;
  readout();
}

st.onTick((dt) => {
  if (!grasp || grasp.t >= 1) return;
  grasp.t = Math.min(1, grasp.t + dt / 2.8);
  poseHand(grasp.t, grasp.plan);
});

/* Showing a step ------------------------------------------------------------- */

function readout() {
  const o = OBJECTS[state.obj];
  const lines = {
    [SCENE]: "<b>2</b> depth cameras · <b>3</b> objects · drag to look around",
    [DEPTH]: `<b>${points.length}</b> points · noise <b>${state.noise.toFixed(1)} mm</b>`,
    [SEGMENT]: `<b>${o.name.toLowerCase()}</b> · <b>${pointsOf(state.obj).length}</b> points, seen from one side`,
    [FIT]: status,
    [GRASP]: status,
  };
  $("readout").innerHTML = lines[state.step];
}

function show() {
  const s = state.step;
  const o = OBJECTS[state.obj];
  STEPS.forEach((_, i) => {
    const tab = $("tab-" + i);
    tab.setAttribute("aria-selected", String(i === s));
    tab.tabIndex = i === s ? 0 : -1;
  });
  $("step-count").textContent = `step ${s + 1} of ${STEPS.length}`;
  $("step-title").textContent = STEPS[s].title;
  $("step-text").textContent = STEPS[s].text;
  $("note").textContent = NOTES[o.id];
  $("note").hidden = s < FIT;
  $("objects").hidden = s < SEGMENT;
  $("noise-row").hidden = s < DEPTH || s > FIT;
  $("again").hidden = s !== FIT;
  $("replay").hidden = s !== GRASP;
  $("prev").disabled = s === SCENE;
  $("next").disabled = s === GRASP;
  press($("objects"), "i", state.obj);

  stopFit();
  grasp = null;
  solids.forEach((m, i) => {
    m.visible = s === SCENE || s === GRASP;
    m.matrix.copy(truePose(OBJECTS[i]));
  });
  cloud.visible = s >= DEPTH && s <= FIT;
  ghost.visible = s === FIT;
  frame.visible = false;
  hand.visible = s === SCENE || s === GRASP;
  hand.position.copy(HOME);
  hand.rotation.set(0, 0, 0);
  hand.userData.open(0.13);
  paintCloud();

  if (s === FIT) startFit({ animate: true });
  if (s === GRASP) {
    if (fitFor !== state.obj || !converged) startFit({ animate: false });
    frame.visible = true;
    startGrasp();
  }
  readout();
}

function go(step) {
  state.step = Math.max(SCENE, Math.min(GRASP, step));
  show();
}

/* Controls ------------------------------------------------------------------ */

$("tabs").innerHTML = STEPS.map((s, i) => `<button type="button" role="tab" id="tab-${i}" data-step="${i}" aria-controls="step-panel">${s.name}</button>`).join("");
onPick($("tabs"), "step", (s) => go(+s));

$("objects").innerHTML = OBJECTS.map((o, i) => `<button type="button" class="chip" data-i="${i}" aria-pressed="false"><span class="sw" style="background:${o.color}"></span>${o.name}</button>`).join("");
onPick($("objects"), "i", (i) => {
  state.obj = +i;
  show();
});

$("prev").addEventListener("click", () => go(state.step - 1));
$("next").addEventListener("click", () => go(state.step + 1));
$("again").addEventListener("click", () => startFit({ animate: true }));
$("replay").addEventListener("click", startGrasp);

$("noise").addEventListener("input", (e) => {
  state.noise = +e.target.value;
  $("noise-val").textContent = state.noise.toFixed(1) + " mm";
  points = observe(state.noise);
  fitFor = -1;
  paintCloud();
  if (state.step === FIT) startFit({ animate: true });
  else readout();
});

document.addEventListener("keydown", (e) => {
  if (/^(INPUT|TEXTAREA|SELECT)$/.test(e.target.tagName) || e.metaKey || e.ctrlKey) return;
  if (e.key === "ArrowRight") go(state.step + 1);
  if (e.key === "ArrowLeft") go(state.step - 1);
});

show();
