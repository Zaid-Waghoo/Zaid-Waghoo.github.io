// Object state estimation. The arm hides objects from the cameras and carries
// one away. Compare a tracker that only trusts the cameras with one that also
// uses what the robot knows: where its arm is, and what its gripper is holding.
import { stage, css, reduced } from "../lib/stage.js";
import { OBJECTS, pose, sample, gauss, geometry, tablePoints, footprint, bestCamera, pointCloud } from "../lib/cell.js";
import { arm, blocked, graspHeight } from "../lib/robot.js";
import { keyframes } from "../lib/motion.js";
import { $, esc, press, onPick, tags } from "../lib/ui.js";

const T = window.THREE;

// Cameras sit high, almost straight over the table, so the arm gets in their way
const CAMS = [new T.Vector3(-0.22, 0.78, 0.16), new T.Vector3(0.22, 0.78, 0.16)];
const NOISE = 0.0012;
const LENGTH = 14; // seconds
const TUB = 1;
const TUB_OBJ = OBJECTS[TUB];
const PICK_AT = [TUB_OBJ.x, TUB_OBJ.z];
const PUT_AT = [-0.06, 0.15];
const GRIP_Y = graspHeight(TUB_OBJ.h / 2, TUB_OBJ.h);
// Share of an object's camera-facing surface that must be visible. Below SEEN
// it counts as not seen; a dropped track only comes back above FOUND, so a
// reading that wobbles around SEEN doesn't flicker between lost and found.
const SEEN = 0.5;
const FOUND = 0.6;
const DROP_AFTER = 0.35; // seconds unseen before the camera-only tracker drops a track

/* The script: where the arm's palm goes, how open the fingers are, its turn */

const REST = [0, 0.3, -0.2];
const ACROSS = Math.PI / 2;
const armAt = keyframes([
  { t: 0, p: REST, w: 0.12, yaw: 0 },
  { t: 1.5, p: REST, w: 0.12, yaw: 0 },
  { t: 3.0, p: [-0.2, 0.1, 0.06], w: 0.12, yaw: 0.35 },
  { t: 5.0, p: [-0.19, 0.1, 0.05], w: 0.12, yaw: 0.35 },
  { t: 6.4, p: [PICK_AT[0], 0.22, PICK_AT[1]], w: 0.16, yaw: ACROSS },
  { t: 7.2, p: [PICK_AT[0], GRIP_Y, PICK_AT[1]], w: 0.16, yaw: ACROSS },
  { t: 7.6, p: [PICK_AT[0], GRIP_Y, PICK_AT[1]], w: 0.118, yaw: ACROSS },
  { t: 8.4, p: [PICK_AT[0], 0.23, PICK_AT[1]], w: 0.118, yaw: ACROSS },
  { t: 10.0, p: [PUT_AT[0], 0.23, PUT_AT[1]], w: 0.118, yaw: ACROSS },
  { t: 10.8, p: [PUT_AT[0], GRIP_Y, PUT_AT[1]], w: 0.118, yaw: ACROSS },
  { t: 11.1, p: [PUT_AT[0], GRIP_Y, PUT_AT[1]], w: 0.16, yaw: ACROSS },
  { t: 12.4, p: REST, w: 0.12, yaw: 0 },
  { t: LENGTH, p: REST, w: 0.12, yaw: 0 },
]);
const GRAB = 7.55; // the gripper closes on the tub
const RELEASE = 10.95; // and lets go

const CHAPTERS = [
  { t: 2.6, label: "arm passes over the box" },
  { t: 7.0, label: "arm picks up the tub" },
  { t: 10.6, label: "tub is put down" },
];

function happening(t) {
  if (t < 1.5) return "arm resting";
  if (t < 6.2) return "arm over the box";
  if (t < GRAB) return "reaching for the tub";
  if (t < RELEASE) return "carrying the tub";
  if (t < 12.4) return "letting go";
  return "arm resting";
}

const isHeld = (i, t) => i === TUB && t >= GRAB && t < RELEASE;

// Where each object really is at time t. The tub rides with the gripper while held.
function truePoses(t, palm) {
  return OBJECTS.map((o, i) => {
    if (i !== TUB || t < GRAB) return pose(o.x, o.h / 2, o.z, (o.yaw * Math.PI) / 180);
    if (t < RELEASE) return pose(palm[0], palm[1] - GRIP_Y + o.h / 2, palm[2]);
    return pose(PUT_AT[0], o.h / 2, PUT_AT[1]);
  });
}

/* Scene -------------------------------------------------------------------- */

const st = stage($("story-canvas"), { eye: [0.55, 0.62, 0.75], cams: CAMS });
const metal = new T.MeshStandardMaterial({ roughness: 0.5, metalness: 0.2 });
const finger = new T.MeshStandardMaterial({ roughness: 0.6 });
const robot = arm(st.scene, new T.Vector3(0, 0, -0.42), metal, finger);
const drawTags = tags(st.box, st.camera);

// Surface points for each object, each with a fixed bit of depth noise
const surfaces = OBJECTS.map((o) => sample(o, 700, o.kind === "bag").map((s) => ({ ...s, noise: gauss() * NOISE })));
const table = tablePoints(0.018, NOISE);
const cloud = pointCloud(surfaces.flat().length + table.length);
st.scene.add(cloud);

// Outlines show where the tracker believes each object is
const outlines = OBJECTS.map((o) => {
  const line = new T.LineSegments(new T.EdgesGeometry(geometry(o), 25), new T.LineBasicMaterial({ transparent: true }));
  line.matrixAutoUpdate = false;
  st.scene.add(line);
  return line;
});

// Put the arm where the script says at time t, and return the objects' true poses
function setScene(t) {
  const a = armAt(t);
  robot.set(new T.Vector3(...a.p), a.yaw, a.w);
  return truePoses(t, a.p);
}

// What the cameras see right now. For each object: the share of its
// camera-facing surface that isn't hidden by the arm, and the visible points.
function look(poses, withTable) {
  const caps = robot.capsules();
  const points = [];
  const share = poses.map((M, i) => {
    const R = new T.Matrix3().setFromMatrix4(M);
    let facing = 0;
    let visible = 0;
    for (const s of surfaces[i]) {
      const p = s.p.clone().applyMatrix4(M);
      const cam = bestCamera(p, s.n.clone().applyMatrix3(R).normalize(), CAMS);
      if (!cam) continue;
      facing++;
      if (blocked(p, cam, caps)) continue;
      visible++;
      points.push({ p: p.addScaledVector(cam.clone().sub(p).normalize(), s.noise), owner: i });
    }
    return facing ? visible / facing : 0;
  });
  if (withTable) {
    const centres = poses.map((M) => new T.Vector3().setFromMatrixPosition(M));
    for (const p of table) {
      const under = centres.some((c, i) => c.y < 0.08 && Math.hypot(p.x - c.x, p.z - c.z) < footprint(OBJECTS[i]) + 0.008);
      if (!under && !blocked(p, CAMS[p.x < 0 ? 0 : 1], caps)) points.push({ p, owner: -1 });
    }
  }
  return { share, points };
}

/* The two trackers, run over the whole clip once at 20 steps a second ------ */

const STEP = 0.05;

// Cameras only: an object is either seen, or after a short while, gone.
// When it shows up again it gets a new ID. Like many camera-only pipelines, it
// only accepts objects resting on the table, so a lifted object drops out too.
function cameraOnlyTracker() {
  let nextId = OBJECTS.length + 1;
  const tracks = OBJECTS.map((o, i) => ({ id: i + 1, alive: true, unseenFor: 0, last: null }));
  return (i, share, M) => {
    const tr = tracks[i];
    if (!tr.alive && share > FOUND) {
      tr.id = nextId++;
      tr.alive = true;
    }
    if (tr.alive && share >= SEEN) {
      tr.unseenFor = 0;
      tr.last = M;
    } else if (tr.alive) {
      tr.unseenFor += STEP;
      if (tr.unseenFor > DROP_AFTER) tr.alive = false;
    }
    const isNew = tr.id > OBJECTS.length;
    return { id: tr.id, status: tr.alive ? (isNew ? "new object" : "seen") : "lost", M: tr.last || M };
  };
}

// State estimation: cameras plus the robot's own state. If the gripper holds
// the object, its pose follows the gripper. If the arm is just in the way, the
// object keeps its last pose. The ID never changes.
function fusedTracker() {
  const last = OBJECTS.map(() => null);
  return (i, share, M, held) => {
    const seen = share >= SEEN;
    let status = "hidden by arm";
    if (held) status = "held by gripper";
    else if (seen) status = "seen";
    if (held || seen || !last[i]) last[i] = M;
    return { id: i + 1, status, M: last[i] };
  };
}

const history = { cameras: [], fused: [] };
{
  const cameraOnly = cameraOnlyTracker();
  const fused = fusedTracker();
  for (let t = 0; t <= LENGTH + 1e-6; t += STEP) {
    const poses = setScene(t);
    const { share } = look(poses, false);
    const onTable = poses.map((M, i) => M.elements[13] < OBJECTS[i].h / 2 + 0.02);
    history.cameras.push(poses.map((M, i) => ({ ...cameraOnly(i, onTable[i] ? share[i] : 0, M.clone()), share: share[i] })));
    history.fused.push(poses.map((M, i) => ({ ...fused(i, share[i], M.clone(), isHeld(i, t)), share: share[i] })));
  }
}

/* Drawing ------------------------------------------------------------------ */

const state = { t: 0, mode: "fused", playing: !reduced };

let colours = {};
st.onTheme(() => {
  colours = {
    table: new T.Color(css("--cloud-dim")),
    ink: new T.Color(css("--ink")),
    marker: new T.Color(css("--marker")),
    objects: OBJECTS.map((o) => new T.Color(o.color)),
  };
  metal.color.set(css("--metal"));
  finger.color.copy(colours.marker);
  draw();
});

function draw() {
  if (!colours.table) return;
  const t = state.t;
  const { points } = look(setScene(t), true);
  cloud.userData.set(points.map(({ p, owner }) => ({ p, c: owner === -1 ? colours.table : colours.objects[owner] })));

  const tracks = history[state.mode][Math.min(history[state.mode].length - 1, Math.round(t / STEP))];
  tracks.forEach((tr, i) => {
    const line = outlines[i];
    const sure = tr.status === "seen" || tr.status === "new object";
    line.visible = tr.status !== "lost";
    line.matrix.copy(tr.M);
    line.material.color.copy(sure ? colours.ink : colours.marker);
    line.material.opacity = sure ? 0.5 : 1;
  });

  drawTags(tracks.map((tr, i) => ({
    at: new T.Vector3().setFromMatrixPosition(tr.M).add(new T.Vector3(0, OBJECTS[i].h / 2 + 0.02, 0)),
    cls: { lost: "lost", "new object": "new", seen: "" }[tr.status] ?? "kept",
    html: `#${tr.id} ${esc(OBJECTS[i].name.toLowerCase())} · ${esc(tr.status)}`,
  })));

  $("rows").innerHTML = tracks.map((tr, i) => `<tr><td>#${tr.id}</td><td>${esc(OBJECTS[i].name)}</td><td>${esc(tr.status)}</td><td>${Math.round(tr.share * 100)}%</td></tr>`).join("");
  $("readout").innerHTML = `t <b>${t.toFixed(1)} s</b> · ${happening(t)} · tub visible to cameras <b>${Math.round(tracks[TUB].share * 100)}%</b>`;
  $("scrub").value = t;
  $("time").textContent = t.toFixed(1) + " s";
}

st.onTick((dt) => {
  if (!state.playing) return;
  state.t = (state.t + dt) % LENGTH;
  draw();
});

/* Controls ----------------------------------------------------------------- */

const EXPLAIN = {
  cameras: "Trusting the cameras alone, an object that can't be seen is gone. When the arm hides the box, its track is dropped, and the box comes back with a new ID. The tub has it worse: once it's lifted off the table, the tracker drops it, and when it's put down it's a new object. Anything still pointing at the old IDs, like the LLM agent's plan, loses them.",
  fused: "State estimation also uses what the robot knows. The arm's joint angles say exactly where the arm is, so a hidden object is just hidden, and it keeps its last pose. The gripper says when it's holding something, so the tub's pose follows the gripper. Every object keeps the same ID the whole time.",
};

function setMode(mode) {
  state.mode = mode;
  press($("mode"), "mode", mode);
  $("mode-text").textContent = EXPLAIN[mode];
  draw();
}

function setPlaying(on) {
  state.playing = on;
  $("play").textContent = on ? "Pause" : "Play";
}

onPick($("mode"), "mode", setMode);
$("play").addEventListener("click", () => setPlaying(!state.playing));
$("scrub").max = LENGTH;
$("scrub").addEventListener("input", (e) => {
  setPlaying(false);
  state.t = +e.target.value;
  draw();
});
$("chapters").innerHTML = CHAPTERS.map((c, i) => `<button type="button" class="chip" data-i="${i}">${c.label}</button>`).join("");
onPick($("chapters"), "i", (i) => {
  state.t = CHAPTERS[+i].t;
  setPlaying(true);
  draw();
});

setMode("fused");
setPlaying(state.playing);
