// LLM agent for robot tasks. An instruction becomes a plan of tool calls, and
// the same plan runs on one arm or on two arms working at the same time.
// The plans here come from simple rules, to show the format; the real agent
// writes them with an LLM that is given the scene and the available actions.
import { stage, css, reduced } from "../lib/stage.js";
import { OBJECTS, geometry, gripWidth } from "../lib/cell.js";
import { arm, graspHeight } from "../lib/robot.js";
import { keyframes } from "../lib/motion.js";
import { $, esc, press, onPick } from "../lib/ui.js";

const T = window.THREE;

const TRAY = { x: 0.25, z: -0.17, w: 0.2, d: 0.15, h: 0.015 };
const ROBOTS = {
  one: [{ name: "arm", base: [0, -0.38] }],
  two: [{ name: "left arm", base: [-0.24, -0.38] }, { name: "right arm", base: [0.24, -0.38] }],
};
const TASK_TIME = 3.6; // seconds for one pick and place
const RETURN_TIME = 1.0;
const ACROSS = Math.PI / 2; // the gripper turns 90 degrees to the object, to close across it

const START = OBJECTS.map((o) => ({ x: o.x, y: o.h / 2, z: o.z, yaw: (o.yaw * Math.PI) / 180 }));
const FRONT_ROW = [-0.25, 0, 0.24];

const INSTRUCTIONS = [
  { id: "tray", text: "Put the tub in the tray" },
  { id: "line", text: "Line everything up along the front" },
  { id: "back", text: "Put everything back" },
];

/* Planning: instruction -> list of { obj, to, label } ----------------------- */

const near = (a, b) => Math.hypot(a.x - b.x, a.z - b.z) < 0.01 && Math.abs(a.y - b.y) < 0.01;

function plan(id, where) {
  let tasks = [];
  if (id === "tray") tasks = [{ obj: 1, label: "tray", to: { x: TRAY.x, y: TRAY.h + OBJECTS[1].h / 2, z: TRAY.z, yaw: where[1].yaw } }];
  if (id === "line") {
    const leftToRight = OBJECTS.map((_, i) => i).sort((a, b) => where[a].x - where[b].x);
    tasks = leftToRight.map((i, slot) => ({ obj: i, label: `front ${["left", "middle", "right"][slot]}`, to: { x: FRONT_ROW[slot], y: OBJECTS[i].h / 2, z: 0.2, yaw: 0 } }));
  }
  if (id === "back") tasks = OBJECTS.map((_, i) => ({ obj: i, label: "start spot", to: { ...START[i] } }));
  return tasks.filter((t) => !near(where[t.obj], t.to));
}

// Give each task to an arm, and group the tasks into rounds. In a round, each
// arm does at most one task, and all arms in the round work at the same time.
function schedule(tasks, robots, where) {
  const queues = robots.map(() => []);
  for (const task of tasks) {
    const middle = (where[task.obj].x + task.to.x) / 2;
    const k = robots.length === 1 ? 0 : middle < 0 ? 0 : 1;
    queues[k].push({ ...task, arm: k });
  }
  const rounds = [];
  for (let r = 0; r < Math.max(0, ...queues.map((q) => q.length)); r++) {
    rounds.push(queues.map((q) => q[r]).filter(Boolean));
  }
  return rounds;
}

/* Scene -------------------------------------------------------------------- */

const st = stage($("story-canvas"), { eye: [0.1, 0.95, 1.15] });
const metal = new T.MeshStandardMaterial({ roughness: 0.5, metalness: 0.2 });
const finger = new T.MeshStandardMaterial({ roughness: 0.6 });
const trayMat = new T.MeshStandardMaterial({ roughness: 0.9 });

const tray = new T.Mesh(new T.BoxGeometry(TRAY.w, TRAY.h, TRAY.d), trayMat);
tray.position.set(TRAY.x, TRAY.h / 2, TRAY.z);
st.scene.add(tray);

const solids = OBJECTS.map((o) => {
  const m = new T.Mesh(geometry(o, o.kind === "bag"), new T.MeshStandardMaterial({ color: o.color, roughness: 0.85 }));
  st.scene.add(m);
  return m;
});

const arms = {};
for (const [key, list] of Object.entries(ROBOTS)) {
  arms[key] = list.map((r) => {
    const a = arm(st.scene, new T.Vector3(r.base[0], 0, r.base[1]), metal, finger);
    a.rest = [r.base[0] * 0.7, 0.3, r.base[1] + 0.2];
    a.set(new T.Vector3(...a.rest));
    return a;
  });
}

st.onTheme(() => {
  metal.color.set(css("--metal"));
  finger.color.set(css("--marker"));
  trayMat.color.set(css("--rule"));
});

/* Running a plan ------------------------------------------------------------ */

const state = { robot: "two", where: START.map((p) => ({ ...p })), run: null, log: [] };

function placeSolids() {
  state.where.forEach((p, i) => {
    solids[i].position.set(p.x, p.y, p.z);
    solids[i].rotation.set(0, p.yaw, 0);
  });
}

// Turn the rounds into keyframes for every arm, plus the times each object is
// held. Every task follows the same shape: reach, grip, lift, carry, place, let go.
function choreograph(rounds, robots) {
  const frames = robots.map((a) => [{ t: 0, p: a.rest, w: 0.13, yaw: 0 }]);
  const holds = [];
  const where = state.where.map((p) => ({ ...p }));
  rounds.forEach((round, r) => {
    const t0 = r * TASK_TIME;
    for (const task of round) {
      const o = OBJECTS[task.obj];
      const from = where[task.obj];
      const to = task.to;
      const w = gripWidth(o);
      const gripFrom = graspHeight(from.y, o.h);
      const gripTo = graspHeight(to.y, o.h);
      const yawFrom = from.yaw + ACROSS;
      const yawTo = to.yaw + ACROSS;
      const f = frames[task.arm];
      const at = (dt, p, open, yaw) => f.push({ t: t0 + dt, p, w: open, yaw });
      at(0.0, f[f.length - 1].p, 0.13, f[f.length - 1].yaw);
      at(0.7, [from.x, gripFrom + 0.12, from.z], w + 0.04, yawFrom);
      at(1.1, [from.x, gripFrom, from.z], w + 0.04, yawFrom);
      at(1.35, [from.x, gripFrom, from.z], w - 0.003, yawFrom);
      at(1.75, [from.x, gripFrom + 0.14, from.z], w - 0.003, yawFrom);
      at(2.55, [to.x, gripTo + 0.14, to.z], w - 0.003, yawTo);
      at(2.95, [to.x, gripTo, to.z], w - 0.003, yawTo);
      at(3.2, [to.x, gripTo, to.z], w + 0.04, yawTo);
      at(3.6, [to.x, gripTo + 0.12, to.z], 0.13, yawTo);
      holds.push({ obj: task.obj, arm: task.arm, from: t0 + 1.35, to: t0 + 3.2, drop: gripFrom - from.y });
      where[task.obj] = { ...to };
    }
  });
  const end = rounds.length * TASK_TIME + RETURN_TIME;
  frames.forEach((f, k) => {
    f.push({ t: rounds.length * TASK_TIME, p: f[f.length - 1].p, w: 0.13, yaw: f[f.length - 1].yaw });
    f.push({ t: end, p: robots[k].rest, w: 0.13, yaw: 0 });
  });
  return { moves: frames.map(keyframes), holds, end, after: where };
}

function give(id) {
  if (state.run) return;
  const robots = arms[state.robot];
  const tasks = plan(id, state.where);
  const rounds = schedule(tasks, ROBOTS[state.robot], state.where);
  const entry = { text: INSTRUCTIONS.find((i) => i.id === id).text, rounds, robot: state.robot, time: null };
  state.log.push(entry);
  if (!rounds.length) {
    entry.time = 0;
    renderLog();
    return;
  }
  state.run = { t: 0, entry, ...choreograph(rounds, robots) };
  if (reduced) finish();
  renderLog();
  setBusy(true);
}

function finish() {
  const run = state.run;
  state.where = run.after;
  run.entry.time = run.end;
  placeSolids();
  arms[state.robot].forEach((a) => a.set(new T.Vector3(...a.rest)));
  state.run = null;
  setBusy(false);
  renderLog();
}

st.onTick((dt) => {
  const run = state.run;
  if (!run) return;
  run.t = Math.min(run.end, run.t + dt);
  const robots = arms[state.robot];
  const palms = run.moves.map((move, k) => {
    const m = move(run.t);
    robots[k].set(new T.Vector3(...m.p), m.yaw, m.w);
    return m;
  });
  // Objects being carried ride with the palm; the rest stay where they were
  for (const h of run.holds) {
    if (run.t < h.from) continue;
    if (run.t <= h.to) {
      const m = palms[h.arm];
      solids[h.obj].position.set(m.p[0], m.p[1] - h.drop, m.p[2]);
      solids[h.obj].rotation.set(0, m.yaw - ACROSS, 0);
    }
  }
  renderStatus();
  if (run.t >= run.end) finish();
});

/* Chat --------------------------------------------------------------------- */

function jobState(entry, r) {
  if (entry.time !== null) return "done";
  const t = state.run ? state.run.t : 0;
  if (t >= (r + 1) * TASK_TIME) return "done";
  if (t >= r * TASK_TIME) return "running";
  return "queued";
}

function renderLog() {
  const names = (k, robot) => ROBOTS[robot][k].name;
  $("log").innerHTML = state.log.slice(-3).map((e) => {
    const steps = e.rounds.flat().length;
    const head = steps
      ? `Plan: ${steps} pick-and-place step${steps > 1 ? "s" : ""}, ${e.rounds.length} round${e.rounds.length > 1 ? "s" : ""}, on ${e.robot === "one" ? "one arm" : "two arms"}.`
      : "Nothing to do. Everything is already where it should be.";
    const jobs = e.rounds.map((round, r) => round.map((task) => {
      const what = esc(OBJECTS[task.obj].name.toLowerCase());
      return `<li class="job" data-round="${r}" data-state="${jobState(e, r)}"><span class="mono">round ${r + 1} · ${esc(names(task.arm, e.robot))}</span><code>pick(${what})</code><code>place(${what}, ${esc(task.label)})</code><span class="mono state">${jobState(e, r)}</span></li>`;
    }).join("")).join("");
    const foot = e.time === null ? '<p class="mono">running…</p>' : steps ? `<p class="mono">done in <b>${e.time.toFixed(1)} s</b></p>` : "";
    return `<div class="msg user">${esc(e.text)}</div><div class="msg agent"><p>${head}</p>${jobs ? `<ol class="jobs">${jobs}</ol>` : ""}${foot}</div>`;
  }).join("");
  $("log").scrollTop = $("log").scrollHeight;
  renderStatus();
}

function renderStatus() {
  const run = state.run;
  if (run) {
    const round = Math.min(run.entry.rounds.length, Math.floor(run.t / TASK_TIME) + 1);
    $("readout").innerHTML = `elapsed <b>${run.t.toFixed(1)} s</b> · round <b>${round}</b> of ${run.entry.rounds.length}`;
    document.querySelectorAll("#log .msg.agent:last-child .job").forEach((li) => {
      const s = jobState(run.entry, +li.dataset.round);
      li.dataset.state = s;
      li.querySelector(".state").textContent = s;
    });
  } else {
    $("readout").innerHTML = `<b>${state.robot === "one" ? "one arm" : "two arms"}</b> · pick an instruction`;
  }
}

function setBusy(busy) {
  document.querySelectorAll("#instructions button, #robot button, #reset").forEach((b) => (b.disabled = busy));
}

function setRobot(key) {
  state.robot = key;
  press($("robot"), "robot", key);
  for (const [k, list] of Object.entries(arms)) list.forEach((a) => (a.root.visible = k === key));
  renderStatus();
}

function resetTable() {
  state.where = START.map((p) => ({ ...p }));
  state.log = [];
  placeSolids();
  renderLog();
}

$("instructions").innerHTML = INSTRUCTIONS.map((i) => `<button type="button" class="chip" data-id="${i.id}">${esc(i.text)}</button>`).join("");
onPick($("instructions"), "id", give);
onPick($("robot"), "robot", (key) => {
  setRobot(key);
  resetTable();
});
$("reset").addEventListener("click", resetTable);

placeSolids();
setRobot(state.robot);
renderLog();
