// Home page hero: the work cell as a point cloud. Point at an object (or let
// it cycle on its own) to pick out its points and snap its pose frame onto it.
import { stage, css, axes, toRobot, reduced } from "../lib/stage.js";
import { OBJECTS, CAMS, observe, pointCloud, truePose, geometry } from "../lib/cell.js";
import { $ } from "../lib/ui.js";

const T = window.THREE;

const st = stage($("hero-canvas"), { eye: [0.5, 0.5, 0.72], cams: CAMS });
st.controls.autoRotate = !reduced;
st.controls.autoRotateSpeed = 0.5;
st.controls.addEventListener("start", () => (st.controls.autoRotate = false));

const points = observe(1.2, 1100);
const cloud = pointCloud(points.length);
st.scene.add(cloud);

// Invisible copies of the objects, used only to find what the pointer is over
const targets = OBJECTS.map((o, i) => {
  const m = new T.Mesh(geometry(o), new T.MeshBasicMaterial({ transparent: true, opacity: 0, depthWrite: false }));
  m.applyMatrix4(truePose(o));
  m.userData.index = i;
  st.scene.add(m);
  return m;
});

const frame = axes(0.075);
frame.visible = false;
st.scene.add(frame);

let active = -1; // index of the highlighted object, or -1 for none
let pointing = false;
let colours = {};

function draw() {
  cloud.userData.set(points.map(({ p, owner }) => ({
    p,
    c: owner === -1 ? colours.table : owner === active ? colours.active : colours.object,
  })));
  frame.visible = active >= 0;
  if (active < 0) {
    $("hero-readout").innerHTML = "point cloud from <b>2 depth cameras</b> · point at an object";
    return;
  }
  const o = OBJECTS[active];
  const M = truePose(o);
  frame.matrix.copy(M);
  const p = toRobot(new T.Vector3().setFromMatrixPosition(M));
  $("hero-readout").innerHTML = `<b>${o.name.toLowerCase()}</b> · x ${p.x.toFixed(3)} y ${p.y.toFixed(3)} z ${p.z.toFixed(3)} m · yaw ${o.yaw}°`;
}

st.onTheme(() => {
  colours = { table: new T.Color(css("--cloud-dim")), object: new T.Color(css("--cloud")), active: new T.Color(css("--marker")) };
  frame.userData.recolor();
  draw();
});

const ray = new T.Raycaster();
const canvas = $("hero-canvas");
function pick(e) {
  const r = canvas.getBoundingClientRect();
  const at = new T.Vector2(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1);
  ray.setFromCamera(at, st.camera);
  const hit = ray.intersectObjects(targets)[0];
  pointing = !!hit;
  const next = hit ? hit.object.userData.index : -1;
  if (hit && next !== active) {
    active = next;
    draw();
  }
}
canvas.addEventListener("pointermove", pick);
canvas.addEventListener("pointerdown", pick);
canvas.addEventListener("pointerleave", () => (pointing = false));

// When nobody is pointing at it, step through the objects on its own
if (!reduced) {
  let n = 0;
  setInterval(() => {
    if (pointing) return;
    n = (n + 1) % (OBJECTS.length + 1);
    active = n === OBJECTS.length ? -1 : n;
    draw();
  }, 2400);
}
