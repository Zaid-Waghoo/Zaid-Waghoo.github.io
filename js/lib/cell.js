// cell.js: the small simulated work cell every page shares.
// A table with a box, a tub and a soft bag, seen by two depth cameras.
// All sizes are in metres. Scene coordinates are three.js's: Y is up.

const T = window.THREE;

// yaw is the turn around the vertical axis, in degrees
export const OBJECTS = [
  { id: "box", name: "Box", kind: "box", w: 0.16, h: 0.06, d: 0.1, x: -0.2, z: 0.06, yaw: 20, color: "#b8915a" },
  { id: "tub", name: "Tub", kind: "cyl", r: 0.06, h: 0.09, x: 0.03, z: -0.09, yaw: 0, color: "#cfd3cc" },
  { id: "bag", name: "Soft bag", kind: "bag", w: 0.18, h: 0.05, d: 0.12, x: 0.22, z: 0.08, yaw: -25, color: "#c0634d" },
];

// Two depth cameras in front of the table, looking down at it
export const CAMS = [new T.Vector3(-0.42, 0.52, 0.42), new T.Vector3(0.42, 0.52, 0.42)];

const BULGE = 0.016; // how much the soft bag sags and bulges

// Width across the object, the way a gripper would hold it
export const gripWidth = (o) => (o.kind === "cyl" ? 2 * o.r : o.d);

// Radius of a circle that covers the object's footprint on the table
export const footprint = (o) => (o.kind === "cyl" ? o.r : Math.max(o.w, o.d) / 2);

// A normally distributed random number (mean 0, standard deviation 1)
export function gauss() {
  let u = 0;
  let v = 0;
  while (!u) u = Math.random();
  while (!v) v = Math.random();
  return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v);
}

// A pose as a 4x4 matrix: position plus a turn around the vertical axis (radians)
export function pose(x, y, z, yaw = 0) {
  return new T.Matrix4().compose(new T.Vector3(x, y, z), new T.Quaternion().setFromEuler(new T.Euler(0, yaw, 0)), new T.Vector3(1, 1, 1));
}

// Where an object really is, resting on the table
export function truePose(o) {
  return pose(o.x, o.h / 2, o.z, (o.yaw * Math.PI) / 180);
}

function bulge(o, p) {
  const t = (p.y + o.h / 2) / o.h;
  p.y += BULGE * t * Math.cos((Math.PI * p.x) / o.w) * Math.cos((Math.PI * p.z) / o.d);
}

// Random points on an object's surface, in its own frame, each with its outward normal.
// deformed = true gives the soft bag its real, bulging shape instead of a clean box.
export function sample(o, n, deformed = false) {
  const out = [];
  const rnd = (s) => (Math.random() - 0.5) * s;
  if (o.kind === "cyl") {
    const side = 2 * Math.PI * o.r * o.h;
    const cap = Math.PI * o.r * o.r;
    for (let i = 0; i < n; i++) {
      const u = Math.random() * (side + 2 * cap);
      const a = Math.random() * 2 * Math.PI;
      if (u < side) {
        out.push({ p: new T.Vector3(o.r * Math.cos(a), rnd(o.h), o.r * Math.sin(a)), n: new T.Vector3(Math.cos(a), 0, Math.sin(a)) });
      } else {
        const top = u < side + cap;
        const rr = o.r * Math.sqrt(Math.random());
        out.push({ p: new T.Vector3(rr * Math.cos(a), top ? o.h / 2 : -o.h / 2, rr * Math.sin(a)), n: new T.Vector3(0, top ? 1 : -1, 0) });
      }
    }
    return out;
  }
  const { w, h, d } = o;
  const faces = [
    { area: h * d, at: () => [w / 2, rnd(h), rnd(d)], n: [1, 0, 0] },
    { area: h * d, at: () => [-w / 2, rnd(h), rnd(d)], n: [-1, 0, 0] },
    { area: w * d, at: () => [rnd(w), h / 2, rnd(d)], n: [0, 1, 0] },
    { area: w * d, at: () => [rnd(w), -h / 2, rnd(d)], n: [0, -1, 0] },
    { area: w * h, at: () => [rnd(w), rnd(h), d / 2], n: [0, 0, 1] },
    { area: w * h, at: () => [rnd(w), rnd(h), -d / 2], n: [0, 0, -1] },
  ];
  const total = faces.reduce((s, f) => s + f.area, 0);
  for (let i = 0; i < n; i++) {
    // pick a face with probability proportional to its area
    let u = Math.random() * total;
    let face = faces[faces.length - 1];
    for (const f of faces) {
      if (u < f.area) { face = f; break; }
      u -= f.area;
    }
    const p = new T.Vector3(...face.at());
    if (deformed) bulge(o, p);
    out.push({ p, n: new T.Vector3(...face.n) });
  }
  return out;
}

// The camera that sees a surface point best, or null if no camera faces it
export function bestCamera(point, normal, cams) {
  let best = null;
  let facing = 0.18;
  for (const c of cams) {
    const dot = normal.dot(c.clone().sub(point).normalize());
    if (dot > facing) { facing = dot; best = c; }
  }
  return best;
}

// What the two cameras see of the still scene: points on surfaces that face a
// camera, with noise mostly along the line of sight, plus the table top.
// Returns a list of { p: Vector3, owner } where owner is the object's index,
// or -1 for the table.
export function observe(noiseMM, perObject = 900) {
  const out = [];
  const s = noiseMM / 1000;
  OBJECTS.forEach((o, i) => {
    const M = truePose(o);
    const R = new T.Matrix3().setFromMatrix4(M);
    for (const { p, n } of sample(o, perObject, o.kind === "bag")) {
      const wp = p.clone().applyMatrix4(M);
      const cam = bestCamera(wp, n.clone().applyMatrix3(R).normalize(), CAMS);
      if (!cam) continue;
      wp.addScaledVector(cam.clone().sub(wp).normalize(), gauss() * s);
      wp.x += gauss() * s * 0.25;
      wp.z += gauss() * s * 0.25;
      out.push({ p: wp, owner: i });
    }
  });
  for (const p of tablePoints(0.016, s)) {
    if (OBJECTS.some((o) => Math.hypot(p.x - o.x, p.z - o.z) < footprint(o) + 0.008)) continue;
    out.push({ p, owner: -1 });
  }
  return out;
}

// A jittered grid of points on the table top
export function tablePoints(spacing, noise) {
  const out = [];
  for (let x = -0.44; x <= 0.44; x += spacing) {
    for (let z = -0.29; z <= 0.29; z += spacing) {
      out.push(new T.Vector3(x + (Math.random() - 0.5) * 0.01, gauss() * noise, z + (Math.random() - 0.5) * 0.01));
    }
  }
  return out;
}

// A three.js geometry for an object (deformed = the bag's real bulging shape)
export function geometry(o, deformed = false) {
  if (o.kind === "cyl") return new T.CylinderGeometry(o.r, o.r, o.h, 48, 1);
  const g = new T.BoxGeometry(o.w, o.h, o.d, deformed ? 16 : 1, deformed ? 4 : 1, deformed ? 12 : 1);
  if (deformed) {
    const a = g.attributes.position;
    const v = new T.Vector3();
    for (let i = 0; i < a.count; i++) {
      v.fromBufferAttribute(a, i);
      bulge(o, v);
      a.setXYZ(i, v.x, v.y, v.z);
    }
    g.computeVertexNormals();
  }
  return g;
}

// A point cloud with room for `max` points, each with its own colour.
// Fill it with set([{ p: Vector3, c: Color }, ...]).
export function pointCloud(max) {
  const pos = new Float32Array(max * 3);
  const col = new Float32Array(max * 3);
  const g = new T.BufferGeometry();
  g.setAttribute("position", new T.BufferAttribute(pos, 3));
  g.setAttribute("color", new T.BufferAttribute(col, 3));
  const points = new T.Points(g, new T.PointsMaterial({ size: 0.0055, vertexColors: true }));
  points.frustumCulled = false;
  points.userData.set = (list) => {
    const n = Math.min(list.length, max);
    for (let i = 0; i < n; i++) {
      const { p, c } = list[i];
      pos[3 * i] = p.x;
      pos[3 * i + 1] = p.y;
      pos[3 * i + 2] = p.z;
      col[3 * i] = c.r;
      col[3 * i + 1] = c.g;
      col[3 * i + 2] = c.b;
    }
    g.setDrawRange(0, n);
    g.attributes.position.needsUpdate = true;
    g.attributes.color.needsUpdate = true;
  };
  return points;
}
