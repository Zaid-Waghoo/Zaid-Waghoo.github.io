// robot.js: a simple robot arm with a two-finger gripper, and a line-of-sight
// test so pages can tell when the arm blocks a camera's view.
//
//   const a = arm(scene, basePosition, metalMaterial, fingerMaterial);
//   a.set(palmPosition, yaw, fingerOpening);   // move it
//   blocked(point, camera, a.capsules());      // is the arm in the way?

const T = window.THREE;

const SHOULDER = 0.28; // height of the shoulder joint above the table
const UPPER = 0.34; // upper arm length
const FORE = 0.32; // forearm length
const WRIST = 0.085; // wrist joint height above the palm

// Gripper sizes (width, height, depth). The calibration page builds the
// robot's own model of its hand from these too.
export const HAND = {
  palm: [0.17, 0.03, 0.08],
  finger: [0.014, 0.075, 0.04],
  fingerY: -0.05, // finger centre below the palm centre
  connector: { at: [0.045, 0.03, 0.025], size: [0.04, 0.03, 0.03] }, // cable connector on one side of the palm
};
const PALM_TO_TIP = -HAND.fingerY + HAND.finger[1] / 2; // palm centre down to the finger tips

// Gripper: palm plus two fingers. Fingers open along the gripper's own X.
export function gripper(metal, finger) {
  const g = new T.Group();
  const palm = new T.Mesh(new T.BoxGeometry(...HAND.palm), metal);
  const left = new T.Mesh(new T.BoxGeometry(...HAND.finger), finger);
  const right = left.clone();
  left.position.y = right.position.y = HAND.fingerY;
  const connector = new T.Mesh(new T.BoxGeometry(...HAND.connector.size), metal);
  connector.position.set(...HAND.connector.at);
  g.add(palm, left, right, connector);
  g.userData.open = (width) => {
    left.position.x = -width / 2 - HAND.finger[0] / 2;
    right.position.x = width / 2 + HAND.finger[0] / 2;
  };
  g.userData.open(0.12);
  return g;
}

// Palm height that puts the finger tips at 40% of an object's height.
// objectY is the object's centre height, h its height.
export function graspHeight(objectY, h) {
  return objectY - 0.1 * h + PALM_TO_TIP;
}

// Palm height that keeps the finger tips `margin` above a surface at height topY.
// Use it for any move over or past an object.
export function clearHeight(topY, margin = 0.015) {
  return topY + PALM_TO_TIP + margin;
}

export function arm(scene, base, metal, finger) {
  const root = new T.Group();
  const unitCylinder = new T.CylinderGeometry(1, 1, 1, 20);
  const unitSphere = new T.SphereGeometry(1, 20, 14);

  const column = new T.Mesh(new T.CylinderGeometry(0.05, 0.06, SHOULDER, 28), metal);
  column.position.set(base.x, SHOULDER / 2, base.z);
  root.add(column);

  const link = (radius) => {
    const m = new T.Mesh(unitCylinder, metal);
    m.userData.radius = radius;
    root.add(m);
    return m;
  };
  const joint = (radius) => {
    const m = new T.Mesh(unitSphere, metal);
    m.scale.setScalar(radius);
    root.add(m);
    return m;
  };
  const upper = link(0.038);
  const fore = link(0.032);
  const wrist = link(0.026);
  const joints = [joint(0.05), joint(0.042), joint(0.032)];
  const hand = gripper(metal, finger);
  root.add(hand);
  scene.add(root);

  const up = new T.Vector3(0, 1, 0);
  const shoulder = new T.Vector3(base.x, SHOULDER, base.z);
  const elbow = new T.Vector3();
  const wristPos = new T.Vector3();
  const palm = new T.Vector3();
  let yawNow = 0;

  // Stretch a unit cylinder between two points
  function between(m, a, b) {
    const d = b.clone().sub(a);
    m.position.copy(a).addScaledVector(d, 0.5);
    m.quaternion.setFromUnitVectors(up, d.clone().normalize());
    m.scale.set(m.userData.radius, d.length(), m.userData.radius);
  }

  // Put the palm at p. The elbow comes from two-link inverse kinematics in the
  // vertical plane through the shoulder and the wrist, elbow up.
  function set(p, yaw = 0, width = 0.12) {
    palm.copy(p);
    yawNow = yaw;
    wristPos.set(p.x, p.y + WRIST, p.z);
    const d = wristPos.clone().sub(shoulder);
    const out = new T.Vector3(d.x, 0, d.z);
    const reach = Math.max(1e-4, out.length());
    out.divideScalar(reach);
    const D = Math.min(UPPER + FORE - 1e-3, Math.hypot(reach, d.y));
    const toWrist = Math.atan2(d.y, reach);
    const bend = Math.acos(Math.min(1, (UPPER * UPPER + D * D - FORE * FORE) / (2 * UPPER * D)));
    elbow.copy(shoulder)
      .addScaledVector(out, UPPER * Math.cos(toWrist + bend))
      .addScaledVector(up, UPPER * Math.sin(toWrist + bend));

    between(upper, shoulder, elbow);
    between(fore, elbow, wristPos);
    between(wrist, wristPos, new T.Vector3(p.x, p.y + 0.01, p.z));
    joints[0].position.copy(shoulder);
    joints[1].position.copy(elbow);
    joints[2].position.copy(wristPos);
    hand.position.copy(p);
    hand.rotation.set(0, yaw, 0);
    hand.userData.open(width);
  }

  // Capsules (a segment and a radius) that roughly cover the arm. The palm is
  // covered by two capsules side by side, since it's wider than it is tall.
  function capsules() {
    const across = new T.Vector3(Math.cos(yawNow), 0, -Math.sin(yawNow)).multiplyScalar(HAND.palm[0] / 2);
    const depth = new T.Vector3(Math.sin(yawNow), 0, Math.cos(yawNow)).multiplyScalar(HAND.palm[2] / 4);
    const r = HAND.palm[2] / 4;
    const tips = new T.Vector3(0, HAND.fingerY, 0);
    const a = palm.clone().sub(across);
    const b = palm.clone().add(across);
    return [
      [shoulder, elbow, 0.04],
      [elbow, wristPos, 0.034],
      [wristPos, palm, 0.028],
      [a.clone().add(depth), b.clone().add(depth), r],
      [a.clone().sub(depth), b.clone().sub(depth), r],
      [a.clone().add(tips), b.clone().add(tips), HAND.finger[2] / 2],
    ];
  }

  set(new T.Vector3(base.x * 0.6, 0.3, base.z + 0.2));
  return { root, hand, set, capsules };
}

// Is the straight line from point p to the camera blocked by any capsule?
export function blocked(p, camera, capsules) {
  return capsules.some(([a, b, r]) => segmentDistance(p, camera, a, b) < r);
}

// Closest distance between segments ab and cd (Ericson, Real-Time Collision Detection, 5.1.9)
function segmentDistance(a, b, c, d) {
  const u = b.clone().sub(a);
  const v = d.clone().sub(c);
  const w = a.clone().sub(c);
  const A = u.dot(u);
  const E = v.dot(v);
  const F = v.dot(w);
  const clamp = (x) => Math.min(1, Math.max(0, x));
  let s = 0;
  let t = 0;
  if (A < 1e-12 && E < 1e-12) return w.length();
  if (A < 1e-12) {
    t = clamp(F / E);
  } else {
    const C = u.dot(w);
    if (E < 1e-12) {
      s = clamp(-C / A);
    } else {
      const B = u.dot(v);
      const den = A * E - B * B;
      s = den > 1e-12 ? clamp((B * F - C * E) / den) : 0;
      t = (B * s + F) / E;
      if (t < 0) { t = 0; s = clamp(-C / A); }
      else if (t > 1) { t = 1; s = clamp((B - C) / A); }
    }
  }
  return a.clone().addScaledVector(u, s).distanceTo(c.clone().addScaledVector(v, t));
}
