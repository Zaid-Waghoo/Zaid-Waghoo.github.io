// The script for the state estimation page: what the arm does and when.
// It reaches over the box (hiding it from the cameras), then picks up the tub
// and puts it down somewhere else. Kept apart from the drawing code so it is
// easy to read, change and check.
import { OBJECTS, pose } from "../lib/cell.js";
import { graspHeight, clearHeight } from "../lib/robot.js";
import { keyframes } from "../lib/motion.js";

export const LENGTH = 14; // seconds
export const TUB = 1;

const BOX = OBJECTS[0];
const TUB_OBJ = OBJECTS[TUB];
const PICK_AT = [TUB_OBJ.x, TUB_OBJ.z];
const PUT_AT = [0.2, -0.18]; // a clear spot at the back right, away from the box
const GRIP_Y = graspHeight(TUB_OBJ.h / 2, TUB_OBJ.h); // palm height when holding the tub
const OVER_BOX = clearHeight(BOX.h); // fingers just clear of the box's top
const OVER_TUB = clearHeight(TUB_OBJ.h, 0.04); // a safe height above the tub
const CARRY = 0.23; // palm height while carrying

const REST = [0, 0.3, -0.2];
const ACROSS = Math.PI / 2; // fingers close across the tub
const OPEN = 0.16;
const HOLD = 0.118; // the tub is 0.12 wide; the fingers press in a little

// Palm position p, finger opening w and turn yaw, over time. Every move near an
// object goes straight up or down, so the fingers never sweep through anything.
export const armAt = keyframes([
  { t: 0, p: REST, w: 0.12, yaw: 0 },
  { t: 1.5, p: REST, w: 0.12, yaw: 0 },
  { t: 3.0, p: [BOX.x, OVER_BOX, BOX.z], w: 0.12, yaw: (BOX.yaw * Math.PI) / 180 },
  { t: 5.0, p: [BOX.x, OVER_BOX, BOX.z], w: 0.12, yaw: (BOX.yaw * Math.PI) / 180 },
  { t: 6.4, p: [PICK_AT[0], OVER_TUB, PICK_AT[1]], w: OPEN, yaw: ACROSS },
  { t: 7.2, p: [PICK_AT[0], GRIP_Y, PICK_AT[1]], w: OPEN, yaw: ACROSS },
  { t: 7.6, p: [PICK_AT[0], GRIP_Y, PICK_AT[1]], w: HOLD, yaw: ACROSS },
  { t: 8.4, p: [PICK_AT[0], CARRY, PICK_AT[1]], w: HOLD, yaw: ACROSS },
  { t: 10.0, p: [PUT_AT[0], CARRY, PUT_AT[1]], w: HOLD, yaw: ACROSS },
  { t: 10.8, p: [PUT_AT[0], GRIP_Y, PUT_AT[1]], w: HOLD, yaw: ACROSS },
  { t: 11.1, p: [PUT_AT[0], GRIP_Y, PUT_AT[1]], w: OPEN, yaw: ACROSS },
  { t: 11.7, p: [PUT_AT[0], OVER_TUB, PUT_AT[1]], w: OPEN, yaw: ACROSS },
  { t: 12.8, p: REST, w: 0.12, yaw: 0 },
  { t: LENGTH, p: REST, w: 0.12, yaw: 0 },
]);
export const GRAB = 7.55; // the fingers touch the tub
export const RELEASE = 10.95; // and let go

export const CHAPTERS = [
  { t: 2.6, label: "arm reaches over the box" },
  { t: 7.0, label: "arm picks up the tub" },
  { t: 10.6, label: "tub is put down" },
];

export function happening(t) {
  if (t < 1.5) return "arm resting";
  if (t < 6.2) return "arm over the box";
  if (t < GRAB) return "reaching for the tub";
  if (t < RELEASE) return "carrying the tub";
  if (t < 12.8) return "letting go";
  return "arm resting";
}

export const isHeld = (i, t) => i === TUB && t >= GRAB && t < RELEASE;

// Where each object really is at time t. The tub rides with the gripper while held.
export function truePoses(t) {
  const palm = armAt(t).p;
  return OBJECTS.map((o, i) => {
    if (i !== TUB || t < GRAB) return pose(o.x, o.h / 2, o.z, (o.yaw * Math.PI) / 180);
    if (t < RELEASE) return pose(palm[0], palm[1] - GRIP_Y + o.h / 2, palm[2]);
    return pose(PUT_AT[0], o.h / 2, PUT_AT[1]);
  });
}
