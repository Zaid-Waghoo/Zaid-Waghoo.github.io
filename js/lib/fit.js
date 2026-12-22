// fit.js: lining up two sets of 3D points.
//
// align(P, Q)              best rigid move of points P onto matched points Q
// match(src, dst)          pair each src point with its nearest dst point
// trim(matches)            drop matches that are much further than the rest
// matchAndAlign(src, dst)  one ICP round: match(), then align()
// iterate(step)            run ICP rounds until they stop improving

const T = window.THREE;

// Index of, and distance to, the point in W nearest to q.
// Brute force: the point sets on these pages are a few thousand at most.
function nearest(W, q) {
  let best = 0;
  let bestSq = Infinity;
  for (let j = 0; j < W.length; j++) {
    const dx = W[j].x - q.x;
    const dy = W[j].y - q.y;
    const dz = W[j].z - q.z;
    const sq = dx * dx + dy * dy + dz * dz;
    if (sq < bestSq) { bestSq = sq; best = j; }
  }
  return [best, Math.sqrt(bestSq)];
}

// Horn's method (1987). The rotation is the top eigenvector of a 4x4 matrix
// built from the points, found here by power iteration. Returns a Matrix4.
export function align(P, Q) {
  const pc = new T.Vector3();
  const qc = new T.Vector3();
  P.forEach((p) => pc.add(p));
  Q.forEach((q) => qc.add(q));
  pc.divideScalar(P.length);
  qc.divideScalar(Q.length);

  // Cross-covariance of the centred points, row by row: xx xy xz yx ... zz
  const S = new Array(9).fill(0);
  for (let i = 0; i < P.length; i++) {
    const a = [P[i].x - pc.x, P[i].y - pc.y, P[i].z - pc.z];
    const b = [Q[i].x - qc.x, Q[i].y - qc.y, Q[i].z - qc.z];
    for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) S[r * 3 + c] += a[r] * b[c];
  }
  const [xx, xy, xz, yx, yy, yz, zx, zy, zz] = S;
  const N = [
    [xx + yy + zz, yz - zy, zx - xz, xy - yx],
    [yz - zy, xx - yy - zz, xy + yx, zx + xz],
    [zx - xz, xy + yx, -xx + yy - zz, yz + zy],
    [xy - yx, zx + xz, yz + zy, -xx - yy + zz],
  ];

  // Shift so every eigenvalue is positive, then power iteration finds the largest
  const shift = N.flat().reduce((s, v) => s + Math.abs(v), 0);
  for (let i = 0; i < 4; i++) N[i][i] += shift;
  let q = [1, 0.01, 0.01, 0.01];
  for (let k = 0; k < 150; k++) {
    const next = N.map((row) => row[0] * q[0] + row[1] * q[1] + row[2] * q[2] + row[3] * q[3]);
    const len = Math.hypot(...next) || 1;
    q = next.map((v) => v / len);
  }

  const M = new T.Matrix4().makeRotationFromQuaternion(new T.Quaternion(q[1], q[2], q[3], q[0]));
  return M.setPosition(qc.clone().sub(pc.clone().applyMatrix4(M)));
}

// Drop bad matches: those further than maxDist, or more than `spread` times the
// median distance. Matches are { p, q, d } (source point, target point, distance).
// The median rule helps when some points belong to something else; when every
// point belongs to the model, pass spread: Infinity, or it can throw away the
// good points that disagree with a wrong answer.
export function trim(matches, { maxDist = Infinity, spread = 3, minLimit = 0.003 } = {}) {
  if (!matches.length) return matches;
  const sorted = matches.map((m) => m.d).sort((a, b) => a - b);
  const limit = Math.min(maxDist, Math.max(minLimit, spread * sorted[sorted.length >> 1]));
  return matches.filter((m) => m.d <= limit);
}

// Match each src point to its nearest dst point, then trim() the bad matches
export function match(src, dst, options) {
  return trim(src.map((p) => {
    const [j, d] = nearest(dst, p);
    return { p, q: dst[j], d };
  }), options);
}

// Average distance of a list of matches
export const meanGap = (matches) => matches.reduce((s, m) => s + m.d, 0) / Math.max(1, matches.length);

// One round of ICP: match, then return the move that best lines src up with
// dst, plus the average gap of the matches it used.
export function matchAndAlign(src, dst, options) {
  const kept = match(src, dst, options);
  if (kept.length < 3) return { move: new T.Matrix4(), gap: Infinity };
  return { move: align(kept.map((m) => m.p), kept.map((m) => m.q)), gap: meanGap(kept) };
}

// Run ICP rounds with a pause between them so you can watch it work.
// step() does one round and returns the average gap. onRound and onDone are
// called with (round, gap). Returns a function that stops it early.
export function iterate(step, { rounds = 40, delay = 90, onRound = () => {}, onDone = () => {} } = {}) {
  let stopped = false;
  let round = 0;
  let prev = Infinity;
  function next() {
    if (stopped) return;
    const gap = step();
    round++;
    const settled = Math.abs(prev - gap) < 1e-6 || round >= rounds;
    prev = gap;
    if (settled) return onDone(round, gap);
    onRound(round, gap);
    if (delay) setTimeout(next, delay);
    else next();
  }
  if (delay) setTimeout(next, delay);
  else next();
  return () => (stopped = true);
}
