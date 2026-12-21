// motion.js: small helpers for animating things over time.

// Smooth start and stop for a value t between 0 and 1
export const ease = (t) => t * t * (3 - 2 * t);

// Keyframes: an array of { t, ...values } sorted by time. Values can be
// numbers or arrays of numbers (like positions). Returns a function that
// gives the eased values at any time t.
//
//   const move = keyframes([{ t: 0, p: [0, 0.3, 0] }, { t: 2, p: [0.1, 0.1, 0] }]);
//   move(1).p  // halfway there
export function keyframes(frames) {
  return (t) => {
    let i = 0;
    while (i < frames.length - 1 && frames[i + 1].t <= t) i++;
    const a = frames[i];
    const b = frames[Math.min(i + 1, frames.length - 1)];
    const k = b.t > a.t ? ease(Math.min(1, Math.max(0, (t - a.t) / (b.t - a.t)))) : 0;
    const out = { t };
    for (const key of Object.keys(a)) {
      if (key === "t") continue;
      const from = a[key];
      const to = b[key] ?? from;
      if (Array.isArray(from)) out[key] = from.map((v, j) => v + (to[j] - v) * k);
      else if (typeof from === "number") out[key] = from + (to - from) * k;
      else out[key] = from;
    }
    return out;
  };
}
