// Shared-memory pub/sub. One process writes camera frames; several others read
// them. Compare sending each reader its own copy with writing each frame once
// into a ring of shared memory slots that every reader reads in place.
import { reduced } from "../lib/stage.js";
import { $, esc, press, onPick } from "../lib/ui.js";

const SIZES = [
  { id: "vga", label: "640 × 480", pixels: 640 * 480 },
  { id: "hd", label: "1280 × 720", pixels: 1280 * 720 },
  { id: "fhd", label: "1920 × 1080", pixels: 1920 * 1080 },
];
const BYTES_PER_PIXEL = 5; // 3 bytes of colour + 2 bytes of depth
const FPS = 30;
const SLOTS = 8;
const TICK = 0.6; // seconds per frame on screen, so 18 times slower than 30 fps

// How often each reader takes a frame: 1 = every frame, 4 = every fourth
const READERS = [
  { name: "state estimation", every: 1 },
  { name: "dashboard", every: 2 },
  { name: "LLM agent", every: 6 },
  { name: "logger", every: 1 },
  { name: "debug viewer", every: 3 },
];

const state = { mode: "shared", size: "hd", readers: 3 };

/* Numbers ------------------------------------------------------------------ */

const frameBytes = () => SIZES.find((s) => s.id === state.size).pixels * BYTES_PER_PIXEL;
const mb = (bytes) => (bytes / 1e6).toFixed(bytes < 1e7 ? 1 : 0);

// Bytes moved each second. With copies, every reader gets every frame.
// With shared memory, each frame is written once and readers read it in place.
function rates() {
  const perSecond = frameBytes() * FPS;
  return { copy: perSecond * state.readers, shared: perSecond };
}

function renderNumbers() {
  const r = rates();
  const rows = [
    { label: "copy to each reader", value: r.copy, on: state.mode === "copy" },
    { label: "shared memory", value: r.shared, on: state.mode === "shared" },
  ];
  $("bars").innerHTML = rows.map((row) => `
    <div class="bar${row.on ? " on" : ""}">
      <span class="mono">${row.label}</span>
      <span class="track"><span style="width:${((row.value / r.copy) * 100).toFixed(1)}%"></span></span>
      <span class="mono"><b>${mb(row.value)}</b> MB/s</span>
    </div>`).join("");
  $("frame-size").textContent = `${mb(frameBytes())} MB a frame`;
}

/* Diagram ------------------------------------------------------------------ */

const W = 720;
const H = 380;
const WRITER = { x: 16, y: 160, w: 150, h: 60 };
const READER_X = 530;
const READER_W = 178;
const readerY = (k, n) => 40 + ((H - 80) * (k + 0.5)) / n - 26;
const slotX = (s) => 214 + s * 40;
const SLOT_Y = 170;

let tick = 0; // frames written so far
let phase = 0; // 0 to 1 within the current tick
let reads = READERS.map(() => ({ slot: -1, skipped: 0, at: -1 }));

function step() {
  tick++;
  const written = tick - 1;
  READERS.forEach((r, k) => {
    if (written % r.every !== 0) return;
    const prev = reads[k].at;
    reads[k] = { slot: written % SLOTS, skipped: prev < 0 ? 0 : written - prev - 1, at: written };
  });
}

const ordinal = (n) => n + ({ 2: "nd", 3: "rd" }[n] || "th");

function box(x, y, w, h, title, sub, cls = "") {
  return `<g class="node ${cls}"><rect x="${x}" y="${y}" width="${w}" height="${h}" rx="6"/>
    <text x="${x + 12}" y="${y + 24}" class="title">${esc(title)}</text>
    <text x="${x + 12}" y="${y + 44}" class="sub">${esc(sub)}</text></g>`;
}

function render() {
  const n = state.readers;
  const ease = phase * phase * (3 - 2 * phase);
  const wx = WRITER.x + WRITER.w;
  const wy = WRITER.y + WRITER.h / 2;
  let svg = box(WRITER.x, WRITER.y, WRITER.w, WRITER.h, "perception", "writes 30 frames/s", "writer");

  for (let k = 0; k < n; k++) {
    const y = readerY(k, n);
    const r = READERS[k];
    const fresh = reads[k].at === tick - 1 && phase < 0.5;
    const rate = r.every === 1 ? "every frame" : `every ${ordinal(r.every)}`;
    if (state.mode === "copy") {
      // A line per reader, and a copy of each frame travelling down every one
      svg += `<line class="wire" x1="${wx}" y1="${wy}" x2="${READER_X}" y2="${y + 26}"/>`;
      const px = wx + (READER_X - wx) * ease;
      const py = wy + (y + 26 - wy) * ease;
      svg += `<rect class="packet" x="${px - 14}" y="${py - 9}" width="28" height="18" rx="3"/>`;
      svg += box(READER_X, y, READER_W, 52, r.name, "gets its own copy", fresh ? "fresh" : "");
    } else {
      // Each reader points at the slot it last read
      const s = reads[k].slot;
      if (s >= 0) svg += `<line class="wire" x1="${READER_X}" y1="${y + 26}" x2="${slotX(s) + 16}" y2="${SLOT_Y + 44}"/>`;
      const skipped = reads[k].skipped > 0 ? ` · skips ${reads[k].skipped}` : "";
      svg += box(READER_X, y, READER_W, 52, r.name, rate + skipped, fresh ? "fresh" : "");
    }
  }

  if (state.mode === "shared") {
    const newest = (tick - 1) % SLOTS;
    for (let s = 0; s < SLOTS; s++) {
      const age = (newest - s + SLOTS) % SLOTS;
      const filled = tick - 1 - age >= 0;
      svg += `<rect class="slot${filled ? " filled" : ""}${s === newest ? " newest" : ""}" x="${slotX(s)}" y="${SLOT_Y}" width="32" height="44" rx="3" style="opacity:${filled ? 1 - age * 0.09 : 1}"/>`;
    }
    svg += `<line class="wire" x1="${wx}" y1="${wy}" x2="${slotX(newest) + 16}" y2="${SLOT_Y}"/>`;
    svg += `<text class="sub" x="${slotX(0)}" y="${SLOT_Y - 14}">ring of ${SLOTS} slots in shared memory</text>`;
    svg += `<text class="sub" x="${slotX(0)}" y="${SLOT_Y + 66}">the oldest slot is reused for the next frame</text>`;
  }

  $("diagram").innerHTML = svg;
}

let last = performance.now();
function frame(now) {
  phase += (now - last) / 1000 / TICK;
  last = now;
  if (phase >= 1) {
    phase -= Math.floor(phase);
    step();
  }
  render();
  requestAnimationFrame(frame);
}

/* Controls ----------------------------------------------------------------- */

const EXPLAIN = {
  copy: "Each reader gets its own copy of every frame, sent over a socket. The more readers you add, the more data gets copied, and a slow reader builds up a queue of old frames.",
  shared: "The writer puts each frame into a slot in shared memory once. Readers read it in place, with no copy. A slow reader just jumps to the newest slot and skips the old ones, which is what you want for live camera data.",
};

function update() {
  press($("mode"), "mode", state.mode);
  press($("sizes"), "size", state.size);
  $("mode-text").textContent = EXPLAIN[state.mode];
  $("readers-val").textContent = state.readers;
  renderNumbers();
  render();
}

$("diagram").setAttribute("viewBox", `0 0 ${W} ${H}`);
$("sizes").innerHTML = SIZES.map((s) => `<button type="button" class="chip" data-size="${s.id}">${s.label}</button>`).join("");
onPick($("mode"), "mode", (m) => { state.mode = m; update(); });
onPick($("sizes"), "size", (s) => { state.size = s; update(); });
$("readers").addEventListener("input", (e) => {
  state.readers = +e.target.value;
  reads = READERS.map(() => ({ slot: -1, skipped: 0, at: -1 }));
  update();
});

for (let i = 0; i < 3; i++) step();
update();
if (!reduced) requestAnimationFrame(frame);
