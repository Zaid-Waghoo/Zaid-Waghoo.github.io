// stage.js: everything needed to draw a 3D view on a page.
//
//   const st = stage(canvas, { eye: [x, y, z], target: [x, y, z], cams: [...] });
//   st.scene.add(thing);
//   st.onTheme(() => { ...read colours with css("--name")... });
//   st.onTick((dt) => { ...animate... });
//
// The view draws a table (outline plus a 5 cm grid) and a glyph for each
// depth camera you pass in. It resizes with its box, only renders while on
// screen, and calls onTheme again when light or dark mode changes.
// three.js is loaded on the page as a global (window.THREE) before this runs.

const T = window.THREE;

export const reduced = matchMedia("(prefers-reduced-motion: reduce)").matches;

// Read a CSS custom property, such as css("--marker")
export function css(name) {
  return getComputedStyle(document.documentElement).getPropertyValue(name).trim();
}

// Lines for a small camera, drawn in the camera's own frame (it looks down -Z).
// Set .matrix to the camera's pose. size scales the glyph.
export function cameraGlyph(material, size = 1) {
  const s = 0.03 * size;
  const corners = [[-1, -0.7], [1, -0.7], [1, 0.7], [-1, 0.7]].map(([a, b]) => [a * s, b * s, -s * 5 / 3]);
  const seg = [];
  corners.forEach((p, i) => seg.push(0, 0, 0, ...p, ...p, ...corners[(i + 1) % 4]));
  const g = new T.BufferGeometry();
  g.setAttribute("position", new T.Float32BufferAttribute(seg, 3));
  const lines = new T.LineSegments(g, material);
  lines.matrixAutoUpdate = false;
  return lines;
}

// The pose of a camera at `from`, looking at `to`
export function lookingAt(from, to) {
  return new T.Matrix4().lookAt(from, to, new T.Vector3(0, 1, 0)).setPosition(from);
}

// A coordinate frame. Red is X, green is Y, blue is Z, with Z up like a robot's
// (three.js itself uses Y up, so robot Y points along three's -Z).
export function axes(size) {
  const g = new T.BufferGeometry();
  g.setAttribute("position", new T.Float32BufferAttribute([0, 0, 0, size, 0, 0, 0, 0, 0, 0, 0, -size, 0, 0, 0, 0, size, 0], 3));
  const colours = new T.Float32BufferAttribute(new Array(18).fill(1), 3);
  g.setAttribute("color", colours);
  const lines = new T.LineSegments(g, new T.LineBasicMaterial({ vertexColors: true, depthTest: false }));
  lines.renderOrder = 10;
  lines.matrixAutoUpdate = false;
  lines.userData.recolor = () => {
    ["--x", "--y", "--z"].forEach((name, i) => {
      const c = new T.Color(css(name));
      colours.setXYZ(i * 2, c.r, c.g, c.b);
      colours.setXYZ(i * 2 + 1, c.r, c.g, c.b);
    });
    colours.needsUpdate = true;
  };
  lines.userData.recolor();
  return lines;
}

// Robots use Z up. Turn a scene position into robot coordinates for readouts.
export function toRobot(v) {
  return { x: v.x, y: -v.z, z: v.y };
}

function table(scene) {
  const W = 0.45;
  const D = 0.3;
  const lines = [];
  for (let x = -W; x <= W + 1e-6; x += 0.05) lines.push(x, 0, -D, x, 0, D);
  for (let z = -D; z <= D + 1e-6; z += 0.05) lines.push(-W, 0, z, W, 0, z);
  const g = new T.BufferGeometry();
  g.setAttribute("position", new T.Float32BufferAttribute(lines, 3));
  const grid = new T.LineSegments(g, new T.LineBasicMaterial({ transparent: true, opacity: 0.6 }));
  const edge = new T.LineSegments(new T.EdgesGeometry(new T.PlaneGeometry(2 * W, 2 * D).rotateX(-Math.PI / 2)), new T.LineBasicMaterial());
  scene.add(grid, edge);
  return { grid, edge };
}

export function stage(canvas, { eye = [0, 0.62, 0.82], target = [0, 0.02, 0], fov = 34, cams = [] } = {}) {
  const renderer = new T.WebGLRenderer({ canvas, antialias: true, alpha: true });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  const scene = new T.Scene();
  const camera = new T.PerspectiveCamera(fov, 1, 0.01, 10);
  camera.position.set(...eye);

  const controls = new T.OrbitControls(camera, canvas);
  controls.target.set(...target);
  controls.enableDamping = true;
  controls.enablePan = false;
  controls.minDistance = 0.45;
  controls.maxDistance = 1.8;
  controls.maxPolarAngle = 1.4;
  controls.update();

  scene.add(new T.HemisphereLight(0xffffff, 0x404040, 0.55));
  const sun = new T.DirectionalLight(0xffffff, 0.6);
  sun.position.set(0.4, 1, 0.6);
  scene.add(sun);

  const { grid, edge } = table(scene);
  const camMat = new T.LineBasicMaterial();
  for (const c of cams) {
    const glyph = cameraGlyph(camMat);
    glyph.matrix.copy(lookingAt(c, new T.Vector3(0, 0, 0)));
    scene.add(glyph);
  }

  // Colours come from the page's CSS, so they follow light and dark mode
  const themeFns = [];
  function theme() {
    grid.material.color.set(css("--rule"));
    edge.material.color.set(css("--muted"));
    camMat.color.set(css("--muted"));
    themeFns.forEach((f) => f());
  }
  theme();
  matchMedia("(prefers-color-scheme: light)").addEventListener("change", theme);
  new MutationObserver(theme).observe(document.documentElement, { attributes: true, attributeFilter: ["data-theme"] });

  const box = canvas.parentElement;
  new ResizeObserver(() => {
    renderer.setSize(box.clientWidth, box.clientHeight, false);
    camera.aspect = box.clientWidth / box.clientHeight;
    camera.updateProjectionMatrix();
  }).observe(box);

  // Render loop, paused while the view is scrolled off screen
  const ticks = [];
  let onScreen = true;
  new IntersectionObserver(([e]) => (onScreen = e.isIntersecting)).observe(box);
  let last = performance.now();
  function frame(now) {
    const dt = Math.min(0.05, (now - last) / 1000);
    last = now;
    if (onScreen) {
      controls.update();
      ticks.forEach((f) => f(dt, now));
      renderer.render(scene, camera);
    }
    requestAnimationFrame(frame);
  }
  requestAnimationFrame(frame);

  return {
    scene,
    camera,
    controls,
    box,
    onTheme(f) { themeFns.push(f); f(); },
    onTick(f) { ticks.push(f); },
  };
}
