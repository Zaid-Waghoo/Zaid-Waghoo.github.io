// ui.js: small helpers shared by the pages' controls.

const T = window.THREE;

export const $ = (id) => document.getElementById(id);

// Escape text before putting it into HTML
export const esc = (s) => String(s).replace(/[&<>"']/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" }[c]));

// Mark one button in a group as pressed. `attr` names the data attribute to match.
export function press(group, attr, value) {
  group.querySelectorAll("button").forEach((b) => b.setAttribute("aria-pressed", String(b.dataset[attr] === String(value))));
}

// Call fn(value) when a button with data-<attr> inside group is clicked
export function onPick(group, attr, fn) {
  group.addEventListener("click", (e) => {
    const b = e.target.closest("button");
    if (b && b.dataset[attr] !== undefined) fn(b.dataset[attr]);
  });
}

// HTML labels that follow points in a 3D view.
//   const draw = tags(viewBox, camera);
//   draw([{ at: Vector3, html: "...", cls: "kept" }, ...]);
export function tags(box, camera) {
  const layer = document.createElement("div");
  layer.className = "tags";
  box.append(layer);
  const v = new T.Vector3();
  return (items) => {
    const w = box.clientWidth;
    const h = box.clientHeight;
    layer.innerHTML = items
      .map((it) => {
        v.copy(it.at).project(camera);
        if (v.z > 1) return "";
        const x = Math.round(((v.x + 1) / 2) * w);
        const y = Math.round(((1 - v.y) / 2) * h);
        return `<span class="tag3d ${it.cls || ""}" style="transform:translate(${x}px,${y}px)">${it.html}</span>`;
      })
      .join("");
  };
}
