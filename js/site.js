// Command menu: press ⌘K, Ctrl+K or "/" to jump anywhere on the site.
// Pages set data-root on <html> ("" for the home page, "../../" for project
// pages) so these links work from any folder.
{
  const root = document.documentElement.dataset.root || "";
  const items = [
    { label: "Home", hint: "page", href: root + "index.html" },
    { label: "Pose estimation", hint: "work", href: root + "projects/pose-estimation/index.html" },
    { label: "Object state estimation", hint: "work", href: root + "projects/state-estimation/index.html" },
    { label: "Camera-to-robot calibration", hint: "work", href: root + "projects/calibration/index.html" },
    { label: "LLM agent for robot tasks", hint: "work", href: root + "projects/llm-agent/index.html" },
    { label: "Shared-memory pub/sub", hint: "work", href: root + "projects/pub-sub/index.html" },
    { label: "Tracking breathing exercises with earphones", hint: "paper", href: root + "projects/breath-monitoring/index.html" },
    { label: "Arm rehab games in VR", hint: "paper", href: "https://arxiv.org/abs/2404.12504" },
    { label: "GitHub", hint: "link", href: "https://github.com/Zaid-Waghoo" },
    { label: "LinkedIn", hint: "link", href: "https://www.linkedin.com/in/zaid-waghoo/" },
    { label: "Google Scholar", hint: "link", href: "https://scholar.google.com/citations?user=TG5hWJEAAAAJ" },
  ];

  const dlg = document.createElement("dialog");
  dlg.className = "palette";
  dlg.setAttribute("aria-label", "Jump to");
  dlg.innerHTML = '<input id="palette-q" type="text" placeholder="Jump to a project, paper or link" autocomplete="off" aria-controls="palette-list"><ul id="palette-list" role="listbox"></ul>';
  document.body.append(dlg);
  const q = dlg.querySelector("input");
  const list = dlg.querySelector("ul");
  let shown = [];
  let sel = 0;

  const esc = (s) => s.replace(/[&<>"']/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" }[c]));

  function render() {
    const term = q.value.trim().toLowerCase();
    shown = items.filter((i) => (i.label + " " + i.hint).toLowerCase().includes(term));
    sel = Math.min(sel, Math.max(0, shown.length - 1));
    list.innerHTML = shown.length
      ? shown.map((i, n) => `<li role="option" aria-selected="${n === sel}"><a href="${esc(i.href)}"><span>${esc(i.label)}</span><span>${esc(i.hint)}</span></a></li>`).join("")
      : '<li class="empty">Nothing matches.</li>';
  }

  function open() {
    q.value = "";
    sel = 0;
    render();
    dlg.showModal();
    q.focus();
  }

  q.addEventListener("input", () => { sel = 0; render(); });
  q.addEventListener("keydown", (e) => {
    if (e.key === "ArrowDown") { sel = Math.min(sel + 1, shown.length - 1); render(); e.preventDefault(); }
    if (e.key === "ArrowUp") { sel = Math.max(sel - 1, 0); render(); e.preventDefault(); }
    if (e.key === "Enter" && shown[sel]) { location.href = shown[sel].href; }
  });
  dlg.addEventListener("click", (e) => { if (e.target === dlg) dlg.close(); });

  document.addEventListener("keydown", (e) => {
    const typing = /^(INPUT|TEXTAREA|SELECT)$/.test(e.target.tagName);
    if ((e.key === "k" && (e.metaKey || e.ctrlKey)) || (e.key === "/" && !typing)) {
      e.preventDefault();
      dlg.open ? dlg.close() : open();
    }
  });
  document.querySelectorAll("[data-open-palette]").forEach((b) => b.addEventListener("click", open));

  // Show the right shortcut for the platform
  const mac = /Mac|iPhone|iPad/.test(navigator.platform);
  document.querySelectorAll("[data-shortcut]").forEach((k) => (k.textContent = mac ? "⌘K" : "Ctrl K"));

  // "On this page" list: highlight the section being read
  const links = [...document.querySelectorAll(".rail a")];
  const spy = new IntersectionObserver((entries) => {
    for (const e of entries) {
      if (e.isIntersecting) links.forEach((a) => a.classList.toggle("on", a.hash === "#" + e.target.id));
    }
  }, { rootMargin: "-30% 0px -60% 0px" });
  links.forEach((a) => {
    const target = document.getElementById(a.hash.slice(1));
    if (target) spy.observe(target);
  });
}
