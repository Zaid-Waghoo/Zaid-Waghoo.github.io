# zaid-waghoo.github.io

Personal site of Zaid Waghoo. Plain HTML, CSS and JavaScript, no framework,
no build step. GitHub Pages serves the files in this repo as they are.

Each work page has a small interactive demo that runs in the browser: a
simulated robot work cell drawn with three.js.

## Files

| Path | What it is |
| --- | --- |
| `index.html` | Home page: intro, live point-cloud hero, work, research |
| `projects/<name>/index.html` | One page per project, served at `/projects/<name>/` |
| `css/style.css` | The only stylesheet. Colours for dark and light mode are at the top |
| `js/site.js` | Runs on every page: the ⌘K command menu and the "on this page" highlight |
| `js/lib/` | Shared code for the 3D demos (see below) |
| `js/pages/` | One script per page that has a demo |
| `js/vendor/` | three.js r147 and its OrbitControls (MIT), saved here so the site makes no requests to other sites |
| `fonts/` | Geist and Geist Mono (SIL Open Font License, see `fonts/GEIST-LICENSE.txt`) |
| `papers/` | PDFs of published papers |
| `images/` | Images, one folder per project |
| `favicon.svg` | Browser tab icon |
| `404.html` | Shown for missing pages. Its links start with `/` because it can be served at any address |
| `robots.txt`, `sitemap.xml` | Help search engines find every page |
| `.nojekyll` | Tells GitHub Pages to skip Jekyll and serve files as they are |

## Shared demo code (`js/lib/`)

| File | What it gives you |
| --- | --- |
| `stage.js` | `stage(canvas, options)`: renderer, camera, mouse controls, the table and camera glyphs. Also `css()`, `axes()`, `cameraGlyph()` |
| `cell.js` | The simulated work cell: `OBJECTS`, `CAMS`, surface `sample()`, what the cameras `observe()`, `pointCloud()` |
| `robot.js` | `arm()` with a two-finger gripper, and `blocked()` to test if the arm hides a point from a camera |
| `fit.js` | Lining up point sets: `align()` (Horn's method), `match()`, `matchAndAlign()` and `iterate()` for ICP |
| `motion.js` | `ease()` and `keyframes()` for scripted motion |
| `ui.js` | Small helpers for page controls, and `tags()` for labels that follow objects in 3D |

Every file starts with a short comment on what it does and how to use it.
All sizes are in metres. Scene coordinates are three.js's, with Y up.
Readouts on the pages use robot coordinates, with Z up.

## Editing

- Links between pages are relative (`../../index.html`), so the site also works
  when opened from a folder or a preview. Each page sets `data-root` on `<html>`
  so `js/site.js` can build links from any folder.
- Colours come from CSS custom properties. Safety yellow (`--marker`) marks
  things you can act on. Red, green and blue (`--x`, `--y`, `--z`) only ever
  mean the X, Y and Z axes.
- To add a project page: copy a folder in `projects/`, update its `<title>`,
  description, canonical URL and `og:` tags, then add it to `index.html`,
  `js/site.js` (the command menu) and `sitemap.xml`. If it has a demo, add a
  script in `js/pages/` built from the pieces in `js/lib/`.
- There is no resume link yet. To add one, put `resume.pdf` in the repo root and
  add a link to the top bar of each page, the home page buttons and the command
  menu in `js/site.js`.

## Preview locally

```
python3 -m http.server 8000
```

Then open http://localhost:8000.
