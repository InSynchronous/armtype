# ahsan.foo, sorted by two FR3 arms

Two official Franka FR3 arms with vacuum cups sort flat painted letters into `AHSAN.FOO`. No ML policy. Every joint angle comes from Jacobian inverse kinematics.

There are two reference cuts and a website now. The clean 14 s pass is a bright white studio with a blue graph-paper tabletop and brushed-aluminum gantry. The 18.5 s silent struggle cut drops the grid, trim, gantry tower and every post effect for an all-white infinity cove and a low white plinth, then makes the arms fumble picks and placements on purpose. The studio site lets anyone type their own text and render a film in that minimal look, entirely inside the browser tab.

[GitHub: InSynchronous/armtype](https://github.com/InSynchronous/armtype) · [Web app: ahsan.foo/armtype](https://ahsan.foo/armtype/)

![AHSAN.FOO Robot Sort Studio homepage](previews/site/webapp-home.png)

## watch it

- `out/ahsan-foo-robot-sort-struggle.mp4` — 1920×1080, 30 fps, 18.5 s, H.264 only, no audio stream, 11.2 MB. All-white minimal set, all post effects off.
- `out/ahsan-foo-robot-sort.mp4` — clean cut, 1920×1080, 30 fps, 14.0 s, H.264/AAC, 24.1 MB.
- `out/ahsan-foo-robot-sort-silent.mp4` — clean cut without audio.
- `out/ahsan-foo-robot-sort-hud.mp4` — annotated clean cut with 7-DOF joint angles, vacuum percentage, phases, word-build tiles and solver readout.
- `out/poster-struggle.jpg` (18.2 s) and `out/poster.jpg` (13.7 s).
- `previews/qa/struggle/contact_2fps.jpg` — 18.5 s strip plus key stills for the failed grasps and aborted placements.
- `previews/qa/main/contact_2fps.jpg` — 2 fps contact sheet for the clean cut; `previews/qa/hud/` holds HUD frames.
- `previews/site/` — desktop, tablet, wide and mobile stills of the studio site, including rendering, done and failed states.

## the studio website

Live at **https://ahsan.foo/armtype/** (the GitHub Pages project site alongside ahsan.foo). Planning, Three.js rendering, H.264 encoding and MP4 muxing all run in the visitor's browser tab. No studio server, no ffmpeg on the host, no signup.

| Rendering a film in the tab | A generated `HELLO WORLD` |
| --- | --- |
| ![Studio rendering HELLO WORLD with live frame count](previews/site/webapp-rendering.png) | ![Final frame of the generated HELLO WORLD film](previews/site/webapp-generated-poster.jpg) |

| On a phone | When a render fails |
| --- | --- |
| ![Mobile studio showing a generated film and download buttons](previews/site/webapp-mobile.png) | ![Failure state with a Try again button](previews/site/desktop-error.png) |

- **The page** (`web/public/index.html`, `styles.css`, `app.js`; no framework, no external requests). Type and controls sit on the left, a 16:9 stage on the right. Poppins ExtraBold is the only webfont; UI copy uses the system sans. The stage opens on the AHSAN.FOO minimal cut, shows the real frame count as it renders, switches to a retry panel on failure, and keeps the last six films for the tab's session. `/` focuses the text field. Reduced-motion users get the poster and no autoplay. Every generated film can be downloaded as MP4 or as a ZIP holding `video.mp4`, `poster.jpg` and `film-info.txt`.
- **No backend.** `web/public/app-planner.js` (55 KB) bundles the FR3 Jacobian IK and the text-to-trajectory generator from `src/fr3_ik.js` and `src/generator/`. `web/public/film-engine.js` (1.0 MB) bundles Three.js plus the white cove, official FR3 meshes, vacuum tools, letter factory and minimal post preset. `web/public/assets/` holds only what the renderer asks for: 8 FR3 DAEs, one 2k HDRI and the Poppins typeface JSON (36 MB total, fetched once and cached by the browser). `web/public/video-worker.js` runs WebCodecs `VideoEncoder` (H.264 High) off the main thread, wraps the AVCC samples in a hand-written ISO BMFF MP4 muxer, and packs the MP4, poster and info into a ZIP with its own stored-ZIP writer. `scripts/build-web.mjs` rebuilds the two bundles and copies the assets.
- **Fast path and fallback.** On a secure origin with WebCodecs (GitHub Pages HTTPS, localhost, current Chrome/Edge/Safari) the main thread renders 1280×720 frames, posts each to the worker as a `VideoFrame`, and the worker encodes faster than real time. Measured here: `HELLO WORLD`, 546 frames and 18.2 s of film, planned, rendered, encoded and muxed in **9.2 s** locally and **10.4 s** on a cold live load from https://ahsan.foo/armtype/ (which first pulls about 53 MB including the 36 MB renderer assets and the 11 MB sample film); `NICE!` (349 frames) in 6.1 s. Output is H.264 High, 1280×720, 30 fps, yuv420p, about 5.4 Mbps (12.3 MB for `HELLO WORLD`), validated with ffprobe. Without WebCodecs (an insecure `http://` origin or an older browser) the page falls back to real-time `MediaRecorder` on the same rendered canvas: Chrome on plain HTTP recorded `OK!` (6.9 s of film) in 7.8 s as H.264 Baseline MP4; other browsers may produce WebM and do not get the ZIP button. A complete live run over HTTPS gets the fast WebCodecs path.
- **Text to motion** (`src/generator/`). `scripts/build-glyphs.mjs` bakes `assets/fonts/glyphs.generated.json`: metrics plus top and mid grip points for 45 glyphs, each chosen so a 36 mm cup seals on solid ink (smallest inscribed radius 18.6 mm at 18 cm cap height). `glyphs.js` normalizes text, lays out a baseline-aligned row, widens gaps for 1–3 letters so the arms stay apart, and scatters tiles into a five-slot bank per arm. Front slots use the mid grip; rear slots use the top grip and slide toward the shoulder until the cup contact is inside reach. `plan.js` writes target programs and solves every frame with the same FR3 LM/Jacobian IK. Unsteady adds 10–15 Hz chatter, overshoots, double-pumps, missed grasps and aborted placements; Steady runs one clean pass. A deterministic retry ladder (scale, arm stagger, then a slower move tempo; 18 tries) handles crowded strings before giving up. `validate.js` rejects any take with a joint-limit violation, a step over 0.47 rad/frame, a capsule/letter/bench hit, an inter-arm surface gap under 1.8 cm or a letter overlap.
- **Numbers.** 160 texts through the final generator (55 curated in each style, plus 50 random texts) from seed 7: 160 planned and passed validation, 136 on the first try, 44 ms average planning, 762 ms worst, 24.1 s longest planned film, glyph scales 0.734–1.22. Real-mesh Chromium audits on generated HELLO WORLD (546 frames, 699M vertices), OK! (207 frames, 210M) and AHSAN.FOO (546 frames, 663M) returned zero letter-box hits and zero bench penetrations, lowest vertex y = 0.016 m. Those reference audits use the 1080p CLI renderer; the browser renderer uses the same meshes, camera and trajectory math at 720p.
- **Hosting.** `.github/workflows/pages.yml` deploys `web/public` to GitHub Pages on pushes that touch the site; the project site is served at https://ahsan.foo/armtype/. For local development run `npm start` (static host on port 4173 plus the legacy `/api/*` Node renderer, which the site no longer calls). Outside the page itself nothing needs to run on a server.

## the look

The earlier dark workshop pass missed the brief. The reference video is a clean product render: white wall, white grid tabletop, minimal aluminum hardware, soft light and soft shadows. That is what v3 is.

![Clean cut at 6.6 s](previews/qa/main/key_6.6.jpg)

- **No props, no clutter.** `src/studio-env.js` builds only three things: a white grid tabletop (3.2 × 1.92 m, blue major / pale medium / faint fine lines, 3840 px grid texture), a plain off-white plaster wall with a 14 mm white base trim, and a light brushed-aluminum gantry (mounting deck, two raised pads at `(±0.42, 0.06, -0.24)`, T-slot center post, two diagonal braces). 8,596 triangles, 54 meshes, two textures. No toolbox, lamp, signs, concrete, wood, tools, labels or grime.
- **Real robot geometry.** Official Franka FR3 COLLADA links (Apache-2.0, `frankarobotics/franka_description`) are driven directly by the solved joints. Painted castings sit near `#dededa` with roughness 0.42; the graphite barrels, machined aluminum, rubber and tool body use separate calibrated PBR materials. The end-effector is a custom vacuum tool: quick-change plate, grooved coupling, bead-blasted body, bellows cup (36 mm lip, 0.095 m past the flange), ejector, OLED vacuum switch, LED ring and pneumatic lines.
- **Flat painted letters.** 16 mm thick extruded Poppins ExtraBold tiles with 2 mm rounded bevels lie flush on the tabletop. Blue is `#2F4BE0`, .FOO is golden `#F2B616`; both use enamel-like paint with a light roughness/orange-peel map. The period is offset 6.5 cm toward the camera so it sits on the same baseline as the letters.
- **Clean studio light.** `src/studio-lighting.js` uses the bright `photo_studio_01` HDRI at low intensity for reflections, a soft neutral key from upper-left/front (4096 shadow map), a large softbox panel, a soft front-right fill, hemisphere bounce and a faint cool kicker. The default scene overrides are environment 0.31 (rotated 137.5°), key 1.35, softbox 0.28, fill 0.42, hemisphere 0.42, gobo 1.3. Shadow softness is tuned so the arms land on the wall/table without a hard CG edge.
- **Tone and post.** Three is pinned to 0.187.0 for `GTAOPass`. `src/postfx.js` runs HalfFloat MSAA 4× → RenderPass → GTAO → subtle bloom (strength 0.05, threshold 1.7) → Neutral `OutputPass` → film grade. Exposure is 0.72 EV; DOF is off; grain 0.0018, vignette 0.022, contrast 0.07, saturation 1.0, CA 0.00015. The word stays crisp across the whole push-in. Whites sit around 213 mean luma with under 0.5% of pixels at or above 250, so the grid and soft shadows stay visible.

The research that drove this (light/exposure first, PBR maps, HDRI, AO, restraint on bloom/grain/vignette, real CAD over procedural toys) is in `RESEARCH.md`.

## the minimal struggle cut

Same robot, different room, worse manners. The graphic blue grid mat and the aluminum gantry are gone. What's left is an all-white cove, a low white plinth, the two arms and the letters.

![AHSAN.FOO in the all-white minimal studio](out/poster-struggle.jpg)

<details>
<summary>Storyboard (2 fps contact sheet)</summary>

![Minimal struggle cut storyboard](previews/qa/struggle/contact_2fps.jpg)

</details>

- **All-white set.** `src/minimal-env.js` builds one continuous white sweep: tabletop, then a 0.58 m quarter-circle cove curving up into the wall, 9.2 m wide and 3.2 m tall, with zero textures. The mount is a single 1.40 × 0.42 × 0.058 m rounded white plinth with two flush satin pads, top at exactly `y = 0.06` under the FR3 mounts at `(±0.42, -0.24)`. That's 4 meshes, 3 materials and 6,576 triangles. No grid, no trim, no T-slot post, no braces, no dark bolts. The letters and the soft gray shadows are the only things on the table with an edge.
- **No post effects.** `look=minimal` disables `GTAOPass`, bloom, DOF and the whole `FilmGradeShader`. Only `RenderPass` → Neutral `OutputPass` runs on a 4× MSAA half-float target. Exposure is 0.98 EV. The light rig drops the gobo and wall wash, uses neutral white colors and softens the 4096 shadow map to radius 13: key 1.0, softbox 0.48, fill 0.82, hemisphere 0.82, rim 0.08, environment 0.36. Sampled frames average 223 luma, with the table around RGB 240 and the cove top around 224–229, and 0% of pixels at or above 250, so the white reads as a gradient instead of a clipped block. No audio track is muxed.
- **Still IK, no network.** `src/struggle-program.js` writes 555 cup targets at 30 fps and `src/plan_struggle.js` solves each one with the same damped Jacobian IK and the same warm-started branch. The "policy" is deterministic noise: low-frequency drift plus action blocks held for 2 or 3 frames (10–15 Hz corrections), peaking around 8 mm sideways, 5.5 mm vertically and 0.044 rad in yaw. Add overshoots, sagging carries, double-pumps before contact and lateral scan hops. Nothing was trained.
- **Five failed grasps.** N, DOT and O1 on the right, H and A2 on the left. In each one the cup descends off the ink, vacuum ramps to 1, the arm test-lifts about 5 cm with nothing attached, vacuum stutters back down, the arm hunts around the hover pose and tries again. The tile never leaves the table on those attempts.
- **Six aborted placements.** N, F and O2 on the right, H, S and A2 on the left. The held tile stops 4.5–6 cm above its resting height, visibly yawed 0.14–0.20 rad, pauses, climbs back up, re-aligns and only then lands. O2 also dips 5.5 cm mid-transfer and overshoots by 4.5 cm before that.
- **Rough timing.** 555 frames, 18.5 s. The left arm finishes its fourth letter at 14.10 s and holds its park pose. The right arm finishes O2 at 17.60 s, leaving 0.90 s on the completed `AHSAN.FOO`.

Checks (`out/plan-report-struggle.md`, `out/plan-audit-struggle.log`, `out/geometry-audit-struggle.log`):

- 1,110 frame solves, 0 IK failures. Worst residual 1.00e-8 m position, 4.79e-9 rad rotation. 0 joint-limit violations, minimum margin 0.2203 rad (L q2, f147).
- Peak joint step 0.3068 rad/frame (9.21 rad/s on R q4 at 8.03 s). Yaw direction reversals run 17–26× the clean cut, height reversals around 3×, and joint-axis sign reversals 2–11×, so the arm hunts instead of gliding.
- Inter-arm clearance 0.3762 m centreline / 0.2594 m surface gap. All 10 attach/release events are pop-free to 7.9e-9 m. Zero letter overlaps on all 555 frames; minimum 3D letter gap 0.0135 m, final row gap 0.0360 m.
- Other letters stay 0.0107 m clear of the moving tool at its tightest (the tool passing placed F during O1's missed grasp). Real-mesh audit over 555 frames and 691.4 million arm vertices: zero letter-box hits, zero bench penetrations, lowest vertex y = 0.0160 m at the cup lip.
- One physical cheat: on a missed grasp the cup lip stays on the tile-top plane (`y = 0.016 m`) even when it lands over bare tabletop, so it hovers 16 mm above the table there. From the hero camera it reads as close enough to touching; it isn't. The vacuum LED ring also turns cyan on those attempts because the vacuum value ramps to 1 even though no tile attaches.

## how it moves

Each arm is a 7-DOF Franka FR3 chain from `src/config.js`: joint 1 at +0.333 m, joints 2–3 offset 0.316 m, joint 4 at 0.0825 m, joint 5 at 0.384 m, joint 6 at 0.088 m, flange 0.107 m past joint 7, then the 0.095 m vacuum tool. `src/fr3_ik.js` builds the analytic 6×7 geometric Jacobian and solves for a vertical cup pose with a damped Levenberg–Marquardt step:

```
(J_f^T J_f + λ(1+w) I) dq_f = J_f^T e + λ w (q_post - q_f)
```

with active-set joint-limit freezing, adaptive damping, step clamp and a damped posture bias. The orientation target is `R = Ry(yaw) · Rx(+π/2)` with the flange placed at `tip - R·[0, 0, toolLength]`.

Seven joints leave a one-dimensional self-motion manifold at every cup pose. `src/plan.js` enumerates every IK branch at `parkStart` (about 3,800 seeds per arm), propagates each survivor frame by frame at 30 Hz, drops branches that fail, and scores complete lifts by limit margin, smoothness, elbow height and inter-arm clearance. It picks the best compatible L/R pair and stores one continuous branch per arm, with no branch hops between frames.

Timeline: 420 frames at 30 fps. Each cycle runs approach, descend, grip (vacuum 0→1, tile attaches at the end), lift, transfer, lower, release (vacuum ramps down, tile detaches at the start), retract, settle. Left owns A, H, S, A; right owns N, ., F, O, O. Position easings are cubic/sine; the transfer arc is `sin(πs)²`, which keeps vertical velocity continuous at both ends. After its last cycle each arm moves to `parkEnd` and holds. Camera pushes from `(0.06, 1.60, 2.08)` to `(0.03, 1.52, 1.86)` at 36° vertical FOV.

Final checks (`out/plan-report.md`, `out/geometry-audit.log`):

- 840 frame solves, hard checks PASS, zero warnings. Worst residual 9.91e-9 m position, 4.07e-9 rad tilt, 1.59e-9 rad yaw, 4.37e-9 rad rotation (mean 2.72 LM iterations, max 5).
- Joint limits hold on every frame. Peak joint step is 0.2276 rad/frame (6.83 rad/s) on R joint 1 during N transfer at 1.83 s; largest step across a phase boundary is 0.0344 rad/frame.
- Minimum inter-arm clearance is 0.482 m centreline / 0.361 m surface gap at 6.60 s. Lowest arm link sits 0.059 m above the table; the tool body tapers to the flat cup lip plane, with lowest tool surface and cup tip at 0.016 m.
- Letter footprints: zero overlaps on all 420 frames; start scatter gap 0.0402 m, final row gap 0.0360 m, global minimum 0.0155 m (a vertically separated overflight). Other letters stay 0.0339 m clear of the tool.
- Both arms park by 10.95 s (left) and 12.22 s (right), leaving 1.77 s on the finished word.
- Independent browser audit over the real FR3 and tool meshes: 486.4 million vertices checked across all frames, lowest vertex y = 0.0160 m at the cup lip, zero bench penetrations, zero letter-box intersections outside each arm's own pick. Robot-module FK matches the trajectory tip to 0.0000 mm and 0.0000°.

## sound

`scripts/make_audio.py` synthesizes a light D-major pad, servo voices driven by joint speed, vacuum grip/release hiss and clicks, and a soft three-note resolve when the last O lands. Master measures about −17.7 LUFS integrated, true peak −1.1 dBFS. The silent cut uses the same frames.

## run it yourself

```zsh
npm install
node src/test-fr3-ik.js          # 16 checks: FK, Jacobian vs finite differences, all config poses
node src/plan.js                 # branch search + 420-frame plan -> src/trajectory.json, out/plan-report.md
node scripts/export_layout.mjs
node scripts/verify_trajectory.mjs
node scripts/audit_plan.mjs     # independent three.js FK / clearance re-check
node scripts/audit_geometry.mjs  # real FR3/tool vertices vs table and letters (Chromium + Metal)
node src/render.mjs --times=0,6.6,13.8 --out=previews --prefix=look --w=1280 --h=720
node src/render.mjs --all --out=frames --prefix=f --w=1920 --h=1080 --quality=96 --workers=2
python3 scripts/make_audio.py
ffmpeg -i out/audio.wav -af loudnorm=I=-17:TP=-1.5:LRA=9 -ar 48000 out/audio_master.wav
scripts/encode.sh out/ahsan-foo-robot-sort.mp4 out/audio_master.wav frames
```

`scripts/build.sh` runs the whole chain including the HUD cut, poster and QA stills. `scripts/qa_video.sh <mp4> <tag>` extracts stills and a contact sheet. The renderer refuses software WebGL and logs the Metal GPU string. `npm start` launches the studio site on port 4173.

For the silent minimal struggle cut:

```zsh
node src/plan_struggle.js
node scripts/audit_struggle.mjs
node scripts/audit_geometry.mjs --traj=src/trajectory_struggle.json
node src/render.mjs --all --out=frames_struggle --prefix=f --w=1920 --h=1080 --quality=96 --workers=2 \
  --traj=src/trajectory_struggle.json --query="look=minimal"
scripts/encode.sh out/ahsan-foo-robot-sort-struggle.mp4 "" frames_struggle
scripts/qa_struggle.sh
```

`scripts/build-struggle.sh` runs that whole chain. `src/scene.js` reads `traj=` to pick a trajectory file and `look=minimal` to swap in the all-white set plus the no-effects post preset; the dolly follows the trajectory's own `duration`. The clean cut's defaults are unchanged; `node scripts/audit_plan.mjs` and `node scripts/audit_geometry.mjs` still pass against `src/trajectory.json`.

## files

- `src/config.js`: FR3 kinematics/limits, mounts, flat tile layout and grip points, scatter, colours, timings, camera path.
- `src/fr3_ik.js`, `src/test-fr3-ik.js`: FK, 6×7 Jacobian, LM solver, branch search, tests.
- `src/plan.js`, `src/trajectory.json`, `out/plan-report.md`: clean timeline, validation, per-frame joints/vacuum/letter poses.
- `src/struggle-program.js`, `src/plan_struggle.js`, `src/trajectory_struggle.json`, `out/plan-report-struggle.md`: exploratory timeline (chatter, misses, test lifts, aborted placements), IK solve and cycle/beat log.
- `scripts/audit_struggle.mjs`, `scripts/build-struggle.sh`, `scripts/qa_struggle.sh`: independent checks, build and QA for the struggle cut.
- `src/generator/`: text normalization, glyph table and layout (`glyphs.js`), target builder (`builder.js`), IK planner (`plan.js`), validation (`validate.js`).
- `web/src/planner-entry.js`, `web/src/film-engine.js`, `scripts/build-web.mjs`: browser bundles for the IK planner and Three.js film studio, plus asset copying.
- `web/public/`: the whole web app: HTML/CSS/JS, `app-planner.js`, `film-engine.js`, `video-worker.js` (WebCodecs + MP4/ZIP muxer), `assets/` (FR3, HDRI, font), sample film and poster.
- `server/index.mjs`: optional local static host and legacy `/api/*` Node job queue; the website does not depend on it.
- `scripts/build-glyphs.mjs`, `assets/fonts/glyphs.generated.json`: glyph metrics and vacuum-grip table for the generator.
- `jobs/`: generated films (`<id>/video.mp4`, `poster.jpg`, `trajectory.json`, `job.json`); runtime output, 30 newest kept.
- `src/studio-env.js`: clean white tabletop + blue grid, plain white wall, minimal aluminum gantry (clean cut).
- `src/minimal-env.js`: all-white tabletop/cove/wall sweep and low white plinth (minimal cut; 4 meshes, 0 textures).
- `src/studio-lighting.js`: HDRI + clean studio light rig and gobo (gobo and wall wash run at zero in minimal; accepts `hdri` and `fontUrl` overrides for the browser bundle).
- `src/fr3-robot.js`: official FR3 mesh assembly, PBR remap, vacuum tool and dress pack.
- `src/letters.js`: flat 16 mm extruded tiles, painted enamel materials, lathed period disc.
- `src/postfx.js`, `src/scene.js`, `src/render.mjs`: composer chain, assembly, deterministic Chromium capture.
- `scripts/`: font conversion, audio, HUD overlay, audits, QA, encode, build, previews.
- `assets/franka/` (FR3 meshes, Apache-2.0), `assets/fonts/` (Poppins, OFL), `assets/hdri/` (Poly Haven CC0 HDRIs).
- `out/`: final cuts, posters, audio masters, reports and logs (`*-struggle.*` belongs to the exploratory cut).
- `previews/`: clean set preview (`studio-preview.jpg`), FR3 asset closeups, QA stills and contact sheets under `previews/qa/`, and website captures under `previews/site/`.
- `archive_v1/`: the first upright-letter 5-DOF version.
- `RESEARCH.md`: research notes and sources.

## what i'd change

The motion is still kinematic. FR3 joints 1–4 are rated to 2.62 rad/s; the clean cut peaks around 6.8 rad/s for a few frames and the struggle cut hits 9.21 rad/s because the chatter is not filtered by inertia. A real controller would stretch those phases or add velocity, torque and contact limits. The pneumatic lines are rigid per link, the vacuum is a binary attach with a visual cup bulge, and the tiles are assumed to seal on solid ink.

And the struggle is authored, not learned. It looks like a shaky policy because the target stream is noisy and makes mistakes in repeatable places; there's no network, no replay buffer and no stochastic rollouts. If I wanted an actual RL comparison, I'd train a small PPO/SAC pick-place policy in sim, log its real action stream and send that through the same Jacobian layer, which would probably fail differently every run and occasionally worse than this.

On the web app side, the next things I'd add are persistent film history (IndexedDB, since blob URLs die with the tab), shareable result links or a small upload endpoint for people who want to post their film, a 1080p toggle, and zipping the MediaRecorder fallback output too. The 36 MB asset payload could shrink to roughly half with pre-gzipped DAEs and HDRI and `DecompressionStream`, which would make the first cold film quicker on slow connections.
