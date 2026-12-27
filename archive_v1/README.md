# ahsan.foo, sorted by two arms

Nine upright letters on a grid tabletop, two 5-DOF arms bolted to an aluminum gantry, 14 seconds. No learned policy and no keyframed joint angles. The arms pick up A H S A N . F O O and build `AHSAN.FOO` while the camera pushes in.

## watch it

- `out/ahsan-foo-robot-sort.mp4`: 1920×1080, 30 fps, 14.0 s, with a light synthesized sound bed.
- `out/ahsan-foo-robot-sort-silent.mp4`: same frames, no audio.
- `out/ahsan-foo-robot-sort-hud.mp4`: annotated cut with live joint angles, per-arm phase, word-build tiles, and solver readout.
- `out/poster.jpg`: hero frame captured at 13.7 s, just before the camera finishes its push-in.

## how it moves

Each arm is a 5R chain: base yaw, shoulder pitch, elbow pitch, wrist pitch, and tool roll. The browser never runs IK; it reads `src/trajectory.json`, which holds five joint angles per arm per frame.

The planner asks the solver for an end-effector pose `[x, y, z, yaw]` with the gripper pointing straight down. The solver builds the 6D pose error and a 6×5 Jacobian at the current `q`, then takes damped least-squares steps with joint-limit and step clamping. With `q1 + q2 + q3 = -π/2` the gripper points straight down, and the tool roll `q4 = q0 - yaw` sets the letter heading. That roll is how a gripper meets a letter rotated -16° and sets it down at 0°.

`src/plan.js` drives each arm through nine phases per cycle: approach, descend, close, lift, transfer, lower, open, retract, settle. Position easings are cubic; the transfer arc uses `sin(πs)²` so vertical velocity stays continuous where lift becomes transfer. The left arm owns A, H, S, A. The right arm owns N, ., F, O, O. Both pipelines run at the same time on their own clocks. A letter stays locked to the end-effector from the end of `close` until the start of `open`; the arm is stationary during both phases, so nothing pops.

Open-loop IK errors at 30 Hz on fixed targets are tiny. The checks print the real numbers:

- IK residuals over all 840 frame solves: 9.98e-9 m position, 0 rad tilt, 1.05e-9 rad yaw (tolerance 1e-8, mean 2.12 iterations, max 5). Independent FK rebuilt from the stored joint angles matches the recorded pose to 0.0000 mm.
- Joint limits hold on all 420 frames, and the finger-tip sweep never leaves the table: the lowest vertex of the real arm meshes sits at y = 0.0030 m (right gripper releasing the period). The maximum single-frame joint step is 0.1472 rad (4.42 rad/s) on the right elbow pitch during the O2 approach; the largest step across a phase boundary is 0.0399 rad/frame.
- Inter-arm clearance stays at 0.540 m minimum (exact segment distance at t = 6.37 s). `scripts/audit_geometry.mjs` transforms 42.7 million arm vertices across the clip and finds zero intersections with any stationary letter box outside the gripper's own intentional grasp, and zero tabletop penetrations.
- Both arms park cleanly by 10.93 s (left) and 12.20 s (right), leaving 1.8 s of hold on the finished word.

## the set

Everything is procedural geometry or canvas textures in Three.js. The letters are Poppins ExtraBold converted from TTF to typeface JSON, extruded 4 cm with 6 mm bevels (5.2 cm total thickness). AHSAN is cobalt `#1839F2`; .FOO is golden yellow `#EDA100`. The period is a slightly squashed lathed disc so it matches the font's dot.

The arms are built from smooth flared white tubes, lathed graphite joint barrels, clearcoat cyan caps, rubber-padded parallel fingers, and aluminum mounts. The tabletop is a 0.25 m / 0.05 m blue graph-paper grid on a 4k canvas texture. The wall, baseboard grain, and leaf shadows are also canvas textures, so there are no external image files. Lighting is a shadow-casting key light (4096 shadow map), a cool fill, and a PMREM environment for the clearcoat and brushed metal; renderer exposure is 1.04 with environment intensity 0.48.

`src/render.mjs` renders frames deterministically in headless Chromium with Metal WebGL. Frame `i` is always `t = i / 30`; the canvas is captured as JPEG at 96 quality and encoded with x264 at CRF 16, limited-range BT.709.

The sound is synthesized from the trajectory in `scripts/make_audio.py`: servo voices follow joint speed, filtered clicks mark grip and release events, a low pad carries the room, and a four-note D-major chime lands when the last O touches the table.

## run it yourself

```zsh
npm install
node src/test-ik.js          # solver checks + Jacobian finite-difference check
node src/plan.js             # builds src/trajectory.json (420 frames)
node scripts/export_layout.mjs
node scripts/verify_trajectory.mjs
node scripts/audit_geometry.mjs   # real arm vertices vs tabletop + letter boxes
node src/render.mjs --times=0,6.6,13.9 --out=previews --prefix=look --w=1280 --h=720
node src/render.mjs --all --out=frames --prefix=f --w=1920 --h=1080 --quality=96 --workers=2
python3 scripts/make_audio.py
ffmpeg -i out/audio.wav -af loudnorm=I=-17:TP=-1.5:LRA=9 -ar 48000 out/audio_master.wav
scripts/encode.sh out/ahsan-foo-robot-sort.mp4 out/audio_master.wav frames
```

`scripts/build.sh` runs the whole chain, including the HUD cut.

## files

- `src/config.js`: arm geometry, letter layout, scatter, colors, timings, camera path.
- `src/ik.js`: FK, 6D pose error, damped least-squares solver.
- `src/plan.js`: phase timeline, letter attachment, validation.
- `src/trajectory.json`: solved per-frame joint angles, jaw values, and letter poses.
- `src/environment.js`: table, wall, gantry, textures, lights.
- `src/robot-model.js`: procedural arm asset with exposed pivots.
- `src/letters.js`: font loading, extrusion, period disc, materials.
- `src/scene.js`: scene assembly, camera path, deterministic frame renderer.
- `src/render.mjs`: headless Chromium frame capture.
- `scripts/`: font conversion, audio, HUD overlay, geometry audit, QA, encode.
- `out/`: final videos, poster, audio wavs, `plan-report.md`, `geometry-audit.log`, `build.log`.
- `previews/qa/`: final contact sheet and key frames from the encoded cuts; `previews/environment-preview.png` and `previews/robot-preview.png` are asset checks.

## what i'd change

The arms are stylized: 5 DOF, no dynamics, and letters balance upright on their own because a 5.2 cm thick extrusion has a wide enough footprint to look plausible. The solver itself has no idea about gravity, torque limits, or collisions. Clearance is checked after solving: `plan.js` tests links and the gripper against letters and the table, and `scripts/audit_geometry.mjs` walks every vertex of the real arm meshes against the letter boxes and tabletop on all 420 frames. For a real cell I'd add a 6th wrist joint, a collision-aware planner, and at least one extra camera angle.
