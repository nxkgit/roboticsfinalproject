# Next steps (updated 2026-12-12)

Read `CLAUDE.md` and `docs/DOT_DRAWING_HANDOFF.md` first. This is the ordered to-do list; the handoff has the details.

## State
- On `main`: base shape drawing (sim-tested), paper drawing with the arm (sim only), and the **floor dot drawing** on the
  Jetson: marker setup, dot shapes (`square`, `triangle`, `star`, `smiley`, ...), the web page `ui/` and the setup wizard.
- Real robot: setup, line, square, triangle, star and smiley all worked (user-tested 2026-12-12) at the default press of 7 mm.

## Hard rules
- Ask before moving the real base or arm (see `CLAUDE.md`). Gripper: small steps, only when asked.
- Repo is public: no passwords, IPs, keys, personal data.

## Steps
1. With the user at the robot: `bash scripts/run_ui.sh`, **Re-run marker setup**, then draw a shape. If dots miss, adjust
   `--press` by 1 mm (both `arm/marker_dot.py` and `src/dot_shape.py` defaults) or re-run `arm/press_ladder.py`.
2. More shapes: add a `shapes/*.yaml` (multi-stroke with `move`/`dot`, see the README "Shape format"), an entry in `SHAPES` in
   `ui/server.py` and an icon in `ui/index.html`. If a run stops with `servo read-back failed`, see the handoff.
3. Strengthen the "still holding" preflight (handoff 2) and add a one-dot test drop before a shape.
4. Speed: 30-60 s per shape is the user's goal; current 90-110 s. Ideas are in the handoff.
5. Course work not related to dots: lab mapping worksheet (`CLAUDE.md`), arm drawing on paper on the real arm.

## Report back
End each stage with a short summary: what ran, what failed, what you changed, and what you need from the user.
