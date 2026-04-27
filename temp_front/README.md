# temp_front

Purpose:
- Show the warning logic currently used by the control front-end in a focused page.

Included page:
- `web/index.html`

How to run from project root:

```powershell
python -m http.server 8092 --bind 0.0.0.0 --directory "d:\04_projects\STM32"
```

Open:

```text
http://<your-ip>:8092/temp_front/web/index.html
```

What is mirrored from current code:
- IK reachability (`inverseKinematics` style check: `minReach <= dist <= maxReach`)
- IK error tone thresholds (`error/40` with 0.42 and 0.75 breakpoints)
- Pseudo-FEA badge thresholds (`maxRatio < 0.45 / < 0.8 / >= 0.8`)
- Guard clamp (`clampByGuard`)
- Auto-pivot skip gate (`shiftMm > maxAutoShiftMm`)
- Trend warn-line mapping (`error/40`, `maxRatio`, `deformation/18` with warn line at normalized 1.0)
