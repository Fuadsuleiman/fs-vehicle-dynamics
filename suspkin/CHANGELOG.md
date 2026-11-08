# Changelog

Dated, newest first. Changes to an output definition are flagged **[output definition]**.

## 0.1.0 (2026-11-08): phase 0 and phase 1a (solver core)

- Package skeleton, README, conventions summary, theory-deviation log.
- Hardpoint file format `suspkin.hardpoints/1` and a validating loader.
- Theory reference test cases and reader scripts copied into `tests/reference/` and run under pytest.
- Constraint library of s06, the point-coordinate corner (double wishbone, push/pullrod to a rocker, damper,
  rack or fixed toe link), Algorithm N, Algorithm C, velocity and acceleration solves, the closed-form oracle.
- Minimal wheel outputs **[output definition]**: wheel centre, spin axis, disc contact point P and locked
  P_k, camber, toe, caster, KPI, scrub, trail, half-track change, wheel recession, damper length.
