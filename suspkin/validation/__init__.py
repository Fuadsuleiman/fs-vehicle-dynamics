"""Validation and cross-tool verification adapters for public sources (not part of the installed package).

- ``validation.chrono``: Project Chrono::Vehicle JSON templates (BSD-3) -> suspkin hardpoint / axle documents.
- ``validation.metrics``: Oberkampf & Roy validation metrics (s11 Routes A and C) for a model curve against a
  measured mean with a +-2 sigma band.
- ``validation.knapczyk``: Knapczyk & Maniowski (2006) knuckle pose (delta, gamma, phi) from a solved suspkin pose.
- ``validation.race``: the RACE Software double-wishbone demo hardpoints (third-party published values, used for
  comparison only) -> suspkin, and the KPI evaluation.

Downloaded files are untrusted data: every reader here parses text, nothing is executed or imported from them.
"""
