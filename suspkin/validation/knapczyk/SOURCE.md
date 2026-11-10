# Knapczyk & Maniowski (2006): digitised rig results

- Paper: J. Knapczyk, M. Maniowski, "Elastokinematic modeling and study of five-rod suspension with subframe",
  Mechanism and Machine Theory 41 (2006) 1031-1047, doi:10.1016/j.mechmachtheory.2005.11.003. Elsevier, paywalled;
  the PDF is held by the team and is **not** committed. Only numbers read from two figures are stored here, for
  comparison, with this citation.
- `fig3_digitised.csv`: Fig. 3 (p.1036), kinematic rig (main spring removed, platform drives z, other platform
  freedoms released): measured mean of 3 repetitions ("+"), +-2 sigma (CI) bounds (dashed) and the authors' model
  curve (red, for reference) of o_x, o_y (mm), delta, gamma, phi (deg) against o_z (mm), 104 rows.
- `fig7_digitised.csv`: Fig. 7 (p.1043), elastokinematic rig (f_x on both wheels): mean regression line and +-2 sigma
  lines of the knuckle displacement x, y, z (mm), e_x, e_y, e_z (deg) against f_x, read at f_x = -1 kN.
- Method: `scripts/validation_knapczyk_digitise.py` on the figure rasters embedded in the PDF
  (`pdfimages -f 6 -l 6` and `-f 13 -l 13`), axis calibration from the tick marks; overlay checked by eye on 3x
  renders. Reading uncertainty about +-1 px: o_z +-0.7 mm, o_x +-0.17 mm, o_y +-0.15 mm, delta +-0.007 deg,
  gamma +-0.03 deg, phi +-0.06 deg (Fig. 3). One or two markers per panel hidden under the red model line are missing.
- Digitised 2026-11-10. These are values read from a figure, not published numbers: the paper prints no table of
  the rig results. The paper states the instrument uncertainty (95 %) as +-0.5, 1.0, 1.0 mm and +-0.1, 0.2, 0.1 deg
  (p.1035), smaller than the +-2 sigma bands of Fig. 3 for o_y and delta.
