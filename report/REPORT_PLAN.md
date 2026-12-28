# Report plan: Spacecraft ADCS mini-thesis

Two deliverables from one body of content:

1. **Markdown version** (`report/REPORT.md`) -- a plain repo file, not
   published as an artifact/shareable page. Reads naturally on GitHub,
   free length, links back into the repo's own `results/*.png` and
   `ATTITUDE_ESTIMATION_NOTES.md`.
2. **IEEE two-column PDF** (`report/latex/`) -- a self-contained, printable
   technical paper for an interview packet. Standard `IEEEtran` conference
   class, no affiliation block (name only on the title page).

Same source material, different compression ratios: the Markdown version can
stay close to the README's voice; the LaTeX version has to fit a hard page
budget, so it's a distilled subset, not a reflow of the same prose.

## Recommended length: 7-8 pages (IEEEtran, 10pt, two-column)

Reasoning: `IEEEtran` conference format runs roughly 1300-1500 words of body
text per page once a page's worth of figures/equations is subtracted. This
project has three substantial technical threads (MEKF formulation + 3
findings, sensor/FDC design tradeoffs, reaction-wheel actuation + the
mass/inertia unification case study) plus system architecture and results --
that's naturally an 8-10 page paper if every subsystem got full treatment.
Targeting 7-8 pages forces the right cut, enabled by pushing derivations to
appendices (see below) and keeping the main body to brief framing + stated
results: a 4-5 page paper would read as a surface skim of a portfolio piece;
10+ pages is past what an interviewer reads end-to-end before a conversation.

## Structure: brief front/back matter, results in-body, derivations in appendices

Main body sections **state what was done and what was found**, each with its
plot/table inline; they do not re-derive the math. Every section that has a
derivation behind it links forward to the appendix that holds it.

### Main body

1. **Abstract** (~120-150 words) -- one paragraph: the project's claim is
   that a from-scratch ADCS stack can be used to probe where standard
   textbook assumptions (df=3 NIS, Mahalanobis optimality, single-sensor
   fault detection) break down, not just to reach a working demo.
2. **Introduction** (~250-350 words) -- three-problem framing (estimate /
   decide / actuate), contributions as a short bullet list, one sentence
   pointing to the appendices for full derivations.
3. **System Architecture** (brief) -- the estimation-control-allocation-
   actuation loop; **Fig. 1: system block diagram** (new, TikZ).
4. **Attitude Estimation** (results, not derivation) -- one short paragraph
   framing the MEKF (propagate/update/reset, MRP error-state), then straight
   into the 3 headline findings as subsections, each: 1-2 sentence
   statement + its existing `results/*.png` plot, no re-derivation inline:
   - 4.1 NIS consistency, E[NIS]=2 not 3 -> full derivation in Appendix A
   - 4.2 Mahalanobis vs. Euclidean FDC gate -> full analysis in Appendix B
   - 4.3 Persistent bias and two-sensor redundancy -> full worked example
     in Appendix C
5. **Reaction-Wheel Actuation** (results) -- pyramid allocation and
   saturation stated in one paragraph (equation referenced, not derived) +
   **Fig. 2: reaction-wheel pyramid geometry** (new, TikZ); the mass/inertia
   mismatch-and-fix case study as a short results paragraph -> full case
   study in Appendix D.
6. **Mission-Mode Integration Results** -- estimation-error and
   control-tracking numbers from the unified-parameters run (placeholder
   table first, see below).
7. **Conclusion** (~150-200 words) -- what was shown, 1 line each on the
   2 already-identified next steps (NEES/NIS Monte Carlo consistency project,
   planned MTB-desaturation merge).
8. **References** -- Crassidis & Markley, Wie, Andrews & Bilanow (TRMM).

### Appendices (derivations and detailed analysis)

- **Appendix A -- NIS Degrees of Freedom.** `H = [v̂×]` rank-2 null space
  derivation, why E[NIS]=2 not 3, connection to the Kalman gain's exact-zero
  row.
- **Appendix B -- Mahalanobis vs. Euclidean Gate, Full Analysis.** The
  `S⁻¹` inverse-variance-weighting argument, the df=2 and null-axis-projection
  attempts that didn't close the gap, why Euclidean was kept.
- **Appendix C -- Persistent Bias and Cross-Sensor Observability.** The
  single-sensor NIS-blindness argument in full, the two-sensor worked
  example table, the rotation-invariant dot-product cross-calibration idea
  (proposed, not implemented).
- **Appendix D -- Reaction-Wheel Allocation, Saturation, and the
  Mass/Inertia Unification Case Study.** Pseudoinverse allocation derivation,
  the saturation-direction bug and fix, the ~2000-4000x inertia mismatch
  discovery and re-grounding of wheel sizing.
- **Appendix E -- MEKF Formulation.** Full propagate/predict/update/reset
  equations (quaternion kinematics, MRP error state, EKF gain), moved out of
  the main body entirely.

## Figures: reused vs. new (TikZ)

| Figure | Source | Notes |
|---|---|---|
| 3 findings plots (Sec. 4) | `results/*.png`, as-is | Generated from real test runs; don't redraw these in TikZ -- they're data, not diagrams |
| Fig. 1 System block diagram | **New, TikZ** | Sensors -> MEKF -> controller -> allocation -> wheels -> plant -> back to sensors |
| Fig. 2 Reaction-wheel pyramid | **New, TikZ** | 4 wheel spin axes in body frame |
| (optional, Appendix E) MEKF signal-flow | **New, TikZ**, appendix only | propagate / predict / update / reset loop -- moved out of main body since it supports the derivation, not the stated result |
| Mission-mode animation (GIF) | n/a in PDF | Markdown version only -- GIF doesn't belong in a static PDF; reference the repo link instead |

(Dropped the separate "null-space geometry" figure from the original
proposal -- Appendix A's derivation covers it in equations; a 5th TikZ figure
isn't worth the added page budget given the 7-8 page target.)

## Tables: placeholders first

Every numeric table (mission-mode integration results, two-sensor NIS
redundancy table, etc.) gets written with placeholder values first
(`[TBD]` / representative structure) so the structure and framing can be
reviewed before pulling in the real numbers from `ATTITUDE_ESTIMATION_NOTES.md`
and this session's logs. No table gets real numbers until the structure is
approved.

## Proposed file layout

```
report/
├── REPORT_PLAN.md       # this file
├── REPORT.md             # markdown mini-thesis
└── latex/
    ├── main.tex          # IEEEtran document (body + appendices)
    ├── refs.bib
    └── figures/
        ├── tikz/         # Figs. 1-2 (+ optional appendix figure) as standalone .tex
        └── results/      # copies of the 3 reused results/*.png
```
