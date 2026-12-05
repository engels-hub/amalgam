# External references for the GEN-04 SIMP goldens

S14 GEN-04 Done-when 2 compares `amg_topopt::opt::optimize` against the published educational
codes `top3d.m` and `top3D125.m`. The spec asks for GNU Octave runs; Octave is not installed on
the reference machine, so each code was ported statement by statement to numpy/scipy and the
port's output is committed here (S14 Refinement log, 2026-12-05).

**The ports themselves are kept outside the repository** for licence reasons: both originals
are distributed for educational use only (`top3D125.m` also says "the authors reserve all
rights"), which is not one of the licences ADR-012 allows. They live on the reference machine
in `G:/amalgam-tools/topopt-ref/` (`top3d.py`, `top3d125.py`; not in git). Whether they may be
committed is QUESTIONS #107. The tests only read the JSON outputs below.

| File | What |
|---|---|
| `top3d.py` (outside the repo) | Port of `top3d.m` (K. Liu, A. Tovar, SMO 50:1175–1196, 2014; https://www.top3d.app/, file from github.com/kliu99/Top3d release 1.0; header: "may be distributed and used for educational purposes") |
| `top3d_cantilever.json` | `python top3d.py` output: cantilever 60×20×4, vf 0.3, p 3, r 1.5, E_min 1e-6, top3d's stop rule (change < 0.01, 156 iterations) |
| `top3d125.py` (outside the repo) | Port of `top3D125.m` (F. Ferrari, O. Sigmund, SMO 62:2211–2228, 2020; DTU TopOpt group; header: "intended for educational purposes", "the authors reserve all rights") with the MBB half-beam boundary conditions |
| `top3d125_mbb.json` | `python top3d125.py` output: MBB half beam 96×32×16, vf 0.5, p 3, r 1.5, density filter (ft 1, zero padding 'D'), E_min 1e-6, 100 iterations |

The ports are test tooling, never linked into any Amalgam binary; each file's header lists its
deviations from the original, all outside the algorithm: E_min 1e-6 as a parameter (the
originals use 1e-9), the MBB half-beam boundary conditions in `top3D125`, LAPACK banded
Cholesky instead of `chol`, no plotting, and one extra FE solve of the final design.

Reproduce: get the ports from `G:/amalgam-tools/topopt-ref/` on the reference machine, or port
the published `.m` files again with the changes above. Then run them from that folder with
numpy ≥ 1.26 and scipy ≥ 1.13, writing the JSON here (times on the reference machine):

```
cd G:/amalgam-tools/topopt-ref
python top3d.py --out <repo>/tests/golden/topopt/ref/top3d_cantilever.json   # ~9 min
python top3d125.py --out <repo>/tests/golden/topopt/ref/top3d125_mbb.json    # ~87 min (163 k DOF banded Cholesky per iteration)
```

Results of `optimize` (CPU f64, OC, no projection, same iteration counts), checked by
`crates/amg-topopt/tests/opt.rs` and pinned in `../opt.toml`:

| Problem | Reference compliance / volume | `optimize` | Difference |
|---|---|---|---|
| top3d cantilever 60×20×4 | 2417.5547 / 0.299998 | 2416.9074 / 0.300000 | −0.027 % / +0.0005 % |
| top3D125 MBB half 96×32×16 | 3346.4876 / 0.500136 | 3347.1838 / 0.500000 | +0.021 % / −0.027 % |

top3D125's volume differs because it constrains the mean of the design variables, not of the
physical (filtered) densities.

Svanberg's MMA test problems (Done-when 1, `crates/amg-topopt/tests/mma.rs`) need no file: the
published optima are in the test (1987 cantilever beam f* = 1.340, x* = (6.016, 5.309, 4.494,
3.502, 2.153); 2007 toy problem x* = (2.0175, 1.7800, 1.2375)), cross-checked with scipy SLSQP
(f* = 1.3399563606 and 8.770245902792).
