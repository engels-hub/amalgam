# TiGL curve networks (test data only)

Profile / guide curve networks for the `amg-nurbs` Gordon-surface tests (S20 KH-15,
`crates/amg-nurbs/tests/gordon_tigl.rs`). Each folder holds `profiles.brep` and `guides.brep`
(OCCT BRep text format, one B-spline edge per curve).

- **Source:** TiGL, <https://github.com/DLR-SC/tigl>, directory
  `tests/TestData/CurveNetworks/`, branch `main` at commit
  `d6a562c63a6bae8dfebeaa14a3afa67df9270d17` (fetched 2026-11-30). Copied verbatim, only the
  `profiles.brep` / `guides.brep` files (the `*_intersections.mat` regression files are not
  used).
- **Copyright:** German Aerospace Center (DLR) and the TiGL contributors.
- **Licence:** Apache License 2.0, full text in [`LICENSE-APACHE-2.0.txt`](LICENSE-APACHE-2.0.txt).
  No changes were made to the files.
- **Reference:** M. Siggel, J. Kleinert, T. Stollenwerk, R. Maierl, "TiGL: an open source
  computational geometry library for parametric aircraft design", *Math. Comput. Sci.* 13
  (2019).

TiGL's own test (`testctiglbsplinealgorithms.cpp`, `GordonSurface`) builds these networks with a
spatial tolerance of 3e-4 (model units) and checks the intersections with 1e-3: the curves meet
only to about that accuracy, which bounds how closely any surface can reproduce all of them.
