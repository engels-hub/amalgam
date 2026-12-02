# Public IGES samples (test data only, IO-07)

Five IGES files from open-source projects. `amg-io`'s `tests/iges_exchange.rs` imports them
(S12 IO-07 Done-when 1), and `amg-ui`'s `tests/io_step.rs` drops one into the app. They are
never compiled, linked or shipped. Each file was copied verbatim: no changes, CRLF line endings
as published. `.gitattributes` here stores them in git-LFS, byte for byte.

| File | Bytes | SHA-256 | Source | Licence |
|---|---|---|---|---|
| `bearing.iges` | 1 284 903 | `e148b6f4240694049c8a2b894dc9f7c74113bb8991e5a12a5dead160fb9f0106` | Open CASCADE Technology, `data/iges/bearing.iges` | LGPL-2.1 with the OCCT exception |
| `hammer.iges` | 1 038 825 | `b62fb4823e109737b56ba2fd18e2d10ecd988776cb16262d59f3e1784feb0a65` | Open CASCADE Technology, `data/iges/hammer.iges` | LGPL-2.1 with the OCCT exception |
| `D150WithGuides_wing.igs` | 85 212 | `2a06b239db07c44d6678f9d721f653d733833494c28915e3d095ae0838d63c55` | TiGL, `tests/TestData/export/D150WithGuides_wing.igs` | Apache-2.0 |
| `D150WithGuides_fuselage.igs` | 3 662 415 | `36fd3a1c72dd82d996f6028d8d82fdd62a7e531474d5cbe5139458b09f627f82` | TiGL, `tests/TestData/export/D150WithGuides_fuselage.igs` | Apache-2.0 |
| `example_45_faces.iges` | 293 888 | `97f433978ec486d1be8e9386a68b57d51b76d1fa304fd074e8a75e3767a7d471` | pythonocc-core, `test/test_io/example_45_faces.iges` | LGPL-3.0 |

Where each file comes from:

- **Open CASCADE Technology (OCCT):** <https://github.com/Open-Cascade-SAS/OCCT>, branch
  `master` at commit `4dbfdcc448c0b3e565488afcd626c84483172db9`, fetched 2026-12-02. The
  sample models ship in OCCT's source tree. Copyright Open CASCADE SAS and the original authors
  (Matra Datavision). Licence: GNU LGPL 2.1 with the Open CASCADE exception, full texts in
  [`LICENSE-LGPL-2.1.txt`](LICENSE-LGPL-2.1.txt) and
  [`OCCT_LGPL_EXCEPTION.txt`](OCCT_LGPL_EXCEPTION.txt). This is the same licence as the OCCT
  library the app links (THIRD_PARTY.md).
- **TiGL:** <https://github.com/DLR-SC/tigl>, branch `main` at commit
  `d6a562c63a6bae8dfebeaa14a3afa67df9270d17`, fetched 2026-12-02. This is the same commit as the
  curve networks in `testdata/kernel/loft/tigl/`. These files are TiGL's IGES exports of the
  D150 test aircraft. Copyright German Aerospace Center (DLR) and the TiGL contributors.
  Licence: Apache License 2.0, full text in [`LICENSE-APACHE-2.0.txt`](LICENSE-APACHE-2.0.txt).
- **pythonocc-core:** <https://github.com/tpaviot/pythonocc-core>, branch `master` at commit
  `d36fdbca551be2eb42ba60da6c9d00556e86513f`, fetched 2026-12-02. This is the test file of its
  IGES reader tests, written by OCCT 6.9. Copyright Thomas Paviot and the pythonocc
  contributors. Licence: GNU LGPL 3.0, the repository's `LICENSE` copied to
  [`LICENSE-LGPL-3.0.txt`](LICENSE-LGPL-3.0.txt) (it supplements the GPL 3.0,
  <https://www.gnu.org/licenses/gpl-3.0.txt>).

Left out on purpose:
- pythonocc-core's `sunglasses_lens.igs` names a third-party service bureau as its origin, so
  its licence is unclear.
- pythonocc-demos' IGES files: that repository declares no licence.
- FreeCAD-library's IGES parts: they have no clear per-file licence.

What the files are, as read by OCCT 8.0.1 (all in mm; none holds a closed solid entity, so
they come in as surface bodies):

| File | Content |
|---|---|
| `bearing.iges` | A ball bearing: 1 body of 213 trimmed faces (healing applies 319 fixes) |
| `hammer.iges` | A hammer: 1 body of 45 trimmed faces (15 fixes) |
| `D150WithGuides_wing.igs` | TiGL's D150 wing: 1 body of 8 B-spline faces |
| `D150WithGuides_fuselage.igs` | TiGL's D150 fuselage: 1 body of 238 faces. The largest file, used for the progress and cancel tests |
| `example_45_faces.iges` | 45 single-face bodies (healing fixes 22 of them) |
