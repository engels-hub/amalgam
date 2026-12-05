# Python parity scripts (S18 SCR-11)

Python scripts that rebuild reference designs through the `amalgam` API, run by
`amg-cli run` (CPython embedded, the `amalgam` module built in) or by any CPython >= 3.12 with
the wheel installed. They are the regression net of the Python API: when a feature dialog, the
generated feature API (SCR-02), selectors (SCR-09) or sketches (SCR-10) change, a script breaks.

| Script | What it rebuilds | Checked by |
|---|---|---|
| `sol29_bracket.py` | SOL-29's self-made Fusion stand-in (`amg-features/tests/solid_fusion/selfmade.rs`), with `--boss-top`, `--bore`, `--broken` for its variants | `golden_scr11_parity_bracket`: same `design.json` (blake3, `meta.uuid` masked) and volumes within 1e-12 as the Rust script; `golden_scr11_python_bracket_matches_the_step_of_the_rust_bracket`: SOL-29's STEP harness |
| `sol29_recompute50.py` | SOL-29's 50-feature bench part (`amg-features/tests/solid_recompute/part.rs`); `--edits` re-checks width edits, `--bench N` times N first-sketch edits (Done-when 4) | `golden_scr11_parity_recompute_50` |
| `s04_*.py` | S04 golden designs (SOL-01, -03, -04, -05, -06, -07), each compared with `tests/golden/solid/<case>.toml` by the script itself | `golden_scr11_s04_rebuilds` |
| `fusion/<name>.py` | Python twins of the owner's Fusion designs (`$AMG_TESTDATA_DIR/fusion/<name>.step`) | `golden_scr11_owner_fusion_designs` (skipped without the folder) |

The tests are in `crates/amg-cli/tests/scripts.rs` (features `python`, `occt`); the CI `golden`
job runs them (every test there is `golden_*`).

## Running

```sh
# one script, with the embedded interpreter
cargo run -p amg-cli --features python,occt -- run tests/scripts/s04_sol05_fillet_chamfer.py
# every golden script test
cargo nextest run -p amg-cli --features python,occt -E 'test(golden_)'
# the Python-side recompute budget of the 50-feature part (release build)
cargo run --release -p amg-cli --features python,occt -- run tests/scripts/sol29_recompute50.py -- --bench 15
```

The `python` feature links `python3.dll`: a CPython >= 3.12 must be on `PATH`.

## Writing a script

- Common options (`_scripts.py`): `--out <file.amg>` saves the design, `--report <file.json>`
  writes body metrics and timings. Golden scripts call `_scripts.check_goldens(...)`, which
  raises `AssertionError` (exit 1 with a traceback) on a mismatch.
- Name it `s04_<wp>_<topic>.py` (golden rebuilds) or `sol29_<name>.py` (a twin of a Rust
  parity script, with a parity test in `scripts.rs`); `golden_scr11_scripts_list_is_complete`
  fails on other names. Helper modules start with `_`.
- Use the generated feature API (`doc.features.solid.extrude(...)`), sketches and selectors.
  A twin reproduces the Rust script's data exactly, including values a Rust constructor sets
  that the dialog leaves at its default (`Shell::inside` sets the outside thickness too) and
  selection keys (`_scripts.keyed`: Rust scripts number their picks 1, 2, ...; the API gives
  key 0, "position + 1").
- Picks by "nearest centroid" use `_scripts.nearest` (first on a tie, Rust `min_by`) or
  `_scripts.nearest_largest` (the 50-feature part's rule).
