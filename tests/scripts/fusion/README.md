# Python twins of the owner's Fusion designs (S18 SCR-11, S04 SOL-29)

One script per owner design: `<name>.py` rebuilds `$AMG_TESTDATA_DIR/fusion/<name>.step`
(folder layout and the per-design notes: `crates/amg-features/tests/solid_fusion/README.md`).
A script takes `--out <file.amg>` (see `../_scripts.py`; put `sys.path.insert(0, <parent>)`
before `import _scripts` if you use the helpers) and saves the finished design there.

`golden_scr11_owner_fusion_designs` (`crates/amg-cli/tests/scripts.rs`) runs each script
through `amg-cli run`, loads the saved design and compares it with the STEP export through
SOL-29's harness: volume and area within 1e-4 relative, bbox within 1e-3 mm, same number of
solids. It skips when `AMG_TESTDATA_DIR` is unset or has no `fusion/` folder. A STEP file
without a script is listed (a failure only with `AMG_REQUIRE_TESTDATA=1`).

No owner design has been supplied yet (S04 open question 1), so there are no scripts here and
SOL-29's Rust `DESIGNS` list is empty too. The whole path is exercised without private data by
`golden_scr11_python_bracket_matches_the_step_of_the_rust_bracket` (`../sol29_bracket.py`
against a STEP written from the Rust bracket).
