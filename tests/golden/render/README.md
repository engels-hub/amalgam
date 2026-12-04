# Render golden images (S10 RND-09)

PNG goldens of small `amg-render` scenes, checked by `amg_testkit::assert_render_golden!` from
`crates/amg-render/tests/golden.rs` (tests `gpu_golden_*`, run by CI's `golden` job on WARP).

- **Generated on WARP**, the CI backend (pinned `Microsoft.Direct3D.WARP` 1.0.20, the DLL that
  `.github/actions/install-warp` puts next to the test binaries). Bless locally with that DLL
  copied into `<target>/debug` and `<target>/debug/deps`:

  ```sh
  AMG_BLESS=1 AMG_WGPU_BACKEND=warp cargo nextest run -p amg-render -E 'test(golden_) & not test(camera_shift)'
  ```

  Blessing is refused when `CI` is set or `AMG_WGPU_BACKEND` is not `warp`. Review the changed
  PNGs before committing them.
- **Thresholds** (design note `viewport-rendering.md` §15): a pixel mismatches when a channel
  differs by more than 3; a case fails when more than 0.1 % of the pixels mismatch or any
  channel differs by more than 48.
- **On failure** `<case>_actual.png` and `<case>_diff.png` are written to
  `<target>/render-diff/` (diff: mismatches red, above 48 yellow, the rest dimmed).
- Local DX12 runs use the same thresholds. A case a hardware adapter cannot match is marked
  `warp_only` (`assert_render_golden!(case, img, warp_only)`); none is today (RTX 5060 Ti:
  at most 4 pixels, 0.009 %, beyond the per-channel tolerance).
- Images are 240x180 and plain git binaries (`.gitattributes` keeps PNG out of git-LFS); keep
  new cases that small.
