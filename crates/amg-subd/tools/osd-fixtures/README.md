# OpenSubdiv oracle (amg-subd test fixtures)

`osd_oracle.cpp` is a small C++ program that reads a cage in a line-based text format, refines
it with OpenSubdiv's `Far::TopologyRefiner` / `PrimvarRefinerReal<double>` and prints every
level's points, faces and limit positions/tangents with 17 significant digits. The Rust tool
`tools/osd_fixtures.rs` (feature `osd-oracle`) writes the inputs, runs this program and stores
the results as JSON in `testdata/subd/osd/`. `tests/osd_fixtures.rs` compares `amg-subd` with
them (S09 FRM-01 Done-when 1).

It is a **test oracle only**: it is never linked into Amalgam, never built by cargo or CI, and
no OpenSubdiv code is committed to the repository. OpenSubdiv is under the Modified Apache 2.0
licence (Apache 2.0 with a trademark clause); see `THIRD_PARTY.md`.

## Rebuilding the fixtures

Use OpenSubdiv **v3.6.0** (tag `v3_6_0`). Build outside the repository and not on `C:`:

```sh
cmake -S crates/amg-subd/tools/osd-fixtures -B G:/amalgam-tools/osd-oracle-build \
      -DOSD_SRC=G:/amalgam-tools/opensubdiv-3.6.0
cmake --build G:/amalgam-tools/osd-oracle-build --config Release -j 3
cargo run -p amg-subd --features osd-oracle --bin osd-fixtures -- \
      G:/amalgam-tools/osd-oracle-build/Release/osd_oracle.exe
```

Only the CPU `sdc`, `vtr` and `far` sources are compiled (no GPU back-ends, no CMake install of
OpenSubdiv). MSVC uses `/fp:precise`; the fixture comparison tolerance (1e-12 × bbox diagonal)
absorbs compiler rounding differences, so regenerating with another compiler is fine.

## Input format

```text
cage
options <EdgeOnly|EdgeAndCorner> <Uniform|Chaikin> <Catmark|Smooth>
levels <n>
verts <count>
<x> <y> <z>          (one line per vertex)
faces <count>
<k> <v0> ... <vk-1>  (one line per face)
creases <count>
<a> <b> <sharpness>
corners <count>
<v> <sharpness>
end
```

Output per level `k`: `level k nv nf`, then `p x y z` refined points, `f k v...` faces, and
`l x y z tx ty tz sx sy sz` limit position and the two first-derivative tangents.
