// OpenSubdiv oracle for amg-subd fixtures (S09 FRM-01, docs/notes/subd-modeling.md §2).
//
// Reads cages in a small text format from a file, refines each one uniformly with
// OpenSubdiv's Far layer (double precision primvars) and writes, per level, the refined
// points, the refined faces and the limit positions and tangents of the level's vertices.
// The Rust side (`cargo run -p amg-subd --features osd-oracle --bin osd-fixtures`) writes the
// input, runs this program and turns its output into the JSON fixtures under
// `testdata/subd/osd/`. Never part of a normal build.
//
// Input (whitespace separated, one cage after another):
//   cage <name>
//   options <boundary: 0 edge-only, 1 edge-and-corner> <crease: 0 uniform, 1 chaikin>
//           <triangles: 0 catmark, 1 smooth>
//   levels <max level>
//   verts <n>  then n lines "x y z"
//   faces <n>  then n lines "k i0 .. ik-1"
//   creases <n> then n lines "a b sharpness"
//   corners <n> then n lines "v sharpness"
//   end
// Output, per cage:
//   cage <name>
//   level <k> <vertex count> <face count>
//   p x y z            (vertex count lines: refined points)
//   f k i0 .. ik-1     (face count lines)
//   l x y z t1x t1y t1z t2x t2y t2z   (vertex count lines: limit position, tangents)
//   end

#include <opensubdiv/far/primvarRefiner.h>
#include <opensubdiv/far/topologyDescriptor.h>
#include <opensubdiv/far/topologyRefinerFactory.h>

#include <cstdio>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

using namespace OpenSubdiv;

struct Vec3 {
    double x = 0, y = 0, z = 0;
    void Clear(void* = nullptr) { x = y = z = 0; }
    void AddWithWeight(Vec3 const& s, double w) {
        x += w * s.x;
        y += w * s.y;
        z += w * s.z;
    }
};

struct Cage {
    std::string name;
    int boundary = 1, crease = 0, triangles = 0, levels = 3;
    std::vector<Vec3> verts;
    std::vector<int> faceSizes, faceVerts;
    std::vector<int> creasePairs;
    std::vector<float> creaseWeights;
    std::vector<int> cornerVerts;
    std::vector<float> cornerWeights;
};

static bool readCage(std::istream& in, Cage& c) {
    std::string tag;
    if (!(in >> tag)) return false;
    if (tag != "cage") throw std::runtime_error("expected 'cage', got " + tag);
    in >> c.name;
    while (in >> tag) {
        if (tag == "end") return true;
        if (tag == "options") {
            in >> c.boundary >> c.crease >> c.triangles;
        } else if (tag == "levels") {
            in >> c.levels;
        } else if (tag == "verts") {
            int n;
            in >> n;
            c.verts.resize(n);
            for (auto& v : c.verts) in >> v.x >> v.y >> v.z;
        } else if (tag == "faces") {
            int n;
            in >> n;
            for (int i = 0; i < n; ++i) {
                int k;
                in >> k;
                c.faceSizes.push_back(k);
                for (int j = 0; j < k; ++j) {
                    int v;
                    in >> v;
                    c.faceVerts.push_back(v);
                }
            }
        } else if (tag == "creases") {
            int n;
            in >> n;
            for (int i = 0; i < n; ++i) {
                int a, b;
                float s;
                in >> a >> b >> s;
                c.creasePairs.push_back(a);
                c.creasePairs.push_back(b);
                c.creaseWeights.push_back(s);
            }
        } else if (tag == "corners") {
            int n;
            in >> n;
            for (int i = 0; i < n; ++i) {
                int v;
                float s;
                in >> v >> s;
                c.cornerVerts.push_back(v);
                c.cornerWeights.push_back(s);
            }
        } else {
            throw std::runtime_error("unknown tag " + tag);
        }
    }
    throw std::runtime_error("unexpected end of input in cage " + c.name);
}

static std::unique_ptr<Far::TopologyRefiner> makeRefiner(Cage const& c, int level) {
    Sdc::Options opts;
    opts.SetVtxBoundaryInterpolation(c.boundary ? Sdc::Options::VTX_BOUNDARY_EDGE_AND_CORNER
                                                : Sdc::Options::VTX_BOUNDARY_EDGE_ONLY);
    opts.SetCreasingMethod(c.crease ? Sdc::Options::CREASE_CHAIKIN
                                    : Sdc::Options::CREASE_UNIFORM);
    opts.SetTriangleSubdivision(c.triangles ? Sdc::Options::TRI_SUB_SMOOTH
                                            : Sdc::Options::TRI_SUB_CATMARK);
    Far::TopologyDescriptor d;
    d.numVertices = (int)c.verts.size();
    d.numFaces = (int)c.faceSizes.size();
    d.numVertsPerFace = c.faceSizes.data();
    d.vertIndicesPerFace = c.faceVerts.data();
    d.numCreases = (int)c.creaseWeights.size();
    d.creaseVertexIndexPairs = c.creasePairs.data();
    d.creaseWeights = c.creaseWeights.data();
    d.numCorners = (int)c.cornerWeights.size();
    d.cornerVertexIndices = c.cornerVerts.data();
    d.cornerWeights = c.cornerWeights.data();
    using Factory = Far::TopologyRefinerFactory<Far::TopologyDescriptor>;
    std::unique_ptr<Far::TopologyRefiner> r(
        Factory::Create(d, Factory::Options(Sdc::SCHEME_CATMARK, opts)));
    if (!r) throw std::runtime_error("TopologyRefinerFactory failed for " + c.name);
    if (level > 0) {
        Far::TopologyRefiner::UniformOptions u(level);
        u.fullTopologyInLastLevel = true;
        r->RefineUniform(u);
    }
    return r;
}

static void writeLevel(FILE* out, Cage const& c, int level) {
    auto r = makeRefiner(c, level);
    std::vector<Vec3> cur = c.verts;
    Far::PrimvarRefinerReal<double> pr(*r);
    for (int k = 1; k <= level; ++k) {
        std::vector<Vec3> next(r->GetLevel(k).GetNumVertices());
        Vec3 const* src = cur.data();
        Vec3* dst = next.data();
        pr.Interpolate(k, src, dst);
        cur.swap(next);
    }
    Far::TopologyLevel const& lv = r->GetLevel(level);
    int nv = lv.GetNumVertices(), nf = lv.GetNumFaces();
    std::vector<Vec3> lim(nv), t1(nv), t2(nv);
    Vec3 const* src = cur.data();
    Vec3* dPos = lim.data();
    Vec3* dT1 = t1.data();
    Vec3* dT2 = t2.data();
    pr.Limit(src, dPos, dT1, dT2);
    std::fprintf(out, "level %d %d %d\n", level, nv, nf);
    for (auto const& p : cur) std::fprintf(out, "p %.17g %.17g %.17g\n", p.x, p.y, p.z);
    for (int f = 0; f < nf; ++f) {
        Far::ConstIndexArray fv = lv.GetFaceVertices(f);
        std::fprintf(out, "f %d", fv.size());
        for (int i = 0; i < fv.size(); ++i) std::fprintf(out, " %d", fv[i]);
        std::fprintf(out, "\n");
    }
    for (int v = 0; v < nv; ++v) {
        std::fprintf(out, "l %.17g %.17g %.17g %.17g %.17g %.17g %.17g %.17g %.17g\n", lim[v].x,
                     lim[v].y, lim[v].z, t1[v].x, t1[v].y, t1[v].z, t2[v].x, t2[v].y, t2[v].z);
    }
}

int main(int argc, char** argv) {
    if (argc != 3) {
        std::fprintf(stderr, "usage: osd_oracle <input.txt> <output.txt>\n");
        return 2;
    }
    try {
        std::ifstream in(argv[1]);
        if (!in) throw std::runtime_error(std::string("cannot open ") + argv[1]);
        FILE* out = std::fopen(argv[2], "w");
        if (!out) throw std::runtime_error(std::string("cannot create ") + argv[2]);
        Cage c;
        while (readCage(in, c)) {
            std::fprintf(out, "cage %s\n", c.name.c_str());
            for (int level = 0; level <= c.levels; ++level) writeLevel(out, c, level);
            std::fprintf(out, "end\n");
            c = Cage();
        }
        std::fclose(out);
    } catch (std::exception const& e) {
        std::fprintf(stderr, "osd_oracle: %s\n", e.what());
        return 1;
    }
    return 0;
}
