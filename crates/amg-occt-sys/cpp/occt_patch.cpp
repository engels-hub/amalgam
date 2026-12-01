// Surface repair (R-S04-9, used by S04 SOL-27): an N-sided patch over a closed boundary
// (`BRepOffsetAPI_MakeFilling`, or a plane when the boundary is planar and only connected) and
// face orientation reversal. Declarations and categories are in occt_shim.hxx.
//
// Both ops run on private copies (category C): the filling reads the support faces' pcurves of
// copied boundary edges, and the reversal rebuilds the shells and compounds of a copy (adding the
// callers' TShapes to new containers would clear their `Free` flag).

#include "amg-occt-sys/cpp/occt_history.hxx"
#include "amg-occt-sys/cpp/occt_shim.hxx"

#include "amg-occt-sys/src/bridge.rs.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <BRepAdaptor_Curve.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepOffsetAPI_MakeFilling.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <GeomAbs_Shape.hxx>
#include <NCollection_HSequence.hxx>
#include <NCollection_IndexedDataMap.hxx>
#include <NCollection_List.hxx>
#include <Precision.hxx>
#include <ShapeAnalysis_FreeBounds.hxx>
#include <Standard_ConstructionError.hxx>
#include <TopAbs_ShapeEnum.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Iterator.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Pnt.hxx>

namespace amg::occt {

namespace {

using namespace history;

// An error that amg-brep reports as `InvalidInput` (same prefix as occt_blend.cpp).
constexpr const char *INVALID = "invalid: ";

[[noreturn]] void fail(const std::string &message) {
  throw Standard_ConstructionError(message.c_str());
}

// The distance between a point and a shape (edge or vertex).
double distance_to(const gp_Pnt &p, const TopoDS_Shape &s) {
  BRepExtrema_DistShapeShape d(BRepBuilderAPI_MakeVertex(p).Vertex(), s);
  if (!d.IsDone() || d.NbSolution() == 0) {
    return Precision::Infinite();
  }
  return d.Value();
}

// Three points of an edge: its ends and its parametric middle.
std::vector<gp_Pnt> edge_points(const TopoDS_Edge &e) {
  BRepAdaptor_Curve c(e);
  const double a = c.FirstParameter();
  const double b = c.LastParameter();
  return {c.Value(a), c.Value(0.5 * (a + b)), c.Value(b)};
}

// The result edge (1-based in `out`) that runs along `e` within `tol`; 0 when none.
int matching_edge(const TopoDS_Edge &e, const ShapeMap &out, double tol) {
  if (BRep_Tool::Degenerated(e)) {
    return 0;
  }
  const std::vector<gp_Pnt> pts = edge_points(e);
  for (int i = 1; i <= out.Extent(); ++i) {
    const TopoDS_Edge &o = TopoDS::Edge(out(i));
    if (BRep_Tool::Degenerated(o)) {
      continue;
    }
    bool all = true;
    for (const gp_Pnt &p : pts) {
      if (distance_to(p, o) > tol) {
        all = false;
        break;
      }
    }
    // Both ways, so an input edge does not match a longer result edge it only lies on.
    if (all) {
      for (const gp_Pnt &p : edge_points(o)) {
        if (distance_to(p, e) > tol) {
          all = false;
          break;
        }
      }
    }
    if (all) {
      return i;
    }
  }
  return 0;
}

// The result vertex (1-based) within `tol` of `v`; 0 when none.
int matching_vertex(const TopoDS_Vertex &v, const ShapeMap &out, double tol) {
  const gp_Pnt p = BRep_Tool::Pnt(v);
  for (int i = 1; i <= out.Extent(); ++i) {
    if (BRep_Tool::Pnt(TopoDS::Vertex(out(i))).Distance(p) <= tol) {
      return i;
    }
  }
  return 0;
}

// The one closed wire of `edges` (planar case), or a null wire.
TopoDS_Wire one_closed_wire(const std::vector<TopoDS_Edge> &edges, double tol) {
  occ::handle<NCollection_HSequence<TopoDS_Shape>> seq = new NCollection_HSequence<TopoDS_Shape>();
  for (const TopoDS_Edge &e : edges) {
    seq->Append(e);
  }
  occ::handle<NCollection_HSequence<TopoDS_Shape>> wires =
      ShapeAnalysis_FreeBounds::ConnectEdgesToWires(seq, tol, false);
  if (wires.IsNull() || wires->Length() != 1) {
    return TopoDS_Wire();
  }
  const TopoDS_Wire w = TopoDS::Wire(wires->Value(1));
  if (!BRep_Tool::IsClosed(w)) {
    return TopoDS_Wire();
  }
  return w;
}

} // namespace

std::unique_ptr<OcOp> fill_patch_op(const OcShapeList &boundary, const OcShapeList &supports,
                                    std::uint8_t continuity, const ProgressSink &sink) {
  if (boundary.shapes.empty()) {
    fail(std::string(INVALID) + "the boundary has no edges");
  }
  // Private copies of the support faces; a boundary edge on one of them is taken from the copy
  // (it carries the pcurve the tangency constraint reads), any other edge is copied alone.
  std::vector<std::unique_ptr<BRepBuilderAPI_Copy>> face_copies;
  std::vector<ShapeMap> face_edges;
  for (const TopoDS_Shape &s : supports.shapes) {
    if (s.IsNull() || s.ShapeType() != TopAbs_FACE) {
      fail(std::string(INVALID) + "a support is not a face");
    }
    face_copies.push_back(std::make_unique<BRepBuilderAPI_Copy>(s, true, false));
    ShapeMap m;
    TopExp::MapShapes(s, TopAbs_EDGE, m);
    face_edges.push_back(std::move(m));
  }
  std::vector<std::unique_ptr<BRepBuilderAPI_Copy>> edge_copies;
  ShapeMap seen;
  // Per distinct input edge: the copied edge and its support face copy (null for none).
  std::vector<TopoDS_Edge> edges;
  std::vector<TopoDS_Face> faces;
  for (const TopoDS_Shape &s : boundary.shapes) {
    if (s.IsNull()) {
      fail(std::string(INVALID) + "a boundary shape is null");
    }
    for (TopExp_Explorer ex(s, TopAbs_EDGE); ex.More(); ex.Next()) {
      const TopoDS_Edge &e = TopoDS::Edge(ex.Current());
      if (BRep_Tool::Degenerated(e) || seen.Contains(e)) {
        continue;
      }
      seen.Add(e);
      TopoDS_Edge copy;
      TopoDS_Face face;
      for (std::size_t f = 0; f < face_edges.size() && continuity > 0; ++f) {
        if (face_edges[f].Contains(e)) {
          const NCollection_List<TopoDS_Shape> &img = face_copies[f]->Modified(e);
          if (!img.IsEmpty()) {
            copy = TopoDS::Edge(img.First());
            copy.Orientation(e.Orientation());
            face = TopoDS::Face(face_copies[f]->Shape());
          }
          break;
        }
      }
      if (copy.IsNull()) {
        edge_copies.push_back(std::make_unique<BRepBuilderAPI_Copy>(e, true, false));
        copy = TopoDS::Edge(edge_copies.back()->Shape());
      }
      edges.push_back(copy);
      faces.push_back(face);
    }
  }
  if (edges.empty()) {
    fail(std::string(INVALID) + "the boundary has no edges");
  }
  double tol = 1e-4;
  for (const TopoDS_Edge &e : edges) {
    tol = std::max(tol, 2.0 * BRep_Tool::Tolerance(e));
  }

  auto op = std::make_unique<OcOp>();
  TopoDS_Shape result;
  // The edges must chain into one closed loop (the filling would close a gap with a free edge).
  const TopoDS_Wire wire = one_closed_wire(edges, tol);
  if (wire.IsNull()) {
    op->errors.push_back(std::string(INVALID) + "the boundary edges don't form one closed loop");
    return op;
  }
  // A planar boundary with only positional continuity: a plane bounded by it (exact).
  if (continuity == 0) {
    try {
      BRepBuilderAPI_MakeFace mk(wire, true);
      if (mk.IsDone()) {
        result = mk.Face();
      }
    } catch (const Standard_Failure &) {
      result.Nullify();
    }
  }
  // The plate: energy criterion degree = constraint order + 2 (OCCT's recommendation), then a
  // denser discretisation with more iterations if that does not converge.
  struct Attempt {
    int degree;
    int points;
    int iterations;
  };
  const Attempt attempts[2] = {{continuity >= 2 ? 4 : 3, 15, 2}, {3, 30, 4}};
  std::string failure;
  for (const Attempt &a : attempts) {
    if (!result.IsNull()) {
      break;
    }
    try {
      BRepOffsetAPI_MakeFilling fill(a.degree, a.points, a.iterations);
      for (std::size_t i = 0; i < edges.size(); ++i) {
        const GeomAbs_Shape order = continuity >= 2 ? GeomAbs_G2 : GeomAbs_G1;
        if (faces[i].IsNull()) {
          fill.Add(edges[i], GeomAbs_C0, true);
        } else {
          fill.Add(edges[i], faces[i], order, true);
        }
      }
      fill.Build();
      if (progress_user_break(sink)) {
        op->cancelled = true;
        return op;
      }
      if (!fill.IsDone()) {
        failure = "the filling did not converge";
        continue;
      }
      result = fill.Shape();
      if (fill.G0Error() > 100.0 * tol) {
        op->warnings.push_back("the patch is " + std::to_string(fill.G0Error()) +
                               " mm off its boundary");
      }
    } catch (const Standard_Failure &f) {
      failure = format_failure(f);
      result.Nullify();
    }
  }
  if (result.IsNull() && !failure.empty()) {
    op->errors.push_back(failure);
    return op;
  }
  if (result.IsNull()) {
    op->errors.emplace_back("the filling gave no face");
    return op;
  }
  op->shape = result;

  // History per boundary operand: an edge is Modified into the patch edge running along it and
  // Generated into the patch face; a vertex is Modified into the coincident patch vertex.
  const Maps out(op->shape);
  Recorder rec(*op, out, true);
  const double match_tol = std::max(10.0 * tol, 1e-3);
  for (std::size_t o = 0; o < boundary.shapes.size(); ++o) {
    const auto operand = static_cast<std::uint16_t>(o);
    const Maps in(boundary.shapes[o]);
    for (int kind = 0; kind < 3; ++kind) {
      for (int i = 1; i <= in.m[kind].Extent(); ++i) {
        const TopoDS_Shape &s = in.m[kind](i);
        bool any = false;
        if (kind == 1) {
          const int j = matching_edge(TopoDS::Edge(s), out.m[1], match_tol);
          if (j != 0) {
            any |= rec.relation(operand, kind, i - 1, MODIFIED, {out.m[1](j)});
          }
          if (seen.Contains(s)) {
            any |= rec.relation(operand, kind, i - 1, GENERATED, {out.m[0](1)});
          }
        } else if (kind == 2) {
          const int j = matching_vertex(TopoDS::Vertex(s), out.m[2], match_tol);
          if (j != 0) {
            any |= rec.relation(operand, kind, i - 1, MODIFIED, {out.m[2](j)});
          }
        }
        if (!any) {
          rec.deleted(operand, kind, i - 1);
        }
      }
    }
  }
  return op;
}

namespace {

// `s` (a copy) rebuilt with the shells in `flip_shells` and the free faces in `flip_faces`
// reversed. Containers are rebuilt; the faces, edges and vertices stay the copy's.
TopoDS_Shape flipped(const TopoDS_Shape &s, const ShapeMap &flip_shells,
                     const ShapeMap &flip_faces) {
  const TopAbs_ShapeEnum t = s.ShapeType();
  if (t == TopAbs_SHELL && flip_shells.Contains(s)) {
    return s.Reversed();
  }
  if (t == TopAbs_FACE && flip_faces.Contains(s)) {
    return s.Reversed();
  }
  if (t != TopAbs_COMPOUND) {
    return s;
  }
  BRep_Builder b;
  TopoDS_Compound c;
  b.MakeCompound(c);
  for (TopoDS_Iterator it(s, false, false); it.More(); it.Next()) {
    b.Add(c, flipped(it.Value(), flip_shells, flip_faces));
  }
  c.Location(s.Location());
  c.Orientation(s.Orientation());
  return c;
}

} // namespace

std::unique_ptr<OcOp> reverse_faces_op(const OcShape &shape, const OcIndex &index,
                                       rust::Slice<const std::uint32_t> faces) {
  const TopoDS_Shape &input = shape.get();
  if (input.IsNull()) {
    fail(std::string(INVALID) + "the shape is null");
  }
  auto op = std::make_unique<OcOp>();
  BRepBuilderAPI_Copy copier(input, false, false);
  const TopoDS_Shape copy = copier.Shape();
  NCollection_IndexedDataMap<TopoDS_Shape, NCollection_List<TopoDS_Shape>, TopTools_ShapeMapHasher>
      shells_of;
  TopExp::MapShapesAndAncestors(copy, TopAbs_FACE, TopAbs_SHELL, shells_of);
  ShapeMap solid_faces;
  for (TopExp_Explorer ex(copy, TopAbs_SOLID); ex.More(); ex.Next()) {
    TopExp::MapShapes(ex.Current(), TopAbs_FACE, solid_faces);
  }
  ShapeMap flip_shells;
  ShapeMap flip_faces;
  for (const std::uint32_t f : faces) {
    if (f >= static_cast<std::uint32_t>(index.faces.Extent())) {
      fail(std::string(INVALID) + "face " + std::to_string(f) + " is out of range");
    }
    const NCollection_List<TopoDS_Shape> &img = copier.Modified(index.faces(static_cast<int>(f) + 1));
    if (img.IsEmpty()) {
      fail("reverse_faces: face " + std::to_string(f) + " has no copy");
    }
    const TopoDS_Shape &face = img.First();
    if (solid_faces.Contains(face)) {
      op->errors.push_back(std::string(INVALID) + "face " + std::to_string(f) +
                           " bounds a solid; only faces of surface bodies can be reversed");
      op->offending_operands.push_back(0);
      op->offending_kinds.push_back(0);
      op->offending_indices.push_back(f);
      return op;
    }
    const int k = shells_of.FindIndex(face);
    if (k != 0 && !shells_of(k).IsEmpty()) {
      flip_shells.Add(shells_of(k).First());
    } else {
      flip_faces.Add(face);
    }
  }
  op->shape = flipped(copy, flip_shells, flip_faces);
  record_operands(*op, {input}, source_of(copier), {}, false);
  return op;
}

} // namespace amg::occt
