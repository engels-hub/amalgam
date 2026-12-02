// Silhouette curves of faces seen along a direction (S04 R-S04-4, SOL-22): the curves on a face
// where its normal is perpendicular to the view direction (the contour generator of a parallel
// projection). Used by silhouette_section and silhouette_tool (occt_extract.cpp).
//
// - Planes have none (a plane seen edge-on is all silhouette, which splits nothing).
// - Spheres: the great circle normal to the direction, exact.
// - Cylinders: the two rulings where the radial direction is normal to the view, exact, over the
//   face's extent along the axis (none when seen along the axis).
// - Everything else (cones, tori, B-splines, surfaces of revolution and extrusion, offsets): the
//   zero set of g(u, v) = n̂ · d traced over the face's UV box (slightly enlarged where the surface
//   allows) with marching squares on a grid, every grid crossing solved to machine precision on
//   its grid line, a Newton-projected point added between neighbours, and each polyline
//   interpolated by a 2D B-spline that becomes an edge on the surface (pcurve exact, 3D curve
//   built by BRepLib within 1e-7). Periodic directions that the face spans wrap, so a loop around
//   a seam stays one edge.
//
// The edges are untrimmed: they reach past the face's boundary (to the enlarged UV box, or the
// face's box along a cylinder axis). Callers trim them with the face (BRepAlgoAPI_Splitter).

#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <utility>
#include <vector>

#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepLib.hxx>
#include <BRepTools.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <Geom2dAPI_Interpolate.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom_Surface.hxx>
#include <NCollection_HArray1.hxx>
#include <Standard_Failure.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Ax2.hxx>
#include <gp_Circ.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Dir.hxx>
#include <gp_Lin.hxx>
#include <gp_Pnt2d.hxx>
#include <gp_Sphere.hxx>
#include <gp_Vec.hxx>

namespace amg::occt::silhouette {

// Grid cells per direction: at least BASE, more for B-spline surfaces with many spans.
constexpr int GRID_BASE = 64;
constexpr int GRID_PER_SPAN = 6;
constexpr int GRID_MAX = 240;
// The UV box is enlarged by this fraction of its size where the surface allows.
constexpr double MARGIN = 0.02;

// g(u, v) = n̂ · d on one surface.
class Field {
public:
  Field(const BRepAdaptor_Surface &s, const gp_Dir &d, double du, double dv)
      : s_(s), d_(d), du_(du), dv_(dv) {}

  double operator()(double u, double v) const {
    gp_Pnt p;
    gp_Vec su;
    gp_Vec sv;
    s_.D1(u, v, p, su, sv);
    gp_Vec n = su.Crossed(sv);
    double m = n.Magnitude();
    if (m < 1e-12 * (su.Magnitude() * sv.Magnitude() + 1e-300)) {
      // A degenerate point (a pole): the normal of a point just inside.
      const double v2 = v + (v < s_.FirstVParameter() + 0.5 * (s_.LastVParameter() -
                                                               s_.FirstVParameter())
                                 ? 1e-7 * dv_
                                 : -1e-7 * dv_);
      s_.D1(u, v2, p, su, sv);
      n = su.Crossed(sv);
      m = n.Magnitude();
      if (m == 0.0) {
        return 0.0;
      }
    }
    return n.Dot(gp_Vec(d_)) / m;
  }

  // The gradient of g by central differences.
  std::pair<double, double> grad(double u, double v) const {
    const double hu = 1e-6 * du_;
    const double hv = 1e-6 * dv_;
    return {((*this)(u + hu, v) - (*this)(u - hu, v)) / (2.0 * hu),
            ((*this)(u, v + hv) - (*this)(u, v - hv)) / (2.0 * hv)};
  }

private:
  const BRepAdaptor_Surface &s_;
  gp_Dir d_;
  double du_;
  double dv_;
};

// The root of g on the segment a → b (g(a) and g(b) of opposite signs), Illinois false
// position to machine precision.
inline gp_Pnt2d root_on(const Field &g, gp_Pnt2d a, double ga, gp_Pnt2d b, double gb) {
  double ta = 0.0;
  double tb = 1.0;
  int side = 0;
  double t = 0.5;
  for (int it = 0; it < 100; ++it) {
    t = (ta * gb - tb * ga) / (gb - ga);
    if (!(t > ta && t < tb)) {
      t = 0.5 * (ta + tb);
    }
    if (tb - ta < 1e-15) {
      break;
    }
    const gp_Pnt2d p(a.X() + t * (b.X() - a.X()), a.Y() + t * (b.Y() - a.Y()));
    const double gt = g(p.X(), p.Y());
    if (gt == 0.0) {
      break;
    }
    if ((gt > 0.0) == (gb > 0.0)) {
      tb = t;
      gb = gt;
      if (side == -1) {
        ga *= 0.5;
      }
      side = -1;
    } else {
      ta = t;
      ga = gt;
      if (side == 1) {
        gb *= 0.5;
      }
      side = 1;
    }
  }
  return gp_Pnt2d(a.X() + t * (b.X() - a.X()), a.Y() + t * (b.Y() - a.Y()));
}

// `p` moved onto g = 0 along the gradient (Newton). False when it does not converge close by.
inline bool project(const Field &g, gp_Pnt2d &p, double reach) {
  gp_Pnt2d q = p;
  for (int it = 0; it < 12; ++it) {
    const double gv = g(q.X(), q.Y());
    if (std::abs(gv) < 1e-15) {
      break;
    }
    const auto [gu, gw] = g.grad(q.X(), q.Y());
    const double n2 = gu * gu + gw * gw;
    if (!(n2 > 0.0) || !std::isfinite(n2)) {
      return false;
    }
    q = gp_Pnt2d(q.X() - gv * gu / n2, q.Y() - gv * gw / n2);
    if (q.Distance(p) > reach) {
      return false;
    }
  }
  if (std::abs(g(q.X(), q.Y())) > 1e-10) {
    return false;
  }
  p = q;
  return true;
}

struct Range {
  double u0, u1, v0, v1;
  bool u_wrap, v_wrap; // the box spans a whole period
};

// The face's UV box, enlarged by MARGIN where the surface allows; a periodic direction the face
// spans is one whole period.
inline Range uv_range(const TopoDS_Face &face, const BRepAdaptor_Surface &s) {
  Range r{};
  BRepTools::UVBounds(face, r.u0, r.u1, r.v0, r.v1);
  const auto widen = [](double &a, double &b, bool periodic, double period, double lo, double hi,
                        bool &wrap) {
    if (periodic && b - a >= period * (1.0 - 1e-9)) {
      b = a + period;
      wrap = true;
      return;
    }
    const double m = MARGIN * (b - a);
    a -= m;
    b += m;
    if (!periodic) {
      a = std::max(a, lo);
      b = std::min(b, hi);
    } else if (b - a >= period) {
      b = a + period;
      wrap = true;
    }
  };
  widen(r.u0, r.u1, s.IsUPeriodic(), s.IsUPeriodic() ? s.UPeriod() : 0.0, s.FirstUParameter(),
        s.LastUParameter(), r.u_wrap);
  widen(r.v0, r.v1, s.IsVPeriodic(), s.IsVPeriodic() ? s.VPeriod() : 0.0, s.FirstVParameter(),
        s.LastVParameter(), r.v_wrap);
  return r;
}

inline int cells(int spans) {
  return std::clamp(GRID_BASE + GRID_PER_SPAN * std::max(0, spans - 1), GRID_BASE, GRID_MAX);
}

// One polyline of the zero set in UV, and whether it closes on itself.
struct Polyline {
  std::vector<gp_Pnt2d> pts;
  bool closed = false;
};

// The zero set of g over `r` by marching squares, as polylines of exact crossings.
inline std::vector<Polyline> march(const Field &g, const Range &r, int nu, int nv) {
  const double hu = (r.u1 - r.u0) / nu;
  const double hv = (r.v1 - r.v0) / nv;
  const auto node = [&](int i, int j) { return gp_Pnt2d(r.u0 + i * hu, r.v0 + j * hv); };
  std::vector<double> val(static_cast<std::size_t>(nu + 1) * (nv + 1));
  const auto at = [&](int i, int j) -> double & {
    return val[static_cast<std::size_t>(j) * (nu + 1) + i];
  };
  for (int j = 0; j <= nv; ++j) {
    for (int i = 0; i <= nu; ++i) {
      const gp_Pnt2d p = node(i, j);
      double gv = g(p.X(), p.Y());
      if (gv == 0.0) {
        gv = 1e-300; // zeros count as positive
      }
      at(i, j) = gv;
    }
  }
  if (r.u_wrap) {
    for (int j = 0; j <= nv; ++j) {
      at(nu, j) = at(0, j);
    }
  }
  if (r.v_wrap) {
    for (int i = 0; i <= nu; ++i) {
      at(i, nv) = at(i, 0);
    }
  }
  // Crossing ids: horizontal edge (i, j)-(i+1, j) = 2 * (j * (nu + 1) + i), vertical
  // (i, j)-(i, j+1) = that + 1. Wrapped columns/rows map onto the first.
  const auto h_id = [&](int i, int j) -> std::int64_t {
    if (r.v_wrap && j == nv) {
      j = 0;
    }
    return 2 * (static_cast<std::int64_t>(j) * (nu + 1) + i);
  };
  const auto v_id = [&](int i, int j) -> std::int64_t {
    if (r.u_wrap && i == nu) {
      i = 0;
    }
    return 2 * (static_cast<std::int64_t>(j) * (nu + 1) + i) + 1;
  };
  std::map<std::int64_t, gp_Pnt2d> point;
  const auto crossing = [&](std::int64_t id, int i0, int j0, int i1, int j1) {
    if (point.count(id) == 0) {
      point[id] = root_on(g, node(i0, j0), at(i0, j0), node(i1, j1), at(i1, j1));
    }
  };
  std::map<std::int64_t, std::vector<std::int64_t>> next;
  const auto link = [&](std::int64_t a, std::int64_t b) {
    next[a].push_back(b);
    next[b].push_back(a);
  };
  for (int j = 0; j < nv; ++j) {
    for (int i = 0; i < nu; ++i) {
      const bool s00 = at(i, j) > 0.0;
      const bool s10 = at(i + 1, j) > 0.0;
      const bool s11 = at(i + 1, j + 1) > 0.0;
      const bool s01 = at(i, j + 1) > 0.0;
      std::array<std::int64_t, 4> e{};
      std::array<bool, 4> has{};
      // bottom, right, top, left
      if (s00 != s10) {
        e[0] = h_id(i, j);
        crossing(e[0], i, j, i + 1, j);
        has[0] = true;
      }
      if (s10 != s11) {
        e[1] = v_id(i + 1, j);
        crossing(e[1], i + 1, j, i + 1, j + 1);
        has[1] = true;
      }
      if (s01 != s11) {
        e[2] = h_id(i, j + 1);
        crossing(e[2], i, j + 1, i + 1, j + 1);
        has[2] = true;
      }
      if (s00 != s01) {
        e[3] = v_id(i, j);
        crossing(e[3], i, j, i, j + 1);
        has[3] = true;
      }
      const int n = has[0] + has[1] + has[2] + has[3];
      if (n == 2) {
        std::int64_t a = -1;
        for (int k = 0; k < 4; ++k) {
          if (has[k]) {
            if (a < 0) {
              a = e[k];
            } else {
              link(a, e[k]);
            }
          }
        }
      } else if (n == 4) {
        const gp_Pnt2d c(r.u0 + (i + 0.5) * hu, r.v0 + (j + 0.5) * hv);
        if ((g(c.X(), c.Y()) > 0.0) == s00) {
          link(e[0], e[1]);
          link(e[2], e[3]);
        } else {
          link(e[0], e[3]);
          link(e[1], e[2]);
        }
      }
    }
  }
  // Walk the chains: open ones from their ends first, then the loops.
  std::vector<Polyline> out;
  std::map<std::int64_t, bool> used;
  const auto walk = [&](std::int64_t start) {
    Polyline line;
    std::int64_t prev = -1;
    std::int64_t cur = start;
    while (true) {
      used[cur] = true;
      line.pts.push_back(point[cur]);
      std::int64_t step = -1;
      for (std::int64_t n : next[cur]) {
        if (n != prev && !used[n]) {
          step = n;
          break;
        }
      }
      if (step < 0) {
        for (std::int64_t n : next[cur]) {
          if (n == start && n != prev && line.pts.size() > 2) {
            line.closed = true;
          }
        }
        break;
      }
      prev = cur;
      cur = step;
    }
    if (line.pts.size() >= 2) {
      out.push_back(std::move(line));
    }
  };
  for (const auto &[id, nb] : next) {
    if (nb.size() == 1 && !used[id]) {
      walk(id);
    }
  }
  for (const auto &[id, nb] : next) {
    if (!used[id]) {
      walk(id);
    }
  }
  return out;
}

// Unwraps periodic jumps along a polyline, adds a projected point between neighbours and drops
// points closer than `eps` (UV).
inline void refine(const Field &g, const Range &r, double period_u, double period_v,
                   Polyline &line) {
  std::vector<gp_Pnt2d> &p = line.pts;
  for (std::size_t i = 1; i < p.size(); ++i) {
    double u = p[i].X();
    double v = p[i].Y();
    if (r.u_wrap) {
      while (u - p[i - 1].X() > 0.5 * period_u) {
        u -= period_u;
      }
      while (p[i - 1].X() - u > 0.5 * period_u) {
        u += period_u;
      }
    }
    if (r.v_wrap) {
      while (v - p[i - 1].Y() > 0.5 * period_v) {
        v -= period_v;
      }
      while (p[i - 1].Y() - v > 0.5 * period_v) {
        v += period_v;
      }
    }
    p[i] = gp_Pnt2d(u, v);
  }
  const double eps = 1e-9 * std::max(r.u1 - r.u0, r.v1 - r.v0);
  std::vector<gp_Pnt2d> out;
  out.reserve(2 * p.size());
  const std::size_t n = p.size();
  const std::size_t segs = line.closed ? n : n - 1;
  for (std::size_t i = 0; i < segs; ++i) {
    const gp_Pnt2d &a = p[i];
    gp_Pnt2d b = p[(i + 1) % n];
    if (line.closed && i + 1 == n) {
      // The closing segment of a loop: back to the first point (shifted by whole periods).
      b = gp_Pnt2d(b.X() + (r.u_wrap ? std::round((a.X() - b.X()) / period_u) * period_u : 0.0),
                   b.Y() + (r.v_wrap ? std::round((a.Y() - b.Y()) / period_v) * period_v : 0.0));
    }
    if (out.empty() || out.back().Distance(a) > eps) {
      out.push_back(a);
    }
    gp_Pnt2d m((a.X() + b.X()) * 0.5, (a.Y() + b.Y()) * 0.5);
    if (a.Distance(b) > 4.0 * eps && project(g, m, a.Distance(b)) && m.Distance(a) > eps &&
        m.Distance(b) > eps) {
      out.push_back(m);
    }
  }
  if (!line.closed && (out.empty() || out.back().Distance(p.back()) > eps)) {
    out.push_back(p.back());
  }
  p = std::move(out);
}

// An edge on `surf` through the UV points: a periodic pcurve when `periodic` (a loop closed in
// UV), else an open one; `closed3d` makes both ends one vertex (a loop closed in 3D only, across
// a period). A null edge when OCCT can't build it.
inline TopoDS_Edge edge_through(const occ::handle<Geom_Surface> &surf,
                                const std::vector<gp_Pnt2d> &pts, bool periodic, bool closed3d) {
  if (pts.size() < 2 || (periodic && pts.size() < 3)) {
    return TopoDS_Edge();
  }
  try {
    occ::handle<NCollection_HArray1<gp_Pnt2d>> arr =
        new NCollection_HArray1<gp_Pnt2d>(1, static_cast<int>(pts.size()));
    for (std::size_t i = 0; i < pts.size(); ++i) {
      arr->SetValue(static_cast<int>(i) + 1, pts[i]);
    }
    Geom2dAPI_Interpolate interp(arr, periodic, 1e-12);
    interp.Perform();
    if (!interp.IsDone()) {
      return TopoDS_Edge();
    }
    const occ::handle<Geom2d_BSplineCurve> c2d = interp.Curve();
    const double t0 = c2d->FirstParameter();
    const double t1 = c2d->LastParameter();
    TopoDS_Edge edge;
    if (periodic || closed3d) {
      const gp_Pnt2d a = c2d->Value(t0);
      const TopoDS_Vertex v = BRepBuilderAPI_MakeVertex(surf->Value(a.X(), a.Y()));
      BRepBuilderAPI_MakeEdge maker(c2d, surf, v, v, t0, t1);
      if (!maker.IsDone()) {
        return TopoDS_Edge();
      }
      edge = maker.Edge();
    } else {
      BRepBuilderAPI_MakeEdge maker(c2d, surf, t0, t1);
      if (!maker.IsDone()) {
        return TopoDS_Edge();
      }
      edge = maker.Edge();
    }
    if (!BRepLib::BuildCurves3d(edge, 1e-7, GeomAbs_C2, 14, 400)) {
      return TopoDS_Edge();
    }
    return edge;
  } catch (const Standard_Failure &) {
    return TopoDS_Edge();
  }
}

// Closes loops that wrap a periodic direction: the polyline's ends differ by whole periods, so
// it is interpolated open with the first point repeated (shifted) at the end.
// Returns whether the line is closed in 3D only.
inline bool close_across_period(Polyline &line, const Range &r, double pu, double pv) {
  if (!line.closed || line.pts.size() < 2) {
    return false;
  }
  const gp_Pnt2d a = line.pts.front();
  const gp_Pnt2d b = line.pts.back();
  // After refine(), the last point is the one before the start (the closing segment's midpoint
  // or the last crossing); the unwrapped start lies one step beyond it.
  const double ku = r.u_wrap ? std::round((b.X() - a.X()) / pu) : 0.0;
  const double kv = r.v_wrap ? std::round((b.Y() - a.Y()) / pv) : 0.0;
  if (ku != 0.0 || kv != 0.0) {
    line.pts.emplace_back(a.X() + ku * pu, a.Y() + kv * pv);
    line.closed = false; // open in UV, closed in 3D
    return true;
  }
  return false;
}

// The silhouette edges of `face` seen along `d` (untrimmed; see the header comment).
inline std::vector<TopoDS_Edge> edges_of(const TopoDS_Face &face, const gp_Dir &d) {
  std::vector<TopoDS_Edge> out;
  const BRepAdaptor_Surface s(face, false);
  switch (s.GetType()) {
  case GeomAbs_Plane:
    return out;
  case GeomAbs_Sphere: {
    const gp_Sphere sp = s.Sphere();
    const gp_Circ c(gp_Ax2(sp.Location(), d), sp.Radius());
    out.push_back(BRepBuilderAPI_MakeEdge(c).Edge());
    return out;
  }
  case GeomAbs_Cylinder: {
    const gp_Cylinder cy = s.Cylinder();
    const gp_Dir a = cy.Axis().Direction();
    const gp_Vec side = gp_Vec(a).Crossed(gp_Vec(d));
    if (side.Magnitude() < 1e-9) {
      return out; // seen along the axis
    }
    const gp_Dir n(side);
    Bnd_Box box;
    BRepBndLib::Add(face, box, false);
    double x0 = 0.0, y0 = 0.0, z0 = 0.0, x1 = 0.0, y1 = 0.0, z1 = 0.0;
    box.Get(x0, y0, z0, x1, y1, z1);
    const gp_XYZ o = cy.Axis().Location().XYZ();
    double t0 = 1e300;
    double t1 = -1e300;
    for (int i = 0; i < 8; ++i) {
      const gp_XYZ corner((i & 1) ? x1 : x0, (i & 2) ? y1 : y0, (i & 4) ? z1 : z0);
      const double t = (corner - o).Dot(a.XYZ());
      t0 = std::min(t0, t);
      t1 = std::max(t1, t);
    }
    const double m = 1.0 + 0.1 * (t1 - t0);
    for (double sign : {1.0, -1.0}) {
      const gp_Pnt p(o + n.XYZ() * (sign * cy.Radius()));
      out.push_back(BRepBuilderAPI_MakeEdge(gp_Lin(p, a), t0 - m, t1 + m).Edge());
    }
    return out;
  }
  default:
    break;
  }
  const Range r = uv_range(face, s);
  if (!(r.u1 > r.u0) || !(r.v1 > r.v0)) {
    return out;
  }
  const int nu = cells(s.GetType() == GeomAbs_BSplineSurface ? s.NbUKnots() : 1);
  const int nv = cells(s.GetType() == GeomAbs_BSplineSurface ? s.NbVKnots() : 1);
  const Field g(s, d, r.u1 - r.u0, r.v1 - r.v0);
  const double pu = s.IsUPeriodic() ? s.UPeriod() : 0.0;
  const double pv = s.IsVPeriodic() ? s.VPeriod() : 0.0;
  TopLoc_Location loc;
  const occ::handle<Geom_Surface> surf = BRep_Tool::Surface(face, loc);
  const occ::handle<Geom_Surface> placed =
      loc.IsIdentity() ? surf
                       : occ::handle<Geom_Surface>::DownCast(surf->Transformed(loc.Transformation()));
  for (Polyline &line : march(g, r, nu, nv)) {
    refine(g, r, pu, pv, line);
    const bool closed3d = close_across_period(line, r, pu, pv);
    const TopoDS_Edge e = edge_through(placed, line.pts, line.closed, closed3d);
    if (!e.IsNull()) {
      out.push_back(e);
    }
  }
  return out;
}

} // namespace amg::occt::silhouette
