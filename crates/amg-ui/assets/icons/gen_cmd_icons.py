"""Generates the UI-24 command icon set (crates/amg-ui/assets/icons/cmd/*.svg).

Style: 24x24, stroke 1.5 on currentColor, round caps/joins, no fill except the operation's
result, which is filled with currentColor at 35 % opacity. Dashed = removed / ghost / reference.
"""
import math
import os
import sys

OUT = sys.argv[1]
ICONS = {}

HEAD = ('<svg xmlns="http://www.w3.org/2000/svg" width="24" height="24" viewBox="0 0 24 24" '
        'fill="none" stroke="currentColor" stroke-width="1.5" stroke-linecap="round" '
        'stroke-linejoin="round">')
RES = 'fill="currentColor" fill-opacity=".35"'
SOLID = 'fill="currentColor" stroke="none"'
DASH = 'stroke-dasharray="2 2"'
THIN = 'stroke-width="1"'


def f(v):
    s = f"{v:.2f}".rstrip("0").rstrip(".")
    return "0" if s in ("-0", "") else s


def P(d, *attrs):
    a = " ".join(x for x in attrs if x)
    return f'<path d="{d}"{" " + a if a else ""}/>'


def M(pts, close=False):
    d = "M" + " L".join(f"{f(x)} {f(y)}" for x, y in pts)
    return d + (" Z" if close else "")


def poly(pts, *attrs, close=True):
    return P(M(pts, close), *attrs)


def line(x1, y1, x2, y2, *attrs):
    return P(f"M{f(x1)} {f(y1)} L{f(x2)} {f(y2)}", *attrs)


def dot(x, y, r=1.5):
    return f'<circle cx="{f(x)}" cy="{f(y)}" r="{f(r)}" {SOLID}/>'


def circle(x, y, r, *attrs):
    a = " ".join(x for x in attrs if x)
    return f'<circle cx="{f(x)}" cy="{f(y)}" r="{f(r)}"{" " + a if a else ""}/>'


def ellipse(x, y, rx, ry, *attrs):
    a = " ".join(x for x in attrs if x)
    return f'<ellipse cx="{f(x)}" cy="{f(y)}" rx="{f(rx)}" ry="{f(ry)}"{" " + a if a else ""}/>'


def head(x1, y1, x2, y2, s=2.6):
    """Arrow head at (x2, y2) pointing away from (x1, y1)."""
    a = math.atan2(y2 - y1, x2 - x1)
    l = (x2 - s * math.cos(a - 0.5), y2 - s * math.sin(a - 0.5))
    r = (x2 - s * math.cos(a + 0.5), y2 - s * math.sin(a + 0.5))
    return P(f"M{f(l[0])} {f(l[1])} L{f(x2)} {f(y2)} L{f(r[0])} {f(r[1])}")


def arrow(x1, y1, x2, y2, *attrs, s=2.6, both=False):
    out = line(x1, y1, x2, y2, *attrs) + head(x1, y1, x2, y2, s)
    if both:
        out += head(x2, y2, x1, y1, s)
    return out


def apt(cx, cy, r, deg):
    a = math.radians(deg)
    return cx + r * math.cos(a), cy - r * math.sin(a)


def arc(cx, cy, r, a0, a1, *attrs, ry=None):
    """Arc from angle a0 to a1 (degrees, counter-clockwise, y up)."""
    ry = r if ry is None else ry
    x0, y0 = cx + r * math.cos(math.radians(a0)), cy - ry * math.sin(math.radians(a0))
    x1, y1 = cx + r * math.cos(math.radians(a1)), cy - ry * math.sin(math.radians(a1))
    large = 1 if abs(a1 - a0) > 180 else 0
    sweep = 0 if a1 > a0 else 1
    return P(f"M{f(x0)} {f(y0)} A{f(r)} {f(ry)} 0 {large} {sweep} {f(x1)} {f(y1)}", *attrs)


def arc_arrow(cx, cy, r, a0, a1, *attrs, s=2.4):
    x1, y1 = apt(cx, cy, r, a1)
    step = -6 if a1 > a0 else 6
    xp, yp = apt(cx, cy, r, a1 + step)
    return arc(cx, cy, r, a0, a1, *attrs) + head(xp, yp, x1, y1, s)


# ---- 3D-ish building blocks (oblique: depth goes up-right by k, k) -------------------------

def box(x, y, w, h, k, front="", top="", side="", extra=""):
    """Oblique box; (x, y) = top-left of the front face."""
    fr = poly([(x, y), (x + w, y), (x + w, y + h), (x, y + h)], front, extra)
    tp = poly([(x, y), (x + k, y - k), (x + w + k, y - k), (x + w, y)], top, extra)
    sd = poly([(x + w, y), (x + w + k, y - k), (x + w + k, y + h - k), (x + w, y + h)], side, extra)
    return tp + sd + fr


def plane(x, y, w, d, k, *attrs):
    """Horizontal parallelogram; (x, y) = front-left corner, depth d up-right with slant k."""
    return poly([(x, y), (x + w, y), (x + w + k, y - d), (x + k, y - d)], *attrs)


def vplane(x, y, w, h, k, *attrs):
    """Vertical plane receding to the right: front edge at x from y to y+h."""
    return poly([(x, y), (x + w, y - k), (x + w, y - k + h), (x, y + h)], *attrs)


def plate(*attrs):
    return plane(2, 21, 15, 5, 5, *attrs)


def patch(x, y, w, h, n=2, *attrs):
    """Triangulated rectangle (n x n cells, one diagonal each)."""
    out = [poly([(x, y), (x + w, y), (x + w, y + h), (x, y + h)], *attrs)]
    for i in range(1, n):
        out.append(line(x + w * i / n, y, x + w * i / n, y + h, THIN))
        out.append(line(x, y + h * i / n, x + w, y + h * i / n, THIN))
    for i in range(n):
        for j in range(n):
            out.append(line(x + w * i / n, y + h * (j + 1) / n, x + w * (i + 1) / n, y + h * j / n, THIN))
    return "".join(out)


def tri(x, y, s, *attrs):
    """Upward triangle with base (x, y)-(x+s, y)."""
    return poly([(x, y), (x + s, y), (x + s / 2, y - s * 0.87)], *attrs)


def pencil(x, y, s=1.0):
    """Small pencil, tip at (x, y), pointing down-left."""
    pts = [(x, y), (x + 1.2 * s, y - 3.4 * s), (x + 5.6 * s, y - 7.8 * s), (x + 7.8 * s, y - 5.6 * s),
           (x + 3.4 * s, y - 1.2 * s)]
    return poly(pts) + line(x + 4.6 * s, y - 6.8 * s, x + 6.8 * s, y - 4.6 * s)


def cross_arrows(cx, cy, r, s=2.2):
    return (arrow(cx, cy, cx + r, cy, s=s) + arrow(cx, cy, cx - r, cy, s=s)
            + arrow(cx, cy, cx, cy - r, s=s) + arrow(cx, cy, cx, cy + r, s=s))


def page(x=5, y=3, w=12, h=17, fold=4):
    return poly([(x, y), (x + w - fold, y), (x + w, y + fold), (x + w, y + h), (x, y + h)]) + \
        P(f"M{f(x + w - fold)} {f(y)} V{f(y + fold)} H{f(x + w)}")


def floppy(x=3, y=3, s=18):
    k = s / 18
    return (poly([(x, y), (x + 14 * k, y), (x + s, y + 4 * k), (x + s, y + s), (x, y + s)])
            + poly([(x + 4 * k, y), (x + 4 * k, y + 5 * k), (x + 12 * k, y + 5 * k), (x + 12 * k, y)], close=False)
            + poly([(x + 3.5 * k, y + s), (x + 3.5 * k, y + 11 * k), (x + 14.5 * k, y + 11 * k), (x + 14.5 * k, y + s)], close=False))


def cyl(cx, top, bot, rx, ry, *attrs):
    return (ellipse(cx, top, rx, ry, *attrs)
            + P(f"M{f(cx - rx)} {f(top)} V{f(bot)} A{f(rx)} {f(ry)} 0 0 0 {f(cx + rx)} {f(bot)} V{f(top)}", *attrs))


def slot(x1, x2, y, r, *attrs):
    return P(f"M{f(x1)} {f(y - r)} H{f(x2)} A{f(r)} {f(r)} 0 0 1 {f(x2)} {f(y + r)} H{f(x1)} "
             f"A{f(r)} {f(r)} 0 0 1 {f(x1)} {f(y - r)} Z", *attrs)


def icon(name, *els):
    assert name not in ICONS, name
    ICONS[name] = "".join(els)


# ============================ app (framework) ============================================
icon("app-search", P("M3 5h11", THIN), P("M3 9h7", THIN), circle(15, 14, 5), line(18.6, 17.6, 21.5, 20.5))
icon("edit-undo", P("M9 14 4 9l5-5"), P("M4 9h10.5a5.5 5.5 0 0 1 0 11H12"))
icon("edit-redo", P("M15 14l5-5-5-5"), P("M20 9H9.5a5.5 5.5 0 0 0 0 11H12"))
icon("select-save-set", poly([(3, 3), (16, 3), (16, 16), (3, 16)], DASH), tri(5, 13, 6, RES),
     P("M14 11h6v10l-3-2.4-3 2.4z"))
icon("select-clear", poly([(3, 3), (19, 3), (19, 19), (3, 19)], DASH), line(8, 8, 14, 14), line(14, 8, 8, 14))
icon("file-new", page(4, 3, 12, 17), line(18, 13, 18, 21), line(14, 17, 22, 17))
icon("file-open", P("M3 19V5h6l2 2h8v3"), P("M3 19l3-9h16l-3 9z", RES))
icon("file-save", floppy())
icon("file-save-as", floppy(2, 2, 15), pencil(13, 22, 1.0))
icon("file-save-compact", floppy(2, 2, 15), arrow(22, 13, 18, 17, s=2), arrow(13, 22, 17, 18, s=2))
icon("file-close", page(4, 3, 12, 17), line(15, 15, 21, 21), line(21, 15, 15, 21))

# ============================ io ==========================================================
icon("io-insert-mesh", patch(9, 10, 12, 11, 2, RES), arrow(3, 3, 9.5, 9.5))
icon("io-export", page(3, 3, 11, 16), box(5.5, 11.5, 4.5, 4.5, 2), arrow(13, 15, 22, 15))
icon("io-canvas", poly([(2, 20), (7, 5), (22, 5), (17, 20)]), P("M5 17l4-5 3 3 2-2 3 4", RES),
     circle(16, 9, 1.6))
icon("io-canvas-calibrate", poly([(3, 3), (21, 3), (21, 15), (3, 15)]), P("M3 12l5-5 4 4 3-3 6 6", RES),
     arrow(4, 20, 20, 20, both=True, s=2.2), line(4, 17.5, 4, 22.5, THIN), line(20, 17.5, 20, 22.5, THIN))

# ============================ inspect =====================================================
icon("inspect-measure", line(3, 8, 3, 20, THIN), line(21, 8, 21, 20, THIN), arrow(5, 14, 19, 14, both=True, s=2.4),
     dot(3, 20), dot(21, 20), P("M7 4h10", THIN), P("M9 6V4M12 6V4M15 6V4", THIN))
icon("inspect-properties", box(3, 9, 12, 12, 5), circle(9, 15, 3),
     P("M9 12v6M6 15h6", THIN), P("M9 12a3 3 0 0 1 3 3H9z", SOLID), P("M9 18a3 3 0 0 1-3-3h3z", SOLID))
icon("inspect-section", box(3, 9, 12, 12, 5),
     poly([(9, 9), (14, 4), (14, 16), (9, 21)], RES), line(9, 9, 9, 21), P("M20 2v15", DASH))
icon("inspect-section-stats", poly([(3, 4), (11, 4), (11, 12), (3, 12)], RES),
     P("M13 21H3"), P("M5 21v-4M9 21v-6M13 21v-3M17 21V9M21 21v-7"))
icon("inspect-interference", poly([(3, 8), (14, 8), (14, 19), (3, 19)]),
     poly([(10, 4), (21, 4), (21, 15), (10, 15)]), poly([(10, 8), (14, 8), (14, 15), (10, 15)], RES))
icon("inspect-draft", poly([(4, 21), (20, 21), (16.5, 9), (7.5, 9)], RES), arrow(12, 15, 12, 2.5, s=2.4),
     P("M4 21L2.8 17M20 21l1.2-4", THIN))
icon("inspect-curvature", P("M2 20C5 8 19 8 22 20"), P("M6.2 13.8C9.5 11.4 14.5 11.4 17.8 13.8", RES),
     P("M2 20h20", THIN), line(12, 4, 12, 10.5, DASH))
icon("inspect-accessibility", poly([(2, 10), (8, 10), (8, 16), (16, 16), (16, 10), (22, 10), (22, 22), (2, 22)]),
     poly([(8, 16), (16, 16), (16, 19), (8, 19)], RES), arrow(12, 2, 12, 13, s=2.4))
icon("inspect-component-colors", box(2, 12, 8, 8, 3, RES, RES, RES), box(11, 12, 8, 8, 3),
     box(7, 4, 6, 5, 2, SOLID))

# ============================ materials ===================================================
# MAT-03: Physical Material (a material ball with its shaded lower half, on a plinth).
icon("materials-physical", circle(12, 10, 7.5), P("M19.5 10a7.5 7.5 0 0 1-15 0a7.5 3 0 0 0 15 0z", RES),
     P("M8.2 7.2a4.5 4.5 0 0 1 3.3-2.2", THIN), poly([(9, 17.2), (15, 17.2), (16.5, 21), (7.5, 21)]))

# ============================ params ======================================================
icon("params-show", P("M3 6h18M3 12h18", THIN), circle(8, 6, 2, RES), circle(15, 12, 2, RES),
     line(3, 16, 3, 21, THIN), line(21, 16, 21, 21, THIN), arrow(5, 18.5, 19, 18.5, both=True, s=2.2))

# ============================ mesh ========================================================
icon("mesh-analysis", patch(3, 3, 12, 12, 2), circle(16, 16, 4.5, RES), line(19.3, 19.3, 22, 22))
icon("mesh-combine", patch(2, 4, 11, 11, 2), patch(9, 10, 11, 11, 2, RES))
icon("mesh-convert", patch(2, 6, 8, 12, 2), arrow(11.5, 12, 15.5, 12, s=2),
     P("M17 6c4 0 5 3 5 6s-1 6-5 6", RES))
icon("mesh-erase-fill", poly([(3, 4), (21, 4), (21, 20), (3, 20)]), line(3, 20, 12, 4, THIN),
     line(12, 4, 21, 20, THIN), poly([(8, 13), (16, 13), (12, 20)], RES), line(8, 13, 3, 4, THIN),
     line(16, 13, 21, 4, THIN), line(8, 13, 16, 13, DASH))
icon("mesh-face-groups", patch(3, 3, 18, 18, 3), poly([(3, 3), (9, 3), (3, 9)], RES),
     poly([(15, 21), (21, 21), (21, 15)], RES), poly([(9, 9), (15, 9), (15, 15), (9, 15)], RES))
icon("mesh-plane-cut", patch(5, 12, 12, 9, 2), patch(5, 2, 12, 7, 1, DASH), plane(2, 11, 17, 3, 3, RES))
icon("mesh-reduce", tri(2, 20, 10, THIN), P("M4.5 15.65L7 20L9.5 15.65Z", THIN), arrow(12.5, 14, 15.5, 14, s=2),
     tri(16, 20, 6))
icon("mesh-remesh", patch(3, 3, 18, 18, 3), arc_arrow(12, 12, 3.5, 60, 330, s=2))
icon("mesh-repair", patch(3, 3, 18, 18, 2), poly([(12, 12), (21, 12), (12, 3)], RES, DASH),
     P("M14 16l2 2 4-5", 'stroke-width="2"'))
icon("mesh-reverse-normal", plane(3, 13, 13, 5, 5, RES), arrow(11, 10, 11, 21), line(11, 10, 11, 3, DASH),
     arc_arrow(17, 6, 3, 200, -20, s=1.8))
icon("mesh-separate", patch(2, 9, 8, 8, 1, RES), patch(14, 9, 8, 8, 1), arrow(8, 5, 3, 5, s=2), arrow(16, 5, 21, 5, s=2))
icon("mesh-shell", circle(12, 12, 9), circle(12, 12, 5.5, DASH),
     *[line(*apt(12, 12, 5.5, a), *apt(12, 12, 9, a + 22), THIN) for a in range(0, 360, 45)],
     P("M3 12a9 9 0 0 1 18 0h-3.5a5.5 5.5 0 0 0-11 0z", RES))
icon("mesh-smooth", P("M3 9l3-4 3 5 3-5 3 6 3-5 3 3", THIN), P("M3 19c3-5 6-5 9-2s6 3 9-2", RES))
icon("mesh-soft-move", line(2, 20, 22, 20, DASH, THIN), P("M2 20c5 0 6-9 10-9s5 9 10 9", RES), arrow(12, 9, 12, 2))
icon("mesh-wrap", P("M12 3c5 0 9 3 9 8s-4 10-9 10-9-5-9-10 4-8 9-8z", RES), tri(6, 15, 5, THIN),
     poly([(12, 9), (17, 9), (17, 15), (12, 15)], THIN))

# ============================ manufacture (am) ===========================================
icon("am-new-setup", plate(RES), line(17, 3, 17, 11), line(13, 7, 21, 7))
icon("am-add-bodies", plate(), box(6, 11, 6, 6, 3, RES, RES, RES), line(19, 2, 19, 8), line(16, 5, 22, 5))
icon("am-remove-items", plate(), box(6, 11, 6, 6, 3, DASH), line(16, 3, 22, 9), line(22, 3, 16, 9))
icon("am-edit-machine", P("M3 21V3h14v18"), line(3, 7, 17, 7), poly([(8, 7), (12, 7), (10, 11)], RES),
     line(3, 18, 17, 18), pencil(13, 21.5, 1.0))
icon("am-place-face-down", plate(), box(7, 4, 6, 5, 3, "", "", RES), arrow(10, 11, 10, 15, s=2),
     plane(7, 19, 6, 2, 2, RES))
icon("am-drop", plate(), box(6, 3, 6, 5, 3, DASH), arrow(9, 10, 9, 16, s=2), plane(6, 19, 6, 2, 2, RES))
icon("am-move-rotate", plate(), box(6, 11, 6, 6, 3, RES), arc_arrow(9, 10, 7, 160, 20, s=2))
icon("am-centre", plate(), line(9.5, 3, 9.5, 21, DASH), line(2, 18.5, 22, 18.5, DASH), box(7, 12, 5, 5, 2.5, RES))
icon("am-overhang-toggle", plate(), poly([(5, 18), (9, 18), (9, 13), (18, 7), (18, 4), (5, 4)]),
     poly([(9, 13), (18, 7), (18, 9.5)], RES, close=True), arc(9, 13, 4, -33, -90, THIN))
icon("am-overhang-settings", poly([(3, 20), (8, 20), (8, 13), (16, 8), (16, 4), (3, 4)]),
     poly([(8, 13), (16, 8), (16, 10.5)], RES), P("M13 16h9M13 20h9", THIN), circle(16, 16, 1.6, RES),
     circle(19.5, 20, 1.6, RES))
icon("am-auto-orient", plate(), poly([(7, 13), (12, 10), (15, 15), (10, 18)], RES), arc_arrow(12, 9, 6, 200, -20, s=2))
icon("am-arrange", plate(), plane(4, 20, 4, 2, 2, RES), plane(10, 20, 4, 2, 2, RES), plane(7, 17, 4, 2, 2, RES),
     plane(13, 17, 4, 2, 2, RES), arrow(20, 4, 20, 10, s=2, both=True), arrow(4, 6, 14, 6, s=2, both=True))
icon("am-send-to-slicer", P("M3 20h11M3 16h11M3 12h11M3 8h11", THIN), poly([(3, 20), (14, 20), (14, 8), (3, 8)], RES),
     arrow(15, 5, 22, 5, s=2), P("M22 5v13", DASH))
icon("am-export-3mf", plate(), box(6, 11, 6, 6, 3, RES), arrow(14, 10, 22, 2, s=2.4), P("M18 2h4v4"))
icon("am-printability", plate(), poly([(4, 18), (8, 18), (8, 7), (4, 7)]), poly([(16, 18), (20, 18), (20, 7), (16, 7)]),
     poly([(8, 7), (16, 7), (16, 10), (8, 10)], RES), P("M4 10.5h4M4 14h4M16 10.5h4M16 14h4", THIN),
     line(8, 4, 16, 4, THIN, DASH))
icon("am-supports", plate(), poly([(4, 4), (20, 4), (20, 8), (4, 8)], RES),
     P("M6.5 8l3.5 5 3.5-5M17.5 8l-2.5 6M10 13l2 3 3-2M12 16v3"))
icon("am-settings", P("M3 21V3h12v18"), line(3, 7, 15, 7), poly([(7, 7), (11, 7), (9, 10)], RES),
     circle(18, 17, 2.2), *[line(*apt(18, 17, 3.2, a), *apt(18, 17, 4.6, a)) for a in range(0, 360, 60)])

# ============================ assembly ====================================================
COMP = lambda x, y, s, *a: box(x, y, s, s, s * 0.45, *a)
icon("assembly-new-component", COMP(3, 9, 11, RES), line(19, 2, 19, 9), line(15.5, 5.5, 22.5, 5.5))
icon("assembly-activate", COMP(3, 9, 11), circle(18, 6, 3.5), dot(18, 6, 2))
icon("assembly-ground", COMP(5, 8, 10, RES), P("M2 19h20"), P("M5 22l3-3M10 22l3-3M15 22l3-3", THIN),
     P("M10 2v6", 'stroke-width="2"'), dot(10, 2, 2))
icon("assembly-unground", COMP(5, 8, 10), P("M2 21h20", DASH), P("M17 2v6", 'stroke-width="2"'), dot(17, 2, 2),
     line(14, 3, 20, 9))
icon("assembly-components-from-bodies", box(2, 13, 6, 6, 3, RES), arrow(10, 15, 13.5, 15, s=2),
     COMP(14, 11, 7), line(17.5, 11, 17.5, 18, THIN), line(14, 14.5, 21, 14.5, THIN))
icon("assembly-copy", COMP(9, 8, 10, DASH), COMP(3, 13, 8, RES))
icon("assembly-paste", P("M6 4H4v17h14V4h-2"), poly([(8, 2), (14, 2), (14, 6), (8, 6)]), box(7, 13, 6, 5, 2.5, RES))
icon("assembly-delete", COMP(3, 10, 10, DASH), line(15, 3, 21, 9), line(21, 3, 15, 9))
icon("assembly-capture-position", COMP(3, 11, 9, RES),
     P("M18 13s-4.5-4-4.5-7a4.5 4.5 0 0 1 9 0c0 3-4.5 7-4.5 7z"), P("M16.3 5.8l1.3 1.3 2.4-2.6", THIN))
icon("assembly-revert-position", COMP(12, 9, 8, DASH), COMP(3, 13, 7, RES), P("M16 6a7 7 0 0 0-9.5 2", ""),
     head(9, 6.6, 6.5, 8, 2.2))
icon("assembly-move", COMP(3, 13, 8, RES), cross_arrows(17, 7, 5, s=2))
# ASM-11: Joint (two components held at one joint origin) and Joint Origin (a frame on a part).
icon("assembly-joint", COMP(2, 14, 7, RES), COMP(14, 3, 7), circle(12, 12, 3.2), dot(12, 12, 1.3),
     line(9.5, 14.5, 10, 14, THIN), line(14, 10, 14.5, 9.5, THIN))
icon("assembly-joint-origin", COMP(2, 12, 9, RES), arrow(16, 11, 16, 3, s=2), arrow(16, 11, 22.5, 11, s=2),
     circle(16, 11, 2.6), dot(16, 11, 1.1))
# ASM-05: As-built Joint (two components touching, held where they are: a pin on the joint) and
# Rigid Group (three components tied by one dashed outline).
icon("assembly-as-built-joint", COMP(2, 12, 8, RES), COMP(10, 4, 8), circle(10, 12, 2.6), dot(10, 12, 1.1),
     P("M15 19h6M18 16v6", 'stroke-width="2"'))
icon("assembly-rigid-group", poly([(1.5, 1.5), (22.5, 1.5), (22.5, 22.5), (1.5, 22.5)], DASH), COMP(4, 11, 6, RES),
     COMP(13, 9, 6), COMP(8, 20, 5, RES), line(10, 12, 13, 12, THIN), line(10, 17, 10, 18, THIN))
# ASM-06: Motion Link (two joints tied by a belt, turning together), Drive Joints (a link swung
# about its joint to a new angle) and Motion Study (a joint value over steps, with a play mark).
icon("assembly-motion-link", circle(7, 15, 5, RES), dot(7, 15, 1.3), circle(18, 8, 3), dot(18, 8, 1),
     line(4.4, 10.7, 16.4, 5.5, DASH), line(9.6, 19.3, 19.6, 10.6, DASH),
     P("M2 7a8 8 0 0 1 5-3.5", ""), head(4.5, 4.6, 7.3, 3.4, 2.2))
icon("assembly-drive-joints", circle(5, 19, 2.6), dot(5, 19, 1.1), line(7.6, 19, 21, 19, DASH),
     poly([(5.7, 15.3), (14, 4.2), (17.2, 6.6), (8.4, 17.6)], RES), P("M18.5 16a14 14 0 0 0-2.6-6.2", ""),
     head(17.4, 12, 15.7, 9.4, 2.4))
icon("assembly-motion-study", P("M3 3v18h18"), P("M3 17c4 0 4-9 8-9s4 5 9 2"), dot(11, 8, 1.6),
     poly([(13, 13.5), (13, 19), (18, 16.25)], RES))

# ============================ construct ===================================================
# Base vocabulary: plane = filled parallelogram, axis = line with dash-dot, point = dot.
icon("construct-plane", plane(2, 18, 15, 10, 5, RES))
icon("construct-axis", line(4, 20, 20, 4, 'stroke-dasharray="6 2 1 2"', 'stroke-width="2"'), dot(4, 20, 1.6),
     dot(20, 4, 1.6))
icon("construct-point", line(12, 3, 12, 8), line(12, 16, 12, 21), line(3, 12, 8, 12), line(16, 12, 21, 12),
     dot(12, 12, 2.5))
icon("construct-offset-plane", plane(2, 21, 15, 6, 5, DASH), plane(2, 11, 15, 6, 5, RES), arrow(13, 18, 13, 9, s=2))
icon("construct-midplane", plane(2, 7, 14, 4, 5), plane(2, 21, 14, 4, 5), plane(2, 14, 14, 4, 5, RES))
icon("construct-plane-at-angle", plane(2, 20, 14, 6, 6), line(2, 20, 16, 20, 'stroke-width="2"'),
     poly([(2, 20), (16, 20), (19, 7), (5, 7)], RES), arc(14, 20, 5, 0, 65, THIN))
icon("construct-tangent-plane", circle(10, 15, 6), P("M4 15a6 2 0 0 0 12 0", THIN),
     poly([(14, 3), (18, 7), (18, 21), (14, 17)], RES))
icon("construct-plane-two-edges", line(3, 20, 12, 20, 'stroke-width="2"'), line(12, 5, 21, 5, 'stroke-width="2"'),
     poly([(3, 20), (12, 20), (21, 5), (12, 5)], RES))
icon("construct-plane-three-points", plane(2, 19, 14, 10, 6, RES), dot(4.5, 17.5), dot(14, 17.5), dot(15, 10.5))
icon("construct-plane-tangent-at-point", P("M3 21c0-8 4-14 13-17", ""), poly([(5, 6), (15, 6), (11, 18), (1, 18)], RES),
     dot(8, 12))
icon("construct-plane-along-path", P("M2 20c6 0 8-4 10-8s4-8 10-8"), poly([(9, 6), (15, 9), (15, 19), (9, 16)], RES),
     dot(12, 12.5))
icon("construct-axis-through-edge", box(3, 10, 10, 10, 4), line(13, 10, 13, 20, 'stroke-width="2"'),
     line(13, 2, 13, 23, 'stroke-dasharray="4 2 1 2"'))
icon("construct-axis-perpendicular-at-point", plane(2, 20, 14, 6, 6, RES), line(12, 2, 12, 17, 'stroke-dasharray="4 2 1 2"'),
     dot(12, 17))
icon("construct-axis-perpendicular-to-face", box(3, 11, 10, 10, 5, "", RES),
     line(10, 8.5, 21, 2, 'stroke-dasharray="4 2 1 2"'), dot(10, 8.5), line(3, 21, 13, 21, ""))
icon("construct-axis-two-planes", poly([(2, 15), (12, 12), (22, 15), (12, 18)], RES),
     poly([(12, 3), (12, 21)], 'stroke-dasharray="4 2 1 2"', close=False), poly([(8, 5), (16, 5), (16, 19), (8, 19)]))
icon("construct-axis-two-points", line(3, 21, 21, 3, 'stroke-dasharray="4 2 1 2"'), dot(7, 17, 2), dot(17, 7, 2))
icon("construct-axis-revolved", cyl(12, 6, 18, 6, 2.2, RES), line(12, 1.5, 12, 22.5, 'stroke-dasharray="4 2 1 2"'))
icon("construct-point-at-vertex", box(3, 9, 12, 12, 5), dot(15, 9, 2.4))
icon("construct-point-two-edges", line(3, 5, 21, 19), line(3, 19, 21, 5), dot(12, 12, 2.4))
icon("construct-point-three-planes", poly([(12, 13), (12, 3), (3, 6), (3, 16)], RES), poly([(12, 13), (12, 3), (21, 6), (21, 16)]),
     poly([(12, 13), (3, 16), (12, 21), (21, 16)]), dot(12, 13, 2.4))
icon("construct-point-edge-plane", plane(2, 19, 15, 7, 5, RES), line(14, 2, 10, 15), line(10, 15, 9, 19, DASH),
     dot(10.3, 14, 2.2))
icon("construct-point-at-center", circle(12, 12, 8), line(12, 8, 12, 16, THIN), line(8, 12, 16, 12, THIN), dot(12, 12, 2.2))
icon("construct-point-along-path", P("M2 18c5-1 7-11 11-12s6 6 9 6"), dot(13, 6, 2.4), arrow(16, 3, 20, 4, s=1.8))

# ============================ solid features ==============================================
icon("solid-extrude", plane(2, 21, 12, 6, 6, RES), P("M2 21V11M14 21V11M20 15V5", DASH),
     plane(2, 11, 12, 6, 6), arrow(8, 18, 8, 4, s=2.4))
icon("solid-revolve", line(4, 2, 4, 22, 'stroke-dasharray="4 2 1 2"'), poly([(4, 8), (9, 8), (9, 16), (4, 16)], RES),
     P("M9 8c6 0 10 1.5 10 4s-4 4-10 4", DASH), arc_arrow(12, 19, 6, 200, 330, s=2))
icon("solid-sweep", P("M3 20c4 0 6-3 8-7s4-8 10-8", DASH), ellipse(4, 18, 2, 3, RES),
     P("M4 15c4 0 6-3 7.5-6.5S16 2 21 2M4 21c5 0 7-3 8.5-6.5S16 8 21 8"), ellipse(21, 5, 1.3, 3))
icon("solid-loft", poly([(3, 20), (13, 20), (19, 16), (9, 16)], RES), ellipse(12, 5, 5, 2),
     P("M3 20C4 13 6 9 7 5M19 16c-1-4-1.5-7-2-11", DASH))
icon("solid-emboss", poly([(2, 15), (12, 21), (22, 15), (12, 9)]),
     poly([(7, 10), (12, 13), (17, 10), (12, 7)], RES), P("M7 10v4l5 3 5-3v-4M12 13v4"))
icon("solid-rib", poly([(3, 21), (21, 21), (21, 17), (7, 17), (7, 3), (3, 3)]), poly([(7, 7), (7, 17), (17, 17)], RES),
     line(4, 4, 20, 20, DASH))
icon("solid-web", poly([(3, 3), (21, 3), (21, 21), (3, 21)]), poly([(6, 6), (18, 6), (18, 18), (6, 18)], THIN),
     poly([(6, 9.5), (18, 9.5), (18, 11), (6, 11)], RES), poly([(6, 13.5), (18, 13.5), (18, 15), (6, 15)], RES),
     poly([(11.25, 6), (12.75, 6), (12.75, 18), (11.25, 18)], RES))
# Hole (SOL-12): a block with a drilled hole (bore dashed inside, drill point at its bottom).
icon("solid-hole", box(2, 11, 14, 10, 6), ellipse(12, 8, 3.2, 1.3, RES),
     P("M8.8 8v7.5l3.2 2.5 3.2-2.5V8", DASH))
# Thread (SOL-25): a rod with helical thread lines over its lower part.
icon("solid-thread", cyl(12, 5, 20, 5, 2), P("M7 10.5l10 2M7 13.5l10 2M7 16.5l10 2", RES))
# Coil (SOL-19): a spring along a dashed axis, the near half of each turn drawn over the far half.
icon("solid-coil", line(12, 2, 12, 22, 'stroke-dasharray="4 2 1 2"'),
     P("M5 19c0 1.6 14 1.6 14 0M5 14c0 1.6 14 1.6 14 0M5 9c0 1.6 14 1.6 14 0", RES),
     P("M19 19c0-1.6-14-3.4-14-5M19 14c0-1.6-14-3.4-14-5M19 9c0-1.6-14-3.4-14-5", THIN))
# Pipe (SOL-19): a hollow tube bent along a dashed path.
icon("solid-pipe", P("M6 22V13a7 7 0 0 1 7-7h9", DASH), P("M3 22V13a10 10 0 0 1 10-10h9"),
     P("M9 22V13a4 4 0 0 1 4-4h9"), ellipse(6, 22, 3, 1), ellipse(22, 6, 1, 3, RES))
icon("solid-boundary-fill", circle(9, 12, 6, DASH), circle(15, 12, 6, DASH),
     P("M12 6.8A6 6 0 0 1 12 17.2A6 6 0 0 1 12 6.8Z", RES))
icon("solid-box", box(3, 9, 12, 12, 6, RES))
# Surface repair (SOL-27): a sheet with its opening filled, two sheets sewn along a seam, two
# sheets pulled apart, a sheet with its normal flipped.
icon("solid-patch", plane(2, 20, 15, 10, 6), plane(7.5, 17.5, 6, 5, 2.5, RES))
icon("solid-stitch", plane(2, 19, 9, 9, 4, RES), plane(11, 19, 9, 9, 4, RES),
     P("M10 17l2 1M11 14.5l2 1M12 12l2 1", THIN))
icon("solid-unstitch", plane(1, 19, 8, 9, 4, RES), plane(14, 19, 8, 9, 4, RES),
     arrow(11, 14, 8, 14, s=2), arrow(13, 14, 16, 14, s=2))
icon("solid-reverse-normal", plane(2, 21, 15, 7, 5, RES), arrow(11, 17, 11, 4, s=2.4),
     P("M15 17v4", DASH), head(15, 17, 15, 22, s=2.2))
icon("solid-cylinder", cyl(12, 6, 18, 8, 3, RES))
icon("solid-sphere", circle(12, 12, 9, RES), ellipse(12, 12, 9, 3.2, THIN))
icon("solid-torus", ellipse(12, 12, 10, 6, RES), ellipse(12, 11.5, 4, 1.8), P("M8 12c0 2 2 3 4 3s4-1 4-3", THIN))
icon("solid-mirror", box(2, 10, 7, 9, 3, RES), line(12, 2, 12, 22, 'stroke-dasharray="4 2 1 2"'),
     box(15, 10, 7, 9, -3, DASH))
icon("solid-pattern", box(2, 6, 5, 5, 2.5, RES), box(13, 6, 5, 5, 2.5, DASH), box(2, 17, 5, 5, 2.5, DASH),
     box(13, 17, 5, 5, 2.5, DASH))
icon("solid-fillet", P("M3 9h7a6 6 0 0 1 6 6v6H3z", ""), P("M10 9a6 6 0 0 1 6 6l4-4a6 6 0 0 0-6-6z", RES),
     P("M3 9l4-4h7M16 21l4-4v-6"))
icon("solid-chamfer", P("M3 9h8l5 5v7H3z"), poly([(11, 9), (16, 14), (20, 10), (15, 5)], RES), P("M3 9l4-4h8M16 21l4-4v-7"))
icon("solid-shell", box(3, 10, 13, 11, 5), poly([(6, 9), (8, 7), (17, 7), (15, 9)], RES),
     P("M6 9v9h9V9", DASH))
icon("solid-combine", box(2, 10, 9, 9, 4, RES), box(9, 7, 9, 9, 4, RES))
icon("solid-split-body", box(2, 11, 8, 10, 4), box(14, 7, 6, 10, 3, RES), P("M12 2v20", 'stroke-dasharray="4 2 1 2"'))
icon("solid-split-face", box(3, 10, 13, 11, 5), poly([(3, 10), (9.5, 10), (9.5, 21), (3, 21)], RES),
     line(9.5, 10, 9.5, 21, 'stroke-width="2"'))
icon("solid-silhouette-split", P("M4 14a8 8 0 0 0 16 0z", RES), circle(12, 14, 8),
     line(4, 14, 20, 14, 'stroke-width="2"'), arrow(12, 1.5, 12, 4.5, s=2))
icon("solid-delete-face", box(3, 10, 12, 11, 5, "", DASH), line(10, 3, 14, 7), line(14, 3, 10, 7))
icon("solid-offset-face", box(3, 13, 12, 8, 5), plane(3, 8, 12, 5, 5, RES), P("M3 13V8M15 13V8M20 8V3", DASH),
     arrow(9, 13, 9, 3.5, s=2))
icon("solid-replace-face", box(3, 13, 12, 8, 5, "", DASH), P("M3 8c3-3 9 2 12-1l5-5c-3 3-9-2-12 1z", RES),
     arrow(9, 9.5, 9, 12.5, s=1.8))
icon("solid-draft", P("M3 21h12l5-5V5H9L5 9z"), poly([(3, 21), (5, 9), (9, 5), (8, 18)], RES, close=False),
     P("M5 9h11l4-4M16 9l-1 12", ""), arc(3, 21, 5, 90, 80, THIN), line(3, 21, 3, 13, DASH))
icon("solid-thicken", P("M3 14c4-6 10-6 18-2"), P("M3 20c4-6 10-6 18-2", ""), P("M3 14v6M21 12v6", ""),
     P("M3 14c4-6 10-6 18-2v6c-8-4-14-4-18 2z", RES), arrow(12, 9.5, 12, 3, s=2))
icon("solid-move", box(2, 12, 8, 9, 4, DASH), box(12, 6, 8, 9, 4, RES), arrow(6, 8, 13, 3, s=2))
icon("solid-align", box(2, 12, 7, 9, 3), box(14, 6, 7, 7, 3, RES), line(2, 21, 22, 21, DASH), arrow(17.5, 14.5, 17.5, 20, s=2))
icon("solid-scale", box(2, 14, 7, 7, 3, RES), box(2, 7, 14, 14, 6, DASH), arrow(10, 13, 17, 6, s=2.2))
icon("solid-press-pull", box(3, 13, 12, 8, 5), plane(3, 13, 12, 5, 5, RES), arrow(10.5, 9, 10.5, 1.5, s=2),
     arrow(10.5, 13, 10.5, 19, s=2))

# ============================ sketch ======================================================
icon("sketch-sketch", plane(2, 21, 14, 9, 5, RES), pencil(10, 15, 1.2))
icon("sketch-finish", plane(2, 21, 14, 9, 5), P("M13 6l3 3 6-7", 'stroke-width="2"'))
icon("sketch-select", P("M5 3l13 6.5-5.5 1.5 4 6.5-2.5 1.5-4-6.5L6 17z", RES))
icon("sketch-line", line(4, 19, 20, 5), dot(4, 19, 2), dot(20, 5, 2))
icon("sketch-rect-2pt", poly([(4, 6), (20, 6), (20, 18), (4, 18)]), dot(4, 18, 2), dot(20, 6, 2))
icon("sketch-rect-3pt", poly([(3, 13), (13, 3), (21, 11), (11, 21)]), dot(3, 13, 2), dot(13, 3, 2), dot(21, 11, 2))
icon("sketch-rect-center", poly([(3, 6), (21, 6), (21, 18), (3, 18)]), dot(12, 12, 2), dot(21, 6, 2),
     line(12, 12, 21, 6, DASH))
icon("sketch-circle-center", circle(12, 12, 9), dot(12, 12, 2), line(12, 12, 18.4, 5.6, DASH))
icon("sketch-circle-2pt", circle(12, 12, 9), dot(5.6, 18.4, 2), dot(18.4, 5.6, 2), line(5.6, 18.4, 18.4, 5.6, DASH))
icon("sketch-circle-3pt", circle(12, 12, 9), dot(3, 12, 2), dot(18.4, 5.6, 2), dot(16.5, 19.8, 2))
icon("sketch-circle-2tangent", line(2, 21, 22, 21), line(2, 21, 12, 3), circle(10.5, 15, 6), dot(10.5, 21, 1.6),
     dot(5.2, 12.3, 1.6))
icon("sketch-arc-3pt", arc(12, 15, 9, 180, 0), dot(3, 15, 2), dot(12, 6, 2), dot(21, 15, 2))
icon("sketch-arc-center", arc(6, 18, 14, 90, 0), dot(6, 18, 2), line(6, 18, 6, 4, DASH), line(6, 18, 20, 18, DASH))
icon("sketch-arc-tangent", line(2, 18, 11, 18), P("M11 18a6.5 6.5 0 0 0 6.5-6.5V6", ""), arc(11, 6, 6.5, 0, -0.1, THIN),
     dot(11, 18, 2), dot(17.5, 6, 2))
icon("sketch-polygon", poly([apt(12, 12, 9, a) for a in range(30, 390, 60)]), dot(12, 12, 1.8))
icon("sketch-ellipse", ellipse(12, 12, 10, 6), line(2, 12, 22, 12, DASH), line(12, 6, 12, 18, DASH), dot(12, 12, 1.8))
icon("sketch-slot-center", slot(7, 17, 12, 5), dot(7, 12, 1.8), dot(17, 12, 1.8), line(7, 12, 17, 12, DASH))
icon("sketch-slot-overall", slot(7, 17, 12, 5), dot(2, 12, 1.8), dot(22, 12, 1.8))
icon("sketch-slot-center-point", slot(7, 17, 12, 5), dot(12, 12, 1.8), dot(17, 12, 1.8), line(12, 12, 17, 12, DASH))
icon("sketch-slot-arc", P("M4 17a10 10 0 0 1 16 0"), P("M8 19.5a6 6 0 0 1 8 0"), P("M4 17a2.3 2.3 0 0 0 4 2.5M20 17a2.3 2.3 0 0 1-4 2.5"),
     dot(12, 19, 1.8), dot(6, 18.3, 1.6), dot(18, 18.3, 1.6))
icon("sketch-point", line(12, 4, 12, 9, THIN), line(12, 15, 12, 20, THIN), line(4, 12, 9, 12, THIN), line(15, 12, 20, 12, THIN),
     circle(12, 12, 2.5, RES))
icon("sketch-construction", line(3, 9, 21, 9), line(3, 17, 21, 17, 'stroke-dasharray="3 2.5"'),
     arrow(12, 10.5, 12, 15.5, s=1.8))
icon("sketch-dimension", poly([(3, 20), (21, 20)]), line(3, 9, 3, 18, THIN), line(21, 9, 21, 18, THIN),
     arrow(6, 12, 18, 12, both=True, s=2.4), dot(3, 20, 1.6), dot(21, 20, 1.6))
icon("sketch-project", box(6, 5, 9, 6, 4), plane(2, 22, 15, 4, 5, ""), poly([(5, 20.5), (14, 20.5), (17, 19), (8, 19)], RES),
     line(6, 11, 6, 19, DASH), line(15, 11, 15, 19, DASH))
icon("sketch-include", box(3, 9, 11, 11, 5), line(3, 20, 14, 20, 'stroke-width="2.5"'), line(14, 9, 14, 20, 'stroke-width="2.5"'),
     line(19, 2, 19, 8), line(16, 5, 22, 5))
icon("sketch-intersect", cyl(10, 5, 19, 6, 2.2), plane(2, 15, 16, 4, 5, RES), P("M4 13a6 2.2 0 0 0 12 0", 'stroke-width="2.5"'))
icon("sketch-trim", line(3, 6, 21, 6, THIN), line(3, 18, 21, 18, THIN), line(8, 3, 8, 21), line(8, 6, 8, 18), line(16, 6, 16, 18, DASH),
     line(16, 3, 16, 6), line(16, 18, 16, 21), P("M14 11l4 2M18 11l-4 2", 'stroke-width="1.5"'))
icon("sketch-extend", line(21, 3, 21, 21, THIN), line(3, 12, 12, 12), line(12, 12, 21, 12, DASH), dot(3, 12, 1.8),
     arrow(12, 8, 18, 8, s=2))
icon("sketch-break", line(3, 12, 10, 12), line(14, 12, 21, 12), line(12, 3, 12, 21, THIN), dot(10, 12, 1.8), dot(14, 12, 1.8))
icon("sketch-fillet", P("M4 21V13a8 8 0 0 1 8-8h8"), P("M4 4v9M4 4h8", DASH), dot(4, 13, 1.7), dot(12, 5, 1.7))
icon("sketch-chamfer", P("M4 21V12l7-7h9"), P("M4 12V4h7", DASH), dot(4, 12, 1.7), dot(11, 5, 1.7))
icon("sketch-offset", P("M3 18c4-9 10-10 18-8"), P("M3 11c4-6 10-7 18-5", DASH), arrow(11, 13.3, 10, 9, s=1.8))
icon("sketch-mirror", tri(2, 18, 8), line(12, 2, 12, 22, 'stroke-dasharray="4 2 1 2"'), tri(14, 18, 8, DASH))
icon("sketch-move", tri(2, 21, 9), cross_arrows(16, 8, 5.5, s=2))
icon("sketch-copy", tri(2, 21, 9), tri(12, 13, 9, DASH), arrow(7.5, 11, 12, 6.5, s=1.8))
icon("sketch-rotate", poly([(12, 12), (20, 12), (20, 18)]), dot(12, 12, 1.8), poly([(12, 12), (12, 4), (6, 4)], DASH),
     arc_arrow(12, 12, 6.5, 100, 15, s=2))
icon("sketch-scale", poly([(3, 21), (9, 21), (3, 15)]), poly([(3, 21), (19, 21), (3, 5)], DASH), dot(3, 21, 1.8),
     arrow(8, 14, 13, 9, s=2))
icon("sketch-pattern-rect", poly([(3, 15), (8, 15), (8, 20), (3, 20)]), poly([(16, 15), (21, 15), (21, 20), (16, 20)], DASH),
     poly([(3, 3), (8, 3), (8, 8), (3, 8)], DASH), poly([(16, 3), (21, 3), (21, 8), (16, 8)], DASH),
     arrow(10, 17.5, 14, 17.5, s=1.8), arrow(5.5, 13, 5.5, 10, s=1.8))
icon("sketch-pattern-circ", dot(12, 12, 1.5), circle(12, 12, 8, THIN, DASH),
     *[circle(*apt(12, 12, 8, a), 2, RES if a == 90 else "") for a in range(90, 450, 72)])
# Constraints (Fusion-like glyphs on two sample curves).
icon("sketch-constraint-coincident", line(3, 20, 12, 12), line(12, 12, 21, 16), circle(12, 12, 3.2, RES), dot(12, 12, 1.4))
icon("sketch-constraint-collinear", line(2, 20, 9, 13), line(15, 7, 22, 1, ""), line(9, 13, 15, 7, DASH), dot(9, 13, 1.6),
     dot(15, 7, 1.6))
icon("sketch-constraint-concentric", circle(12, 12, 9), circle(12, 12, 4.5, RES), dot(12, 12, 1.4))
icon("sketch-constraint-curvature", P("M2 19h9c5 0 8-4 10-14"), P("M11 19c4 0 7-3 9-9", DASH), dot(11, 19, 1.8))
icon("sketch-constraint-equal", line(3, 8, 13, 3), line(11, 21, 21, 16), P("M17 6h5M17 10h5", 'stroke-width="2"'),
     line(7, 4, 9, 7, THIN), line(15, 17, 17, 20, THIN))
icon("sketch-constraint-fix", line(3, 21, 12, 12), dot(12, 12, 1.8),
     poly([(13, 11), (21, 11), (21, 18), (13, 18)], RES), P("M14.5 11V8.5a2.5 2.5 0 0 1 5 0V11"))
icon("sketch-constraint-horizontal-vertical", line(3, 20, 21, 20), line(3, 20, 3, 3), line(4, 19, 19, 8, DASH),
     arc_arrow(3, 20, 11, 35, 8, s=1.8), arc_arrow(3, 20, 9, 55, 84, s=1.8))
icon("sketch-constraint-midpoint", line(3, 19, 21, 7), poly([(12, 13), (9.5, 18), (14.5, 18)], RES, close=True),
     dot(12, 13, 1.8), dot(3, 19, 1.4), dot(21, 7, 1.4))
icon("sketch-constraint-parallel", line(3, 14, 14, 3), line(10, 21, 21, 10), P("M8 8l8 8", THIN, DASH))
icon("sketch-constraint-perpendicular", line(4, 20, 21, 20), line(4, 20, 4, 3), poly([(4, 14), (10, 14), (10, 20)], RES, close=False))
icon("sketch-constraint-symmetric", line(12, 2, 12, 22, 'stroke-dasharray="4 2 1 2"'), dot(5, 9, 2), dot(19, 9, 2),
     line(5, 9, 19, 9, DASH), poly([(3, 18), (8, 15), (8, 21)], RES), poly([(21, 18), (16, 15), (16, 21)], RES))
icon("sketch-constraint-tangent", circle(10, 13, 7), line(2, 6, 22, 6), dot(10, 6, 1.8))
# UI-18 advanced sketch tools.
icon("sketch-spline-fit", P("M3 18C6 6 10 6 12 12S18 18 21 6"), dot(3, 18, 1.8), dot(8.5, 8.6, 1.8), dot(12, 12, 1.8),
     dot(15.5, 15.4, 1.8), dot(21, 6, 1.8))
icon("sketch-spline-control", poly([(3, 19), (7, 5), (16, 19), (21, 5)], DASH, close=False),
     P("M3 19C5.5 10 9 9 11.5 12S18 14 21 5"),
     *[poly([(x - 1.4, y - 1.4), (x + 1.4, y - 1.4), (x + 1.4, y + 1.4), (x - 1.4, y + 1.4)], RES)
       for x, y in [(3, 19), (7, 5), (16, 19), (21, 5)]])
icon("sketch-conic", line(3, 20, 12, 4, DASH), line(12, 4, 21, 20, DASH), P("M3 20Q12 4 21 20", 'stroke-width="2"'),
     dot(3, 20, 1.8), dot(21, 20, 1.8), dot(12, 4, 1.6))
icon("sketch-text", P("M4 20L9.5 5h1L16 20M6.2 14.5h7.6"), P("M15 9h6M18 9v11", THIN), line(2, 21.5, 22, 21.5, DASH),
     dot(4, 20, 1.6))
icon("sketch-insert-dxf", page(3, 2, 13, 18), line(6, 15, 12, 9), circle(11, 15, 2.2), arrow(21, 12, 21, 22, s=2),
     line(17, 22, 22, 22))
icon("sketch-insert-svg", page(3, 2, 13, 18), P("M6 16C6 9 13 15 13 8"), line(13, 8, 13, 5.5, THIN), dot(13, 5.5, 1.1),
     arrow(21, 12, 21, 22, s=2), line(17, 22, 22, 22))
icon("sketch-canvas", poly([(3, 4), (21, 4), (21, 20), (3, 20)]), P("M3 17l5-6 4 4 3-3 6 6", RES), circle(16, 8.5, 1.8))
icon("sketch-intersection-curve", circle(12, 10, 7.5), plane(2, 18, 16, 5, 5, RES),
     P("M4.6 12a7.5 2.4 0 0 0 14.8 0", 'stroke-width="2.5"'))
icon("sketch-project-to-surface", P("M2 18c6-5 14-5 20 0", RES), P("M7 15.6c3-1.5 7-1.5 10 0", 'stroke-width="2.5"'),
     P("M7 4h10", DASH), arrow(7, 4, 7, 13, s=1.8), arrow(17, 4, 17, 13, s=1.8))

# ============================ form (FRM-17) ==============================================
BLOB = "M12 4.5c5 0 7.5 2.5 7.5 7.5s-2.5 7.5-7.5 7.5-7.5-2.5-7.5-7.5 2.5-7.5 7.5-7.5z"
SMALL = "M10 9c4 0 6 2 6 6s-2 6-6 6-6-2-6-6 2-6 6-6z"
icon("form-create-form", P(SMALL, RES), P("M4 15c4 2 8 2 12 0M10 9c2 4 2 8 0 12", THIN), line(19, 3, 19, 9),
     line(16, 6, 22, 6))
icon("form-finish", P(SMALL), P("M14 6l3 3 5-7", 'stroke-width="2"'))
icon("form-select", P("M4 12c0-6 4-8 8-8s8 2 8 8"), P("M10 9l11 5-4.5 1.2 2.6 4.6-2 1.2-2.7-4.7-3.2 3z", RES))
icon("form-display-box", box(3, 8, 13, 13, 5, RES), line(9.5, 8, 9.5, 21, THIN), line(3, 14.5, 16, 14.5, THIN))
icon("form-display-control-frame", P(BLOB, RES), poly([(2.5, 2.5), (21.5, 2.5), (21.5, 21.5), (2.5, 21.5)], THIN),
     dot(2.5, 2.5), dot(21.5, 2.5), dot(21.5, 21.5), dot(2.5, 21.5))
icon("form-display-smooth", P(BLOB, RES), P("M4.5 12c5 2.5 10 2.5 15 0M12 4.5c2.5 5 2.5 10 0 15", THIN))
icon("form-convert", P("M6.5 7c3 0 4.5 1.5 4.5 5s-1.5 5-4.5 5-4.5-1.5-4.5-5 1.5-5 4.5-5z"), arrow(12, 12, 15.5, 12, s=1.8),
     poly([(17, 7), (22, 7), (22, 17), (17, 17)], RES), line(17, 12, 22, 12, THIN))

# ============================ simulation (sim) ===========================================
def rect(x1, y1, x2, y2, *attrs):
    return poly([(x1, y1), (x2, y1), (x2, y2), (x1, y2)], *attrs)


def ground(y, x1=3, x2=21):
    return line(x1, y, x2, y) + "".join(line(x, y, x - 2.5, y + 3, THIN) for x in range(x1 + 3, x2 + 1, 4))


icon("sim-new-study", box(3, 10, 10, 10, 4, RES), arrow(8, 2, 8, 8, s=2), line(19, 2, 19, 8), line(16, 5, 22, 5))
icon("sim-study-materials", box(3, 11, 9, 9, 3), circle(17, 8, 4.5, RES), line(14, 15, 21, 21, THIN),
     line(21, 15, 14, 21, THIN))
icon("sim-fixed", rect(6, 3, 18, 14, RES), ground(17))
icon("sim-pin", rect(3, 5, 21, 19), circle(12, 12, 4.5), circle(12, 12, 2, RES), line(12, 2, 12, 22, DASH))
icon("sim-frictionless", rect(5, 3, 19, 12, RES), circle(9, 15, 2.3), circle(15, 15, 2.3), line(3, 18.5, 21, 18.5))
icon("sim-symmetry", rect(4, 6, 12, 18, RES), rect(12, 6, 20, 18, DASH), line(12, 2, 12, 22, 'stroke-dasharray="4 1.5 1 1.5"'))
icon("sim-force", rect(4, 14, 20, 21, RES), arrow(12, 2, 12, 12))
icon("sim-pressure", rect(3, 15, 21, 21, RES), arrow(6, 4, 6, 13, s=2), arrow(12, 4, 12, 13, s=2),
     arrow(18, 4, 18, 13, s=2))
icon("sim-bearing", circle(12, 14, 7.5), arc(12, 14, 7.5, 200, 340, 'stroke-width="3"'), circle(12, 14, 2, RES),
     arrow(12, 2, 12, 10, s=2))
icon("sim-gravity", box(3, 11, 9, 9, 3, RES), arrow(18, 2, 18, 21, s=2.6), P("M16 7h-3", THIN))
icon("sim-new-load-case", rect(7, 3, 19, 15), rect(3, 7, 15, 19, RES), arrow(9, 9, 9, 16, s=1.8),
     line(19, 16, 19, 22), line(16, 19, 22, 19))

# ---- ASM-11 joint type glyphs (not commands): written to the parent folder as joint-*.svg --------
JOINT_ICONS = {
    "joint-rigid": poly([(3, 3), (14, 3), (14, 14), (3, 14)]) + poly([(10, 10), (21, 10), (21, 21), (10, 21)], RES)
    + dot(12, 12, 1.8),
    "joint-revolute": line(12, 2, 12, 22, 'stroke-dasharray="3 2"') + arc_arrow(12, 12, 8, 210, -40)
    + dot(12, 12, 2),
    "joint-slider": poly([(8, 8), (16, 8), (16, 16), (8, 16)], RES) + arrow(2.5, 12, 21.5, 12, s=2.4, both=True),
    "joint-cylindrical": arrow(12, 2.5, 12, 21.5, s=2.4, both=True) + arc_arrow(12, 12, 7.5, 200, -20),
    "joint-pin-slot": slot(5, 19, 12, 4.5) + circle(8.5, 12, 2.2, RES) + arrow(12.5, 12, 19, 12, s=2),
    "joint-planar": plane(2, 19, 15, 10, 5, RES) + cross_arrows(12, 10.5, 5, s=2),
    "joint-ball": circle(12, 12, 8.5) + ellipse(12, 12, 8.5, 3, DASH) + circle(12, 12, 2.5, RES),
}

os.makedirs(OUT, exist_ok=True)
for old in os.listdir(OUT):
    if old.endswith(".svg"):
        os.remove(os.path.join(OUT, old))
for name, body in ICONS.items():
    with open(os.path.join(OUT, name + ".svg"), "w", newline="\n") as fh:
        fh.write(HEAD + body + "</svg>\n")
parent = os.path.dirname(os.path.abspath(OUT))
for name, body in JOINT_ICONS.items():
    with open(os.path.join(parent, name + ".svg"), "w", newline="\n") as fh:
        fh.write(HEAD + body + "</svg>\n")
print(len(ICONS), "icons,", len(JOINT_ICONS), "joint glyphs")
