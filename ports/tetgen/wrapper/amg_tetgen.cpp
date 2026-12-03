// C API over TetGen (Amalgam, S13 FEM-02). See amg_tetgen.h.
#define TETLIBRARY
#include "tetgen.h"

#include "amg_tetgen.h"

#include <cstdio>
#include <exception>
#include <mutex>
#include <new>
#include <string>
#include <vector>

int (*amg_tetgen_cancel_fn)(void *) = NULL;
void *amg_tetgen_cancel_user = NULL;

struct amg_tg_result {
    int32_t status = AMG_TG_ERROR;
    std::string error;
    std::vector<double> vertices;
    std::vector<uint32_t> tets;
};

namespace {

std::mutex g_call_mutex;

const char *tetgen_error(int code)
{
    switch (code) {
    case 1: return "out of memory";
    case 2: return "internal error";
    case 3: return "the input surface has self-intersections";
    case 4: return "a very small input feature size was detected";
    case 5: return "two very close input facets were detected";
    case 10: return "an input error was detected";
    default: return "error";
    }
}

struct HookGuard {
    HookGuard(amg_tg_cancel_fn f, void *u)
    {
        amg_tetgen_cancel_user = u;
        amg_tetgen_cancel_fn = f;
    }
    ~HookGuard()
    {
        amg_tetgen_cancel_fn = NULL;
        amg_tetgen_cancel_user = NULL;
    }
};

}  // namespace

extern "C" {

void amg_tg_default_params(amg_tg_params *out)
{
    if (out == nullptr)
        return;
    out->max_volume = 0.0;
    out->radius_edge = 1.5;
    out->min_dihedral = 10.0;
    out->preserve_surface = 0;
    out->verbose = 0;
}

int32_t amg_tg_tetrahedralize(const double *vertices, size_t nv, const uint32_t *faces,
                              size_t nf, const amg_tg_params *params, amg_tg_cancel_fn cancel,
                              void *user, amg_tg_result **out)
{
    amg_tg_result *r = new (std::nothrow) amg_tg_result();
    if (out != nullptr)
        *out = r;
    if (r == nullptr)
        return AMG_TG_ERROR;
    if (out == nullptr || params == nullptr || vertices == nullptr || faces == nullptr ||
        nv < 4 || nf < 4) {
        r->error = "null argument or too few vertices/faces";
        return r->status;
    }
    for (size_t i = 0; i < 3 * nf; ++i) {
        if (faces[i] >= nv) {
            r->error = "face index out of range";
            return r->status;
        }
    }
    try {
        std::lock_guard<std::mutex> lock(g_call_mutex);
        HookGuard hook(cancel, user);
        if (cancel != nullptr && cancel(user) != 0)
            throw (int)AMG_TETGEN_CANCELLED;

        tetgenio in, outio;
        in.firstnumber = 0;
        in.numberofpoints = static_cast<int>(nv);
        in.pointlist = new REAL[3 * nv];
        for (size_t i = 0; i < 3 * nv; ++i)
            in.pointlist[i] = vertices[i];
        in.numberoffacets = static_cast<int>(nf);
        in.facetlist = new tetgenio::facet[nf];
        in.facetmarkerlist = new int[nf];
        for (size_t i = 0; i < nf; ++i) {
            tetgenio::facet &f = in.facetlist[i];
            tetgenio::init(&f);
            f.numberofpolygons = 1;
            f.polygonlist = new tetgenio::polygon[1];
            tetgenio::init(&f.polygonlist[0]);
            f.polygonlist[0].numberofvertices = 3;
            f.polygonlist[0].vertexlist = new int[3];
            for (int j = 0; j < 3; ++j)
                f.polygonlist[0].vertexlist[j] = static_cast<int>(faces[3 * i + j]);
            in.facetmarkerlist[i] = 1;
        }

        std::string sw = "pz";
        char buf[128];
        if (params->radius_edge > 0.0) {
            std::snprintf(buf, sizeof buf, "q%.6g/%.6g", params->radius_edge,
                          params->min_dihedral > 0.0 ? params->min_dihedral : 0.0);
            sw += buf;
        }
        if (params->max_volume > 0.0) {
            std::snprintf(buf, sizeof buf, "a%.9g", params->max_volume);
            sw += buf;
        }
        if (params->preserve_surface != 0)
            sw += "Y";
        sw += params->verbose != 0 ? "V" : "Q";

        tetgenbehavior b;
        std::vector<char> cmd(sw.begin(), sw.end());
        cmd.push_back('\0');
        if (!b.parse_commandline(cmd.data())) {
            r->error = "bad switches: " + sw;
            return r->status;
        }
        tetrahedralize(&b, &in, &outio);

        if (outio.numberofcorners != 4) {
            r->error = "TetGen returned no linear tets";
            return r->status;
        }
        r->vertices.assign(outio.pointlist, outio.pointlist + 3 * outio.numberofpoints);
        r->tets.resize(static_cast<size_t>(outio.numberoftetrahedra) * 4);
        for (size_t i = 0; i < r->tets.size(); ++i)
            r->tets[i] = static_cast<uint32_t>(outio.tetrahedronlist[i]);
        r->status = AMG_TG_OK;
    } catch (int code) {
        r->vertices.clear();
        r->tets.clear();
        if (code == AMG_TETGEN_CANCELLED) {
            r->status = AMG_TG_CANCELLED;
            r->error = "cancelled";
        } else {
            r->status = AMG_TG_ERROR;
            r->error = std::string("TetGen error ") + std::to_string(code) + ": " +
                       tetgen_error(code);
        }
    } catch (const std::bad_alloc &) {
        r->status = AMG_TG_ERROR;
        r->error = "out of memory";
    } catch (const std::exception &e) {
        r->status = AMG_TG_ERROR;
        r->error = e.what();
    } catch (...) {
        r->status = AMG_TG_ERROR;
        r->error = "unknown C++ exception";
    }
    return r->status;
}

int32_t amg_tg_result_status(const amg_tg_result *r)
{
    return r == nullptr ? AMG_TG_ERROR : r->status;
}

const char *amg_tg_result_error(const amg_tg_result *r)
{
    return r == nullptr ? "null result" : r->error.c_str();
}

size_t amg_tg_result_vertex_count(const amg_tg_result *r)
{
    return r == nullptr ? 0 : r->vertices.size() / 3;
}

size_t amg_tg_result_tet_count(const amg_tg_result *r)
{
    return r == nullptr ? 0 : r->tets.size() / 4;
}

void amg_tg_result_copy(const amg_tg_result *r, double *vertices, uint32_t *tets)
{
    if (r == nullptr)
        return;
    if (vertices != nullptr)
        std::copy(r->vertices.begin(), r->vertices.end(), vertices);
    if (tets != nullptr)
        std::copy(r->tets.begin(), r->tets.end(), tets);
}

void amg_tg_result_free(amg_tg_result *r)
{
    delete r;
}

const char *amg_tg_version(void)
{
    return "TetGen 1.6.0 libigl/tetgen@e05aca7 amg1";
}

int32_t amg_tg_api_version(void)
{
    return AMG_TG_API_VERSION;
}

}  // extern "C"
