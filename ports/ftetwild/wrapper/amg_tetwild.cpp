// C API over fTetWild (Amalgam, S13 FEM-02). See amg_tetwild.h.
#include "amg_tetwild.h"

#include <floattetwild/AmgCancel.h>
#include <floattetwild/FloatTetwild.h>
#include <floattetwild/Logger.hpp>
#include <floattetwild/Mesh.hpp>
#include <floattetwild/Parameters.h>

#include <geogram/basic/assert.h>
#include <geogram/basic/common.h>
#include <geogram/basic/logger.h>
#include <geogram/basic/numeric.h>
#include <geogram/mesh/mesh.h>

#include <oneapi/tbb/global_control.h>

#include <Eigen/Dense>

#include <algorithm>
#include <exception>
#include <mutex>
#include <new>
#include <string>
#include <thread>
#include <vector>

#ifndef AMG_FTW_COMMIT
#define AMG_FTW_COMMIT "unknown"
#endif

struct amg_ftw_result {
    int32_t status = AMG_FTW_ERROR;
    std::string error;
    std::vector<double> vertices;
    std::vector<uint32_t> tets;
};

namespace {

std::mutex g_call_mutex;
std::once_flag g_init_once;

void init_once()
{
    std::call_once(g_init_once, [] {
        // No signal/FPE handlers: this runs inside a Rust process.
        GEO::initialize(GEO::GEOGRAM_INSTALL_NONE);
        GEO::set_assert_mode(GEO::ASSERT_THROW);
        GEO::Logger::instance()->set_quiet(true);
        floatTetWild::Logger::init(false);
    });
}

struct CallbackGuard {
    ~CallbackGuard() { floatTetWild::amg_set_callbacks(nullptr, nullptr, nullptr); }
};

}  // namespace

extern "C" {

void amg_ftw_default_params(amg_ftw_params *out)
{
    if (out == nullptr)
        return;
    floatTetWild::Parameters p;
    *out = amg_ftw_params{};
    out->edge_length_abs = 0.0;
    out->edge_length_rel = p.ideal_edge_length_rel;
    out->eps_rel = p.eps_rel;
    out->max_its = p.max_its;
    out->stop_energy = p.stop_energy;
    out->num_threads = 0;
    out->verbose = 0;
}

int32_t amg_ftw_tetrahedralize(const double *vertices, size_t nv, const uint32_t *faces,
                               size_t nf, const amg_ftw_params *params,
                               amg_ftw_cancel_fn cancel, amg_ftw_progress_fn progress,
                               void *user, amg_ftw_result **out)
{
    amg_ftw_result *r = new (std::nothrow) amg_ftw_result();
    if (out != nullptr)
        *out = r;
    if (r == nullptr)
        return AMG_FTW_ERROR;
    if (out == nullptr || params == nullptr || (nv > 0 && vertices == nullptr) ||
        (nf > 0 && faces == nullptr)) {
        r->error = "null argument";
        return r->status;
    }
    try {
        for (size_t i = 0; i < 3 * nf; ++i) {
            if (faces[i] >= nv) {
                r->error = "face index out of range";
                return r->status;
            }
        }
        std::lock_guard<std::mutex> lock(g_call_mutex);
        init_once();
        // Reproducible meshes (S13 FEM-27): both process-wide generators restart on every call,
        // so a mesh does not depend on what this process meshed before.
        floatTetWild::Random::reset();
        GEO::Numeric::random_reset();
        spdlog::set_level(params->verbose != 0 ? spdlog::level::info : spdlog::level::off);
        floatTetWild::logger().set_level(params->verbose != 0 ? spdlog::level::info
                                                               : spdlog::level::off);

        unsigned hw = std::max(1u, std::thread::hardware_concurrency());
        unsigned threads = params->num_threads > 0
                               ? std::min(hw, static_cast<unsigned>(params->num_threads))
                               : hw;
        // fTetWild's CLI uses a 64 MB TBB worker stack; keep that while this call runs.
        tbb::global_control parallelism(tbb::global_control::max_allowed_parallelism, threads);
        tbb::global_control stack(tbb::global_control::thread_stack_size, 64u * 1024u * 1024u);

        floatTetWild::Parameters p;
        p.is_quiet = params->verbose == 0;
        p.log_level = params->verbose != 0 ? 3 : 6;
        if (params->edge_length_abs > 0.0)
            p.ideal_edge_length_abs = params->edge_length_abs;
        if (params->edge_length_rel > 0.0)
            p.ideal_edge_length_rel = params->edge_length_rel;
        if (params->eps_rel > 0.0)
            p.eps_rel = params->eps_rel;
        if (params->max_its > 0)
            p.max_its = params->max_its;
        if (params->stop_energy > 0.0)
            p.stop_energy = params->stop_energy;
        p.num_threads = threads;
        if (params->bg_vertices != nullptr && params->bg_tets != nullptr &&
            params->bg_values != nullptr && params->bg_nv > 0 && params->bg_nt > 0) {
            p.apply_sizing_field = true;
            p.V_sizing_field.resize(static_cast<Eigen::Index>(3 * params->bg_nv));
            for (size_t i = 0; i < 3 * params->bg_nv; ++i)
                p.V_sizing_field(static_cast<Eigen::Index>(i)) = params->bg_vertices[i];
            p.T_sizing_field.resize(static_cast<Eigen::Index>(4 * params->bg_nt));
            for (size_t i = 0; i < 4 * params->bg_nt; ++i)
                p.T_sizing_field(static_cast<Eigen::Index>(i)) =
                  static_cast<int>(params->bg_tets[i]);
            p.values_sizing_field.resize(static_cast<Eigen::Index>(params->bg_nv));
            for (size_t i = 0; i < params->bg_nv; ++i)
                p.values_sizing_field(static_cast<Eigen::Index>(i)) = params->bg_values[i];
        }

        GEO::Mesh sf;
        sf.vertices.create_vertices(static_cast<GEO::index_t>(nv));
        for (size_t i = 0; i < nv; ++i) {
            double *q = sf.vertices.point_ptr(static_cast<GEO::index_t>(i));
            q[0] = vertices[3 * i];
            q[1] = vertices[3 * i + 1];
            q[2] = vertices[3 * i + 2];
        }
        sf.facets.create_triangles(static_cast<GEO::index_t>(nf));
        for (size_t i = 0; i < nf; ++i)
            for (GEO::index_t j = 0; j < 3; ++j)
                sf.facets.set_vertex(static_cast<GEO::index_t>(i), j, faces[3 * i + j]);

        floatTetWild::amg_set_callbacks(cancel, progress, user);
        CallbackGuard guard;
        Eigen::MatrixXd vo;
        Eigen::MatrixXi to;
        int code = floatTetWild::tetrahedralization(sf, p, vo, to);
        if (code != 0) {
            r->error = "fTetWild returned " + std::to_string(code) + " (empty or degenerate input)";
            return r->status;
        }
        r->vertices.resize(static_cast<size_t>(vo.rows()) * 3);
        for (Eigen::Index i = 0; i < vo.rows(); ++i)
            for (Eigen::Index j = 0; j < 3; ++j)
                r->vertices[static_cast<size_t>(3 * i + j)] = vo(i, j);
        r->tets.resize(static_cast<size_t>(to.rows()) * 4);
        for (Eigen::Index i = 0; i < to.rows(); ++i)
            for (Eigen::Index j = 0; j < 4; ++j)
                r->tets[static_cast<size_t>(4 * i + j)] = static_cast<uint32_t>(to(i, j));
        r->status = AMG_FTW_OK;
    } catch (const floatTetWild::AmgCancelled &) {
        r->vertices.clear();
        r->tets.clear();
        r->status = AMG_FTW_CANCELLED;
        r->error = "cancelled";
    } catch (const std::bad_alloc &) {
        r->status = AMG_FTW_ERROR;
        r->error = "out of memory";
    } catch (const std::exception &e) {
        r->status = AMG_FTW_ERROR;
        r->error = e.what();
    } catch (...) {
        r->status = AMG_FTW_ERROR;
        r->error = "unknown C++ exception";
    }
    return r->status;
}

int32_t amg_ftw_result_status(const amg_ftw_result *r)
{
    return r == nullptr ? AMG_FTW_ERROR : r->status;
}

const char *amg_ftw_result_error(const amg_ftw_result *r)
{
    return r == nullptr ? "null result" : r->error.c_str();
}

size_t amg_ftw_result_vertex_count(const amg_ftw_result *r)
{
    return r == nullptr ? 0 : r->vertices.size() / 3;
}

size_t amg_ftw_result_tet_count(const amg_ftw_result *r)
{
    return r == nullptr ? 0 : r->tets.size() / 4;
}

void amg_ftw_result_copy(const amg_ftw_result *r, double *vertices, uint32_t *tets)
{
    if (r == nullptr)
        return;
    if (vertices != nullptr)
        std::copy(r->vertices.begin(), r->vertices.end(), vertices);
    if (tets != nullptr)
        std::copy(r->tets.begin(), r->tets.end(), tets);
}

void amg_ftw_result_free(amg_ftw_result *r)
{
    delete r;
}

const char *amg_ftw_version(void)
{
    return "fTetWild " AMG_FTW_COMMIT " amg2";
}

int32_t amg_ftw_api_version(void)
{
    return AMG_FTW_API_VERSION;
}

}  // extern "C"
