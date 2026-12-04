/* C API over fTetWild's in-process library (Amalgam, S13 FEM-02, ports/ftetwild).
 *
 * One call meshes one closed (or dirty) triangle surface into a TET4 mesh. Calls are
 * serialised inside the library: fTetWild keeps process-global state (logger, statistics).
 * No C++ exception crosses this boundary. Units are whatever the caller uses (Amalgam: mm).
 *
 * Since API version 2 (S13 FEM-27) the result is reproducible: the same input and parameters
 * give a bit-identical mesh whatever the thread count, the machine load and what the process
 * meshed before (fixed shuffle seeds, generators restarted per call, sorted TBB results). */
#ifndef AMG_TETWILD_H
#define AMG_TETWILD_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Bumped when a declaration below or the contract changes (2: reproducible results);
 * amg-tetwild-sys checks it. */
#define AMG_FTW_API_VERSION 2

/* Result codes. */
#define AMG_FTW_OK 0
#define AMG_FTW_CANCELLED 1
#define AMG_FTW_ERROR 2

typedef struct amg_ftw_params {
    /* Target edge length, absolute (> 0), or <= 0 to use edge_length_rel. */
    double edge_length_abs;
    /* Target edge length relative to the bounding-box diagonal (fTetWild -l; default 0.05). */
    double edge_length_rel;
    /* Envelope relative to the bounding-box diagonal (fTetWild -e; default 1e-3). */
    double eps_rel;
    /* Optimisation iterations (default 80) and the stop energy (default 10). */
    int32_t max_its;
    double stop_energy;
    /* TBB threads; 0 = all hardware threads. */
    int32_t num_threads;
    /* Non-zero: keep fTetWild's console log (spdlog, info level). */
    int32_t verbose;
    /* Optional background sizing mesh (fTetWild --bg-mesh, in-process): bg_nv vertices
     * (xyz), bg_nt tets (4 indices) and one target edge length per vertex. Null = none. */
    const double *bg_vertices;
    size_t bg_nv;
    const uint32_t *bg_tets;
    size_t bg_nt;
    const double *bg_values;
} amg_ftw_params;

/* Returns non-zero to cancel. Called from fTetWild's threads (TBB workers included). */
typedef int (*amg_ftw_cancel_fn)(void *user);
/* stage 1..5: simplify, delaunay, insert, optimise, extract; fraction in [0, 1]. */
typedef void (*amg_ftw_progress_fn)(void *user, int32_t stage, double fraction);

typedef struct amg_ftw_result amg_ftw_result;

/* Defaults of fTetWild's command line. */
void amg_ftw_default_params(amg_ftw_params *out);

/* Meshes `nv` vertices (xyz) and `nf` triangles. Always sets *out (free it with
 * amg_ftw_result_free) and returns its status. */
int32_t amg_ftw_tetrahedralize(const double *vertices, size_t nv, const uint32_t *faces,
                               size_t nf, const amg_ftw_params *params,
                               amg_ftw_cancel_fn cancel, amg_ftw_progress_fn progress,
                               void *user, amg_ftw_result **out);

int32_t amg_ftw_result_status(const amg_ftw_result *r);
/* Error text (UTF-8, NUL-terminated, empty when OK); valid until the result is freed. */
const char *amg_ftw_result_error(const amg_ftw_result *r);
size_t amg_ftw_result_vertex_count(const amg_ftw_result *r);
size_t amg_ftw_result_tet_count(const amg_ftw_result *r);
/* Copies 3 * vertex_count doubles and 4 * tet_count indices. */
void amg_ftw_result_copy(const amg_ftw_result *r, double *vertices, uint32_t *tets);
void amg_ftw_result_free(amg_ftw_result *r);

/* "fTetWild <commit> amg<API>" (goes into mesh cache keys). */
const char *amg_ftw_version(void);
int32_t amg_ftw_api_version(void);

#ifdef __cplusplus
}
#endif

#endif /* AMG_TETWILD_H */
