/* C API over TetGen 1.6 (Hang Si, AGPL-3.0) for Amalgam (S13 FEM-02, ports/tetgen).
 *
 * Constrained Delaunay tetrahedralisation of a closed triangle surface with quality and volume
 * constraints (tetgen -pq<ratio>/<dihedral>a<volume>). Boundary triangles may be split
 * (Steiner points) but stay on the input surface. Calls are serialised; no C++ exception
 * crosses this boundary. */
#ifndef AMG_TETGEN_H
#define AMG_TETGEN_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define AMG_TG_API_VERSION 1

#define AMG_TG_OK 0
#define AMG_TG_CANCELLED 1
#define AMG_TG_ERROR 2

typedef struct amg_tg_params {
    /* Largest tet volume (-a), <= 0: none. */
    double max_volume;
    /* Largest radius-edge ratio (-q, default 1.5), <= 0: no quality refinement. */
    double radius_edge;
    /* Smallest dihedral angle in degrees (-q .../<deg>, default 10). */
    double min_dihedral;
    /* Non-zero: keep the input boundary triangles (-Y, no Steiner points on the surface). */
    int32_t preserve_surface;
    /* Non-zero: print TetGen's log. */
    int32_t verbose;
} amg_tg_params;

typedef int (*amg_tg_cancel_fn)(void *user);
typedef struct amg_tg_result amg_tg_result;

void amg_tg_default_params(amg_tg_params *out);

/* Meshes nv vertices (xyz) and nf triangles; *out is always set (free with amg_tg_result_free).
 * The error text names TetGen's code (3: self-intersections, 4: small feature, ...). */
int32_t amg_tg_tetrahedralize(const double *vertices, size_t nv, const uint32_t *faces,
                              size_t nf, const amg_tg_params *params, amg_tg_cancel_fn cancel,
                              void *user, amg_tg_result **out);

int32_t amg_tg_result_status(const amg_tg_result *r);
const char *amg_tg_result_error(const amg_tg_result *r);
size_t amg_tg_result_vertex_count(const amg_tg_result *r);
size_t amg_tg_result_tet_count(const amg_tg_result *r);
void amg_tg_result_copy(const amg_tg_result *r, double *vertices, uint32_t *tets);
void amg_tg_result_free(amg_tg_result *r);

const char *amg_tg_version(void);
int32_t amg_tg_api_version(void);

#ifdef __cplusplus
}
#endif

#endif /* AMG_TETGEN_H */
