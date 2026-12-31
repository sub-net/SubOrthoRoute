#ifndef SUB_ORTHOROUTE_H
#define SUB_ORTHOROUTE_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SUB_ORTHOROUTE_VERSION_MAJOR 0
#define SUB_ORTHOROUTE_VERSION_MINOR 3
#define SUB_ORTHOROUTE_VERSION_PATCH 0
#define SUB_ORTHOROUTE_VERSION_STRING "0.3.0"

#define SUB_ORTHOROUTE_OK 0
#define SUB_ORTHOROUTE_ERR_NULL 1
#define SUB_ORTHOROUTE_ERR_INVALID 2
#define SUB_ORTHOROUTE_ERR_FORMAT 3
#define SUB_ORTHOROUTE_ERR_PANIC 4

typedef struct SubOrthoRouteBuf {
    uint8_t *data;
    size_t len;
} SubOrthoRouteBuf;

/* Alignment: pointers must match the pointee alignment (1 for bytes, 4 for u32).
 * Lifetime: solve buffers stay valid until sub_orthoroute_free.
 * Slice length: sor1_bytes must hold `len` readable bytes.
 * Error string: the pointer from sub_orthoroute_error stays valid until the next
 * FFI call on the same thread. Copy it if a longer lifetime is required.
 * Failed solve writes {NULL, 0} to out_sor1.
 */
int sub_orthoroute_solve(
    uint32_t node_count,
    uint8_t route_mode,
    uint8_t layer_count,
    float target_aspect_ratio,
    SubOrthoRouteBuf *out_sor1
);
int sub_orthoroute_verify(const uint8_t *sor1_bytes, size_t len, uint8_t *out_certified);
int sub_orthoroute_decode_sor1(
    const uint8_t *sor1_bytes,
    size_t len,
    uint32_t *out_nodes,
    uint32_t *out_segments
);
void sub_orthoroute_free(SubOrthoRouteBuf buf);
int sub_orthoroute_error_code(void);
const char *sub_orthoroute_error(void);

#ifdef __cplusplus
}
#endif

#endif /* SUB_ORTHOROUTE_H */
