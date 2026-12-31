#include "sub_orthoroute.h"

#include <stdio.h>

int main(void) {
    SubOrthoRouteBuf buf = {NULL, 0};
    if (sub_orthoroute_solve(8, 1, 4, 1.5f, &buf) != SUB_ORTHOROUTE_OK) {
        fprintf(stderr, "solve failed: %s\n", sub_orthoroute_error());
        return 1;
    }
    if (buf.data == NULL || buf.len < 68) {
        fprintf(stderr, "invalid SOR1 buffer\n");
        sub_orthoroute_free(buf);
        return 1;
    }
    uint8_t certified = 0;
    if (sub_orthoroute_verify(buf.data, buf.len, &certified) != SUB_ORTHOROUTE_OK || certified != 1) {
        fprintf(stderr, "verify failed (certified=%u): %s\n", (unsigned)certified, sub_orthoroute_error());
        sub_orthoroute_free(buf);
        return 1;
    }
    uint32_t nodes = 0, segs = 0;
    if (sub_orthoroute_decode_sor1(buf.data, buf.len, &nodes, &segs) != SUB_ORTHOROUTE_OK || nodes != 8) {
        fprintf(stderr, "decode_sor1 failed\n");
        sub_orthoroute_free(buf);
        return 1;
    }
    sub_orthoroute_free(buf);
    if (sub_orthoroute_error_code() != SUB_ORTHOROUTE_OK) {
        fprintf(stderr, "unexpected error code\n");
        return 1;
    }
    printf("smoke_c_ffi: ok (nodes=%u segs=%u)\n", (unsigned)nodes, (unsigned)segs);
    return 0;
}
