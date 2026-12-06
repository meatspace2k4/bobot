/* The sim has no secure world. This stands in for libteec in the robot root: sessions open, and the one
   question answered is the activation state (command 0x53), as an activated robot. */
#include <stdint.h>
typedef struct { uint32_t started, paramTypes; struct { void *buffer; uint64_t size; } params[4]; } Op;
uint32_t TEEC_InitializeContext(const char *name, void *ctx) { return 0; }
void TEEC_FinalizeContext(void *ctx) {}
uint32_t TEEC_OpenSession(void *ctx, void *s, const void *uuid, uint32_t m, const void *d, void *op, uint32_t *origin) {
    if (origin) *origin = 0;
    return 0;
}
void TEEC_CloseSession(void *s) {}
uint32_t TEEC_InvokeCommand(void *s, uint32_t cmd, Op *op, uint32_t *origin) {
    if (origin) *origin = 0;
    if (cmd == 0x53 && op && op->params[0].buffer && op->params[0].size >= 16) {
        uint8_t *b = op->params[0].buffer;
        for (int i = 0; i < 16; i++) b[i] = 0;
        b[0] = 1;                       /* activated */
        op->params[0].size = 16;
        return 0;
    }
    return 0xFFFF000A;                  /* TEEC_ERROR_NOT_SUPPORTED */
}
