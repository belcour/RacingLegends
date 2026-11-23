#ifndef GPL_SIM_STUB_H
#define GPL_SIM_STUB_H

#include <stdint.h>

/* Called by generated stubs for original functions that are not translated yet. */
void gpl_stub(const char *name, uint32_t addr);

#endif
