#ifndef GPL_SIM_GMEM_H
#define GPL_SIM_GMEM_H

/* Game memory: the original gpl.exe image (headers, .text, .rdata, .data, .bss, .rsrc) mapped
 * read/write at its original base address (0x400000) in this 32-bit process. Translated code
 * addresses globals by their original addresses; initial values (constant tables, car
 * definitions, physics parameters) come from the user's own gpl.exe. Code is never executed. */

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

#define GMEM_BASE 0x00400000u

bool gmem_load(const char *exe_path);
uint32_t gmem_image_size(void);

/* Game heap (psys memAlloc). */
void *gmem_alloc(size_t size);
void gmem_free(void *p);

#endif
