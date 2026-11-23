#ifndef GPL_CORE_FS_H
#define GPL_CORE_FS_H

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

/* Game data root (the original GPL install directory). */
void fs_set_root(const char *root);
const char *fs_root(void);

/* Resolve a game-relative path ("tracks\\Daytona\\TRACK.INI") to a real host path,
 * accepting '\\' or '/' separators and matching each component case-insensitively.
 * Returns false if no such file exists. */
bool fs_resolve(const char *game_path, char *out, size_t out_size);

/* Read an entire file (game-relative path). Caller frees *data with free(). */
bool fs_read_all(const char *game_path, uint8_t **data, size_t *size);

#endif
