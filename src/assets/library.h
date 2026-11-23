#ifndef GPL_ASSETS_LIBRARY_H
#define GPL_ASSETS_LIBRARY_H

/* Resource search path: an ordered list of .dat archives and loose directories, searched
 * by case-insensitive file name, as the original libfile layer does. Also caches 3DO objects. */

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

#include "obj3d.h"

typedef struct Library Library;

Library *lib_create(void);
void lib_destroy(Library *lib);

/* Add a .dat archive (game-relative path). Earlier sources take precedence. */
bool lib_add_dat(Library *lib, const char *game_path);
/* Add a loose directory (game-relative path). */
bool lib_add_dir(Library *lib, const char *game_path);

/* Find a file by name. Returns a pointer to its bytes (owned by the library), or NULL. */
const uint8_t *lib_find(Library *lib, const char *name, size_t *size);

/* Load (cached) a 3DO object by name ("lotus.3do"). NULL if missing or invalid. */
const Obj3D *lib_object(Library *lib, const char *name);

#endif
