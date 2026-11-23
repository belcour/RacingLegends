#include "fs.h"

#include <dirent.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/stat.h>

static char g_root[4096] = ".";

void fs_set_root(const char *root)
{
    snprintf(g_root, sizeof g_root, "%s", root);
    size_t n = strlen(g_root);
    while (n > 1 && g_root[n - 1] == '/')
        g_root[--n] = '\0';
}

const char *fs_root(void) { return g_root; }

/* Find `name` inside directory `dir` ignoring case; append the real name to dir. */
static bool append_component(char *path, size_t cap, const char *name)
{
    size_t len = strlen(path);
    if (len + 1 + strlen(name) + 1 > cap)
        return false;

    char exact[4096];
    snprintf(exact, sizeof exact, "%s/%s", path, name);
    struct stat st;
    if (stat(exact, &st) == 0) {
        snprintf(path, cap, "%s", exact);
        return true;
    }

    DIR *d = opendir(path);
    if (!d)
        return false;
    struct dirent *e;
    bool found = false;
    while ((e = readdir(d)) != NULL) {
        if (strcasecmp(e->d_name, name) == 0) {
            path[len] = '/';
            snprintf(path + len + 1, cap - len - 1, "%s", e->d_name);
            found = true;
            break;
        }
    }
    closedir(d);
    return found;
}

bool fs_resolve(const char *game_path, char *out, size_t out_size)
{
    if (game_path[0] == '/') { /* already a host path */
        snprintf(out, out_size, "%s", game_path);
        struct stat st;
        return stat(out, &st) == 0;
    }
    snprintf(out, out_size, "%s", g_root);

    char comp[512];
    const char *p = game_path;
    while (*p) {
        size_t n = 0;
        while (*p && *p != '/' && *p != '\\') {
            if (n + 1 < sizeof comp)
                comp[n++] = *p;
            p++;
        }
        comp[n] = '\0';
        while (*p == '/' || *p == '\\')
            p++;
        if (n == 0 || strcmp(comp, ".") == 0)
            continue;
        if (!append_component(out, out_size, comp))
            return false;
    }
    return true;
}

bool fs_read_all(const char *game_path, uint8_t **data, size_t *size)
{
    char path[4096];
    if (!fs_resolve(game_path, path, sizeof path))
        return false;
    FILE *f = fopen(path, "rb");
    if (!f)
        return false;
    fseek(f, 0, SEEK_END);
    long n = ftell(f);
    fseek(f, 0, SEEK_SET);
    uint8_t *buf = malloc(n > 0 ? (size_t)n : 1);
    if (!buf || fread(buf, 1, (size_t)n, f) != (size_t)n) {
        free(buf);
        fclose(f);
        return false;
    }
    fclose(f);
    *data = buf;
    *size = (size_t)n;
    return true;
}
