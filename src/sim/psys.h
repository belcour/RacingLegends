#ifndef GPL_SIM_PSYS_H
#define GPL_SIM_PSYS_H

#include <stdbool.h>

/* Background task rate of the original (ticks per second of game time). */
#define PSYS_TICK_RATE 36

void psys_set_dir(const char *game_dir);
bool psys_add_library(const char *dat_path);
void psys_tick(void);

#endif
