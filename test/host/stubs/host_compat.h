/* Forced into every file compiled for the PC tests (-include) */
#pragma once
#ifndef _GNU_SOURCE
#define _GNU_SOURCE     /* fopencookie() for the simulated SD card */
#endif
#include <stdio.h>
#include <stddef.h>
#include "sdkconfig.h"
size_t strlcpy(char *dst, const char *src, size_t size);
void esp_restart(void);

/* host_print.c opens print files on the simulated SD card (sim.c) */
FILE *sim_fopen(const char *path, const char *mode);
#define HP_FOPEN sim_fopen
