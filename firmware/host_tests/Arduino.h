#pragma once
#include <stdint.h>
#include <stddef.h>
#include <math.h>
extern unsigned long g_ms;
static inline unsigned long millis() { return g_ms; }
