// Infrared sensors that look down in front of the feet: a pin reads low while something is close under it. Each gets its power from a pin of its own.
#pragma once
#include "brain.h"
#if N_EDGE
static void edge_begin() { for (int i = 0; i < 4; i++) { pinMode(EDGE_POWER[i], OUTPUT); digitalWrite(EDGE_POWER[i], HIGH); pinMode(EDGE_PIN[i], INPUT_PULLUP); } }      // a wire that is off reads as an edge: the safe side
static uint8_t edge_read() { uint8_t e = 0; for (int i = 0; i < 4; i++) e |= digitalRead(EDGE_PIN[i]) << i; return e; }
#else
static void edge_begin() {}
static uint8_t edge_read() { return 0; }
#endif
