// SPDX-License-Identifier: MIT
//
// GPIO timing test points for the logic analyzer (M4 node tests CN-T-02/03/07).
// Diagnostic only: they never change sampling, sending or feedback behaviour.
//
//   TP_ENCODE  GPIO7   high at t0, low when the sample is encoded (read and encode window)
//   TP_SEND    GPIO8   high while zsock_sendto() runs (hand-over to the network stack)
//   TP_TR      GPIO9   short pulse when a complete feedback datagram is received (candidate tr)
//   TP_T1      GPIO10  short pulse right after the cue output was written (trace t1)
//   TP_MATCH   GPIO11  short pulse when a cue response is decoded, matched, recorded
//                      and handed to the output thread
//   TP_OUT     GPIO12  short pulse when the output thread starts the cue output
//
// GPIO9 -> GPIO11 -> GPIO12 -> GPIO10 splits "validate and activate" into
// decode/match/record, hand-over to the output thread and the LED write.
//
// Disable with APP_TEST_POINTS 0 in app_config.h.

#ifndef TP_H_
#define TP_H_

#include <stdbool.h>
#include "app_config.h"

enum tp_id { TP_ENCODE = 0, TP_SEND = 1, TP_TR = 2, TP_T1 = 3, TP_MATCH = 4, TP_OUT = 5, TP_COUNT };

#if APP_TEST_POINTS
int tp_init(void);
void tp_set(enum tp_id id, bool high);
void tp_pulse(enum tp_id id);
#else
static inline int tp_init(void) { return 0; }
static inline void tp_set(enum tp_id id, bool high) { (void)id; (void)high; }
static inline void tp_pulse(enum tp_id id) { (void)id; }
#endif

#endif // TP_H_
