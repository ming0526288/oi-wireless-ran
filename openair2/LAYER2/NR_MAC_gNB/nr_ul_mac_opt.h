/*
 * Licensed under the OAI Public License, Version 1.1.
 * Local state and policies for the uplink scheduling experiments.
 */
#ifndef NR_UL_MAC_OPT_H
#define NR_UL_MAC_OPT_H

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <math.h>

enum ul_probe_policy { UL_PROBE_LEGACY, UL_PROBE_RESIDUAL, UL_PROBE_FAIR_RR, UL_PROBE_BUDGET_AWARE };

enum {
  UL_INTERVAL_MIN = 8,
  UL_INTERVAL_MAX = 512,
  UL_INTERVAL_SAMPLES = 4,
  UL_WINDOW_MIN = 5,
  UL_BUDGET_ROUNDS = 16,
  UL_LARGE_BYTES = 1000,
  UL_SMALL_BYTES = 512,
  UL_SHARED_PRBS = 48,
  UL_RESERVED_PRBS = 18
};

struct ul_mac_opt_ue {
  uint32_t probe_wait;
  uint32_t service_gap;
  uint32_t previous_rx;
  unsigned interval_samples;
  bool has_rx;
  double interval;
  double jitter;
};

struct ul_mac_opt_cell {
  unsigned budget_used;
  unsigned budget_round;
  unsigned budget_limit;
  unsigned cpu_round;
  unsigned probe_cursor;
};

struct ul_mac_opt_rank {
  uint64_t key;
  unsigned index;
};

enum ul_probe_window { UL_WINDOW_FALLBACK, UL_WINDOW_DUE, UL_WINDOW_OUTSIDE };

static inline unsigned ul_tick_delta(unsigned newer, unsigned older, unsigned cycle)
{
  return newer >= older ? newer - older : cycle - older + newer;
}

static inline void ul_record_data(struct ul_mac_opt_ue *ue, unsigned tick, unsigned cycle)
{
  if (!ue->has_rx) {
    ue->has_rx = true;
    ue->previous_rx = tick;
    return;
  }
  const unsigned delta = ul_tick_delta(tick, ue->previous_rx, cycle);
  if (delta == 0)
    return;
  ue->previous_rx = tick;
  if (delta < UL_INTERVAL_MIN || delta > UL_INTERVAL_MAX) {
    ue->interval_samples = 0;
    return;
  }
  if (ue->interval_samples == 0) {
    ue->interval = delta;
    ue->jitter = 0;
  } else {
    const double error = delta - ue->interval;
    ue->interval += error / 8;
    ue->jitter += (fabs(error) - ue->jitter) / 8;
  }
  if (ue->interval_samples < UL_INTERVAL_SAMPLES)
    ue->interval_samples++;
}

static inline enum ul_probe_window ul_arrival_window(const struct ul_mac_opt_ue *ue,
                                                      unsigned tick,
                                                      unsigned cycle,
                                                      unsigned width_scale)
{
  if (ue->interval_samples < UL_INTERVAL_SAMPLES || ue->jitter > ue->interval / 4)
    return UL_WINDOW_FALLBACK;
  const unsigned elapsed = ul_tick_delta(tick, ue->previous_rx, cycle);
  const double width = fmax(UL_WINDOW_MIN, width_scale * ue->jitter);
  if (elapsed > 2 * ue->interval + width)
    return UL_WINDOW_FALLBACK;
  return fabs(elapsed - ue->interval) <= width ? UL_WINDOW_DUE : UL_WINDOW_OUTSIDE;
}

static inline void ul_budget_next_round(struct ul_mac_opt_cell *cell, unsigned slots, unsigned percent)
{
  if (cell->budget_round == 0) {
    cell->budget_used = 0;
    cell->budget_limit = (UL_BUDGET_ROUNDS * slots * percent + 99) / 100;
  }
  cell->budget_round = (cell->budget_round + 1) % UL_BUDGET_ROUNDS;
}

static inline uint32_t ul_wait_next(uint32_t wait)
{
  return wait < UINT32_MAX ? wait + 1 : wait;
}

static inline uint64_t ul_probe_key(uint32_t wait,
                                    enum ul_probe_window window,
                                    unsigned index,
                                    unsigned cursor,
                                    unsigned capacity)
{
  const unsigned distance = (index + capacity - cursor) % capacity;
  return ((uint64_t)(window == UL_WINDOW_DUE) << 48) | ((uint64_t)wait << 16) | (capacity - distance);
}

static inline uint64_t ul_debt_key(double score, uint32_t gap, unsigned gap_max, unsigned alpha_percent)
{
  const double weighted = score * (1.0 + gap * (alpha_percent / 100.0));
  uint64_t key = 0;
  // Positive IEEE-754 encodings have the same order as their values.
  _Static_assert(sizeof(double) == sizeof(key), "64-bit floating-point rank required");
  if (isfinite(weighted) && weighted > 0)
    memcpy(&key, &weighted, sizeof(key));
  return key | ((uint64_t)(gap >= gap_max) << 63);
}

static inline unsigned ul_shared_prb_limit(unsigned contiguous, unsigned min_prb, unsigned seats, int bytes, bool small_waiting)
{
  if (seats < 2 || bytes <= UL_LARGE_BYTES || !small_waiting || contiguous < min_prb + UL_RESERVED_PRBS)
    return contiguous;
  const unsigned available = contiguous - UL_RESERVED_PRBS;
  const unsigned limit = available < UL_SHARED_PRBS ? available : UL_SHARED_PRBS;
  return limit >= min_prb ? limit : contiguous;
}

// Stable descending radix sort with at most 16 passes, independent of UE count.
static inline void ul_sort_ranks(struct ul_mac_opt_rank *ranks, struct ul_mac_opt_rank *scratch, unsigned count)
{
  if (count < 2)
    return;
  uint64_t varying = 0;
  for (unsigned i = 1; i < count; ++i)
    varying |= ranks[0].key ^ ranks[i].key;

  for (unsigned shift = 0; varying; shift += 4, varying >>= 4) {
    if ((varying & 15) == 0)
      continue;
    unsigned bins[16] = {0};
    for (unsigned i = 0; i < count; ++i)
      ++bins[(ranks[i].key >> shift) & 15];
    unsigned offset = 0;
    for (int i = 15; i >= 0; --i) {
      const unsigned entries = bins[i];
      bins[i] = offset;
      offset += entries;
    }
    for (unsigned i = 0; i < count; ++i)
      scratch[bins[(ranks[i].key >> shift) & 15]++] = ranks[i];
    memcpy(ranks, scratch, count * sizeof(*ranks));
  }
}
#endif
