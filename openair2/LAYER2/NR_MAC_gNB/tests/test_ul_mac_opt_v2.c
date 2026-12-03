#include "../nr_ul_mac_opt.h"

#include <assert.h>
#include <stdio.h>

static void test_estimator(void)
{
  const unsigned cycle = 1024 * 80;
  struct ul_mac_opt_ue ue = {0};
  for (unsigned tick = 0; tick <= 128; tick += 32)
    ul_record_data_v2(&ue, tick, cycle, 128);
  assert(ue.interval_samples == UL_INTERVAL_SAMPLES);
  assert(ue.interval == 32.0);
  ul_record_data_v2(&ue, 133, cycle, 120);
  ul_record_data_v2(&ue, 148, cycle, 12);
  assert(ue.previous_rx == 128 && ue.interval_samples == UL_INTERVAL_SAMPLES);
  assert(ul_arrival_window_v2(&ue, 130, cycle, 2, 25) == UL_WINDOW_OUTSIDE);
  ul_record_data_v2(&ue, 176, cycle, 128);
  assert(ul_arrival_window_v2(&ue, 192, cycle, 2, 25) == UL_WINDOW_DUE);
  assert(ul_arrival_window_v2(&ue, 272, cycle, 2, 25) == UL_WINDOW_FALLBACK);
  ul_record_data_v2(&ue, 689, cycle, 128);
  assert(ue.interval_samples == 0 && ue.previous_rx == 689);

  ue = (struct ul_mac_opt_ue){.has_rx = true, .previous_rx = cycle - 20, .interval = 32, .interval_samples = 4};
  assert(ul_arrival_window_v2(&ue, 12, cycle, 2, 25) == UL_WINDOW_DUE);
  ul_record_data_v2(&ue, 12, cycle, 128);
  assert(ue.interval == 32 && ue.previous_rx == 12);
  ue.interval = 160;
  ue.jitter = 20;
  assert(ul_arrival_window_v2(&ue, 172, cycle, 2, 25) == UL_WINDOW_FALLBACK);
}

static void test_v21_window(void)
{
  const unsigned cycle = 1024 * 80;
  struct ul_mac_opt_ue ue = {.interval = 32, .previous_rx = cycle - 4, .interval_samples = UL_INTERVAL_SAMPLES};
  assert(ul_arrival_window_v21(&ue, 3, cycle, 2, 50, 25) == UL_WINDOW_OUTSIDE);
  assert(ul_arrival_window_v21(&ue, 4, cycle, 2, 50, 25) == UL_WINDOW_DUE);
  assert(ul_arrival_window_v2(&ue, 4, cycle, 2, 50) == UL_WINDOW_OUTSIDE);
  assert(ul_arrival_window_v21(&ue, 36, cycle, 2, 50, 25) == UL_WINDOW_DUE);
  assert(ul_arrival_window_v21(&ue, 37, cycle, 2, 50, 25) == UL_WINDOW_OUTSIDE);
  assert(ul_arrival_window_v21(&ue, 68, cycle, 2, 50, 25) == UL_WINDOW_OUTSIDE);
  assert(ul_arrival_window_v21(&ue, 69, cycle, 2, 50, 25) == UL_WINDOW_FALLBACK);
  ue.interval = 16;
  ue.jitter = 8;
  assert(ul_arrival_window_v21(&ue, 0, cycle, 2, 50, 25) == UL_WINDOW_DUE);
  assert(ul_arrival_window_v21(&ue, 0, cycle, 2, 50, 30) == UL_WINDOW_OUTSIDE);
  ue.jitter = 8.01;
  assert(ul_arrival_window_v21(&ue, 4, cycle, 2, 50, 25) == UL_WINDOW_FALLBACK);
  ue.interval = 160;
  ue.jitter = 12.01;
  assert(ul_arrival_window_v21(&ue, 4, cycle, 2, 50, 25) == UL_WINDOW_FALLBACK);
  ue.interval_samples--;
  ue.jitter = 0;
  assert(ul_arrival_window_v21(&ue, 4, cycle, 2, 50, 25) == UL_WINDOW_FALLBACK);

  struct ul_mac_opt_cell cell = {0};
  ul_budget_next_round_v2(&cell, 2, 15, 80);
  assert(cell.budget_limit == 5 && cell.due_limit == 26);
  cell.budget_used = 5;
  assert(!ul_probe_admitted(&cell, UL_WINDOW_FALLBACK));
  assert(ul_probe_admitted(&cell, UL_WINDOW_DUE));
}

static void test_probe(void)
{
  uint16_t mask[66];
  const unsigned cap = ul_probe_prb_limit(66, 66, 5, 2, 1240, true);
  assert(cap == 60);
  for (unsigned rb = 0; rb < 66; ++rb)
    mask[rb] = rb < cap ? 0 : 1;
  assert(find_residual_probe_rbs(mask, 66, 5, 1) == 60);
  mask[60] = 0;
  assert(find_residual_probe_rbs(mask, 66, 5, 1) == -1);
  assert(ul_probe_prb_limit(66, 66, 5, 2, 1240, false) == 66);
  assert(ul_probe_prb_limit(66, 66, 5, 1, 1240, true) == 66);
  assert(ul_probe_prb_limit(60, 66, 5, 2, 1240, true) == 60);
  assert(ul_shared_prb_limit(66, 5, 2, 1240, true) == 48);

  struct ul_mac_opt_ue fast = {.interval = 32, .probe_wait = 4, .interval_samples = 4};
  struct ul_mac_opt_ue slow = {.interval = 160, .probe_wait = 4, .interval_samples = 4};
  assert(ul_probe_key_v2(&fast, UL_WINDOW_FALLBACK, 0, 0, 64) > ul_probe_key_v2(&slow, UL_WINDOW_FALLBACK, 1, 0, 64));
  slow.probe_wait = 30;
  assert(ul_probe_key_v2(&slow, UL_WINDOW_FALLBACK, 1, 0, 64) > ul_probe_key_v2(&fast, UL_WINDOW_FALLBACK, 0, 0, 64));
  slow.probe_wait = UINT32_MAX;
  assert(ul_probe_key_v2(&fast, UL_WINDOW_DUE, 0, 0, 64) > ul_probe_key_v2(&slow, UL_WINDOW_FALLBACK, 1, 0, 64));

  struct ul_mac_opt_cell cell = {0};
  ul_budget_next_round_v2(&cell, 2, 25, 80);
  assert(cell.budget_limit == 8 && cell.due_limit == 26);
  cell.budget_used = cell.budget_limit;
  assert(!ul_probe_admitted(&cell, UL_WINDOW_FALLBACK) && ul_probe_admitted(&cell, UL_WINDOW_DUE));
  cell.due_used = cell.due_limit;
  assert(!ul_probe_admitted(&cell, UL_WINDOW_DUE) && !ul_probe_admitted(&cell, UL_WINDOW_OUTSIDE));
  for (unsigned i = 0; i < 16; ++i)
    ul_budget_next_round_v2(&cell, 2, 25, 80);
  assert(cell.budget_used == 0 && cell.due_used == 0);
}

static void test_bsr_age(void)
{
  const unsigned cycle = 80 * 1024;
  struct ul_mac_opt_ue ue = {0};
  assert(ul_bsr_age_ms(&ue, true, cycle - 8, 80) == 0);
  assert(ul_bsr_age_ms(&ue, true, 8, 80) == 2.0);
  assert(ul_bsr_age_ms(&ue, true, 400, 80) == UL_V2_AGE_CAP_MS);
  assert(ul_bsr_age_ms(&ue, true, cycle - 7, 80) == UL_V2_AGE_CAP_MS);
  assert(ul_bsr_age_ms(&ue, false, 409, 80) == 0);
  assert(ul_bsr_age_ms(&ue, true, 410, 80) == 0);
  assert(ul_bsr_age_ms(&ue, true, 458, 80) == 6.0);
  assert(ul_debt_key_v2(1, 30, 0, 4, 50, 4) < ul_debt_key_v2(25, 2, 0, 4, 50, 4));
  assert(ul_debt_key_v2(1, 300, 3, 4, 50, 4) < ul_debt_key_v2(25, 2, 0, 4, 50, 4));
  assert(ul_debt_key_v2(1, 30, 4, 4, 50, 4) > ul_debt_key_v2(25, 2, 0, 4, 50, 4));
  assert(ul_debt_key_v2(1, 500, 0, 4, 50, 4) == ul_debt_key_v2(1, 50, 0, 4, 50, 4));

  // Counting passes may vary by key, but the 64-bit stable radix sort has at most 16 linear passes.
  struct ul_mac_opt_rank ranks[] = {{5, 0}, {9, 1}, {5, 2}, {UINT64_C(1) << 63, 3}};
  struct ul_mac_opt_rank scratch[4];
  ul_sort_ranks(ranks, scratch, 4);
  assert(ranks[0].index == 3 && ranks[1].index == 1 && ranks[2].index == 0 && ranks[3].index == 2);
}

int main(void)
{
  test_estimator();
  test_v21_window();
  test_probe();
  test_bsr_age();
  puts("V2 estimator, PRB reservation, budgets, probe ranking, BSR age and stable ordering passed");
  return 0;
}
