#include "../nr_ul_mac_opt.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static void test_burst_coalescing_and_period(void)
{
  const unsigned cycle = 1024 * 80;

  // UE 2: 161 B packet split by 5-PRB probe into 115 B + 46 B every 32 slots.
  struct ul_mac_opt_ue ue2 = {0};
  for (unsigned k = 0; k < 6; ++k) {
    const unsigned t0 = k * 32;
    ul_record_data_v3(&ue2, t0, cycle, 115);
    ul_record_data_v3(&ue2, t0 + 15, cycle, 46);
  }
  assert(ue2.burst_samples == UL_V3_BURST_SAMPLES);
  assert(fabs(ue2.burst_ewma - 161.0) < 1e-6);
  assert(ue2.interval_samples == UL_INTERVAL_SAMPLES);
  assert(fabs(ue2.interval - 32.0) < 1e-6);
  assert(ue2.jitter < 1e-6);
  // Target bytes should trigger probe widening above 5-PRB TBS (123 B).
  assert(ul_probe_target_bytes_v3(&ue2, 123) == 177);

  // Tiny RLC STATUS PDU (< 16 B) must be ignored completely.
  ul_record_data_v3(&ue2, 6 * 32 - 5, cycle, 8);
  assert(fabs(ue2.burst_ewma - 161.0) < 1e-6);

  // Once widened to 8 PRB (unfragmented 161 B), closely spaced packets (18 slots) must NOT coalesce.
  ul_record_data_v3(&ue2, 6 * 32, cycle, 161);
  ul_record_data_v3(&ue2, 6 * 32 + 18, cycle, 161);
  assert(ue2.burst_bytes == 161);
  assert(fabs(ue2.burst_ewma - 161.0) < 1e-6);

  // Frame wrap-around coalescing.
  struct ul_mac_opt_ue wrap = {0};
  ul_record_data_v3(&wrap, cycle - 10, cycle, 115);
  ul_record_data_v3(&wrap, 5, cycle, 46);
  assert(wrap.burst_bytes == 161);
  ul_record_data_v3(&wrap, 22, cycle, 161);
  assert(wrap.burst_samples == 1 && fabs(wrap.burst_ewma - 161.0) < 1e-6);
  assert(wrap.previous_rx == 22 && wrap.interval == 32.0);

  // UE 3: 97 B packet every 160 slots fits inside 5-PRB TBS (123 B) -> target = 0 (keep 5 PRB).
  struct ul_mac_opt_ue ue3 = {0};
  for (unsigned k = 0; k < 6; ++k)
    ul_record_data_v3(&ue3, k * 160, cycle, 97);
  assert(ue3.burst_samples == UL_V3_BURST_SAMPLES);
  assert(fabs(ue3.burst_ewma - 97.0) < 1e-6);
  assert(ul_probe_target_bytes_v3(&ue3, 123) == 0);

  // UE 1: 1232 B video packet every 12 slots, including occasional 5-PRB probe split (115 + 1117 B).
  struct ul_mac_opt_ue ue1 = {0};
  ul_record_data_v3(&ue1, 0, cycle, 115);
  ul_record_data_v3(&ue1, 10, cycle, 1117);
  for (unsigned k = 1; k < 6; ++k)
    ul_record_data_v3(&ue1, 10 + k * 12, cycle, 1232);
  assert(ue1.burst_samples == UL_V3_BURST_SAMPLES);
  assert(fabs(ue1.burst_ewma - 1232.0) < 1e-6);
  // Large flow (> 320 B) must NOT widen idle probes.
  assert(ul_probe_target_bytes_v3(&ue1, 123) == 0);
}

static void test_high_end_placement_and_guard_prb(void)
{
  uint16_t mask[66];

  // For UE 2 (8 PRB) + 2 PRB guard + 1 OAI top sentinel = 11 PRB reserved -> UE 1 capped at 55 PRB.
  const unsigned cap8 = ul_probe_prb_limit_v3(66, 66, 5, 8, 2, 2, 1240, true, false);
  assert(cap8 == 55);
  for (unsigned rb = 0; rb < 66; ++rb)
    mask[rb] = rb < cap8 ? 0 : 1;

  // High-end placement puts 8 PRB at RB 57..64 (57 + 8 = 65 < 66), leaving RB 55..56 as 2 blank guard RBs!
  const int start8 = find_residual_probe_rbs_high(mask, 66, 8, 1);
  assert(start8 == 57);
  assert(start8 + 8 < 66);
  assert(start8 - (int)cap8 == 2);

  // For UE 3 (5 PRB) + 2 PRB guard + 1 = 8 PRB reserved -> UE 1 capped at 58 PRB, UE 3 at RB 60..64.
  const unsigned cap5 = ul_probe_prb_limit_v3(66, 66, 5, 5, 2, 2, 1240, true, false);
  assert(cap5 == 58);
  for (unsigned rb = 0; rb < 66; ++rb)
    mask[rb] = rb < cap5 ? 0 : 1;
  const int start5 = find_residual_probe_rbs_high(mask, 66, 5, 1);
  assert(start5 == 60);
  assert(start5 - (int)cap5 == 2);

  // Graceful fallback: when only RB 59..64 (6 RBs) are free, 8 PRB fails (-1) and 5 PRB succeeds at RB 60.
  for (unsigned rb = 0; rb < 66; ++rb)
    mask[rb] = rb < 59 ? 0 : 1;
  assert(find_residual_probe_rbs_high(mask, 66, 8, 1) == -1);
  assert(find_residual_probe_rbs_high(mask, 66, 5, 1) == 60);

  // When only RB 61..65 are free (only 4 usable RBs 61..64 before sentinel RB 65), even 5 PRB returns -1.
  for (unsigned rb = 0; rb < 66; ++rb)
    mask[rb] = rb < 61 ? 0 : 1;
  assert(find_residual_probe_rbs_high(mask, 66, 5, 1) == -1);

  // Boundary guards: DTX guard, no admitted probe, 1 seat, small UE, or already capped.
  assert(ul_probe_prb_limit_v3(66, 66, 5, 8, 2, 2, 1240, true, true) == 66);
  assert(ul_probe_prb_limit_v3(66, 66, 5, 8, 2, 2, 1240, false, false) == 66);
  assert(ul_probe_prb_limit_v3(66, 66, 5, 8, 2, 1, 1240, true, false) == 66);
  assert(ul_probe_prb_limit_v3(66, 66, 5, 8, 2, 2, 200, true, false) == 66);
  assert(ul_probe_prb_limit_v3(55, 66, 5, 8, 2, 2, 1240, true, false) == 55);
  // Degenerate guard=0, req=5 matches V2 (60 PRB).
  assert(ul_probe_prb_limit_v3(66, 66, 5, 5, 0, 2, 1240, true, false) == 60);
}

int main(void)
{
  test_burst_coalescing_and_period();
  test_high_end_placement_and_guard_prb();
  puts("V3 burst coalescing, adaptive probe target, high-end placement, guard PRB and fallback passed");
  return 0;
}
