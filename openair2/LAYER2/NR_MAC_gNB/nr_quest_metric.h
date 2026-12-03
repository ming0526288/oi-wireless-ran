#ifndef OAI_STEP4_QUEST_METRIC_H
#define OAI_STEP4_QUEST_METRIC_H
#include <math.h>
#include "common/utils/quest_config.h"

/* TS 23.501 Table 5.7.4-1, 5QI 9. The PER is a common proxy for the
 * M-LWDF delay-violation probability, which is not provided by the bearer. */
enum { RESEARCH_5QI = 9, RESEARCH_PRIORITY = 90, RESEARCH_PDB_US = 300000 };
#define RESEARCH_MLWDF_GAMMA 1e-6

/* P24 (10), (13), (15), (16). Preserve OAI's common TBS proxy and EWMA. */
static inline double quest_metric(enum research_ul_sched mode, double tbs, double historical,
                                  double hol_us, unsigned pdb_us, unsigned priority, double gamma)
{
  const double rate = isfinite(tbs) ? fmax(0.0, tbs) : 0.0;
  const double average = isfinite(historical) ? fmax(1e-9, historical) : 1e-9;
  const double pf = rate / average;
  if (mode == RESEARCH_UL_PF)
    return pf;

  const double hol_ms = isfinite(hol_us) ? fmax(0.0, hol_us) / 1000.0 : 0.0;
  const double pdb_ms = fmax(0.001, pdb_us / 1000.0);
  const double remaining = fmax(0.001, pdb_ms - hol_ms);
  switch (mode) {
    case RESEARCH_UL_EDF:
      return 1.0 / remaining;
    case RESEARCH_UL_MLWDF:
      if (!(gamma > 0.0 && gamma < 1.0))
        gamma = RESEARCH_MLWDF_GAMMA;
      return -log(gamma) * (hol_ms / pdb_ms) * pf;
    case RESEARCH_UL_QUEST:
      return 90.0 / fmax(1.0, priority) * rate / remaining;
    default:
      return pf;
  }
}

static inline int quest_descending(double lhs, double rhs)
{
  return (lhs < rhs) - (lhs > rhs);
}
#endif
