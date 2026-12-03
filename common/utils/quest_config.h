/* Paired simulator research configuration. */
#ifndef OAI_STEP4_QUEST_CONFIG_H
#define OAI_STEP4_QUEST_CONFIG_H
#include <pthread.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

enum research_ul_sched { RESEARCH_UL_PF, RESEARCH_UL_EDF, RESEARCH_UL_MLWDF, RESEARCH_UL_QUEST };

static int quest_hol_mode;
static enum research_ul_sched research_ul_mode;
static pthread_once_t quest_config_once = PTHREAD_ONCE_INIT;

static void quest_config_init(void)
{
  const char *hol = getenv("OAI_QUEST_HOL_BSR");
  if (hol && strcmp(hol, "0") && strcmp(hol, "1"))
    abort();
  quest_hol_mode = hol && strcmp(hol, "1") == 0;
  const char *mode = getenv("OAI_RESEARCH_UL_SCHED");
  if (!mode || strcmp(mode, "pf") == 0)
    research_ul_mode = RESEARCH_UL_PF;
  else if (strcmp(mode, "edf") == 0)
    research_ul_mode = RESEARCH_UL_EDF;
  else if (strcmp(mode, "mlwdf") == 0)
    research_ul_mode = RESEARCH_UL_MLWDF;
  else if (strcmp(mode, "quest") == 0)
    research_ul_mode = RESEARCH_UL_QUEST;
  else
    abort();
  if (!quest_hol_mode && research_ul_mode != RESEARCH_UL_PF)
    abort();
}

static inline int quest_private_hol(void)
{
  pthread_once(&quest_config_once, quest_config_init);
  return quest_hol_mode;
}

static inline enum research_ul_sched quest_scheduler(void)
{
  pthread_once(&quest_config_once, quest_config_init);
  return research_ul_mode;
}

static inline uint64_t quest_monotonic_us(void)
{
  struct timespec t;
  if (clock_gettime(CLOCK_MONOTONIC, &t))
    abort();
  return (uint64_t)t.tv_sec * UINT64_C(1000000) + t.tv_nsec / 1000;
}
#endif
