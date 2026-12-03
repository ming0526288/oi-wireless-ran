/* Paper-private 16-bit HOL encoding, 10us units, not a TS38.321 BSR field.
 * Standard mode must not call this as an implicit wire-format extension.
 */
#ifndef NR_QUEST_HOL_H
#define NR_QUEST_HOL_H
#include <stddef.h>
#include <stdint.h>
static inline uint16_t quest_hol_quantize(uint64_t microseconds)
{
  uint64_t units = microseconds / 10;
  return units > UINT16_MAX ? UINT16_MAX : (uint16_t)units;
}
static inline int quest_hol_encode(uint8_t *out, size_t available, uint64_t us)
{
  if (!out || available < 2) return 0;
  uint16_t units = quest_hol_quantize(us);
  out[0] = units >> 8;
  out[1] = units & 255;
  return 2;
}
static inline int quest_hol_decode(const uint8_t *in, size_t available, uint32_t *us)
{
  if (!in || !us || available < 2) return 0;
  *us = ((uint32_t)in[0] * 256 + in[1]) * 10;
  return 2;
}
/* Private UE-wide HOL format: original BSR payload followed by 2 octets.
 * Long empty BSR also carries a zero/explicit HOL field as an engineering rule.
 * Return original payload length, reject inconsistent or truncated data.
 */
static inline int quest_bsr_decode(const uint8_t *ce, size_t wire_len, int short_bsr,
                                  uint32_t *hol_us)
{
  if (!ce || !hol_us || wire_len < 3) return 0;
  unsigned groups = short_bsr ? 1 : __builtin_popcount((unsigned)ce[0]);
  size_t original = short_bsr ? 1 : 1 + groups;
  if (wire_len != original + 2) return 0;
  return quest_hol_decode(ce+original,2,hol_us) ? (int)original : 0;
}
#endif
