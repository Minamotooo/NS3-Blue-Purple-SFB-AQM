/**
 * sfb-queue-disc.h
 *
 * ns-3 header for Stochastic Fair BLUE (SFB) queue discipline
 *
 * Based on:
 *   Feng, Shin, Kandlur, Saha — "The BLUE Active Queue Management
 *   Algorithms", IEEE/ACM Transactions on Networking, Vol. 10 No. 4,
 *   August 2002.  Section IV (pp. 521-525).
 */

#pragma once

#include "ns3/queue-disc.h"
#include "ns3/queue-size.h"
#include "ns3/random-variable-stream.h"
#include "ns3/traced-value.h"
#include "ns3/trace-source-accessor.h"
#include "ns3/drop-tail-queue.h"

#include <vector>
#include <deque>
#include <unordered_map>
#include <cstdint>
#include <cmath>

namespace ns3 {

// ═══════════════════════════════════════════════════════════════════════════
//  SfbFlowID  —  5-tuple connection identifier
//
//  Paper §IV-A:
//    "Each hash function maps a flow, via its connection ID (Source address,
//     Destination address, Source port, Destination port, Protocol), into
//     one of the N accounting bins in that level."
// ═══════════════════════════════════════════════════════════════════════════

struct SfbFlowID
{
  uint32_t srcIp   = 0;
  uint32_t dstIp   = 0;
  uint16_t srcPort = 0;
  uint16_t dstPort = 0;
  uint8_t  protocol = 0;   // IPPROTO_TCP=6, IPPROTO_UDP=17
};


// ═══════════════════════════════════════════════════════════════════════════
//  SfbBin  —  a single accounting bin
//
//  Paper §IV-A:
//    "Each bin in SFB keeps a marking/dropping probability p_m as in BLUE,
//     which is updated based on bin occupancy."
//
//  Paper Fig. 14:
//    if B[i][h_i].qlen > bin_size  →  p_m += Δ,  drop packet
//    if B[i][h_i].qlen == 0        →  p_m -= Δ
// ═══════════════════════════════════════════════════════════════════════════

struct SfbBin
{
  double   p_m  = 0.0;   // BLUE marking probability, always in [0, 1]
  uint32_t qlen = 0;     // packets currently mapped to this bin
  Time     lastUpdate = Time (0);  // last p_m update time (BLUE freeze-time)
};


// ═══════════════════════════════════════════════════════════════════════════
//  SfbQueueDisc  —  the complete ns-3 queue discipline
//
//  Implements all three layers from the paper:
//
//  [1]  Core SFB (§IV-A, Fig. 14)
//       Hash each packet's 5-tuple into one bin per level.
//       Compute p_min = min(p_m across all mapped bins).
//       p_min == 1  →  nonresponsive flow  →  rate-limit.
//       p_min <  1  →  probabilistic drop with probability p_min.
//
//  [2]  Moving hash (§IV-D)
//       Rotate hash functions every HashInterval enqueue calls.
//       Mitigates persistent misclassification of responsive flows.
//
//  [3]  Double-buffered warm-up (§IV-D)
//       A second bin set is maintained in parallel and pre-heated so
//       nonresponsive flows are caught immediately after rotation
//       (eliminates the "parole" window of the naive moving-hash).
// ═══════════════════════════════════════════════════════════════════════════

class SfbQueueDisc : public QueueDisc
{
public:

  // ── ns-3 boilerplate ────────────────────────────────────────────────────

  static TypeId GetTypeId ();

  SfbQueueDisc ();
  ~SfbQueueDisc () override;


  // ── Static analysis ─────────────────────────────────────────────────────

  /**
   * Closed-form misclassification probability — paper equation (1):
   *
   *   p = [ 1 - (1 - 1/N)^M ]^L
   *
   * @param L   number of levels
   * @param N   bins per level
   * @param M   number of simultaneously active nonresponsive flows
   * @return    probability a well-behaved TCP flow is mis-identified
   *
   * Paper §IV-C:
   *   "gives a closed-form expression of the probability that a well-behaved
   *    TCP flow gets misclassified as being nonresponsive."
   */
  static double MisclassificationProb (int L, int N, int M);


  // ── Accessors for per-bin state ──────────────────────────────────────────

  /** Returns p_m of the bin at (level, binIndex) in the active bin matrix. */
  double   GetBinPm   (int level, int binIndex) const;

  /** Returns the current packet occupancy of (level, binIndex). */
  uint32_t GetBinQlen (int level, int binIndex) const;

  /** Returns how many moving-hash rotations have occurred. */
  uint64_t GetHashRotationCount () const;


protected:

  // ── QueueDisc interface ──────────────────────────────────────────────────

  /**
   * DoEnqueue — core SFB decision per paper Fig. 14.
   *
   * 1. Hash 5-tuple into one bin per level.
   * 2. Update each bin's p_m based on occupancy.
   * 3. p_min = min(p_m) across all mapped bins.
   * 4. p_min == 1  →  ratelimit()
   *    p_min <  1  →  probabilistic drop with prob p_min
   * 5. Accept: increment bin qlen, enqueue to internal FIFO.
   */
  bool DoEnqueue (Ptr<QueueDiscItem> item) override;

  /**
   * DoDequeue — decrement bin occupancy when a packet leaves.
   * Must mirror DoEnqueue's bin accounting exactly.
   */
  Ptr<QueueDiscItem> DoDequeue () override;

  /** DoPeek — non-destructive front-of-queue inspection. */
  Ptr<const QueueDiscItem> DoPeek () override;

  /** CheckConfig — validate attribute combinations and create internal queue. */
  bool CheckConfig () override;

  /** InitializeParams — allocate bin matrices and draw initial hash seeds. */
  void InitializeParams () override;


private:

  // ── Internal types ───────────────────────────────────────────────────────

  using BinMatrix = std::vector<std::vector<SfbBin>>;   // [level][bin_index]

  // Per-flow token bucket for rate-limiting nonresponsive flows
  // Paper §IV-A: "limited to a fixed amount of bandwidth"
  struct TokenBucket
  {
    double tokens   = 0.0;
    Time   lastSeen = Time (0);
  };


  // ── Private methods ──────────────────────────────────────────────────────

  /**
   * Rotate active ↔ warm-up bins — moving hash (§IV-D).
   *
   * Paper: "As one set of bins is being used for queue management,
   *         a second set of bins using the next set of hash functions
   *         can be warmed up. Consequently, nonresponsive flows are
   *         rate-limited right from the beginning."
   */
  void RotateHashes ();

  /**
   * Token-bucket rate limiter for a single nonresponsive flow.
   *
   * @param flow      identifies the flow being policed
   * @param pktBytes  size of the arriving packet in bytes
   * @return true  → within rate limit, accept packet
   *         false → exceeds limit, caller should drop
   */
  bool ApplyRateLimit (const SfbFlowID& flow, uint32_t pktBytes);

  /**
   * Extract a 5-tuple SfbFlowID from an ns-3 QueueDiscItem.
   * Peeks IP, TCP, and UDP headers without modifying the packet.
   */
  SfbFlowID ExtractFlowID (Ptr<const QueueDiscItem> item) const;

  /**
   * Bob Jenkins one-at-a-time hash over the 5-tuple with a per-level seed.
   *
   * @param flow   5-tuple to hash
   * @param level  which level (selects the seed from @p seeds)
   * @param seeds  vector of per-level seeds (active or warm-up)
   * @return       bin index in [0, m_binsPerLevel)
   */
  int BinIndex (const SfbFlowID&            flow,
                int                          level,
                const std::vector<uint32_t>& seeds) const;

  /** Hash SfbFlowID to uint64 key for unordered_map. */
  uint64_t FlowKey (const SfbFlowID& flow) const;


  // ── Attributes (set via ns-3 attribute system) ───────────────────────────

  // Paper §IV-B: "two hash functions each mapping to 23 bins"
  int    m_levels      = 2;       ///< L — number of hash levels
  int    m_binsPerLevel = 23;     ///< N — bins per level
  int    m_binSize     = 13;      ///< max packets per bin before p_m increments
  double m_delta       = 0.0025;  ///< BLUE increment step (d1)
  double m_decrement   = 0.00025; ///< BLUE decrement step (d2)
  Time   m_freezeTime  = MilliSeconds (10); ///< min interval between bin p_m updates
  double m_rateLimitBps = 0.16e6 / 8.0; ///< bytes/s cap for nonresponsive flows
  int    m_hashInterval = 0;      ///< enqueue calls between hash rotations (0=off)
  QueueSize m_bufferSize{QueueSizeUnit::BYTES, 200000}; ///< internal FIFO capacity


  // ── Runtime state ────────────────────────────────────────────────────────

  // Active bin matrix (L × N) — drives every enqueue decision
  BinMatrix m_bins;

  // Warm-up bin matrix (L × N) — pre-heated in parallel, swapped in on rotation
  // Paper §IV-D: eliminates the "parole" window of naive moving hash
  BinMatrix m_warm;

  // Independent hash seeds — one per level
  std::vector<uint32_t> m_seeds;       ///< active seeds
  std::vector<uint32_t> m_warmSeeds;   ///< warm-up seeds

  // Per-packet bin accounting — stores active+warm bin indices and the
  // rotation epoch for every accepted packet.  DoDequeue uses the epoch
  // delta to pick the correct index set after hash rotation:
  //   epochDiff == 0: use activeIdx (m_bins) and warmIdx (m_warm)
  //   epochDiff == 1: old warm is now active -> use warmIdx for m_bins only
  //   epochDiff >= 2: both stale, skip (accepted approximation)
  struct PacketRecord
  {
    std::vector<int> activeIdx;
    std::vector<int> warmIdx;    ///< empty when m_hashInterval == 0
    uint64_t         epoch = 0;
  };
  std::unordered_map<uint64_t, std::deque<PacketRecord>> m_flowBinMap;

  // Token buckets — one per rate-limited flow, keyed on FlowKey(flow)
  std::unordered_map<uint64_t, TokenBucket> m_tokenBuckets;

  // RNG shared across all probabilistic decisions
  Ptr<UniformRandomVariable> m_rng;

  // Counters
  uint64_t m_enqueueCount  = 0;   ///< total enqueue calls (drives rotation)
  uint64_t m_hashRotations = 0;   ///< number of hash rotations performed


  // ── Trace sources ────────────────────────────────────────────────────────

  TracedValue<double>   m_pminTrace;          ///< p_min of last enqueued packet
  TracedValue<uint32_t> m_rateLimitedTrace;   ///< cumulative rate-limited events
};

} // namespace ns3