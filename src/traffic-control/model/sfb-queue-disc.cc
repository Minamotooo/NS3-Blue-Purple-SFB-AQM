/**
 * sfb-queue-disc.cpp
 *
 * ns-3 implementation of Stochastic Fair BLUE (SFB)
 *
 * Based on:
 *   Feng, Shin, Kandlur, Saha — "The BLUE Active Queue Management
 *   Algorithms", IEEE/ACM Transactions on Networking, Vol. 10 No. 4,
 *   August 2002.  Section IV (pp. 521-525).
 *
 * Three layers implemented:
 *   [1] Core SFB          §IV-A, Fig. 14
 *   [2] Moving hash       §IV-D  (hash_interval > 0)
 *   [3] Double-buffered   §IV-D  (always on when moving hash is on)
 */

#include "sfb-queue-disc.h"

#include "ns3/log.h"
#include "ns3/simulator.h"
#include "ns3/ipv4-header.h"
#include "ns3/ipv4-queue-disc-item.h"   // needed: GetHeader() carries IP hdr separately
#include "ns3/tcp-header.h"
#include "ns3/udp-header.h"
#include "ns3/boolean.h"
#include "ns3/double.h"
#include "ns3/integer.h"
#include "ns3/uinteger.h"

namespace ns3 {

NS_LOG_COMPONENT_DEFINE ("SfbQueueDisc");
NS_OBJECT_ENSURE_REGISTERED (SfbQueueDisc);

// ═══════════════════════════════════════════════════════════════════════════
//  TypeId registration — exposes every SFB knob to ns-3 attributes
// ═══════════════════════════════════════════════════════════════════════════

TypeId SfbQueueDisc::GetTypeId ()
{
  static TypeId tid = TypeId ("ns3::SfbQueueDisc")
    .SetParent<QueueDisc> ()
    .SetGroupName ("TrafficControl")
    .AddConstructor<SfbQueueDisc> ()

    // ── Bloom-filter topology ───────────────────────────────────────────
    // Paper §IV-B: "two hash functions each mapping to 23 bins"
    .AddAttribute ("Levels",
                   "L: number of hash levels (= independent hash functions). "
                   "Creates N^L virtual buckets per paper eq. 1.",
                   IntegerValue (2),
                   MakeIntegerAccessor (&SfbQueueDisc::m_levels),
                   MakeIntegerChecker<int> (1, 16))

    .AddAttribute ("BinsPerLevel",
                   "N: bins per level. Total state = L * N bins.",
                   IntegerValue (23),
                   MakeIntegerAccessor (&SfbQueueDisc::m_binsPerLevel),
                   MakeIntegerChecker<int> (2, 1024))

    // ── Bin sizing ──────────────────────────────────────────────────────
    // Paper §IV-B: "size of each bin is set to 13, approximately 50% more
    //               than 1/23 of the available buffer space."
    .AddAttribute ("BinSize",
                   "Maximum packets per bin before p_m is incremented. "
                   "Set to ~50% above (BufferPkts / N) to allow overbooking.",
                   IntegerValue (13),
                   MakeIntegerAccessor (&SfbQueueDisc::m_binSize),
                   MakeIntegerChecker<int> (1, 65535))

    // ── BLUE step size ──────────────────────────────────────────────────
    .AddAttribute ("Delta",
                   "Δ: step size for incrementing/decrementing per-bin p_m.",
                   DoubleValue (0.0025),
                   MakeDoubleAccessor (&SfbQueueDisc::m_delta),
                   MakeDoubleChecker<double> (1e-6, 1.0))

    .AddAttribute ("Decrement",
             "d2: per-bin p_m decrement when the bin occupancy is zero.",
             DoubleValue (0.00025),
             MakeDoubleAccessor (&SfbQueueDisc::m_decrement),
             MakeDoubleChecker<double> (1e-6, 1.0))

    .AddAttribute ("FreezeTime",
             "Minimum interval between updates of the same bin p_m.",
             TimeValue (MilliSeconds (10)),
             MakeTimeAccessor (&SfbQueueDisc::m_freezeTime),
             MakeTimeChecker ())

    // ── Rate limiting ───────────────────────────────────────────────────
    // Paper §IV-B: "rate-limit nonresponsive flows to 0.16 Mb/s"
    .AddAttribute ("RateLimitBps",
                   "Bytes per second cap applied to any flow whose p_min reaches 1. "
                   "Enforced via a per-flow token bucket.",
                   DoubleValue (0.16e6 / 8.0),   // convert Mb/s → bytes/s
                   MakeDoubleAccessor (&SfbQueueDisc::m_rateLimitBps),
                   MakeDoubleChecker<double> (1.0))

    // ── Moving hash (§IV-D) ─────────────────────────────────────────────
    // Paper: "periodically or randomly reset the bins and change the
    //         hash functions"
    .AddAttribute ("HashInterval",
                   "Rotate hash functions every N enqueue calls. "
                   "0 = disabled (static SFB, no moving hash).",
                   IntegerValue (0),
                   MakeIntegerAccessor (&SfbQueueDisc::m_hashInterval),
                   MakeIntegerChecker<int> (0))

    // ── Internal FIFO capacity ──────────────────────────────────────────
    // Paper §IV-B: "configured with 200 kB of buffer space"
    // This attribute is read by CheckConfig() when it creates the internal
    // DropTailQueue.  It must live here (not inherited as "MaxSize") because
    // ObjectFactory only searches the disc's own TypeId chain; passing
    // "MaxSize" to tch.SetRootQueueDisc() triggers "Invalid attribute set".
    .AddAttribute ("BufferSize",
                   "Capacity of the internal FIFO queue. "
                   "Paper §IV-B specifies 200 kB.",
                   QueueSizeValue (QueueSize (QueueSizeUnit::BYTES, 200000)),
                   MakeQueueSizeAccessor (&SfbQueueDisc::m_bufferSize),
                   MakeQueueSizeChecker ())

    // ── Trace sources ───────────────────────────────────────────────────
    .AddTraceSource ("PminTrace",
                     "p_min value computed for the most recently enqueued packet.",
                     MakeTraceSourceAccessor (&SfbQueueDisc::m_pminTrace),
                     "ns3::TracedValueCallback::Double")

    .AddTraceSource ("RateLimitedFlow",
                     "Fired when a packet is identified as nonresponsive (p_min=1).",
                     MakeTraceSourceAccessor (&SfbQueueDisc::m_rateLimitedTrace),
                     "ns3::TracedValueCallback::Uint32")
  ;
  return tid;
}


// ═══════════════════════════════════════════════════════════════════════════
//  Construction / destruction
// ═══════════════════════════════════════════════════════════════════════════

SfbQueueDisc::SfbQueueDisc ()
  : QueueDisc (QueueDiscSizePolicy::SINGLE_INTERNAL_QUEUE),
    m_pminTrace (0.0),
    m_rateLimitedTrace (0)
{
  NS_LOG_FUNCTION (this);
  m_rng = CreateObject<UniformRandomVariable> ();
}

SfbQueueDisc::~SfbQueueDisc ()
{
  NS_LOG_FUNCTION (this);
}


// ═══════════════════════════════════════════════════════════════════════════
//  InitializeParams  —  allocate bin matrices and draw initial hash seeds
// ═══════════════════════════════════════════════════════════════════════════

void SfbQueueDisc::InitializeParams ()
{
  NS_LOG_FUNCTION (this);
  Time now = Simulator::Now ();

  // Active bins — used for every enqueue decision
  m_bins.assign (m_levels, std::vector<SfbBin> (m_binsPerLevel));

  // Warm-up bins — pre-heated in parallel, swapped in on hash rotation
  // Paper §IV-D: "a second set of bins using the next set of hash functions
  //               can be warmed up … nonresponsive flows are rate-limited
  //               right from the beginning."
  m_warm.assign (m_levels, std::vector<SfbBin> (m_binsPerLevel));

  // Draw one independent seed per level for both active and warm-up sets
  m_seeds.resize (m_levels);
  m_warmSeeds.resize (m_levels);
  for (int l = 0; l < m_levels; ++l)
    {
      for (int b = 0; b < m_binsPerLevel; ++b)
        {
          m_bins[l][b].lastUpdate = now;
          m_warm[l][b].lastUpdate = now;
        }
      m_seeds[l]     = static_cast<uint32_t> (m_rng->GetInteger (0, 0xFFFFFFFF));
      m_warmSeeds[l] = static_cast<uint32_t> (m_rng->GetInteger (0, 0xFFFFFFFF));
    }

  m_enqueueCount = 0;
  m_hashRotations = 0;
  m_flowBinMap.clear ();
  m_tokenBuckets.clear ();

  NS_LOG_INFO ("SFB initialised: L=" << m_levels
               << " N=" << m_binsPerLevel
               << " bin_size=" << m_binSize
               << " d1=" << m_delta
               << " d2=" << m_decrement
               << " freeze=" << m_freezeTime.GetMilliSeconds () << "ms"
               << " hash_interval=" << m_hashInterval);
}


// ═══════════════════════════════════════════════════════════════════════════
//  CheckConfig  —  validate attribute combinations
// ═══════════════════════════════════════════════════════════════════════════

bool SfbQueueDisc::CheckConfig ()
{
  NS_LOG_FUNCTION (this);

  if (GetNInternalQueues () == 0)
    {
      // Create the internal FIFO using our own BufferSize attribute.
      // Using the inherited "MaxSize" approach fails because ObjectFactory
      // looks up attributes in the disc's own TypeId chain only — passing
      // "MaxSize" to tch.SetRootQueueDisc() raises "Invalid attribute set".
      AddInternalQueue (CreateObjectWithAttributes<DropTailQueue<QueueDiscItem>> (
        "MaxSize", QueueSizeValue (m_bufferSize)));
    }

  if (GetNInternalQueues () != 1)
    {
      NS_LOG_ERROR ("SfbQueueDisc requires exactly one internal queue.");
      return false;
    }

  if (m_binSize > static_cast<int> (
        GetInternalQueue (0)->GetMaxSize ().GetValue () / m_binsPerLevel) * 2)
    {
      NS_LOG_WARN ("bin_size may be too large relative to queue capacity. "
                   "Paper recommends ~50% overbooking over 1/N of buffer.");
    }

  return true;
}


// ═══════════════════════════════════════════════════════════════════════════
//  DoEnqueue  —  core SFB decision (paper Fig. 14)
//
//  Pseudocode from Fig. 14:
//    enque():
//      Calculate hashes h_0 … h_{L-1}
//      Update bins at each level
//      p_min = min(B[0][h_0].p_m, …, B[L-1][h_{L-1}].p_m)
//      if (p_min == 1)  ratelimit()
//      else             mark/drop with probability p_min
// ═══════════════════════════════════════════════════════════════════════════

bool SfbQueueDisc::DoEnqueue (Ptr<QueueDiscItem> item)
{
  NS_LOG_FUNCTION (this << item);
  Time now = Simulator::Now ();

  ++m_enqueueCount;

  // ── Optional: rotate hash functions (moving hash §IV-D) ────────────────
  if (m_hashInterval > 0 && m_enqueueCount % m_hashInterval == 0)
    {
      RotateHashes ();
    }

  // ── Extract 5-tuple flow identifier ────────────────────────────────────
  SfbFlowID flow = ExtractFlowID (item);

  const uint32_t pktBytes = item->GetSize ();

  // ── Step 1: per-level bin updates ──────────────────────────────────────
  // Paper Fig. 14:
  //   for i = 0 to L-1:
  //     if B[i][h_i].qlen > bin_size  →  p_m += Δ,  drop packet
  //     else if B[i][h_i].qlen == 0   →  p_m -= Δ
  std::vector<int> activeIdx (m_levels);
  std::vector<int> warmIdx   (m_levels);

  for (int l = 0; l < m_levels; ++l)
    {
      activeIdx[l] = BinIndex (flow, l, m_seeds);
      warmIdx[l]   = BinIndex (flow, l, m_warmSeeds);

      SfbBin& ab = m_bins[l][activeIdx[l]];

      // Paper Fig. 14: drop and exit immediately when bin is full.
      // Remaining levels must NOT be processed (no spurious p_m decrement).
      if (ab.qlen > static_cast<uint32_t> (m_binSize))
        {
          if (now - ab.lastUpdate > m_freezeTime)
            {
              ab.p_m = std::min (1.0, ab.p_m + m_delta);
              ab.lastUpdate = now;
            }
          DropBeforeEnqueue (item, "BinFull");
          return false;
        }
      else if (ab.qlen == 0)
        {
          if (now - ab.lastUpdate > m_freezeTime)
            {
              ab.p_m = std::max (0.0, ab.p_m - m_decrement);
              ab.lastUpdate = now;
            }
        }

      if (m_hashInterval > 0)
        {
          SfbBin& wb = m_warm[l][warmIdx[l]];
          if (wb.qlen > static_cast<uint32_t> (m_binSize))
            {
              if (now - wb.lastUpdate > m_freezeTime)
                {
                  wb.p_m = std::min (1.0, wb.p_m + m_delta);
                  wb.lastUpdate = now;
                }
            }
          else if (wb.qlen == 0)
            {
              if (now - wb.lastUpdate > m_freezeTime)
                {
                  wb.p_m = std::max (0.0, wb.p_m - m_decrement);
                  wb.lastUpdate = now;
                }
            }
        }
    }

  // ── Step 2: compute p_min ──────────────────────────────────────────────
  // Paper: "The decision to mark a packet is based on p_min,
  //         the minimum p_m value of all bins to which the flow is mapped."
  double pMin = 1.0;
  for (int l = 0; l < m_levels; ++l)
    pMin = std::min (pMin, m_bins[l][activeIdx[l]].p_m);

  m_pminTrace = pMin;
  NS_LOG_DEBUG ("p_min = " << pMin << " for flow "
                << flow.srcIp << ":" << flow.srcPort
                << " → " << flow.dstIp << ":" << flow.dstPort);

  // ── Step 3: classify the flow ──────────────────────────────────────────
  // Paper: "If p_min is 1, the packet is identified as belonging to a
  //         nonresponsive flow and is then rate-limited."
  if (pMin >= 1.0)
    {
      ++m_rateLimitedTrace;
      NS_LOG_INFO ("Nonresponsive flow detected — applying rate limit.");

      if (!ApplyRateLimit (flow, pktBytes))
        {
          DropBeforeEnqueue (item, "RateLimited");
          return false;
        }
      // Within rate-limit allowance: fall through and enqueue
    }
  else
    {
      // Probabilistic drop for responsive flows
      // Paper: "mark/drop with probability p_min"
      if (m_rng->GetValue () < pMin)
        {
          DropBeforeEnqueue (item, "SfbProbabilisticDrop");
          return false;
        }
    }

  // ── Step 4: accept — enqueue and update occupancy ──────────────────────
  // Pre-check: if the FIFO is already full, drop via DropBeforeEnqueue so
  // the drop is counted correctly and bin qlen is never incremented for it.
  Ptr<InternalQueue> iq = GetInternalQueue (0);
  if (iq->GetCurrentSize () >= iq->GetMaxSize ())
    {
      DropBeforeEnqueue (item, "QueueFull");
      return false;
    }

  bool ok = iq->Enqueue (item);

  if (ok)
    {
      for (int l = 0; l < m_levels; ++l)
        {
          m_bins[l][activeIdx[l]].qlen++;

          // Mirror qlen into the warm bins so their p_m can be pre-heated
          // correctly.  Without this, warm qlen stays 0 → p_m decays to 0
          // → after every rotation the bad flow gets a clean slate and is
          // never identified as nonresponsive.
          if (m_hashInterval > 0)
            m_warm[l][warmIdx[l]].qlen++;
        }

      // Build a PacketRecord with both index sets and the current epoch so
      // DoDequeue can apply the right decrement after hash rotation.
      PacketRecord rec;
      rec.activeIdx = activeIdx;
      if (m_hashInterval > 0) rec.warmIdx = warmIdx;
      rec.epoch     = m_hashRotations;

      uint64_t key = FlowKey (flow);
      m_flowBinMap[key].push_back (std::move (rec));

      NS_LOG_LOGIC ("Enqueued — queue size: " << GetCurrentSize ()
                    << "  p_min: " << pMin);
    }

  return ok;
}


// ═══════════════════════════════════════════════════════════════════════════
//  DoDequeue  —  decrement bin occupancy on every successful dequeue
// ═══════════════════════════════════════════════════════════════════════════

Ptr<QueueDiscItem> SfbQueueDisc::DoDequeue ()
{
  NS_LOG_FUNCTION (this);

  Ptr<InternalQueue> iq = GetInternalQueue (0);
  Ptr<QueueDiscItem> item = iq->Dequeue ();
  if (!item)
    {
      NS_LOG_LOGIC ("Queue empty on dequeue.");
      return nullptr;
    }

  SfbFlowID flow = ExtractFlowID (item);
  uint64_t  key  = FlowKey (flow);

  auto it = m_flowBinMap.find (key);
  if (it != m_flowBinMap.end () && !it->second.empty ())
    {
      const PacketRecord& rec = it->second.front ();
      uint64_t epochDiff = m_hashRotations - rec.epoch;

      if (epochDiff == 0)
        {
          // Same epoch: decrement both active and warm bins.
          for (int l = 0; l < m_levels; ++l)
            {
              if (m_bins[l][rec.activeIdx[l]].qlen > 0)
                --m_bins[l][rec.activeIdx[l]].qlen;
              if (!rec.warmIdx.empty () && m_warm[l][rec.warmIdx[l]].qlen > 0)
                --m_warm[l][rec.warmIdx[l]].qlen;
            }
        }
      else if (epochDiff == 1)
        {
          // One rotation has occurred: old warm bins are now the active bins.
          // Use warmIdx to decrement m_bins; old activeIdx are stale.
          // New warm bins (fresh after rotation) need no decrement.
          if (!rec.warmIdx.empty ())
            for (int l = 0; l < m_levels; ++l)
              if (m_bins[l][rec.warmIdx[l]].qlen > 0)
                --m_bins[l][rec.warmIdx[l]].qlen;
        }
      // epochDiff >= 2: both index sets are completely stale after two or
      // more rotations; accept the small qlen approximation error.

      it->second.pop_front ();
      if (it->second.empty ())
        m_flowBinMap.erase (it);
    }

  return item;
}


// ═══════════════════════════════════════════════════════════════════════════
//  DoPeek
// ═══════════════════════════════════════════════════════════════════════════

Ptr<const QueueDiscItem> SfbQueueDisc::DoPeek ()
{
  NS_LOG_FUNCTION (this);
  Ptr<InternalQueue> iq = GetInternalQueue (0);
  return iq->Peek ();
}


// ═══════════════════════════════════════════════════════════════════════════
//  RotateHashes  —  double-buffered moving hash (paper §IV-D)
//
//  Paper: "As one set of bins is being used for queue management, a second
//          set of bins using the next set of hash functions can be warmed
//          up … nonresponsive flows are rate-limited right from the
//          beginning."
// ═══════════════════════════════════════════════════════════════════════════

void SfbQueueDisc::RotateHashes ()
{
  NS_LOG_FUNCTION (this);
  Time now = Simulator::Now ();

  // Swap warm-up set into active position
  m_bins  = m_warm;
  m_seeds = m_warmSeeds;

  // Fresh warm-up set with new random seeds
  m_warm.assign (m_levels, std::vector<SfbBin> (m_binsPerLevel));
  for (int l = 0; l < m_levels; ++l)
    {
      for (int b = 0; b < m_binsPerLevel; ++b)
        {
          m_warm[l][b].lastUpdate = now;
        }
      m_warmSeeds[l] = static_cast<uint32_t> (m_rng->GetInteger (0, 0xFFFFFFFF));
    }

  // Do NOT clear m_flowBinMap.  Each PacketRecord carries an epoch field;
  // DoDequeue uses epochDiff to decide which index set is still valid after
  // this rotation.  Clearing here was discarding in-flight packets' records,
  // causing qlen to never be decremented and bins to appear permanently full.
  ++m_hashRotations;

  NS_LOG_INFO ("Hash rotation #" << m_hashRotations
               << " at tick " << m_enqueueCount);
}


// ═══════════════════════════════════════════════════════════════════════════
//  ApplyRateLimit  —  token bucket per identified nonresponsive flow
//
//  Paper §IV-A: "flows identified as being nonresponsive are simply limited
//                to a fixed amount of bandwidth … enforced by limiting the
//                rate of packet enqueues for flows with p_min values of 1."
// ═══════════════════════════════════════════════════════════════════════════

bool SfbQueueDisc::ApplyRateLimit (const SfbFlowID& flow, uint32_t pktBytes)
{
  NS_LOG_FUNCTION (this << pktBytes);

  uint64_t key = FlowKey (flow);
  auto&    tb  = m_tokenBuckets[key];

  Time now     = Simulator::Now ();
  double elapsed = (now - tb.lastSeen).GetSeconds ();

  if (tb.lastSeen == Time (0))
    elapsed = 0.0;

  // Refill tokens at the configured rate cap
  tb.tokens   = std::min (static_cast<double> (pktBytes),
                         tb.tokens + elapsed * m_rateLimitBps);
  tb.lastSeen = now;

  if (tb.tokens >= static_cast<double> (pktBytes))
    {
      tb.tokens -= pktBytes;
      return true;   // within allowance
    }

  return false;   // exceeds cap — caller drops
}


// ═══════════════════════════════════════════════════════════════════════════
//  ExtractFlowID  —  pull 5-tuple from IP/TCP/UDP headers
//
//  Paper §IV-A: "Source address, Destination address, Source port,
//                Destination port, Protocol"
// ═══════════════════════════════════════════════════════════════════════════

SfbFlowID SfbQueueDisc::ExtractFlowID (Ptr<const QueueDiscItem> item) const
{
  SfbFlowID f;

  // CRITICAL: In ns-3, Ipv4QueueDiscItem stores the IP header as METADATA
  // via GetHeader(), NOT inside the packet buffer returned by GetPacket().
  // Calling GetPacket()->PeekHeader<Ipv4Header>() always returns 0 and yields
  // an all-zeros FlowID for every flow, breaking all per-flow accounting.
  // Fix: cast to Ipv4QueueDiscItem and call GetHeader() directly.
  Ptr<const Ipv4QueueDiscItem> ipItem =
      DynamicCast<const Ipv4QueueDiscItem> (item);
  if (!ipItem)
    return f;   // non-IPv4 traffic: return zero FlowID

  const Ipv4Header& ipHdr = ipItem->GetHeader ();
  f.srcIp    = ipHdr.GetSource ()     .Get ();
  f.dstIp    = ipHdr.GetDestination ().Get ();
  f.protocol = ipHdr.GetProtocol ();

  // GetPacket() returns the L4 payload (TCP or UDP header + data), no IP hdr.
  Ptr<const Packet> pkt = item->GetPacket ();
  if (!pkt)
    return f;
  Ptr<Packet> copy = pkt->Copy ();

  if (f.protocol == 6)    // TCP
    {
      TcpHeader tcpHdr;
      if (copy->PeekHeader (tcpHdr))
        {
          f.srcPort = tcpHdr.GetSourcePort ();
          f.dstPort = tcpHdr.GetDestinationPort ();
        }
    }
  else if (f.protocol == 17)   // UDP
    {
      UdpHeader udpHdr;
      if (copy->PeekHeader (udpHdr))
        {
          f.srcPort = udpHdr.GetSourcePort ();
          f.dstPort = udpHdr.GetDestinationPort ();
        }
    }

  return f;
}


// ═══════════════════════════════════════════════════════════════════════════
//  BinIndex  —  Bob Jenkins one-at-a-time hash → bin number
// ═══════════════════════════════════════════════════════════════════════════

int SfbQueueDisc::BinIndex (const SfbFlowID&            flow,
                             int                          level,
                             const std::vector<uint32_t>& seeds) const
{
  uint32_t h = seeds[level];

  auto mix = [&] (uint32_t v) {
    h += v;
    h += (h << 10);
    h ^= (h >>  6);
  };

  mix (flow.srcIp);
  mix (flow.dstIp);
  mix (static_cast<uint32_t> (flow.srcPort) << 16 | flow.dstPort);
  mix (flow.protocol);

  h += (h <<  3);
  h ^= (h >> 11);
  h += (h << 15);

  return static_cast<int> (h % static_cast<uint32_t> (m_binsPerLevel));
}


// ═══════════════════════════════════════════════════════════════════════════
//  FlowKey  —  compress FlowID to uint64 for unordered_map
// ═══════════════════════════════════════════════════════════════════════════

uint64_t SfbQueueDisc::FlowKey (const SfbFlowID& f) const
{
  uint64_t h = 1469598103934665603ull;
  auto mix = [&h] (uint64_t v) {
    h ^= v;
    h *= 1099511628211ull;
  };

  mix (f.srcIp);
  mix (f.dstIp);
  mix (f.srcPort);
  mix (f.dstPort);
  mix (f.protocol);
  return h;
}


// ═══════════════════════════════════════════════════════════════════════════
//  MisclassificationProb  —  paper equation (1)
//
//  p = [1 - (1 - 1/N)^M]^L
//
//  §IV-C: "gives a closed-form expression of the probability that a
//          well-behaved TCP flow gets misclassified as being nonresponsive
//          as a function of number of levels L, bins per level N, and
//          number of nonresponsive flows M."
// ═══════════════════════════════════════════════════════════════════════════

double SfbQueueDisc::MisclassificationProb (int L, int N, int M)
{
  double perLevel = 1.0 - std::pow (1.0 - 1.0 / N, static_cast<double> (M));
  return std::pow (perLevel, static_cast<double> (L));
}


// ═══════════════════════════════════════════════════════════════════════════
//  Accessors
// ═══════════════════════════════════════════════════════════════════════════

double SfbQueueDisc::GetBinPm (int level, int binIndex) const
{
  NS_ASSERT_MSG (level    >= 0 && level    < m_levels,      "Level out of range");
  NS_ASSERT_MSG (binIndex >= 0 && binIndex < m_binsPerLevel, "Bin index out of range");
  return m_bins[level][binIndex].p_m;
}

uint32_t SfbQueueDisc::GetBinQlen (int level, int binIndex) const
{
  NS_ASSERT_MSG (level    >= 0 && level    < m_levels,      "Level out of range");
  NS_ASSERT_MSG (binIndex >= 0 && binIndex < m_binsPerLevel, "Bin index out of range");
  return m_bins[level][binIndex].qlen;
}

uint64_t SfbQueueDisc::GetHashRotationCount () const
{
  return m_hashRotations;
}

} // namespace ns3