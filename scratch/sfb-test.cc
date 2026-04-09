#include "ns3/core-module.h"
#include "ns3/network-module.h"
#include "ns3/internet-module.h"
#include "ns3/point-to-point-module.h"
#include "ns3/applications-module.h"
#include "ns3/traffic-control-module.h"
#include "ns3/ipv4-header.h"
#include "ns3/ipv4-queue-disc-item.h"
#include "ns3/sfb-queue-disc.h"

using namespace ns3;

NS_LOG_COMPONENT_DEFINE ("SfbReplication");

// ── Globals for loss tracking ────────────────────────────────────────────
uint64_t g_tcpRxPkts    = 0;
uint64_t g_badRxPkts    = 0;
uint64_t g_tcpRxBytes   = 0;
uint64_t g_badRxBytes   = 0;
uint64_t g_tcpDropPkts  = 0;
uint64_t g_badDropPkts  = 0;
uint64_t g_tcpDropBytes = 0;
uint64_t g_badDropBytes = 0;
bool     g_measuring = false;   // only count during the 100-s measurement window

void TcpRxCallback  (Ptr<const Packet> p, const Address&)
{
  if (!g_measuring)
    {
      return;
    }
  ++g_tcpRxPkts;
  g_tcpRxBytes += p->GetSize ();
}

void BadRxCallback  (Ptr<const Packet> p, const Address&)
{
  if (!g_measuring)
    {
      return;
    }
  ++g_badRxPkts;
  g_badRxBytes += p->GetSize ();
}

// Classify a queued-disc drop by inspecting the IP protocol field.
// UDP == nonresponsive bad flow; TCP == legitimate flow.
// NOTE: in ns-3 the IP header is stored as metadata in Ipv4QueueDiscItem,
//       NOT in the packet buffer — PeekHeader() would always return 0.
//       We must cast to Ipv4QueueDiscItem and call GetHeader() instead.
void DropCallback (Ptr<const QueueDiscItem> item, const char* reason)
{
  if (!g_measuring) return;
  const uint32_t sz = item ? item->GetSize () : 0;
  Ptr<const Ipv4QueueDiscItem> ipItem =
      DynamicCast<const Ipv4QueueDiscItem> (item);
  if (!ipItem)
    {
      ++g_tcpDropPkts;
      g_tcpDropBytes += sz;
      return;
    }

  if (ipItem->GetHeader ().GetProtocol () == 17)
    {
      ++g_badDropPkts;
      g_badDropBytes += sz;
    }
  else
    {
      ++g_tcpDropPkts;
      g_tcpDropBytes += sz;
    }
}

void StartMeasuring () { g_measuring = true; }

int main (int argc, char *argv[])
{
  // ── Paper §IV-B parameters ─────────────────────────────────────────────
  uint32_t nTcpFlows   = 400;     // paper: "400 TCP sources"
  uint32_t pktSizeBytes = 1000;   // paper: "1 kB packets"
  double   badRateMbps = 45.0;    // paper tests both 2 Mb/s and 45 Mb/s
  double   warmup      = 100.0;   // paper: measure AFTER 100 s
  double   measure     = 100.0;   // paper: measure FOR  100 s
  // Start windows are exposed as knobs because ns-3 OnOff TCP aborts on
  // connection-failed callbacks. Delaying the bad UDP source avoids starving
  // initial TCP handshakes while preserving the long measurement interval.
  double   tcpStartMin = 1.0;
  double   tcpStartMax = 3.0;
  double   badStart    = 10.0;
  double   simTime     = warmup + measure;

  CommandLine cmd;
  cmd.AddValue ("nTcp",    "Number of TCP flows",         nTcpFlows);
  cmd.AddValue ("pktSize", "Packet size (bytes)",         pktSizeBytes);
  cmd.AddValue ("badRate", "Nonresponsive flow Mb/s",     badRateMbps);
  cmd.AddValue ("tcpStartMin", "TCP source start min (s)", tcpStartMin);
  cmd.AddValue ("tcpStartMax", "TCP source start max (s)", tcpStartMax);
  cmd.AddValue ("badStart",    "Bad UDP flow start time (s)", badStart);
  cmd.Parse (argc, argv);

  if (tcpStartMax <= tcpStartMin)
    {
      NS_LOG_UNCOND ("tcpStartMax must be > tcpStartMin; adjusting to min+1s.");
      tcpStartMax = tcpStartMin + 1.0;
    }

  if (badStart < 0.0)
    {
      badStart = 0.0;
    }

  // ── Topology: mirrors Fig. 4 exactly ──────────────────────────────────
  //
  //   n0-n4  ──100Mbps──>  [A] ──45Mbps/10ms──>  [B]  ──100Mbps──>  n5-n9
  //   (mixed delays)                                       (mixed delays)
  //
  // Mixed access delays from Fig. 4:  1ms, 5ms, 5ms, 20ms, 20ms
  //
  NodeContainer sources, sinks, routers;
  sources.Create (5);    // n0-n4
  sinks.Create   (5);    // n5-n9
  routers.Create (2);    // A, B

  // Paper §IV-B: "same network as Fig. 4 with the transmission delay of
  // ALL of the links set to 10ms"  (not the mixed delays shown in Fig. 4)
  std::vector<std::string> srcDelays = {"10ms","10ms","10ms","10ms","10ms"};
  std::vector<std::string> snkDelays = {"10ms","10ms","10ms","10ms","10ms"};

  PointToPointHelper accessLink, bottleneck;
  accessLink.SetDeviceAttribute ("DataRate", StringValue ("100Mbps"));
  // Disable default queue — only SFB manages the bottleneck
  bottleneck.SetDeviceAttribute  ("DataRate", StringValue ("45Mbps"));
  bottleneck.SetChannelAttribute ("Delay",    StringValue ("10ms"));
  bottleneck.SetQueue ("ns3::DropTailQueue",
                       "MaxSize", StringValue ("1p"));

  NetDeviceContainer sourceDevs[5], sinkDevs[5];
  for (int i = 0; i < 5; ++i)
    {
      accessLink.SetChannelAttribute ("Delay", StringValue (srcDelays[i]));
      sourceDevs[i] = accessLink.Install (sources.Get (i), routers.Get (0));

      accessLink.SetChannelAttribute ("Delay", StringValue (snkDelays[i]));
      sinkDevs[i] = accessLink.Install (routers.Get (1), sinks.Get (i));
    }

  NetDeviceContainer bottleneckDevs =
      bottleneck.Install (routers.Get (0), routers.Get (1));

  // ── Internet stack ─────────────────────────────────────────────────────
  // IMPORTANT: InternetStackHelper MUST be installed before
  // TrafficControlHelper because tch.Install() needs the
  // TrafficControlLayer that lives inside the Internet stack.
  // Installing tch first leaves tc==nullptr and triggers NS_ASSERT(tc).
  InternetStackHelper stack;
  stack.Install (sources);
  stack.Install (sinks);
  stack.Install (routers);

  // ── SFB on the bottleneck (paper §IV-B) ───────────────────────────────
  // "SFB queue is configured with 200 kB of buffer space and maintains
  //  two hash functions each mapping to 23 bins.
  //  The size of each bin is set to 13."
  TrafficControlHelper tch;
  tch.SetRootQueueDisc ("ns3::SfbQueueDisc",
    "Levels",       IntegerValue (2),
    "BinsPerLevel", IntegerValue (23),
    "BinSize",      IntegerValue (13),
    "Delta",        DoubleValue  (0.0025),
    "RateLimitBps", DoubleValue  (0.16e6 / 8.0),   // "rate-limit to 0.16 Mb/s"
    "HashInterval", IntegerValue (0),               // 0 = static SFB (paper §IV-B)
    "BufferSize",   QueueSizeValue (QueueSize ("200000B")));  // paper: 200 kB
  // Note: MaxSize is set here as an attribute (inherited from QueueDisc base
  // class) so CheckConfig() can read it via GetMaxSize() when it creates the
  // internal FIFO.  Do NOT call qd->GetInternalQueue(0) right after
  // tch.Install() — CheckConfig() runs lazily at sim-start, so m_queues is
  // still empty and GetInternalQueue(0) would fire NS_ASSERT(i<m_queues.size()).

  QueueDiscContainer qdiscs = tch.Install (bottleneckDevs.Get (0));
  Ptr<QueueDisc> qd = qdiscs.Get (0);

  Ipv4AddressHelper addr;

  for (int i = 0; i < 5; ++i)
    {
      std::ostringstream base;
      base << "10.1." << (i+1) << ".0";
      addr.SetBase (base.str ().c_str (), "255.255.255.0");
      addr.Assign (sourceDevs[i]);
    }

  addr.SetBase ("10.2.0.0", "255.255.255.0");
  addr.Assign (bottleneckDevs);

  for (int i = 0; i < 5; ++i)
    {
      std::ostringstream base;
      base << "10.3." << (i+1) << ".0";
      addr.SetBase (base.str ().c_str (), "255.255.255.0");
      addr.Assign (sinkDevs[i]);
    }

  Ipv4GlobalRoutingHelper::PopulateRoutingTables ();

  // ── Applications ───────────────────────────────────────────────────────
  //
  // Paper: "400 TCP sources … run for 100 s from randomly selected nodes
  //         in (n0-n4) to randomly selected nodes in (n5-n9)"
  // Paper: "Pareto on/off sources with mean on-times of 2 s,
  //         mean off-times of 3 s, 1 kB packets"
  //
  // ns-3 equivalent: OnOffApplication with Pareto random variables
  //
  uint16_t port = 9000;
  Ptr<UniformRandomVariable> nodeRng = CreateObject<UniformRandomVariable> ();

  // ── Pareto on/off helper ───────────────────────────────────────────────
  // mean on  = 2 s  → Pareto shape=2, scale = mean*(shape-1)/shape = 1.0
  // mean off = 3 s  → Pareto shape=2, scale = 1.5
  auto makeParetoAttr = [] (double mean) -> std::string
  {
    // ns-3 ParetoRandomVariable: mean = scale * shape / (shape-1)
    // With shape=2: scale = mean/2
    double scale = mean / 2.0;
    std::ostringstream ss;
    ss << "ns3::ParetoRandomVariable[Shape=2.0|Scale=" << scale << "]";
    return ss.str ();
  };

  for (uint32_t f = 0; f < nTcpFlows; ++f)
    {
      uint32_t srcNode = f % 5;
      uint32_t snkNode = static_cast<uint32_t> (nodeRng->GetValue (0, 5));


      Ipv4Address snkAddr =
          sinks.Get (snkNode)->GetObject<Ipv4> ()
                             ->GetAddress (1, 0).GetLocal ();

      // Pareto on/off TCP sender
      OnOffHelper onoff ("ns3::TcpSocketFactory",
                         InetSocketAddress (snkAddr, port));
      onoff.SetAttribute ("PacketSize",  UintegerValue (pktSizeBytes));
      onoff.SetAttribute ("DataRate",    StringValue ("100Mbps"));
      onoff.SetAttribute ("OnTime",      StringValue (makeParetoAttr (2.0)));
      onoff.SetAttribute ("OffTime",     StringValue (makeParetoAttr (3.0)));

      // Default uses a wider TCP start window to prevent late connect-fail
      // aborts in ns-3 OnOffApplication under very early overload.
      // For strict paper timing, pass: --tcpStartMin=0 --tcpStartMax=1.
      double startJitter = nodeRng->GetValue (tcpStartMin, tcpStartMax);
      ApplicationContainer srcApp = onoff.Install (sources.Get (srcNode));
      srcApp.Start (Seconds (startJitter));
      srcApp.Stop  (Seconds (simTime));

      // Receiver
      PacketSinkHelper sinkHelper ("ns3::TcpSocketFactory",
                                   InetSocketAddress (Ipv4Address::GetAny (), port));
      ApplicationContainer snkApp = sinkHelper.Install (sinks.Get (snkNode));
      snkApp.Start (Seconds (0.0));

      // Count received bytes for loss rate calculation
      snkApp.Get (0)->TraceConnectWithoutContext (
          "Rx", MakeCallback (&TcpRxCallback));

      ++port;
    }

  // ── Nonresponsive UDP flow ─────────────────────────────────────────────
  // Paper §IV-B: "one nonresponsive, constant rate source …
  //               transmits at a rate of 2 Mb/s [or] 45 Mb/s"
  Ipv4Address badSnkAddr =
      sinks.Get (0)->GetObject<Ipv4> ()
                   ->GetAddress (1, 0).GetLocal ();

  std::ostringstream badRate;
  badRate << badRateMbps << "Mbps";

  OnOffHelper badFlow ("ns3::UdpSocketFactory",
                       InetSocketAddress (badSnkAddr, port));
  badFlow.SetAttribute ("PacketSize",  UintegerValue (pktSizeBytes));
  badFlow.SetAttribute ("DataRate",    StringValue (badRate.str ()));
  badFlow.SetConstantRate (DataRate (badRate.str ()), pktSizeBytes);

  ApplicationContainer badApp = badFlow.Install (sources.Get (0));
  badApp.Start (Seconds (badStart));
  badApp.Stop  (Seconds (simTime));

  PacketSinkHelper badSink ("ns3::UdpSocketFactory",
                             InetSocketAddress (Ipv4Address::GetAny (), port));
  ApplicationContainer badSnkApp = badSink.Install (sinks.Get (0));
  badSnkApp.Start (Seconds (0.0));
  badSnkApp.Get (0)->TraceConnectWithoutContext (
      "Rx", MakeCallback (&BadRxCallback));

  // ── Drop tracking ──────────────────────────────────────────────────────
  // Connect to the queue disc drop trace to count drops per flow class
  // Connect drop trace — DropCallback inspects the IP protocol to attribute
  // drops to TCP flows or the UDP bad flow separately.
  qd->TraceConnectWithoutContext ("DropBeforeEnqueue", MakeCallback (&DropCallback));

  // ── Open measurement window after warmup ───────────────────────────────
  Simulator::Schedule (Seconds (warmup), &StartMeasuring);

  // ── Run simulation ─────────────────────────────────────────────────────
  NS_LOG_UNCOND ("Running " << simTime << "s simulation ("
                 << warmup << "s warmup + "
                 << measure << "s measurement), tcpStart=["
                 << tcpStartMin << "," << tcpStartMax
                 << "], badStart=" << badStart << "...");

  Simulator::Stop (Seconds (simTime));
  Simulator::Run ();
  Simulator::Destroy ();

  // ── Results — mirrors Table III in the paper ───────────────────────────
  //
  // Paper Table III reports packet loss in Mb/s for:
  //   Total | Nonresponsive flow | All TCP flows
  //
  // SFB (45 Mb/s bad flow):  Total=44.85  Bad=44.84  TCP=0.01
  //
  double tcpLossMbps = static_cast<double> (g_tcpDropBytes) * 8.0 / measure / 1e6;
  double badLossMbps = static_cast<double> (g_badDropBytes) * 8.0 / measure / 1e6;
  double tcpRxMbps   = static_cast<double> (g_tcpRxBytes) * 8.0 / measure / 1e6;
  double badRxMbps   = static_cast<double> (g_badRxBytes) * 8.0 / measure / 1e6;

  NS_LOG_UNCOND ("\n=== Results (measurement window only) ===");
    NS_LOG_UNCOND ("TCP  received packets : " << g_tcpRxPkts);
    NS_LOG_UNCOND ("Bad  received packets : " << g_badRxPkts);
    NS_LOG_UNCOND ("TCP  dropped packets  : " << g_tcpDropPkts);
    NS_LOG_UNCOND ("Bad  dropped packets  : " << g_badDropPkts);

    NS_LOG_UNCOND ("TCP  received bytes   : " << g_tcpRxBytes);
    NS_LOG_UNCOND ("Bad  received bytes   : " << g_badRxBytes);
    NS_LOG_UNCOND ("TCP  dropped bytes    : " << g_tcpDropBytes);
    NS_LOG_UNCOND ("Bad  dropped bytes    : " << g_badDropBytes);

    double tcpLoss = g_tcpRxBytes + g_tcpDropBytes > 0
      ? 100.0 * static_cast<double> (g_tcpDropBytes)
        / static_cast<double> (g_tcpRxBytes + g_tcpDropBytes)
      : 0.0;
    double badLoss = g_badRxBytes + g_badDropBytes > 0
      ? 100.0 * static_cast<double> (g_badDropBytes)
        / static_cast<double> (g_badRxBytes + g_badDropBytes)
      : 0.0;

  NS_LOG_UNCOND ("\nTCP  loss rate        : " << tcpLoss << "%");
  NS_LOG_UNCOND ("Bad  loss rate        : " << badLoss << "%");
    NS_LOG_UNCOND ("TCP  received (Mb/s)  : " << tcpRxMbps);
    NS_LOG_UNCOND ("Bad  received (Mb/s)  : " << badRxMbps);
  NS_LOG_UNCOND ("\nTCP  loss (Mb/s)      : " << tcpLossMbps
                 << "  (paper: ~0.01)");
  NS_LOG_UNCOND ("Bad  loss (Mb/s)      : " << badLossMbps
                 << "  (paper: ~44.84)");

  // Misclassification check — paper eq. (1) with L=2, N=23, M=1
  NS_LOG_UNCOND ("\nMisclassification prob (M=1) : "
      << SfbQueueDisc::MisclassificationProb (2, 23, 1) * 100.0 << "%");
  NS_LOG_UNCOND ("Misclassification prob (M=8) : "
      << SfbQueueDisc::MisclassificationProb (2, 23, 8) * 100.0 << "%");

  Ptr<SfbQueueDisc> sfb = DynamicCast<SfbQueueDisc> (qdiscs.Get (0));
  NS_LOG_UNCOND ("Hash rotations        : " << sfb->GetHashRotationCount ());

  return 0;
}