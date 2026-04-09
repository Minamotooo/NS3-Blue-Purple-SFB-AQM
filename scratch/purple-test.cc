#include "ns3/core-module.h"
#include "ns3/network-module.h"
#include "ns3/internet-module.h"
#include "ns3/point-to-point-module.h"
#include "ns3/applications-module.h"
#include "ns3/traffic-control-module.h"
#include "ns3/flow-monitor-module.h"
#include "ns3/purple-queue-disc.h"

using namespace ns3;

NS_LOG_COMPONENT_DEFINE ("PurpleTest");

static uint32_t g_pmIncCount  = 0;
static uint32_t g_pmDecCount  = 0;
static uint32_t g_dropCount   = 0;
static double   g_lastPm      = 0.0;


void PmTracer (double oldVal, double newVal)
{
  if (newVal > oldVal)
    {
      g_pmIncCount++;
      std::cout << "[" << Simulator::Now ().GetSeconds () << "s]"
                << "  Pm UP:   " << oldVal << " -> " << newVal
                << "  (congestion detected)"
                << std::endl;
    }
  else
    {
      g_pmDecCount++;
      std::cout << "[" << Simulator::Now ().GetSeconds () << "s]"
                << "  Pm DOWN: " << oldVal << " -> " << newVal
                << "  (link easing)"
                << std::endl;
    }
  g_lastPm = newVal;
}


void DropTracer (Ptr<const QueueDiscItem> item, const char* reason)
{
  g_dropCount++;
  std::cout << "[" << Simulator::Now ().GetSeconds () << "s]"
            << "  DROP #" << g_dropCount
            << "  reason=" << reason
            << "  pktSize=" << item->GetSize () << "B"
            << "  Pm="      << g_lastPm
            << std::endl;
}


void QueueSnapshot (Ptr<QueueDisc> qdisc)
{
  uint32_t cur = qdisc->GetCurrentSize ().GetValue ();
  uint32_t max = qdisc->GetMaxSize ().GetValue ();
  double   fill = (max > 0) ? (double)cur / max * 100.0 : 0.0;

  std::cout << "[" << Simulator::Now ().GetSeconds () << "s]"
            << "  Queue: " << cur << "/" << max << " pkts"
            << "  (" << fill << "% full)"
            << "  Pm=" << g_lastPm
            << std::endl;

  Simulator::Schedule (MilliSeconds (500), &QueueSnapshot, qdisc);
}


int main (int argc, char *argv[])
{
  double simTime = 10.0;
  CommandLine cmd;
  cmd.Parse (argc, argv);

  std::cout << "\n======================================" << std::endl;
  std::cout << "   Purple Queue Disc - Live Test" << std::endl;
  std::cout << "   Sim time : " << simTime << "s" << std::endl;
  std::cout << "   Bottleneck: 2 Mbps / 20ms" << std::endl;
  std::cout << "   Queue size: 50 packets" << std::endl;
  std::cout << "   Threshold : 80% (Purple early-warning)" << std::endl;
  std::cout << "======================================\n" << std::endl;

  // -------------------------------------------------------
  // Topology:  S0 --10Mbps-- R0 --2Mbps(bottleneck)-- R1 --10Mbps-- D0
  // -------------------------------------------------------
  NodeContainer sNodes, rNodes, dNodes;
  sNodes.Create (1);
  rNodes.Create (2);
  dNodes.Create (1);

  PointToPointHelper p2p;
  p2p.SetDeviceAttribute  ("DataRate", StringValue ("10Mbps"));
  p2p.SetChannelAttribute ("Delay",    StringValue ("2ms"));
  NetDeviceContainer devS0R0 = p2p.Install (sNodes.Get (0), rNodes.Get (0));
  NetDeviceContainer devR1D0 = p2p.Install (rNodes.Get (1), dNodes.Get (0));

  p2p.SetDeviceAttribute  ("DataRate", StringValue ("2Mbps"));
  p2p.SetChannelAttribute ("Delay",    StringValue ("20ms"));
  NetDeviceContainer devR0R1 = p2p.Install (rNodes.Get (0), rNodes.Get (1));

  // -------------------------------------------------------
  // Internet stack FIRST (required before queue disc ops)
  // -------------------------------------------------------
  InternetStackHelper stack;
  stack.InstallAll ();

  Ipv4AddressHelper address;
  address.SetBase ("10.1.1.0", "255.255.255.0"); address.Assign (devS0R0);
  address.SetBase ("10.1.2.0", "255.255.255.0"); address.Assign (devR0R1);
  address.SetBase ("10.1.3.0", "255.255.255.0"); address.Assign (devR1D0);

  Ipv4GlobalRoutingHelper::PopulateRoutingTables ();

  // -------------------------------------------------------
  // Install Purple on the bottleneck
  // bare helper uninstalls the default disc safely AFTER stack
  // -------------------------------------------------------
  TrafficControlHelper tchClean;
  tchClean.Uninstall (devR0R1.Get (0));

  TrafficControlHelper tch;
  uint16_t handle = tch.SetRootQueueDisc (
    "ns3::PurpleQueueDisc",
    "Increment",  DoubleValue (0.005),
    "Decrement",  DoubleValue (0.0005),
    "FreezeTime", TimeValue   (MilliSeconds (50)),
    "Threshold",  DoubleValue (0.8)
  );
  tch.AddInternalQueues (handle, 1, "ns3::DropTailQueue",
                         "MaxSize", StringValue ("50p"));

  QueueDiscContainer qdiscs = tch.Install (devR0R1.Get (0));
  Ptr<QueueDisc> purple = qdiscs.Get (0);

  // Connect trace callbacks
  purple->TraceConnectWithoutContext ("Pm",               MakeCallback (&PmTracer));
  purple->TraceConnectWithoutContext ("DropBeforeEnqueue",MakeCallback (&DropTracer));

  // Schedule periodic queue snapshots
  Simulator::Schedule (Seconds (1.0), &QueueSnapshot, purple);

  // -------------------------------------------------------
  // Applications
  // -------------------------------------------------------
  uint16_t port = 9;
  Address sinkAddr (InetSocketAddress (Ipv4Address ("10.1.3.2"), port));

  PacketSinkHelper sinkHelper ("ns3::TcpSocketFactory", sinkAddr);
  ApplicationContainer sinkApp = sinkHelper.Install (dNodes.Get (0));
  sinkApp.Start (Seconds (0.1));
  sinkApp.Stop  (Seconds (simTime));

  BulkSendHelper sendHelper ("ns3::TcpSocketFactory", sinkAddr);
  sendHelper.SetAttribute ("MaxBytes", UintegerValue (0)); // unlimited
  ApplicationContainer srcApp = sendHelper.Install (sNodes.Get (0));
  srcApp.Start (Seconds (1.0));
  srcApp.Stop  (Seconds (simTime - 1.0));

  // -------------------------------------------------------
  // Flow monitor
  // -------------------------------------------------------
  FlowMonitorHelper fmHelper;
  Ptr<FlowMonitor> monitor = fmHelper.InstallAll ();

  // -------------------------------------------------------
  // Run
  // -------------------------------------------------------
  Simulator::Stop (Seconds (simTime));
  Simulator::Run ();
  monitor->CheckForLostPackets ();

  // -------------------------------------------------------
  // Final summary
  // -------------------------------------------------------
  std::cout << "\n======================================" << std::endl;
  std::cout << "   PURPLE QUEUE - FINAL SUMMARY" << std::endl;
  std::cout << "======================================" << std::endl;
  std::cout << "  Pm increases (congestion events) : " << g_pmIncCount  << std::endl;
  std::cout << "  Pm decreases (link idle events)  : " << g_pmDecCount  << std::endl;
  std::cout << "  Total packets dropped by Purple  : " << g_dropCount   << std::endl;
  std::cout << "  Final Pm value                   : " << g_lastPm      << std::endl;
  std::cout << "--------------------------------------" << std::endl;

  auto stats = monitor->GetFlowStats ();
  for (auto &kv : stats)
    {
      auto &s = kv.second;
      double loss       = s.txPackets > 0
                          ? (double)s.lostPackets / s.txPackets * 100.0 : 0.0;
      double avgDelay   = s.rxPackets > 0
                          ? s.delaySum.GetSeconds () / s.rxPackets * 1000.0 : 0.0;
      double throughput = s.rxBytes * 8.0 / (simTime - 1.0) / 1e6;

      std::cout << "  Flow " << kv.first << ":"
                << "  Sent="       << s.txPackets
                << "  Recv="       << s.rxPackets
                << "  Lost="       << s.lostPackets
                << "  Loss="       << loss        << "%"
                << "  AvgDelay="   << avgDelay    << "ms"
                << "  Throughput=" << throughput  << "Mbps"
                << std::endl;
    }
  std::cout << "======================================\n" << std::endl;

  Simulator::Destroy ();
  return 0;
}