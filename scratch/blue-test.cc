#include "ns3/core-module.h"
#include "ns3/network-module.h"
#include "ns3/internet-module.h"
#include "ns3/point-to-point-module.h"
#include "ns3/applications-module.h"
#include "ns3/traffic-control-module.h"
#include "ns3/flow-monitor-module.h"
#include "ns3/ipv4-flow-classifier.h"
#include <fstream>
#include <iostream>

#include "ns3/blue-queue-disc.h"
#include "ns3/purple-queue-disc.h"
#include "ns3/sfb-queue-disc.h"

using namespace ns3;

uint32_t    g_nFlows    = 50;
std::string g_bottleBW  = "5Mbps";
std::string g_bottleDel = "20ms";
double      g_simTime   = 20.0;
bool        g_enableBadUdp = true;
std::string g_badRateMbps  = "5Mbps";
uint32_t    g_badPktSize   = 1000;

static const double SAMPLE_INTERVAL = 0.1; // sample every 100ms

static std::vector<std::pair<double, uint32_t>> g_queueSamples;
static Ptr<QueueDisc> g_bottleQdisc;

// ── Scheduled every SAMPLE_INTERVAL to record queue occupancy ───────────────
void SampleQueueSize ()
{
  if (g_bottleQdisc)
    {
      uint32_t sz = g_bottleQdisc->GetCurrentSize ().GetValue ();
      g_queueSamples.push_back ({Simulator::Now ().GetSeconds (), sz});
    }
  Simulator::Schedule (Seconds (SAMPLE_INTERVAL), &SampleQueueSize);
}

// ── Run one simulation with the chosen queue type ────────────────────────────
void RunEvaluation (std::string   queueType,
                    std::ofstream &csv,
                    std::ofstream &qcsv)
{
  g_queueSamples.clear ();
  g_bottleQdisc = nullptr;

  NodeContainer sources, sinks, routers;
  sources.Create (g_nFlows);
  sinks.Create   (g_nFlows);
  routers.Create (2);

  PointToPointHelper accessLink;
  accessLink.SetDeviceAttribute  ("DataRate", StringValue ("100Mbps"));
  accessLink.SetChannelAttribute ("Delay",    StringValue ("2ms"));

  PointToPointHelper bottleneckLink;
  bottleneckLink.SetDeviceAttribute  ("DataRate", StringValue (g_bottleBW));
  bottleneckLink.SetChannelAttribute ("Delay",    StringValue (g_bottleDel));

  NetDeviceContainer bottleDevs =
      bottleneckLink.Install (routers.Get (0), routers.Get (1));

  std::vector<NetDeviceContainer> sourceDevs, sinkDevs;
  for (uint32_t i = 0; i < g_nFlows; ++i)
    {
      sourceDevs.push_back (accessLink.Install (sources.Get (i), routers.Get (0)));
      sinkDevs.push_back   (accessLink.Install (routers.Get (1), sinks.Get (i)));
    }

  InternetStackHelper stack;
  stack.Install (sources);
  stack.Install (routers);
  stack.Install (sinks);

  TrafficControlHelper tch;

  if (queueType == "RED")
    {
      tch.SetRootQueueDisc ("ns3::RedQueueDisc",
                            "MinTh", DoubleValue (15),
                            "MaxTh", DoubleValue (45),
                            "QW",    DoubleValue (0.002));
    }
  else if (queueType == "BLUE")
    {
      uint16_t handle = tch.SetRootQueueDisc ("ns3::BlueQueueDisc",
                                              "Increment", DoubleValue (0.0025),
                                              "Decrement", DoubleValue (0.00025));
      tch.AddInternalQueues (handle, 1, "ns3::DropTailQueue",
                             "MaxSize", StringValue ("100p"));
    }
  else if (queueType == "PURPLE")
    {
      uint16_t handle = tch.SetRootQueueDisc ("ns3::PurpleQueueDisc",
                                              "Increment", DoubleValue (0.0025),
                                              "Decrement", DoubleValue (0.00025),
                                              "Threshold", DoubleValue (0.5));
      tch.AddInternalQueues (handle, 1, "ns3::DropTailQueue",
                             "MaxSize", StringValue ("100p"));
    }
  else if (queueType == "SFB")
    {
      // Keep a 100-packet queue budget for apples-to-apples comparison.
      // With N=23 bins, 1/N of 100 is ~4.3 packets; paper suggests ~50%
      // overbooking for BinSize, hence BinSize=7.
      tch.SetRootQueueDisc ("ns3::SfbQueueDisc",
                            "Levels",       IntegerValue (2),
                            "BinsPerLevel", IntegerValue (23),
                            "BinSize",      IntegerValue (7),
                            "Delta",        DoubleValue (0.0025),
                            "Decrement",    DoubleValue (0.00025),
                            "FreezeTime",   TimeValue (MilliSeconds (10)),
                            "RateLimitBps", DoubleValue (0.16e6 / 8.0),
                            "HashInterval", IntegerValue (0),
                            "BufferSize",   QueueSizeValue (QueueSize ("100p")));
    }

  // Install and grab the bottleneck disc (index 0 = router0 → router1)
  QueueDiscContainer qdiscs = tch.Install (bottleDevs);
  g_bottleQdisc = qdiscs.Get (0);

  Ipv4AddressHelper address;
  address.SetBase ("10.1.1.0", "255.255.255.0");
  for (uint32_t i = 0; i < g_nFlows; ++i) address.Assign (sourceDevs[i]);
  address.SetBase ("10.2.1.0", "255.255.255.0");
  address.Assign (bottleDevs);
  address.SetBase ("10.3.1.0", "255.255.255.0");
  for (uint32_t i = 0; i < g_nFlows; ++i) address.Assign (sinkDevs[i]);

  Ipv4GlobalRoutingHelper::PopulateRoutingTables ();

  uint16_t port = 50000;
  for (uint32_t i = 0; i < g_nFlows; ++i)
    {
      PacketSinkHelper sink ("ns3::TcpSocketFactory",
                             InetSocketAddress (Ipv4Address::GetAny (), port));
      sink.Install (sinks.Get (i)).Start (Seconds (0.0));

      Ptr<Ipv4> ipv4 = sinks.Get (i)->GetObject<Ipv4> ();
      BulkSendHelper source ("ns3::TcpSocketFactory",
                             InetSocketAddress (ipv4->GetAddress (1, 0).GetLocal (), port));
      source.SetAttribute ("MaxBytes", UintegerValue (0));
      // Tighter stagger: 0.05s apart so all flows active by ~3.5s
      source.Install (sources.Get (i)).Start (Seconds (1.0 + (i * 0.05)));
    }

  // Optional nonresponsive UDP source: required to evaluate SFB's main goal
  // (protect responsive TCP against an unresponsive high-rate flow).
  if (g_enableBadUdp)
    {
      uint16_t badPort = static_cast<uint16_t> (port + 1000);
      Ptr<Ipv4> badSnkIpv4 = sinks.Get (0)->GetObject<Ipv4> ();
      Ipv4Address badSnkAddr = badSnkIpv4->GetAddress (1, 0).GetLocal ();

      PacketSinkHelper badSink ("ns3::UdpSocketFactory",
                                InetSocketAddress (Ipv4Address::GetAny (), badPort));
      badSink.Install (sinks.Get (0)).Start (Seconds (0.0));

      OnOffHelper badFlow ("ns3::UdpSocketFactory",
                           InetSocketAddress (badSnkAddr, badPort));
      badFlow.SetAttribute ("PacketSize", UintegerValue (g_badPktSize));
      badFlow.SetAttribute ("DataRate",   StringValue (g_badRateMbps));
      badFlow.SetConstantRate (DataRate (g_badRateMbps), g_badPktSize);
      ApplicationContainer badApps = badFlow.Install (sources.Get (0));
      badApps.Start (Seconds (1.0));
      badApps.Stop  (Seconds (g_simTime));
    }

  FlowMonitorHelper flowmon;
  Ptr<FlowMonitor>  monitor = flowmon.InstallAll ();

  // Kick off queue sampling from t=0
  Simulator::Schedule (Seconds (0.0), &SampleQueueSize);

  std::cout << "\n[SIM] Running " << queueType
            << " (badUdp=" << (g_enableBadUdp ? "on" : "off")
            << ", badRate=" << g_badRateMbps << ") ..." << std::endl;
  Simulator::Stop (Seconds (g_simTime));
  Simulator::Run ();

  // ── Flow stats ─────────────────────────────────────────────────────────────
  monitor->CheckForLostPackets ();
  auto stats = monitor->GetFlowStats ();

  double totalSent = 0, totalLost = 0, totalDelaySum = 0, totalRx = 0;
  double tcpSent = 0, tcpLost = 0, tcpDelaySum = 0, tcpRx = 0;
  double udpSent = 0, udpLost = 0, udpDelaySum = 0, udpRx = 0;

  Ptr<Ipv4FlowClassifier> classifier = DynamicCast<Ipv4FlowClassifier> (flowmon.GetClassifier ());
  for (auto const &kv : stats)
    {
      totalSent += kv.second.txPackets;
      totalLost += kv.second.lostPackets;
      totalRx   += kv.second.rxPackets;
      if (kv.second.rxPackets > 0)
        totalDelaySum += kv.second.delaySum.GetSeconds ();

      if (classifier)
        {
          Ipv4FlowClassifier::FiveTuple t = classifier->FindFlow (kv.first);
          if (t.protocol == 6) // TCP
            {
              tcpSent += kv.second.txPackets;
              tcpLost += kv.second.lostPackets;
              tcpRx   += kv.second.rxPackets;
              if (kv.second.rxPackets > 0)
                tcpDelaySum += kv.second.delaySum.GetSeconds ();
            }
          else if (t.protocol == 17) // UDP
            {
              udpSent += kv.second.txPackets;
              udpLost += kv.second.lostPackets;
              udpRx   += kv.second.rxPackets;
              if (kv.second.rxPackets > 0)
                udpDelaySum += kv.second.delaySum.GetSeconds ();
            }
        }
    }

  double lossRate = (totalSent > 0) ? (totalLost / totalSent) * 100.0    : 0.0;
  double avgDelay = (totalRx   > 0) ? (totalDelaySum / totalRx) * 1000.0 : 0.0;
  double tcpLossRate = (tcpSent > 0) ? (tcpLost / tcpSent) * 100.0 : 0.0;
  double udpLossRate = (udpSent > 0) ? (udpLost / udpSent) * 100.0 : 0.0;
  double tcpAvgDelay = (tcpRx > 0) ? (tcpDelaySum / tcpRx) * 1000.0 : 0.0;
  double udpAvgDelay = (udpRx > 0) ? (udpDelaySum / udpRx) * 1000.0 : 0.0;

  std::cout << "[RES] " << queueType
            << " | Sent="  << totalSent
            << " | Lost="  << totalLost
            << " | Loss="  << lossRate << "%"
            << " | Delay=" << avgDelay << "ms"
            << std::endl;

    std::cout << "[RES] " << queueType
        << " | TCP Loss=" << tcpLossRate << "%"
        << " | UDP Loss=" << udpLossRate << "%"
        << " | TCP Delay=" << tcpAvgDelay << "ms"
        << " | UDP Delay=" << udpAvgDelay << "ms"
        << std::endl;

    csv << queueType << ","
      << totalSent << "," << totalLost << "," << lossRate << "," << avgDelay << ","
      << tcpSent << "," << tcpLost << "," << tcpLossRate << "," << tcpAvgDelay << ","
      << udpSent << "," << udpLost << "," << udpLossRate << "," << udpAvgDelay << "\n";

  // ── Dump queue trace for this algorithm ────────────────────────────────────
  for (auto const &s : g_queueSamples)
    qcsv << queueType << "," << s.first << "," << s.second << "\n";

  Simulator::Destroy ();
}

int main (int argc, char *argv[])
{
  CommandLine cmd;
  cmd.AddValue ("nFlows",    "Number of TCP flows",       g_nFlows);
  cmd.AddValue ("bottleBW",  "Bottleneck link bandwidth", g_bottleBW);
  cmd.AddValue ("bottleDel", "Bottleneck link delay",     g_bottleDel);
  cmd.AddValue ("simTime",   "Simulation time (s)",       g_simTime);
  cmd.AddValue ("badUdp",    "Enable nonresponsive UDP flow", g_enableBadUdp);
  cmd.AddValue ("badRate",   "UDP bad-flow offered rate", g_badRateMbps);
  cmd.AddValue ("badPkt",    "UDP bad-flow packet size (bytes)", g_badPktSize);
  cmd.Parse (argc, argv);

  std::ofstream csvFile ("aqm-comparison-results.csv");
  csvFile << "Algorithm,Sent,Lost,LossRate(%),AvgDelay(ms),"
          << "TcpSent,TcpLost,TcpLossRate(%),TcpAvgDelay(ms),"
          << "UdpSent,UdpLost,UdpLossRate(%),UdpAvgDelay(ms)\n";

  // Queue trace: one row per sample per algorithm
  // Algorithm, Time(s), QueueSize(packets)
  std::ofstream qFile ("aqm-queue-trace.csv");
  qFile << "Algorithm,Time(s),QueueSize(packets)\n";

  RunEvaluation ("RED",    csvFile, qFile);
  RunEvaluation ("BLUE",   csvFile, qFile);
  RunEvaluation ("PURPLE", csvFile, qFile);
  RunEvaluation ("SFB",    csvFile, qFile);

  csvFile.close ();
  qFile.close ();

  std::cout << "\n[DONE] Summary   -> aqm-comparison-results.csv" << std::endl;
  std::cout << "[DONE] Queue trace -> aqm-queue-trace.csv"        << std::endl;
  return 0;
}