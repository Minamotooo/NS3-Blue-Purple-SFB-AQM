#include "ns3/applications-module.h"
#include "ns3/blue-queue-disc.h"
#include "ns3/core-module.h"
#include "ns3/energy-module.h"
#include "ns3/flow-monitor-module.h"
#include "ns3/internet-module.h"
#include "ns3/ipv4-flow-classifier.h"
#include "ns3/ipv6-flow-classifier.h"
#include "ns3/lr-wpan-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/purple-queue-disc.h"
#include "ns3/sfb-queue-disc.h"
#include "ns3/sixlowpan-module.h"
#include "ns3/traffic-control-module.h"
#include "ns3/wifi-module.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <utility>
#include <vector>

using namespace ns3;

namespace
{

struct ResultRow
{
    std::string wireless;
    std::string group;
    std::string algorithm;
    uint32_t nNodes;
    uint32_t nFlows;
    uint32_t pps;
    uint32_t pktSize;
    double txRange;
    double coverage;
    double simTime;
    uint32_t tcpFlows;
    uint32_t udpFlows;

    double throughputMbps;
    double avgDelayMs;
    double pdrPercent;
    double dropRatioPercent;
    uint64_t txPackets;
    uint64_t rxPackets;
    uint64_t lostPackets;
    double energyJ;

    double tcpThroughputMbps;
    double tcpAvgDelayMs;
    double tcpPdrPercent;
    double tcpDropRatioPercent;
    uint64_t tcpTxPackets;
    uint64_t tcpRxPackets;
    uint64_t tcpLostPackets;

    double udpThroughputMbps;
    double udpAvgDelayMs;
    double udpPdrPercent;
    double udpDropRatioPercent;
    uint64_t udpTxPackets;
    uint64_t udpRxPackets;
    uint64_t udpLostPackets;
};

struct LrwpanEnergyTracker
{
    lrwpan::PhyEnumeration lastState = lrwpan::IEEE_802_15_4_PHY_TRX_OFF;
    Time lastTs = Seconds (0);
    double energyJ = 0.0;
    bool initialized = false;
};

static double
LrwpanStateCurrentA (lrwpan::PhyEnumeration s)
{
    // Typical rough values for 802.15.4 radios at 3V.
    static const double txCurrent = 0.0174;
    static const double rxCurrent = 0.0188;
    static const double idleCurrent = 0.000426;
    static const double offCurrent = 0.000020;

    switch (s)
    {
    case lrwpan::IEEE_802_15_4_PHY_BUSY_TX:
    case lrwpan::IEEE_802_15_4_PHY_TX_ON:
        return txCurrent;
    case lrwpan::IEEE_802_15_4_PHY_BUSY_RX:
    case lrwpan::IEEE_802_15_4_PHY_RX_ON:
    case lrwpan::IEEE_802_15_4_PHY_BUSY:
        return rxCurrent;
    case lrwpan::IEEE_802_15_4_PHY_IDLE:
        return idleCurrent;
    default:
        return offCurrent;
    }
}

static void
LrwpanTrxStateTrace (LrwpanEnergyTracker* tracker,
                     Time now,
                     lrwpan::PhyEnumeration oldState,
                     lrwpan::PhyEnumeration newState)
{
    if (!tracker->initialized)
    {
        tracker->initialized = true;
        tracker->lastState = oldState;
        tracker->lastTs = now;
    }

    const double dt = (now - tracker->lastTs).GetSeconds ();
    if (dt > 0.0)
    {
        tracker->energyJ += 3.0 * LrwpanStateCurrentA (tracker->lastState) * dt;
    }

    tracker->lastState = newState;
    tracker->lastTs = now;
}

static std::string
PpsToRateString (uint32_t pps, uint32_t pktSize)
{
    const uint64_t bps = static_cast<uint64_t> (pps) * static_cast<uint64_t> (pktSize) * 8ULL;
    return std::to_string (bps) + "bps";
}

using QueueTraceSamples = std::vector<std::pair<double, uint32_t>>;

static void
SampleQueueSize (Ptr<QueueDisc> qdisc,
                 QueueTraceSamples* samples,
                 double intervalSeconds,
                 double simTimeSeconds)
{
    if (!qdisc || !samples)
    {
        return;
    }

    const double now = Simulator::Now ().GetSeconds ();
    if (now <= simTimeSeconds + 1e-9)
    {
        samples->push_back ({now, qdisc->GetCurrentSize ().GetValue ()});
    }

    if (now + intervalSeconds <= simTimeSeconds + 1e-9)
    {
        Simulator::Schedule (Seconds (intervalSeconds),
                             &SampleQueueSize,
                             qdisc,
                             samples,
                             intervalSeconds,
                             simTimeSeconds);
    }
}

static void
WriteQueueTraceCsv (const std::string& csvPath,
                    const std::string& wireless,
                    const std::string& group,
                    const std::string& algorithm,
                    uint32_t nNodes,
                    uint32_t nFlows,
                    const QueueTraceSamples& samples)
{
    std::ofstream out (csvPath, std::ios::out);
    if (!out.is_open ())
    {
        NS_FATAL_ERROR ("Cannot open queue trace CSV: " << csvPath);
    }

    out << "Wireless,Group,Algorithm,Nodes,Flows,Time(s),QueueSize(packets)\n";
    for (const auto& s : samples)
    {
        out << wireless << ","
            << group << ","
            << algorithm << ","
            << nNodes << ","
            << nFlows << ","
            << std::fixed << std::setprecision (6) << s.first << ","
            << s.second
            << "\n";
    }
}

static QueueDiscContainer
InstallAqm (const std::string& algorithm, const NetDeviceContainer& devices)
{
    TrafficControlHelper tch;

    if (algorithm == "RED")
    {
        tch.SetRootQueueDisc ("ns3::RedQueueDisc",
                              "MinTh", DoubleValue (15),
                              "MaxTh", DoubleValue (45),
                              "QW", DoubleValue (0.002));
    }
    else if (algorithm == "BLUE")
    {
        uint16_t handle = tch.SetRootQueueDisc ("ns3::BlueQueueDisc",
                                                "Increment", DoubleValue (0.0025),
                                                "Decrement", DoubleValue (0.00025));
        tch.AddInternalQueues (handle,
                               1,
                               "ns3::DropTailQueue",
                               "MaxSize",
                               StringValue ("100p"));
    }
    else if (algorithm == "PURPLE")
    {
        uint16_t handle = tch.SetRootQueueDisc ("ns3::PurpleQueueDisc",
                                                "Increment", DoubleValue (0.0025),
                                                "Decrement", DoubleValue (0.00025),
                                                "Threshold", DoubleValue (0.5),
                                                "Verbose", BooleanValue (false));
        tch.AddInternalQueues (handle,
                               1,
                               "ns3::DropTailQueue",
                               "MaxSize",
                               StringValue ("100p"));
    }
    else if (algorithm == "SFB")
    {
        tch.SetRootQueueDisc ("ns3::SfbQueueDisc",
                              "Levels", IntegerValue (2),
                              "BinsPerLevel", IntegerValue (23),
                              "BinSize", IntegerValue (7),
                              "Delta", DoubleValue (0.0025),
                              "Decrement", DoubleValue (0.00025),
                              "FreezeTime", TimeValue (MilliSeconds (10)),
                              "RateLimitBps", DoubleValue (0.16e6 / 8.0),
                              "HashInterval", IntegerValue (0),
                              "BufferSize", QueueSizeValue (QueueSize ("100p")));
    }
    else
    {
        NS_FATAL_ERROR ("Unsupported algorithm: " << algorithm);
    }

    return tch.Install (devices);
}

static void
ResetRootQueueDiscIfPresent (Ptr<Node> node, Ptr<NetDevice> dev)
{
    Ptr<TrafficControlLayer> tcl = node->GetObject<TrafficControlLayer> ();
    if (!tcl)
    {
        return;
    }

    Ptr<QueueDisc> existing = tcl->GetRootQueueDiscOnDevice (dev);
    if (existing)
    {
        tcl->DeleteRootQueueDiscOnDevice (dev);
    }
}

static ResultRow
/*
 * Wi-Fi topology
 *
 *  sta[0]   sta[1]   sta[2]   ...   sta[N-1]
 *    \        |        |               /
 *     \       |        |              /
 *      +--------------------------------+
 *            802.11 shared channel
 *                    |
 *                 ap[0]
 *              (AQM egress)
 *
 *  AQM at ap[0]: SFB
 *  TCP flows: ap[0] -> sta[i]
 *  UDP bad flow: ap[0] -> sta[0]
 */
RunWifiExperiment (const std::string& group,
                   const std::string& algorithm,
                   uint32_t nNodes,
                   uint32_t nFlows,
                   uint32_t pps,
                   uint32_t pktSize,
                   double txRange,
                   double simTime,
                   const std::string& badRate,
                   double nodeSpeed,
                   const std::string& queueTraceCsv,
                   double queueSampleMs)
{
    ResultRow out{};
    out.wireless = "wifi";
    out.group = group;
    out.algorithm = algorithm;
    out.nNodes = nNodes;
    out.nFlows = nFlows;
    out.pps = pps;
    out.pktSize = pktSize;
    out.txRange = txRange;
    out.coverage = 2.0 * txRange;
    out.simTime = simTime;

    const uint32_t tcpFlows = (group == "B" && nFlows > 0) ? (nFlows - 1) : nFlows;
    const uint32_t udpFlows = (group == "B" && nFlows > 0) ? 1u : 0u;
    out.tcpFlows = tcpFlows;
    out.udpFlows = udpFlows;

    NodeContainer apNode;
    apNode.Create (1);

    NodeContainer staNodes;
    staNodes.Create (nNodes);

    YansWifiChannelHelper wifiChannel = YansWifiChannelHelper::Default ();
    YansWifiPhyHelper wifiPhy;
    wifiPhy.SetChannel (wifiChannel.Create ());

    WifiHelper wifi;
    wifi.SetStandard (WIFI_STANDARD_80211g);
    wifi.SetRemoteStationManager ("ns3::ConstantRateWifiManager",
                                  "DataMode", StringValue ("ErpOfdmRate24Mbps"),
                                  "ControlMode", StringValue ("ErpOfdmRate6Mbps"));

    Ssid ssid = Ssid ("aqm-wireless");

    WifiMacHelper wifiMac;
    wifiMac.SetType ("ns3::ApWifiMac", "Ssid", SsidValue (ssid));
    NetDeviceContainer apDev = wifi.Install (wifiPhy, wifiMac, apNode);

    wifiMac.SetType ("ns3::StaWifiMac",
                     "Ssid", SsidValue (ssid),
                     "ActiveProbing", BooleanValue (false));
    NetDeviceContainer staDevs = wifi.Install (wifiPhy, wifiMac, staNodes);

    MobilityHelper apMob;
    apMob.SetMobilityModel ("ns3::ConstantPositionMobilityModel");
    apMob.Install (apNode);

    MobilityHelper staMob;
    Ptr<UniformRandomVariable> xRv = CreateObject<UniformRandomVariable> ();
    xRv->SetAttribute ("Min", DoubleValue (-txRange));
    xRv->SetAttribute ("Max", DoubleValue (txRange));

    Ptr<UniformRandomVariable> yRv = CreateObject<UniformRandomVariable> ();
    yRv->SetAttribute ("Min", DoubleValue (-txRange));
    yRv->SetAttribute ("Max", DoubleValue (txRange));

    Ptr<RandomRectanglePositionAllocator> staPos = CreateObject<RandomRectanglePositionAllocator> ();
    staPos->SetX (xRv);
    staPos->SetY (yRv);
    staMob.SetPositionAllocator (staPos);

    const std::string speedExpr = "ns3::ConstantRandomVariable[Constant=" + std::to_string (nodeSpeed) + "]";
    staMob.SetMobilityModel ("ns3::RandomWalk2dMobilityModel",
                             "Mode", StringValue ("Time"),
                             "Time", TimeValue (Seconds (2.0)),
                             "Speed", StringValue (speedExpr),
                             "Bounds", RectangleValue (Rectangle (-txRange,
                                                                   txRange,
                                                                   -txRange,
                                                                   txRange)));
    staMob.Install (staNodes);

    InternetStackHelper stack;
    stack.Install (apNode);
    stack.Install (staNodes);

    NetDeviceContainer allWifi;
    allWifi.Add (apDev);
    allWifi.Add (staDevs);

    Ipv4AddressHelper ipv4;
    ipv4.SetBase ("10.1.0.0", "255.255.0.0");
    Ipv4InterfaceContainer ifs = ipv4.Assign (allWifi);

    // Install selected AQM on the AP egress so all flows share one queue.
    NetDeviceContainer aqmDev;
    aqmDev.Add (apDev.Get (0));
    ResetRootQueueDiscIfPresent (apNode.Get (0), apDev.Get (0));
    QueueDiscContainer qdiscs = InstallAqm (algorithm, aqmDev);
    Ptr<QueueDisc> aqmQdisc = (qdiscs.GetN () > 0) ? qdiscs.Get (0) : nullptr;

    QueueTraceSamples queueSamples;
    if (!queueTraceCsv.empty () && aqmQdisc && queueSampleMs > 0.0)
    {
        Simulator::Schedule (Seconds (0.0),
                             &SampleQueueSize,
                             aqmQdisc,
                             &queueSamples,
                             queueSampleMs / 1000.0,
                             simTime);
    }

    const double initialEnergyJ = 10000.0;
    NodeContainer wirelessNodes;
    wirelessNodes.Add (apNode);
    wirelessNodes.Add (staNodes);

    BasicEnergySourceHelper energySrc;
    energySrc.Set ("BasicEnergySourceInitialEnergyJ", DoubleValue (initialEnergyJ));
    energy::EnergySourceContainer energySources = energySrc.Install (wirelessNodes);

    WifiRadioEnergyModelHelper wifiEnergy;
    wifiEnergy.Install (allWifi, energySources);

    const uint16_t basePort = 50000;
    const uint16_t badPort = basePort + static_cast<uint16_t> (tcpFlows) + 100;
    const std::string tcpRate = PpsToRateString (pps, pktSize);

    ApplicationContainer apps;
    for (uint32_t i = 0; i < tcpFlows; ++i)
    {
        uint16_t port = static_cast<uint16_t> (basePort + i);
        const uint32_t receiverIndex = i % nNodes;
        PacketSinkHelper sink ("ns3::TcpSocketFactory",
                               InetSocketAddress (Ipv4Address::GetAny (), port));
        apps.Add (sink.Install (staNodes.Get (receiverIndex)));

        OnOffHelper src ("ns3::TcpSocketFactory",
                         InetSocketAddress (ifs.GetAddress (receiverIndex + 1), port));
        src.SetAttribute ("PacketSize", UintegerValue (pktSize));
        src.SetAttribute ("DataRate", StringValue (tcpRate));
        src.SetAttribute ("OnTime", StringValue ("ns3::ConstantRandomVariable[Constant=1]"));
        src.SetAttribute ("OffTime", StringValue ("ns3::ConstantRandomVariable[Constant=0]"));
        src.SetConstantRate (DataRate (tcpRate), pktSize);

        ApplicationContainer one = src.Install (apNode.Get (0));
        one.Start (Seconds (1.0 + 0.02 * i));
        one.Stop (Seconds (simTime - 1.0));
        apps.Add (one);
    }

    if (udpFlows == 1)
    {
        PacketSinkHelper badSink ("ns3::UdpSocketFactory",
                                  InetSocketAddress (Ipv4Address::GetAny (), badPort));
        apps.Add (badSink.Install (staNodes.Get (0)));

        OnOffHelper bad ("ns3::UdpSocketFactory",
                         InetSocketAddress (ifs.GetAddress (1), badPort));
        bad.SetAttribute ("PacketSize", UintegerValue (pktSize));
        bad.SetAttribute ("DataRate", StringValue (badRate));
        bad.SetAttribute ("OnTime", StringValue ("ns3::ConstantRandomVariable[Constant=1]"));
        bad.SetAttribute ("OffTime", StringValue ("ns3::ConstantRandomVariable[Constant=0]"));
        bad.SetConstantRate (DataRate (badRate), pktSize);

        ApplicationContainer badApp = bad.Install (apNode.Get (0));
        badApp.Start (Seconds (1.5));
        badApp.Stop (Seconds (simTime - 1.0));
        apps.Add (badApp);
    }

    apps.Start (Seconds (0.2));

    FlowMonitorHelper fmh;
    Ptr<FlowMonitor> monitor = fmh.InstallAll ();

    Simulator::Stop (Seconds (simTime));
    Simulator::Run ();

    monitor->CheckForLostPackets ();
    std::map<FlowId, FlowMonitor::FlowStats> stats = monitor->GetFlowStats ();
    Ptr<Ipv4FlowClassifier> c4 = DynamicCast<Ipv4FlowClassifier> (fmh.GetClassifier ());

    uint64_t tcpTxPackets = 0;
    uint64_t tcpRxPackets = 0;
    uint64_t tcpLostPackets = 0;
    uint64_t tcpRxBytes = 0;
    double tcpDelaySumS = 0.0;

    uint64_t udpTxPackets = 0;
    uint64_t udpRxPackets = 0;
    uint64_t udpLostPackets = 0;
    uint64_t udpRxBytes = 0;
    double udpDelaySumS = 0.0;

    for (const auto& kv : stats)
    {
        if (!c4)
        {
            continue;
        }

        const auto t = c4->FindFlow (kv.first);
        const bool isTcpFlow =
            (tcpFlows > 0) &&
            (t.destinationPort >= basePort && t.destinationPort <= basePort + tcpFlows - 1);
        const bool isUdpFlow = (udpFlows == 1 && t.destinationPort == badPort);

        if (!isTcpFlow && !isUdpFlow)
        {
            continue;
        }

        if (isTcpFlow)
        {
            tcpTxPackets += kv.second.txPackets;
            tcpRxPackets += kv.second.rxPackets;
            tcpLostPackets += kv.second.lostPackets;
            tcpRxBytes += kv.second.rxBytes;
            tcpDelaySumS += kv.second.delaySum.GetSeconds ();
        }
        else
        {
            udpTxPackets += kv.second.txPackets;
            udpRxPackets += kv.second.rxPackets;
            udpLostPackets += kv.second.lostPackets;
            udpRxBytes += kv.second.rxBytes;
            udpDelaySumS += kv.second.delaySum.GetSeconds ();
        }
    }

    // FlowMonitor lostPackets can under-report losses in some low-power stacks;
    // enforce end-to-end loss floors separately for TCP and UDP.
    const uint64_t tcpE2eLostPackets = (tcpTxPackets > tcpRxPackets) ? (tcpTxPackets - tcpRxPackets) : 0;
    tcpLostPackets = std::max (tcpLostPackets, tcpE2eLostPackets);
    if (tcpLostPackets > tcpTxPackets)
    {
        tcpLostPackets = tcpTxPackets;
    }

    const uint64_t udpE2eLostPackets = (udpTxPackets > udpRxPackets) ? (udpTxPackets - udpRxPackets) : 0;
    udpLostPackets = std::max (udpLostPackets, udpE2eLostPackets);
    if (udpLostPackets > udpTxPackets)
    {
        udpLostPackets = udpTxPackets;
    }

    const uint64_t txPackets = tcpTxPackets + udpTxPackets;
    const uint64_t rxPackets = tcpRxPackets + udpRxPackets;
    const uint64_t lostPackets = tcpLostPackets + udpLostPackets;
    const uint64_t rxBytes = tcpRxBytes + udpRxBytes;
    const double delaySumS = tcpDelaySumS + udpDelaySumS;

    const double tx = static_cast<double> (txPackets);
    const double rx = static_cast<double> (rxPackets);
    const double tcpTx = static_cast<double> (tcpTxPackets);
    const double tcpRx = static_cast<double> (tcpRxPackets);
    const double udpTx = static_cast<double> (udpTxPackets);
    const double udpRx = static_cast<double> (udpRxPackets);

    out.throughputMbps = (simTime > 0.0) ? (static_cast<double> (rxBytes) * 8.0 / (simTime * 1e6)) : 0.0;
    out.avgDelayMs = (rx > 0.0) ? ((delaySumS / rx) * 1000.0) : 0.0;
    out.pdrPercent = (tx > 0.0) ? (rx / tx * 100.0) : 0.0;
    out.dropRatioPercent = (tx > 0.0) ? (static_cast<double> (lostPackets) / tx * 100.0) : 0.0;
    out.txPackets = txPackets;
    out.rxPackets = rxPackets;
    out.lostPackets = lostPackets;

    out.tcpThroughputMbps = (simTime > 0.0) ? (static_cast<double> (tcpRxBytes) * 8.0 / (simTime * 1e6)) : 0.0;
    out.tcpAvgDelayMs = (tcpRx > 0.0) ? ((tcpDelaySumS / tcpRx) * 1000.0) : 0.0;
    out.tcpPdrPercent = (tcpTx > 0.0) ? (tcpRx / tcpTx * 100.0) : 0.0;
    out.tcpDropRatioPercent = (tcpTx > 0.0) ? (static_cast<double> (tcpLostPackets) / tcpTx * 100.0) : 0.0;
    out.tcpTxPackets = tcpTxPackets;
    out.tcpRxPackets = tcpRxPackets;
    out.tcpLostPackets = tcpLostPackets;

    out.udpThroughputMbps = (simTime > 0.0) ? (static_cast<double> (udpRxBytes) * 8.0 / (simTime * 1e6)) : 0.0;
    out.udpAvgDelayMs = (udpRx > 0.0) ? ((udpDelaySumS / udpRx) * 1000.0) : 0.0;
    out.udpPdrPercent = (udpTx > 0.0) ? (udpRx / udpTx * 100.0) : 0.0;
    out.udpDropRatioPercent = (udpTx > 0.0) ? (static_cast<double> (udpLostPackets) / udpTx * 100.0) : 0.0;
    out.udpTxPackets = udpTxPackets;
    out.udpRxPackets = udpRxPackets;
    out.udpLostPackets = udpLostPackets;

    double energyConsumed = 0.0;
    for (uint32_t i = 0; i < energySources.GetN (); ++i)
    {
        Ptr<energy::BasicEnergySource> src = DynamicCast<energy::BasicEnergySource> (energySources.Get (i));
        if (src)
        {
            energyConsumed += (initialEnergyJ - src->GetRemainingEnergy ());
        }
    }
    out.energyJ = energyConsumed;

    if (!queueTraceCsv.empty ())
    {
        WriteQueueTraceCsv (queueTraceCsv,
                            out.wireless,
                            out.group,
                            out.algorithm,
                            out.nNodes,
                            out.nFlows,
                            queueSamples);
    }

    Simulator::Destroy ();
    return out;
}

static ResultRow
/*
 * LR-WPAN topology
 *
 *                sender[0]
 *              (AQM egress)
 *                    |
 *      802.15.4 + 6LoWPAN shared channel
 *                    |
 *      r[0]   r[1]   r[2]  ...  r[N-1]
 *       |      |      |           |
 *      (receivers laid out on a square grid)
 *
 *  AQM at sender[0]: SFB
 *  TCP flows: sender[0] -> r[i]
 *  UDP bad flow: sender[0] -> r[0]
 */
RunLrwpanExperiment (const std::string& group,
                     const std::string& algorithm,
                     uint32_t nNodes,
                     uint32_t nFlows,
                     uint32_t pps,
                     uint32_t pktSize,
                     double txRange,
                     double simTime,
                     const std::string& badRate,
                     const std::string& queueTraceCsv,
                     double queueSampleMs)
{
    ResultRow out{};
    out.wireless = "lrwpan";
    out.group = group;
    out.algorithm = algorithm;
    out.nNodes = nNodes;
    out.nFlows = nFlows;
    out.pps = pps;
    out.pktSize = pktSize;
    out.txRange = txRange;
    out.coverage = 2.0 * txRange;
    out.simTime = simTime;

    const uint32_t tcpFlows = (group == "B" && nFlows > 0) ? (nFlows - 1) : nFlows;
    const uint32_t udpFlows = (group == "B" && nFlows > 0) ? 1u : 0u;
    out.tcpFlows = tcpFlows;
    out.udpFlows = udpFlows;

    NodeContainer sender;
    sender.Create (1);

    NodeContainer receivers;
    receivers.Create (nNodes);

    NodeContainer allNodes;
    allNodes.Add (sender);
    allNodes.Add (receivers);

    MobilityHelper mobility;
    Ptr<ListPositionAllocator> pos = CreateObject<ListPositionAllocator> ();
    pos->Add (Vector (0.0, 0.0, 0.0));

    const uint32_t side = static_cast<uint32_t> (std::ceil (std::sqrt (static_cast<double> (nNodes))));
    const double spacing = (side > 1) ? ((2.0 * txRange) / static_cast<double> (side - 1)) : 0.0;
    for (uint32_t i = 0; i < nNodes; ++i)
    {
        const uint32_t r = i / side;
        const uint32_t c = i % side;
        const double x = -txRange + c * spacing;
        const double y = -txRange + r * spacing;
        pos->Add (Vector (x, y, 0.0));
    }

    mobility.SetPositionAllocator (pos);
    mobility.SetMobilityModel ("ns3::ConstantPositionMobilityModel");
    mobility.Install (allNodes);

    LrWpanHelper lr;
    lr.SetPropagationDelayModel ("ns3::ConstantSpeedPropagationDelayModel");
    lr.AddPropagationLossModel ("ns3::LogDistancePropagationLossModel");

    NetDeviceContainer lrDevs = lr.Install (allNodes);
    lr.CreateAssociatedPan (lrDevs, 0xbeef);

    SixLowPanHelper six;
    NetDeviceContainer sixDevs = six.Install (lrDevs);

    InternetStackHelper internet;
    internet.SetIpv4StackInstall (false);
    internet.Install (allNodes);

    Ipv6AddressHelper ipv6;
    ipv6.SetBase (Ipv6Address ("2001:1::"), Ipv6Prefix (64));
    Ipv6InterfaceContainer ifs6 = ipv6.Assign (sixDevs);

    // Install selected AQM on sender egress device.
    NetDeviceContainer aqmDev;
    aqmDev.Add (sixDevs.Get (0));
    ResetRootQueueDiscIfPresent (sender.Get (0), sixDevs.Get (0));
    QueueDiscContainer qdiscs = InstallAqm (algorithm, aqmDev);
    Ptr<QueueDisc> aqmQdisc = (qdiscs.GetN () > 0) ? qdiscs.Get (0) : nullptr;

    QueueTraceSamples queueSamples;
    if (!queueTraceCsv.empty () && aqmQdisc && queueSampleMs > 0.0)
    {
        Simulator::Schedule (Seconds (0.0),
                             &SampleQueueSize,
                             aqmQdisc,
                             &queueSamples,
                             queueSampleMs / 1000.0,
                             simTime);
    }

    std::vector<LrwpanEnergyTracker> trackers (lrDevs.GetN ());
    for (uint32_t i = 0; i < lrDevs.GetN (); ++i)
    {
        auto dev = DynamicCast<lrwpan::LrWpanNetDevice> (lrDevs.Get (i));
        if (!dev)
        {
            continue;
        }

        trackers[i].initialized = true;
        trackers[i].lastState = lrwpan::IEEE_802_15_4_PHY_TRX_OFF;
        trackers[i].lastTs = Seconds (0);

        dev->GetPhy ()->TraceConnectWithoutContext (
            "TrxState",
            MakeBoundCallback (&LrwpanTrxStateTrace, &trackers[i]));
    }

    const uint16_t basePort = 50000;
    const uint16_t badPort = basePort + static_cast<uint16_t> (tcpFlows) + 100;
    const std::string tcpRate = PpsToRateString (pps, pktSize);

    ApplicationContainer apps;
    for (uint32_t i = 0; i < tcpFlows; ++i)
    {
        const uint16_t port = static_cast<uint16_t> (basePort + i);
        const uint32_t receiverIndex = i % nNodes;

        PacketSinkHelper sink ("ns3::TcpSocketFactory",
                               Inet6SocketAddress (Ipv6Address::GetAny (), port));
        apps.Add (sink.Install (receivers.Get (receiverIndex)));

        OnOffHelper src ("ns3::TcpSocketFactory",
                         Inet6SocketAddress (ifs6.GetAddress (receiverIndex + 1, 1), port));
        src.SetAttribute ("PacketSize", UintegerValue (pktSize));
        src.SetAttribute ("DataRate", StringValue (tcpRate));
        src.SetAttribute ("OnTime", StringValue ("ns3::ConstantRandomVariable[Constant=1]"));
        src.SetAttribute ("OffTime", StringValue ("ns3::ConstantRandomVariable[Constant=0]"));
        src.SetConstantRate (DataRate (tcpRate), pktSize);

        ApplicationContainer one = src.Install (sender.Get (0));
        one.Start (Seconds (1.0 + 0.02 * i));
        one.Stop (Seconds (simTime - 1.0));
        apps.Add (one);
    }

    if (udpFlows == 1)
    {
        PacketSinkHelper badSink ("ns3::UdpSocketFactory",
                                  Inet6SocketAddress (Ipv6Address::GetAny (), badPort));
        apps.Add (badSink.Install (receivers.Get (0)));

        OnOffHelper bad ("ns3::UdpSocketFactory",
                         Inet6SocketAddress (ifs6.GetAddress (1, 1), badPort));
        bad.SetAttribute ("PacketSize", UintegerValue (pktSize));
        bad.SetAttribute ("DataRate", StringValue (badRate));
        bad.SetAttribute ("OnTime", StringValue ("ns3::ConstantRandomVariable[Constant=1]"));
        bad.SetAttribute ("OffTime", StringValue ("ns3::ConstantRandomVariable[Constant=0]"));
        bad.SetConstantRate (DataRate (badRate), pktSize);

        ApplicationContainer badApp = bad.Install (sender.Get (0));
        badApp.Start (Seconds (1.5));
        badApp.Stop (Seconds (simTime - 1.0));
        apps.Add (badApp);
    }

    apps.Start (Seconds (0.2));

    FlowMonitorHelper fmh;
    Ptr<FlowMonitor> monitor = fmh.InstallAll ();

    Simulator::Stop (Seconds (simTime));
    Simulator::Run ();

    monitor->CheckForLostPackets ();
    std::map<FlowId, FlowMonitor::FlowStats> stats = monitor->GetFlowStats ();
    Ptr<Ipv6FlowClassifier> c6 = DynamicCast<Ipv6FlowClassifier> (fmh.GetClassifier6 ());

    uint64_t tcpTxPackets = 0;
    uint64_t tcpRxPackets = 0;
    uint64_t tcpLostPackets = 0;
    uint64_t tcpRxBytes = 0;
    double tcpDelaySumS = 0.0;

    uint64_t udpTxPackets = 0;
    uint64_t udpRxPackets = 0;
    uint64_t udpLostPackets = 0;
    uint64_t udpRxBytes = 0;
    double udpDelaySumS = 0.0;

    for (const auto& kv : stats)
    {
        if (!c6)
        {
            continue;
        }

        const auto t = c6->FindFlow (kv.first);
        const bool isTcpFlow =
            (tcpFlows > 0) &&
            (t.destinationPort >= basePort && t.destinationPort <= basePort + tcpFlows - 1);
        const bool isUdpFlow = (udpFlows == 1 && t.destinationPort == badPort);

        if (!isTcpFlow && !isUdpFlow)
        {
            continue;
        }

        if (isTcpFlow)
        {
            tcpTxPackets += kv.second.txPackets;
            tcpRxPackets += kv.second.rxPackets;
            tcpLostPackets += kv.second.lostPackets;
            tcpRxBytes += kv.second.rxBytes;
            tcpDelaySumS += kv.second.delaySum.GetSeconds ();
        }
        else
        {
            udpTxPackets += kv.second.txPackets;
            udpRxPackets += kv.second.rxPackets;
            udpLostPackets += kv.second.lostPackets;
            udpRxBytes += kv.second.rxBytes;
            udpDelaySumS += kv.second.delaySum.GetSeconds ();
        }
    }

    // FlowMonitor lostPackets can under-report losses in some low-power stacks;
    // enforce end-to-end loss floors separately for TCP and UDP.
    const uint64_t tcpE2eLostPackets = (tcpTxPackets > tcpRxPackets) ? (tcpTxPackets - tcpRxPackets) : 0;
    tcpLostPackets = std::max (tcpLostPackets, tcpE2eLostPackets);
    if (tcpLostPackets > tcpTxPackets)
    {
        tcpLostPackets = tcpTxPackets;
    }

    const uint64_t udpE2eLostPackets = (udpTxPackets > udpRxPackets) ? (udpTxPackets - udpRxPackets) : 0;
    udpLostPackets = std::max (udpLostPackets, udpE2eLostPackets);
    if (udpLostPackets > udpTxPackets)
    {
        udpLostPackets = udpTxPackets;
    }

    const uint64_t txPackets = tcpTxPackets + udpTxPackets;
    const uint64_t rxPackets = tcpRxPackets + udpRxPackets;
    const uint64_t lostPackets = tcpLostPackets + udpLostPackets;
    const uint64_t rxBytes = tcpRxBytes + udpRxBytes;
    const double delaySumS = tcpDelaySumS + udpDelaySumS;

    const double tx = static_cast<double> (txPackets);
    const double rx = static_cast<double> (rxPackets);
    const double tcpTx = static_cast<double> (tcpTxPackets);
    const double tcpRx = static_cast<double> (tcpRxPackets);
    const double udpTx = static_cast<double> (udpTxPackets);
    const double udpRx = static_cast<double> (udpRxPackets);

    out.throughputMbps = (simTime > 0.0) ? (static_cast<double> (rxBytes) * 8.0 / (simTime * 1e6)) : 0.0;
    out.avgDelayMs = (rx > 0.0) ? ((delaySumS / rx) * 1000.0) : 0.0;
    out.pdrPercent = (tx > 0.0) ? (rx / tx * 100.0) : 0.0;
    out.dropRatioPercent = (tx > 0.0) ? (static_cast<double> (lostPackets) / tx * 100.0) : 0.0;
    out.txPackets = txPackets;
    out.rxPackets = rxPackets;
    out.lostPackets = lostPackets;

    out.tcpThroughputMbps = (simTime > 0.0) ? (static_cast<double> (tcpRxBytes) * 8.0 / (simTime * 1e6)) : 0.0;
    out.tcpAvgDelayMs = (tcpRx > 0.0) ? ((tcpDelaySumS / tcpRx) * 1000.0) : 0.0;
    out.tcpPdrPercent = (tcpTx > 0.0) ? (tcpRx / tcpTx * 100.0) : 0.0;
    out.tcpDropRatioPercent = (tcpTx > 0.0) ? (static_cast<double> (tcpLostPackets) / tcpTx * 100.0) : 0.0;
    out.tcpTxPackets = tcpTxPackets;
    out.tcpRxPackets = tcpRxPackets;
    out.tcpLostPackets = tcpLostPackets;

    out.udpThroughputMbps = (simTime > 0.0) ? (static_cast<double> (udpRxBytes) * 8.0 / (simTime * 1e6)) : 0.0;
    out.udpAvgDelayMs = (udpRx > 0.0) ? ((udpDelaySumS / udpRx) * 1000.0) : 0.0;
    out.udpPdrPercent = (udpTx > 0.0) ? (udpRx / udpTx * 100.0) : 0.0;
    out.udpDropRatioPercent = (udpTx > 0.0) ? (static_cast<double> (udpLostPackets) / udpTx * 100.0) : 0.0;
    out.udpTxPackets = udpTxPackets;
    out.udpRxPackets = udpRxPackets;
    out.udpLostPackets = udpLostPackets;

    double lrEnergy = 0.0;
    for (auto& tr : trackers)
    {
        if (!tr.initialized)
        {
            continue;
        }

        const double tail = (Seconds (simTime) - tr.lastTs).GetSeconds ();
        if (tail > 0.0)
        {
            tr.energyJ += 3.0 * LrwpanStateCurrentA (tr.lastState) * tail;
        }
        lrEnergy += tr.energyJ;
    }
    out.energyJ = lrEnergy;

    if (!queueTraceCsv.empty ())
    {
        WriteQueueTraceCsv (queueTraceCsv,
                            out.wireless,
                            out.group,
                            out.algorithm,
                            out.nNodes,
                            out.nFlows,
                            queueSamples);
    }

    Simulator::Destroy ();
    return out;
}

static void
AppendSummaryRow (const std::string& csvPath, const ResultRow& r)
{
    const bool exists = std::ifstream (csvPath).good ();
    std::ofstream out (csvPath, std::ios::app);
    if (!out.is_open ())
    {
        NS_FATAL_ERROR ("Cannot open output CSV: " << csvPath);
    }

    if (!exists)
    {
        out << "Wireless,Group,Algorithm,Nodes,Flows,Pps,PacketSize,TxRange,Coverage(2xTx),SimTime(s),"
            << "Throughput(Mbps),AvgDelay(ms),PDR(%),DropRatio(%),Energy(J)\n";
    }

    out << r.wireless << ","
        << r.group << ","
        << r.algorithm << ","
        << r.nNodes << ","
        << r.nFlows << ","
        << r.pps << ","
        << r.pktSize << ","
        << std::fixed << std::setprecision (2) << r.txRange << ","
        << std::fixed << std::setprecision (2) << r.coverage << ","
        << std::fixed << std::setprecision (2) << r.simTime << ","
        << std::fixed << std::setprecision (6) << r.throughputMbps << ","
        << std::fixed << std::setprecision (6) << r.avgDelayMs << ","
        << std::fixed << std::setprecision (6) << r.pdrPercent << ","
        << std::fixed << std::setprecision (6) << r.dropRatioPercent << ","
        << std::fixed << std::setprecision (6) << r.energyJ
        << "\n";
}

static void
AppendRow (const std::string& csvPath, const ResultRow& r)
{
    const bool exists = std::ifstream (csvPath).good ();
    std::ofstream out (csvPath, std::ios::app);
    if (!out.is_open ())
    {
        NS_FATAL_ERROR ("Cannot open output CSV: " << csvPath);
    }

    if (!exists)
    {
        out << "Wireless,Group,Algorithm,Nodes,Flows,Pps,PacketSize,TxRange,Coverage(2xTx),SimTime(s),"
            << "Throughput(Mbps),AvgDelay(ms),PDR(%),DropRatio(%),TxPackets,RxPackets,LostPackets,Energy(J),"
            << "TcpFlows,UdpFlows,"
            << "TcpThroughput(Mbps),TcpAvgDelay(ms),TcpPDR(%),TcpDropRatio(%),TcpTxPackets,TcpRxPackets,TcpLostPackets,"
            << "UdpThroughput(Mbps),UdpAvgDelay(ms),UdpPDR(%),UdpDropRatio(%),UdpTxPackets,UdpRxPackets,UdpLostPackets\n";
    }

    out << r.wireless << ","
        << r.group << ","
        << r.algorithm << ","
        << r.nNodes << ","
        << r.nFlows << ","
        << r.pps << ","
        << r.pktSize << ","
        << std::fixed << std::setprecision (2) << r.txRange << ","
        << std::fixed << std::setprecision (2) << r.coverage << ","
        << std::fixed << std::setprecision (2) << r.simTime << ","
        << std::fixed << std::setprecision (6) << r.throughputMbps << ","
        << std::fixed << std::setprecision (6) << r.avgDelayMs << ","
        << std::fixed << std::setprecision (6) << r.pdrPercent << ","
        << std::fixed << std::setprecision (6) << r.dropRatioPercent << ","
        << r.txPackets << ","
        << r.rxPackets << ","
        << r.lostPackets << ","
        << std::fixed << std::setprecision (6) << r.energyJ << ","
        << r.tcpFlows << ","
        << r.udpFlows << ","
        << std::fixed << std::setprecision (6) << r.tcpThroughputMbps << ","
        << std::fixed << std::setprecision (6) << r.tcpAvgDelayMs << ","
        << std::fixed << std::setprecision (6) << r.tcpPdrPercent << ","
        << std::fixed << std::setprecision (6) << r.tcpDropRatioPercent << ","
        << r.tcpTxPackets << ","
        << r.tcpRxPackets << ","
        << r.tcpLostPackets << ","
        << std::fixed << std::setprecision (6) << r.udpThroughputMbps << ","
        << std::fixed << std::setprecision (6) << r.udpAvgDelayMs << ","
        << std::fixed << std::setprecision (6) << r.udpPdrPercent << ","
        << std::fixed << std::setprecision (6) << r.udpDropRatioPercent << ","
        << r.udpTxPackets << ","
        << r.udpRxPackets << ","
        << r.udpLostPackets
        << "\n";
}

} // namespace

int
main (int argc, char* argv[])
{
    std::string wireless = "wifi"; // wifi | lrwpan
    std::string group = "B";       // A (TCP-only) | B ((n-1) TCP + 1 UDP)
    std::string algorithm = "SFB"; // RED | BLUE | PURPLE | SFB
    std::string outCsv = "node-all-results.csv";

    uint32_t nNodes = 20;
    uint32_t nFlows = 20;
    uint32_t pps = 200;
    uint32_t pktSize = 512;
    double txRange = 50.0;
    double simTime = 10.0;
    double nodeSpeed = 5.0;
    std::string badRate = "45Mbps";
    std::string queueTraceCsv = "";
    double queueSampleMs = 10.0;
    bool bluePurpleNodeSweep = false;
    bool bluePurpleFlowSweep = false;
    bool bluePurplePpsSweep = false;
    bool bluePurpleSpeedSweep = false;
    bool bluePurpleCoverageSweep = false;

    CommandLine cmd;
    cmd.AddValue ("wireless", "Wireless type: wifi or lrwpan", wireless);
    cmd.AddValue ("group", "Experiment group: A (TCP-only) or B ((n-1) TCP + 1 UDP)", group);
    cmd.AddValue ("algorithm", "AQM algorithm: RED, BLUE, PURPLE, SFB", algorithm);
    cmd.AddValue ("nNodes", "Number of wireless receiver nodes", nNodes);
    cmd.AddValue ("nFlows", "Total flow count (Group B uses n-1 TCP + 1 UDP)", nFlows);
    cmd.AddValue ("pps", "Packets per second per TCP flow", pps);
    cmd.AddValue ("pktSize", "Packet size (bytes)", pktSize);
    cmd.AddValue ("txRange", "Transmission range reference (coverage is 2xTx)", txRange);
    cmd.AddValue ("nodeSpeed", "Wi-Fi node speed (m/s) for mobile stations", nodeSpeed);
    cmd.AddValue ("simTime", "Simulation time in seconds", simTime);
    cmd.AddValue ("badRate", "Bad UDP offered load for Group B", badRate);
    cmd.AddValue ("outCsv", "Output CSV file path", outCsv);
    cmd.AddValue ("queueTraceCsv", "Optional queue trace CSV path (empty disables queue tracing)", queueTraceCsv);
    cmd.AddValue ("queueSampleMs", "Queue trace sampling interval in milliseconds", queueSampleMs);
    cmd.AddValue ("bluePurpleNodeSweep",
                  "Run batch: wireless={wifi,lrwpan}, algorithm={BLUE,PURPLE}, group=A, nNodes={20,40,60,80,100}",
                  bluePurpleNodeSweep);
    cmd.AddValue ("bluePurpleFlowSweep",
                  "Run batch: wireless={wifi,lrwpan}, algorithm={BLUE,PURPLE}, group=A, nNodes=20, nFlows={10,20,30,40,50}",
                  bluePurpleFlowSweep);
    cmd.AddValue ("bluePurplePpsSweep",
                  "Run batch: wireless={wifi,lrwpan}, algorithm={BLUE,PURPLE}, group=A, nNodes=20, nFlows=20, pps={100,200,300,400,500}",
                  bluePurplePpsSweep);
    cmd.AddValue ("bluePurpleSpeedSweep",
                  "Run batch (mobility only): wireless=wifi, algorithm={BLUE,PURPLE}, group=A, nNodes=20, nFlows=20, fixed pps, nodeSpeed={5,10,15,20,25}",
                  bluePurpleSpeedSweep);
    cmd.AddValue ("bluePurpleCoverageSweep",
                  "Run batch (static only): wireless=lrwpan, algorithm={BLUE,PURPLE}, group=A, nNodes=20, nFlows=20, fixed pps, square-side={1x,2x,3x,4x,5x} of base txRange",
                  bluePurpleCoverageSweep);
    cmd.Parse (argc, argv);

    const uint32_t enabledBatchModes = (bluePurpleNodeSweep ? 1u : 0u) +
                                       (bluePurpleFlowSweep ? 1u : 0u) +
                                       (bluePurplePpsSweep ? 1u : 0u) +
                                       (bluePurpleSpeedSweep ? 1u : 0u) +
                                       (bluePurpleCoverageSweep ? 1u : 0u);
    if (enabledBatchModes > 1)
    {
        NS_FATAL_ERROR ("Use only one of --bluePurpleNodeSweep, --bluePurpleFlowSweep, --bluePurplePpsSweep, --bluePurpleSpeedSweep, or --bluePurpleCoverageSweep at a time");
    }

    if (!(group == "A" || group == "B"))
    {
        NS_FATAL_ERROR ("group must be A or B");
    }

    if (nFlows < 1)
    {
        NS_FATAL_ERROR ("nFlows must be >= 1");
    }

    if (group == "B" && nFlows < 2)
    {
        NS_FATAL_ERROR ("Group B requires nFlows >= 2 to realize (n-1) TCP + 1 UDP");
    }

    if (!(algorithm == "RED" || algorithm == "BLUE" || algorithm == "PURPLE" || algorithm == "SFB"))
    {
        NS_FATAL_ERROR ("algorithm must be one of: RED, BLUE, PURPLE, SFB");
    }

    if (nodeSpeed <= 0.0)
    {
        NS_FATAL_ERROR ("nodeSpeed must be > 0");
    }

    if (queueSampleMs <= 0.0)
    {
        NS_FATAL_ERROR ("queueSampleMs must be > 0");
    }

    if (bluePurpleNodeSweep)
    {
        // Dedicated batch mode requested for BLUE/PURPLE node sweep.
        group = "A";
        if (outCsv == "node-all-results.csv")
        {
            outCsv = "blue-purple-node.csv";
        }

        const std::vector<std::string> wirelessSet = {"wifi", "lrwpan"};
        const std::vector<std::string> algorithmSet = {"BLUE", "PURPLE"};
        const std::vector<uint32_t> nodeSet = {20, 40, 60, 80, 100};

        for (const auto& w : wirelessSet)
        {
            for (const auto& a : algorithmSet)
            {
                for (uint32_t n : nodeSet)
                {
                    ResultRow row;
                    if (w == "wifi")
                    {
                        row = RunWifiExperiment (group,
                                                 a,
                                                 n,
                                                 nFlows,
                                                 pps,
                                                 pktSize,
                                                 txRange,
                                                 simTime,
                                                 badRate,
                                                 nodeSpeed,
                                                 queueTraceCsv,
                                                 queueSampleMs);
                    }
                    else
                    {
                        row = RunLrwpanExperiment (group,
                                                   a,
                                                   n,
                                                   nFlows,
                                                   pps,
                                                   pktSize,
                                                   txRange,
                                                   simTime,
                                                   badRate,
                                                   queueTraceCsv,
                                                   queueSampleMs);
                    }

                    AppendSummaryRow (outCsv, row);

                    std::cout << "[DONE] " << w
                              << " group=" << group
                              << " algo=" << a
                              << " nodes=" << n
                              << " -> " << outCsv
                              << std::endl;
                }
            }
        }

        std::cout << "[DONE] BLUE/PURPLE node sweep finished -> " << outCsv << std::endl;
        return 0;
    }

    if (bluePurpleFlowSweep)
    {
        // Dedicated batch mode requested for BLUE/PURPLE flow sweep.
        group = "A";
        if (outCsv == "node-all-results.csv")
        {
            outCsv = "blue-purple-flow.csv";
        }

        const uint32_t fixedNodes = 20;
        const std::vector<std::string> wirelessSet = {"wifi", "lrwpan"};
        const std::vector<std::string> algorithmSet = {"BLUE", "PURPLE"};
        const std::vector<uint32_t> flowSet = {10, 20, 30, 40, 50};

        for (const auto& w : wirelessSet)
        {
            for (const auto& a : algorithmSet)
            {
                for (uint32_t f : flowSet)
                {
                    ResultRow row;
                    if (w == "wifi")
                    {
                        row = RunWifiExperiment (group,
                                                 a,
                                                 fixedNodes,
                                                 f,
                                                 pps,
                                                 pktSize,
                                                 txRange,
                                                 simTime,
                                                 badRate,
                                                 nodeSpeed,
                                                 queueTraceCsv,
                                                 queueSampleMs);
                    }
                    else
                    {
                        row = RunLrwpanExperiment (group,
                                                   a,
                                                   fixedNodes,
                                                   f,
                                                   pps,
                                                   pktSize,
                                                   txRange,
                                                   simTime,
                                                   badRate,
                                                   queueTraceCsv,
                                                   queueSampleMs);
                    }

                    AppendSummaryRow (outCsv, row);

                    std::cout << "[DONE] " << w
                              << " group=" << group
                              << " algo=" << a
                              << " nodes=" << fixedNodes
                              << " flows=" << f
                              << " -> " << outCsv
                              << std::endl;
                }
            }
        }

        std::cout << "[DONE] BLUE/PURPLE flow sweep finished -> " << outCsv << std::endl;
        return 0;
    }

    if (bluePurplePpsSweep)
    {
        // Dedicated batch mode requested for BLUE/PURPLE PPS sweep.
        group = "A";
        if (outCsv == "node-all-results.csv")
        {
            outCsv = "blue-purple-pps.csv";
        }

        const uint32_t fixedNodes = 20;
        const uint32_t fixedFlows = 20;
        const std::vector<std::string> wirelessSet = {"wifi", "lrwpan"};
        const std::vector<std::string> algorithmSet = {"BLUE", "PURPLE"};
        const std::vector<uint32_t> ppsSet = {100, 200, 300, 400, 500};

        for (const auto& w : wirelessSet)
        {
            for (const auto& a : algorithmSet)
            {
                for (uint32_t p : ppsSet)
                {
                    ResultRow row;
                    if (w == "wifi")
                    {
                        row = RunWifiExperiment (group,
                                                 a,
                                                 fixedNodes,
                                                 fixedFlows,
                                                 p,
                                                 pktSize,
                                                 txRange,
                                                 simTime,
                                                 badRate,
                                                 nodeSpeed,
                                                 queueTraceCsv,
                                                 queueSampleMs);
                    }
                    else
                    {
                        row = RunLrwpanExperiment (group,
                                                   a,
                                                   fixedNodes,
                                                   fixedFlows,
                                                   p,
                                                   pktSize,
                                                   txRange,
                                                   simTime,
                                                   badRate,
                                                   queueTraceCsv,
                                                   queueSampleMs);
                    }

                    AppendSummaryRow (outCsv, row);

                    std::cout << "[DONE] " << w
                              << " group=" << group
                              << " algo=" << a
                              << " nodes=" << fixedNodes
                              << " flows=" << fixedFlows
                              << " pps=" << p
                              << " -> " << outCsv
                              << std::endl;
                }
            }
        }

        std::cout << "[DONE] BLUE/PURPLE PPS sweep finished -> " << outCsv << std::endl;
        return 0;
    }

    if (bluePurpleSpeedSweep)
    {
        // Dedicated batch mode requested for BLUE/PURPLE speed sweep on mobile nodes.
        group = "A";
        if (outCsv == "node-all-results.csv")
        {
            outCsv = "blue-purple-speed.csv";
        }

        const uint32_t fixedNodes = 20;
        const uint32_t fixedFlows = 20;
        const uint32_t fixedPps = pps;
        const std::vector<std::string> algorithmSet = {"BLUE", "PURPLE"};
        const std::vector<double> speedSet = {5.0, 10.0, 15.0, 20.0, 25.0};

        for (const auto& a : algorithmSet)
        {
            for (double s : speedSet)
            {
                ResultRow row = RunWifiExperiment (group,
                                                   a,
                                                   fixedNodes,
                                                   fixedFlows,
                                                   fixedPps,
                                                   pktSize,
                                                   txRange,
                                                   simTime,
                                                   badRate,
                                                   s,
                                                   queueTraceCsv,
                                                   queueSampleMs);

                AppendSummaryRow (outCsv, row);

                std::cout << "[DONE] wifi"
                          << " group=" << group
                          << " algo=" << a
                          << " nodes=" << fixedNodes
                          << " flows=" << fixedFlows
                          << " pps=" << fixedPps
                          << " speed=" << s
                          << "m/s"
                          << " -> " << outCsv
                          << std::endl;
            }
        }

        std::cout << "[DONE] BLUE/PURPLE speed sweep finished (wifi mobility only) -> " << outCsv
                  << std::endl;
        return 0;
    }

    if (bluePurpleCoverageSweep)
    {
        // Dedicated batch mode requested for BLUE/PURPLE coverage sweep on static nodes only.
        group = "A";
        if (outCsv == "node-all-results.csv")
        {
            outCsv = "blue-purple-coverage.csv";
        }

        const uint32_t fixedNodes = 20;
        const uint32_t fixedFlows = 20;
        const uint32_t fixedPps = pps;
        const std::vector<std::string> algorithmSet = {"BLUE", "PURPLE"};
        const std::vector<double> coverageSideMultipliers = {1.0, 2.0, 3.0, 4.0, 5.0};

        // Here txRange is interpreted as the base square-side length requested by the experiment.
        // The simulator's coordinate span uses [-txRange,+txRange], so side length = 2*txRange.
        for (const auto& a : algorithmSet)
        {
            for (double k : coverageSideMultipliers)
            {
                const double coverageSide = k * txRange;
                const double runTxRange = coverageSide / 2.0;

                ResultRow row = RunLrwpanExperiment (group,
                                                     a,
                                                     fixedNodes,
                                                     fixedFlows,
                                                     fixedPps,
                                                     pktSize,
                                                     runTxRange,
                                                     simTime,
                                                     badRate,
                                                     queueTraceCsv,
                                                     queueSampleMs);

                AppendSummaryRow (outCsv, row);

                std::cout << "[DONE] lrwpan"
                          << " group=" << group
                          << " algo=" << a
                          << " nodes=" << fixedNodes
                          << " flows=" << fixedFlows
                          << " pps=" << fixedPps
                          << " coverageSide=" << coverageSide
                          << "m"
                          << " -> " << outCsv
                          << std::endl;
            }
        }

        std::cout << "[DONE] BLUE/PURPLE coverage sweep finished (lrwpan static only) -> " << outCsv
                  << std::endl;
        return 0;
    }

    ResultRow row;
    if (wireless == "wifi")
    {
        row = RunWifiExperiment (group,
                                 algorithm,
                                 nNodes,
                                 nFlows,
                                 pps,
                                 pktSize,
                                 txRange,
                                 simTime,
                                 badRate,
                                 nodeSpeed,
                                 queueTraceCsv,
                                 queueSampleMs);
    }
    else if (wireless == "lrwpan")
    {
        row = RunLrwpanExperiment (group,
                                   algorithm,
                                   nNodes,
                                   nFlows,
                                   pps,
                                   pktSize,
                                   txRange,
                                   simTime,
                                   badRate,
                                   queueTraceCsv,
                                   queueSampleMs);
    }
    else
    {
        NS_FATAL_ERROR ("wireless must be wifi or lrwpan");
    }

    AppendRow (outCsv, row);

    std::cout << "[DONE] " << wireless
              << " group=" << group
              << " algo=" << algorithm
              << " nodes=" << nNodes
              << " -> " << outCsv
              << std::endl;

    return 0;
}
