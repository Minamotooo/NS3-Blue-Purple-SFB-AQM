/*
 * SPDX-License-Identifier: GPL-2.0-only
 */

/**
 * This example demonstrates a comprehensive ns-3 simulation with three different network types:
 * 1. Point-to-Point Link: High-speed link between n0 and n1
 * 2. CSMA LAN: Ethernet-like shared medium with n1, n2, n3, n4
 * 3. WiFi Network: Wireless network with Access Point (AP) on n0 and wireless stations (STA)
 * 
 * A UDP echo client runs on a WiFi station node and communicates with an echo server
 * on a node in the CSMA LAN, demonstrating multi-hop routing across different network types.
 */

// Include necessary ns-3 modules
#include "ns3/applications-module.h"    // Application layer (UDP Echo, etc.)
#include "ns3/core-module.h"            // Core functionality (logging, timing)
#include "ns3/csma-module.h"            // CSMA/Ethernet implementation
#include "ns3/internet-module.h"        // Internet protocol stack
#include "ns3/mobility-module.h"        // Mobility models (movement simulation)
#include "ns3/network-module.h"         // Network core classes
#include "ns3/point-to-point-module.h" // Point-to-point links
#include "ns3/ssid.h"                   // WiFi SSID (network name) class
#include "ns3/yans-wifi-helper.h"       // WiFi channel and PHY helpers (YANS = Yet Another Network Simulator)

// ============================================================================
// Network Topology
// ============================================================================
// This simulation combines three distinct network segments:
//
//   Wifi 10.1.3.0 Network
//                 AP (Access Point)
//  *    *    *    *
//  |    |    |    |    10.1.1.0 (Point-to-Point)
// n5   n6   n7   n0 -------------- n1   n2   n3   n4
//        (WiFi STAs)  point-to-point  |    |    |    |
//                     5 Mbps, 2ms     ================
//                              10.1.2.0 (CSMA LAN)
//                              100 Mbps
//
// Networks:
// - P2P Link: Connects n0 (WiFi AP) to n1 (gateway to CSMA)
// - CSMA LAN: Ethernet-like shared medium with n1, n2, n3, n4
// - WiFi: n0 is Access Point, n5-n7 and beyond are WiFi Station devices
// - Communication: WiFi client sends echo requests to CSMA server
// ============================================================================

using namespace ns3;  // Use ns3 namespace

// Define a logging component for this script
NS_LOG_COMPONENT_DEFINE("ThirdScriptExample");

// ============================================================================
// Main Entry Point
// ============================================================================
int
main(int argc, char* argv[])
{
    // ========================================================================
    // Declare Simulation Parameters
    // ========================================================================
    // Flag to control debug output from applications
    bool verbose = true;
    
    // Number of additional CSMA nodes on the LAN01
    uint32_t nCsma = 3;
    
    // Number of WiFi station devices (wireless clients)
    // Limit: 18 nodes maximum due to grid position allocator constraints
    uint32_t nWifi = 3;
    
    // Flag to enable PCAP (packet capture) tracing for analysis
    bool tracing = false;

    // ========================================================================
    // Parse Command-Line Arguments
    // ========================================================================
    CommandLine cmd(__FILE__);
    cmd.AddValue("nCsma", "Number of \"extra\" CSMA nodes/devices", nCsma);
    cmd.AddValue("nWifi", "Number of wifi STA devices", nWifi);
    cmd.AddValue("verbose", "Tell echo applications to log if true", verbose);
    cmd.AddValue("tracing", "Enable pcap tracing", tracing);

    cmd.Parse(argc, argv);

    // ========================================================================
    // Validate WiFi Node Count
    // ========================================================================
    // The GridPositionAllocator arranges nodes in a grid layout
    // With default parameters, the bounding box can accommodate maximum 18 nodes
    // Exceeding 18 nodes would cause the grid to exceed the defined boundary
    if (nWifi > 18)
    {
        std::cout << "nWifi should be 18 or less; otherwise grid layout exceeds the bounding box"
                  << std::endl;
        return 1;  // Exit with error code
    }

    // ========================================================================
    // Configure Logging
    // ========================================================================
    if (verbose)
    {
        LogComponentEnable("UdpEchoClientApplication", LOG_LEVEL_INFO);
        LogComponentEnable("UdpEchoServerApplication", LOG_LEVEL_INFO);
    }

    // ========================================================================
    // Create Nodes for Point-to-Point Link
    // ========================================================================
    // Create 2 nodes for the P2P link: n0 (AP) and n1 (gateway)
    NodeContainer p2pNodes;
    p2pNodes.Create(2);

    // ========================================================================
    // Configure and Install Point-to-Point Devices
    // ========================================================================
    PointToPointHelper pointToPoint;
    pointToPoint.SetDeviceAttribute("DataRate", StringValue("5Mbps"));
    pointToPoint.SetChannelAttribute("Delay", StringValue("2ms"));

    NetDeviceContainer p2pDevices;
    p2pDevices = pointToPoint.Install(p2pNodes);

    // ========================================================================
    // Create Nodes and Configure CSMA LAN
    // ========================================================================
    NodeContainer csmaNodes;
    csmaNodes.Add(p2pNodes.Get(1));  // Add n1 as gateway
    csmaNodes.Create(nCsma);          // Add nCsma additional nodes

    CsmaHelper csma;
    csma.SetChannelAttribute("DataRate", StringValue("100Mbps"));
    csma.SetChannelAttribute("Delay", TimeValue(NanoSeconds(6560)));

    NetDeviceContainer csmaDevices;
    csmaDevices = csma.Install(csmaNodes);

    // ========================================================================
    // Create WiFi Station Nodes and Access Point
    // ========================================================================
    // WiFi Station (STA) nodes: wireless clients that connect to an AP
    NodeContainer wifiStaNodes;
    wifiStaNodes.Create(nWifi);  // Create nWifi station devices
    
    // WiFi Access Point (AP): wireless router that STAs connect to
    // n0 serves dual role: P2P endpoint AND WiFi Access Point
    NodeContainer wifiApNode = p2pNodes.Get(0);

    // ========================================================================
    // Configure WiFi Channel and Physical Layer (PHY)
    // ========================================================================
    // YansWifiChannelHelper configures the wireless channel
    // Uses default settings: 2.4 GHz band, standard propagation loss model
    YansWifiChannelHelper channel = YansWifiChannelHelper::Default();
    
    // YansWifiPhyHelper configures the physical layer of WiFi devices
    // Handles transmit power, frame reception, antenna characteristics
    YansWifiPhyHelper phy;
    // Set the wireless channel that this PHY will use for transmission/reception
    phy.SetChannel(channel.Create());

    // ========================================================================
    // Configure WiFi MAC (Media Access Control) Layer
    // ========================================================================
    // WifiMacHelper configures the MAC layer (handles frame transmission, addressing)
    WifiMacHelper mac;
    
    // SSID = Service Set Identifier (WiFi network name)
    // WiFi devices use SSID to identify and join the correct network
    Ssid ssid = Ssid("ns-3-ssid");

    // ========================================================================
    // Create WiFi Helper and Configure Station Devices
    // ========================================================================
    // WifiHelper is the main factory for creating WiFi devices
    WifiHelper wifi;

    // Configure WiFi Station (STA) MAC settings
    NetDeviceContainer staDevices;
    // Set MAC type to "StaWifiMac" - WiFi client behavior
    // "Ssid" parameter: the network to connect to
    // "ActiveProbing" = false: STAs won't send probe requests (passive mode)
    mac.SetType("ns3::StaWifiMac", "Ssid", SsidValue(ssid), "ActiveProbing", BooleanValue(false));
    // Install WiFi STA devices on all station nodes
    staDevices = wifi.Install(phy, mac, wifiStaNodes);

    // ========================================================================
    // Configure Access Point (AP) Device
    // ========================================================================
    // Configure WiFi Access Point MAC settings
    NetDeviceContainer apDevices;
    // Set MAC type to "ApWifiMac" - Access Point behavior
    // APs advertise their SSID and accept STA connections
    mac.SetType("ns3::ApWifiMac", "Ssid", SsidValue(ssid));
    // Install WiFi AP device on the AP node (n0)
    apDevices = wifi.Install(phy, mac, wifiApNode);

    // ========================================================================
    // Configure Mobility Models (Node Movement)
    // ========================================================================
    // Mobility models define how nodes move in space
    // Important for wireless simulations: affects signal range and path loss
    MobilityHelper mobility;

    // ========================================================================
    // Configure Position Allocator for WiFi Stations
    // ========================================================================
    // GridPositionAllocator arranges nodes in a grid pattern
    // Parameters define the grid starting position, spacing, and layout
    mobility.SetPositionAllocator("ns3::GridPositionAllocator",
                                  "MinX",      DoubleValue(0.0),   // Grid starting X coordinate
                                  "MinY",      DoubleValue(0.0),   // Grid starting Y coordinate
                                  "DeltaX",    DoubleValue(5.0),   // Spacing between nodes in X direction (5 meters)
                                  "DeltaY",    DoubleValue(10.0),  // Spacing between nodes in Y direction (10 meters)
                                  "GridWidth", UintegerValue(3),   // Number of columns in grid (3 nodes per row)
                                  "LayoutType", StringValue("RowFirst"));  // Fill grid row-by-row (left to right)

    // ========================================================================
    // Configure Random Mobility for WiFi Stations
    // ========================================================================
    // RandomWalk2dMobilityModel: nodes move randomly in 2D space
    // Simulates realistic WiFi client movement patterns
    mobility.SetMobilityModel("ns3::RandomWalk2dMobilityModel",
                              "Bounds",  // Define boundary rectangle
                              RectangleValue(Rectangle(-50, 50, -50, 50)));  // Area from (-50,-50) to (50,50)
    // Install random mobility on all WiFi station nodes
    mobility.Install(wifiStaNodes);

    // ========================================================================
    // Configure Fixed Position for Access Point
    // ========================================================================
    // AP uses ConstantPositionMobilityModel: stays in one fixed location
    // This is typical for WiFi routers/APs
    mobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    mobility.Install(wifiApNode);

    // ========================================================================
    // Install Internet Protocol Stack
    // ========================================================================
    // InternetStackHelper installs TCP/IP stack (IPv4, UDP, TCP, routing)
    InternetStackHelper stack;
    stack.Install(csmaNodes);        // Install on all CSMA nodes
    stack.Install(wifiApNode);       // Install on WiFi AP (n0)
    stack.Install(wifiStaNodes);     // Install on all WiFi stations (n5, n6, n7, ...)

    // ========================================================================
    // Assign IP Addresses to All Network Segments
    // ========================================================================
    Ipv4AddressHelper address;

    // Assign addresses to Point-to-Point network (10.1.1.0/24)
    // n0 gets 10.1.1.1, n1 gets 10.1.1.2
    address.SetBase("10.1.1.0", "255.255.255.0");
    Ipv4InterfaceContainer p2pInterfaces;
    p2pInterfaces = address.Assign(p2pDevices);

    // Assign addresses to CSMA LAN (10.1.2.0/24)
    // n1 gets 10.1.2.1, n2 gets 10.1.2.2, n3 gets 10.1.2.3, n4 gets 10.1.2.4
    address.SetBase("10.1.2.0", "255.255.255.0");
    Ipv4InterfaceContainer csmaInterfaces;
    csmaInterfaces = address.Assign(csmaDevices);

    // Assign addresses to WiFi network (10.1.3.0/24)
    // WiFi stations get 10.1.3.1, 10.1.3.2, ..., 10.1.3.nWifi
    // WiFi AP (n0) gets 10.1.3.nWifi+1
    address.SetBase("10.1.3.0", "255.255.255.0");
    address.Assign(staDevices);      // Assign to all WiFi stations
    address.Assign(apDevices);       // Assign to WiFi AP

    // ========================================================================
    // Configure and Install Echo Server
    // ========================================================================
    // UDP Echo Server runs on the last CSMA node (e.g., n4 if nCsma=3)
    UdpEchoServerHelper echoServer(9);

    ApplicationContainer serverApps = echoServer.Install(csmaNodes.Get(nCsma));
    serverApps.Start(Seconds(1));
    serverApps.Stop(Seconds(10));

    // ========================================================================
    // Configure and Install Echo Client
    // ========================================================================
    // UDP Echo Client runs on the last WiFi station node (e.g., n7 if nWifi=3)
    // Client connects to the server on CSMA network
    UdpEchoClientHelper echoClient(csmaInterfaces.GetAddress(nCsma), 9);
    echoClient.SetAttribute("MaxPackets", UintegerValue(1));           // Send 1 packet
    echoClient.SetAttribute("Interval", TimeValue(Seconds(1)));        // 1 second interval
    echoClient.SetAttribute("PacketSize", UintegerValue(1024));        // 1024 bytes per packet

    // Install client on the last WiFi STA node (wifiStaNodes.Get(nWifi - 1))
    ApplicationContainer clientApps = echoClient.Install(wifiStaNodes.Get(nWifi - 1));
    clientApps.Start(Seconds(2));    // Client starts at 2 seconds
    clientApps.Stop(Seconds(10));    // Client stops at 10 seconds

    // ========================================================================
    // Populate Routing Tables
    // ========================================================================
    // Automatically compute routing tables for all nodes based on network topology
    // Enables multi-hop routing from WiFi client through AP to CSMA LAN and server
    Ipv4GlobalRoutingHelper::PopulateRoutingTables();

    // ========================================================================
    // Set Simulation Stop Time
    // ========================================================================
    // Explicitly stop simulation at 10 seconds
    // Any events after this time will not be processed
    Simulator::Stop(Seconds(10));

    // ========================================================================
    // Enable Packet Capture (PCAP) - Optional Tracing
    // ========================================================================
    // If tracing is enabled, save packet captures for analysis with Wireshark
    if (tracing)
    {
        // Set WiFi PCAP data link type to IEEE 802.11 with radiotap headers
        // Allows detailed analysis of WiFi frames (signal strength, data rates, etc.)
        phy.SetPcapDataLinkType(WifiPhyHelper::DLT_IEEE802_11_RADIO);
        
        // Enable PCAP on all point-to-point devices
        // Creates files: third-0-0.pcap, third-1-0.pcap
        pointToPoint.EnablePcapAll("third");
        
        // Enable PCAP on WiFi AP device
        // Captures all frames transmitted/received by the Access Point
        // Creates file: third-0-0.pcap (for AP)
        phy.EnablePcap("third", apDevices.Get(0));
        
        // Enable PCAP on first CSMA device in promiscuous mode
        // Promiscuous mode (true): captures all frames on the medium, not just those destined to this device
        // Creates file: third-0-0.pcap (for CSMA)
        csma.EnablePcap("third", csmaDevices.Get(0), true);
    }

    // ========================================================================
    // Run the Simulation
    // ========================================================================
    // Execute the simulation from time 0 to 10 seconds
    // Events are processed in chronological order
    Simulator::Run();
    
    // Clean up all simulation objects and deallocate memory
    Simulator::Destroy();
    
    return 0;  // Exit the program successfully
}
