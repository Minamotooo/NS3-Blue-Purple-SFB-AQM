/*
 * SPDX-License-Identifier: GPL-2.0-only
 */

/**
 * This example demonstrates a more complex ns-3 simulation with mixed network topologies.
 * It consists of two separate network segments connected by a point-to-point link:
 * 1. A point-to-point link between two nodes (n0 and n1)
 * 2. A CSMA (Ethernet-like) LAN with n1 and additional nodes (n2, n3, ...)
 * 
 * A UDP echo client on n0 communicates with a UDP echo server on the LAN.
 * The simulation demonstrates inter-network communication and routing across different link types.
 */

// Include necessary ns-3 modules
#include "ns3/applications-module.h"      // Application layer (UDP Echo, etc.)
#include "ns3/core-module.h"              // Core functionality (logging, timing)
#include "ns3/csma-module.h"              // CSMA/Ethernet link implementation
#include "ns3/internet-module.h"          // Internet protocol stack (IPv4, UDP, TCP)
#include "ns3/ipv4-global-routing-helper.h" // Global routing for IPv4 networks
#include "ns3/network-module.h"           // Network core (Nodes, NetDevices)
#include "ns3/point-to-point-module.h"   // Point-to-point link implementation

// ============================================================================
// Network Topology
// ============================================================================
// This simulation creates a hybrid network with two segments:
//
//       10.1.1.0 (Point-to-Point)
// n0 -------------- n1   n2   n3   n4
//    point-to-point  |    |    |    |
//    5 Mbps, 2ms     ================
//                   10.1.2.0 (CSMA LAN)
//                   100 Mbps, 6560 ns delay
//
// Segments:
// - P2P Link: connects n0 (client) to n1
// - CSMA LAN: n1 serves as gateway to the LAN, with n2, n3, n4 as additional nodes
// - Communication: n0 sends echo requests to server on CSMA LAN (e.g., on n4)
// ============================================================================

using namespace ns3;  // Use ns3 namespace

// Define a logging component for this script
NS_LOG_COMPONENT_DEFINE("SecondScriptExample");

// ============================================================================
// Main Entry Point
// ============================================================================
int
main(int argc, char* argv[])
{
    // ========================================================================
    // Declare Simulation Parameters
    // ========================================================================
    // Flag to control whether applications print debug information
    bool verbose = true;
    
    // Number of additional CSMA nodes beyond the two required nodes
    // Default is 3, so total CSMA nodes = 3 + 1 (n1 connected from p2p) = 4 nodes on LAN
    uint32_t nCsma = 3;

    // ========================================================================
    // Parse Command-Line Arguments
    // ========================================================================
    // Create command-line parser to allow users to override default parameters
    CommandLine cmd(__FILE__);
    
    // Register the nCsma parameter - users can set via: ./program --nCsma=5
    cmd.AddValue("nCsma", "Number of \"extra\" CSMA nodes/devices", nCsma);
    
    // Register the verbose parameter - users can set via: ./program --verbose=false
    cmd.AddValue("verbose", "Tell echo applications to log if true", verbose);

    // Parse the command line arguments
    cmd.Parse(argc, argv);

    // ========================================================================
    // Configure Logging
    // ========================================================================
    // Only enable application logging if verbose flag is true
    if (verbose)
    {
        LogComponentEnable("UdpEchoClientApplication", LOG_LEVEL_INFO);
        LogComponentEnable("UdpEchoServerApplication", LOG_LEVEL_INFO);
    }

    // Ensure at least 1 CSMA node (prevent having 0 extra nodes)
    nCsma = nCsma == 0 ? 1 : nCsma;

    // ========================================================================
    // Create Nodes for Point-to-Point Link
    // ========================================================================
    // Create 2 nodes for the point-to-point connection
    NodeContainer p2pNodes;
    p2pNodes.Create(2);  // p2pNodes[0] = n0 (client), p2pNodes[1] = n1 (gateway)

    // ========================================================================
    // Create Nodes for CSMA LAN
    // ========================================================================
    // Create a container for CSMA LAN nodes
    // Start with n1 (from p2p) as the gateway to the LAN
    NodeContainer csmaNodes;
    csmaNodes.Add(p2pNodes.Get(1));  // Add n1 as first CSMA node (gateway to P2P)
    csmaNodes.Create(nCsma);         // Create nCsma additional nodes (n2, n3, n4, ...)

    // ========================================================================
    // Configure Point-to-Point Link
    // ========================================================================
    // PointToPointHelper creates and configures p2p devices and channels
    PointToPointHelper pointToPoint;
    
    // Set link bandwidth to 5 Megabits per second
    pointToPoint.SetDeviceAttribute("DataRate", StringValue("5Mbps"));
    
    // Set propagation delay to 2 milliseconds
    pointToPoint.SetChannelAttribute("Delay", StringValue("2ms"));

    // ========================================================================
    // Install Point-to-Point Devices
    // ========================================================================
    // Create point-to-point devices on p2pNodes and the channel connecting them
    NetDeviceContainer p2pDevices;
    p2pDevices = pointToPoint.Install(p2pNodes);

    // ========================================================================
    // Configure CSMA Channel (Ethernet-like Shared Medium)
    // ========================================================================
    // CsmaHelper creates CSMA devices and channels
    // CSMA = Carrier Sense Multiple Access (similar to Ethernet)
    CsmaHelper csma;
    
    // Set CSMA link bandwidth to 100 Megabits per second (faster than P2P)
    csma.SetChannelAttribute("DataRate", StringValue("100Mbps"));
    
    // Set propagation delay to 6560 nanoseconds (approximately the speed of light in copper)
    csma.SetChannelAttribute("Delay", TimeValue(NanoSeconds(6560)));

    // ========================================================================
    // Install CSMA Devices
    // ========================================================================
    // Create CSMA devices on all nodes in the LAN (n1, n2, n3, ...)
    // All devices share a common CSMA channel (like a shared Ethernet bus)
    NetDeviceContainer csmaDevices;
    csmaDevices = csma.Install(csmaNodes);

    // ========================================================================
    // Install Internet Protocol Stack
    // ========================================================================
    // InternetStackHelper installs TCP/IP stack on nodes
    InternetStackHelper stack;
    
    // Install stack only on n0 (P2P side only)
    // n0 needs the stack to run the client application
    stack.Install(p2pNodes.Get(0));
    
    // Install stack on all CSMA nodes (n1, n2, n3, ...)
    // This installs on n1 a second time, but that's OK - stacks aren't duplicated
    stack.Install(csmaNodes);

    // ========================================================================
    // Assign IP Addresses to Point-to-Point Link
    // ========================================================================
    // Create address helper for IP allocation
    Ipv4AddressHelper address;
    
    // Set base address for P2P link: 10.1.1.0/24
    // n0 will get 10.1.1.1, n1 will get 10.1.1.2
    address.SetBase("10.1.1.0", "255.255.255.0");
    Ipv4InterfaceContainer p2pInterfaces;
    p2pInterfaces = address.Assign(p2pDevices);

    // ========================================================================
    // Assign IP Addresses to CSMA LAN
    // ========================================================================
    // Reuse address helper but with a new base for CSMA network
    // Set base address for CSMA LAN: 10.1.2.0/24
    // n1 will get 10.1.2.1, n2 will get 10.1.2.2, n3 will get 10.1.2.3, etc.
    address.SetBase("10.1.2.0", "255.255.255.0");
    Ipv4InterfaceContainer csmaInterfaces;
    csmaInterfaces = address.Assign(csmaDevices);

    // ========================================================================
    // Configure and Install UDP Echo Server
    // ========================================================================
    // UDP Echo Server listens for incoming echo requests and sends replies
    UdpEchoServerHelper echoServer(9);

    // Install server on the last CSMA node (at index nCsma)
    // For example, if nCsma=3, server runs on csmaNodes[3] which is n4
    ApplicationContainer serverApps = echoServer.Install(csmaNodes.Get(nCsma));
    
    // Server starts at simulation time 1 second
    serverApps.Start(Seconds(1));
    // Server stops at simulation time 10 seconds
    serverApps.Stop(Seconds(10));

    // ========================================================================
    // Configure and Install UDP Echo Client
    // ========================================================================
    // UDP Echo Client sends echo requests to the server and waits for replies
    // Client targets the server's IP address on CSMA LAN (e.g., 10.1.2.4 if server is on n4)
    UdpEchoClientHelper echoClient(csmaInterfaces.GetAddress(nCsma), 9);
    
    // Configure client parameters:
    // Maximum number of packets to send (1 packet total)
    echoClient.SetAttribute("MaxPackets", UintegerValue(1));
    
    // Interval between packets in seconds (only matters if MaxPackets > 1)
    echoClient.SetAttribute("Interval", TimeValue(Seconds(1)));
    
    // Size of each echo request packet (1024 bytes)
    echoClient.SetAttribute("PacketSize", UintegerValue(1024));

    // Install client on n0 (the node on the P2P side)
    ApplicationContainer clientApps = echoClient.Install(p2pNodes.Get(0));
    
    // Client starts at simulation time 2 seconds (gives server time to start)
    clientApps.Start(Seconds(2));
    // Client stops at simulation time 10 seconds
    clientApps.Stop(Seconds(10));

    // ========================================================================
    // Populate Global Routing Tables
    // ========================================================================
    // Automatically compute routing tables based on network topology
    // This enables routing between the P2P and CSMA networks
    // Routing algorithm determines paths for packets to reach destination IP addresses
    Ipv4GlobalRoutingHelper::PopulateRoutingTables();

    // ========================================================================
    // Enable Packet Capture (PCAP)
    // ========================================================================
    // PCAP (Packet CAPture) files record all packets transmitted/received
    // These files can be analyzed with Wireshark for detailed packet inspection
    
    // Enable PCAP on all point-to-point devices
    // Creates files: second-0-0.pcap, second-1-0.pcap (one per device)
    pointToPoint.EnablePcapAll("second");
    
    // Enable PCAP on CSMA device 1 (second device in csmaDevices)
    // Creates file: scratch/second/second-0-1.pcap
    // The last parameter 'true' enables promiscuous mode (captures all traffic)
    csma.EnablePcap("scratch/second/second", csmaDevices.Get(1), true);

    // ========================================================================
    // Run the Simulation
    // ========================================================================
    // Execute the simulation from time 0 until all events complete
    // Events are processed in chronological order
    Simulator::Run();
    
    // Clean up all simulation objects and deallocate memory
    Simulator::Destroy();
    
    return 0;  // Exit the program successfully
}
