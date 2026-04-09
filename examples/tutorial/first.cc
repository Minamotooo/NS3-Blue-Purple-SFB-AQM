/*
 * SPDX-License-Identifier: GPL-2.0-only
 */

/**
 * This example demonstrates a simple ns-3 simulation with two nodes communicating
 * over a point-to-point link. A UDP echo server on node 1 receives packets from
 * a UDP echo client on node 0, demonstrating basic network simulation concepts.
 */

// Include ns-3 modules for applications, core functionality, internet stack, network devices, and point-to-point links
#include "ns3/applications-module.h"    // Application layer helpers (UdpEcho, etc.)
#include "ns3/core-module.h"            // Core ns-3 functionality (logging, timing, etc.)
#include "ns3/internet-module.h"        // Internet protocol stack (IPv4, IPv6, TCP, UDP, etc.)
#include "ns3/network-module.h"         // Network core classes (Nodes, NetDevices, etc.)
#include "ns3/point-to-point-module.h" // Point-to-point link implementation

// ============================================================================
// Network Topology
// ============================================================================
// This simulation creates a simple point-to-point network with 2 nodes:
//
//       10.1.1.0 network
// n0 -------------- n1
//    point-to-point link
//    (5 Mbps, 2ms delay)
//
// n0: Runs UDP Echo Client - sends echo requests
// n1: Runs UDP Echo Server - receives requests and sends replies
// ============================================================================

using namespace ns3;  // Use ns3 namespace to avoid prefixing all ns3:: calls

// Define a logging component for this script - allows enabling debug output with this component name
NS_LOG_COMPONENT_DEFINE("FirstScriptExample");

// ============================================================================
// Main Entry Point
// ============================================================================
int
main(int argc, char* argv[])
{
    // Create a command-line parser to handle runtime arguments
    // This allows users to modify simulation parameters from the command line
    CommandLine cmd(__FILE__);
    cmd.Parse(argc, argv);

    // ========================================================================
    // Configure Simulation Resolution and Logging
    // ========================================================================
    // Set time resolution to nanoseconds - all time values will be precise to 1ns
    Time::SetResolution(Time::NS);
    
    // Enable informational logging for UDP Echo applications to see simulation events
    LogComponentEnable("UdpEchoClientApplication", LOG_LEVEL_INFO);
    LogComponentEnable("UdpEchoServerApplication", LOG_LEVEL_INFO);

    // ========================================================================
    // Create Network Nodes
    // ========================================================================
    // NodeContainer is a collection of nodes - these are the endpoints of communication
    NodeContainer nodes;
    nodes.Create(2);  // Create 2 nodes (n0 and n1)

    // ========================================================================
    // Configure Point-to-Point Link
    // ========================================================================
    // PointToPointHelper is a factory class that creates point-to-point devices and channels
    PointToPointHelper pointToPoint;
    
    // Set the link bandwidth to 5 Megabits per second
    pointToPoint.SetDeviceAttribute("DataRate", StringValue("5Mbps"));
    
    // Set the link propagation delay to 2 milliseconds (round-trip latency)
    pointToPoint.SetChannelAttribute("Delay", StringValue("2ms"));

    // ========================================================================
    // Install Network Devices
    // ========================================================================
    // NetDeviceContainer holds the network interface cards (NICs) for the nodes
    NetDeviceContainer devices;
    // Install point-to-point devices on both nodes and create the channel between them
    devices = pointToPoint.Install(nodes);

    // ========================================================================
    // Install Internet Protocol Stack
    // ========================================================================
    // InternetStackHelper installs the TCP/IP stack (IPv4, UDP, TCP, etc.) on nodes
    // This makes the nodes capable of network communication using standard protocols
    InternetStackHelper stack;
    stack.Install(nodes);  // Install TCP/IP stack on both nodes

    // ========================================================================
    // Assign IP Addresses
    // ========================================================================
    // Ipv4AddressHelper helps allocate IP addresses to devices
    Ipv4AddressHelper address;
    // Set the network address to 10.1.1.0 with netmask 255.255.255.0 (/24 subnet)
    // This allows 254 usable host addresses (10.1.1.1 to 10.1.1.254)
    address.SetBase("10.1.1.0", "255.255.255.0");

    // Assign IP addresses to the devices and store in Ipv4InterfaceContainer
    // n0 gets 10.1.1.1, n1 gets 10.1.1.2
    Ipv4InterfaceContainer interfaces = address.Assign(devices);

     // Configure and Install UDP Echo Server Application
    // ========================================================================
    // UDP Echo Server listens on a port and echoes back any received packets
    // Port 9 is the echo protocol port (standard well-known port)
    UdpEchoServerHelper echoServer(9);

    // Install the echo server on node 1 (the receiving node)
    ApplicationContainer serverApps = echoServer.Install(nodes.Get(1));
    
    // Server starts at simulation time 1 second
    serverApps.Start(Seconds(1));
    // Server stops at simulation time 10 seconds
    serverApps.Stop(Seconds(10));

    // ========================================================================
    // Configure and Install UDP Echo Client Application
    // ========================================================================
    // UDP Echo Client sends echo requests to a server and measures responses
    // Configure it to send packets to node 1's IP address on port 9
    UdpEchoClientHelper echoClient(interfaces.GetAddress(1), 9);
    
    // Configure client parameters:
    // Maximum number of packets to send (1 packet total)
    echoClient.SetAttribute("MaxPackets", UintegerValue(1));
    
    // Interval between successive packets (1 second - only matters if MaxPackets > 1)
    echoClient.SetAttribute("Interval", TimeValue(Seconds(1)));
    
    // Size of each echo request packet (1024 bytes = 1 KB)
    echoClient.SetAttribute("PacketSize", UintegerValue(1024));

    // Install the echo client on node 0 (the sending node)
    ApplicationContainer clientApps = echoClient.Install(nodes.Get(0));
    
    // Client starts at simulation time 2 seconds (gives server time to start)
    clientApps.Start(Seconds(2));
    // Client stops at simulation time 10 seconds
    clientApps.Stop(Seconds(10));

    // ========================================================================
    // Run the Simulation
    // ========================================================================
    // Execute the simulation from time 0 to the last scheduled event
    // The simulation engine processes events in time-stamp order
    // With current settings, packets are sent at ~2 seconds and simulation runs until ~10 seconds
    Simulator::Run();
    
    // Clean up all simulation objects and deallocate memory
    // This is good practice to avoid memory leaks
    Simulator::Destroy();
    
    return 0;  // Exit the program successfully
}
