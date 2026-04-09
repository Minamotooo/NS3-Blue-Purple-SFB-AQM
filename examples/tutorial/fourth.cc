/*
 * SPDX-License-Identifier: GPL-2.0-only
 */

/**
 * Tutorial 4: Introduction to ns-3 Tracing System
 * 
 * This example demonstrates the ns-3 tracing framework, which allows you to:
 * - Monitor changes to object attributes in real-time
 * - Hook callback functions to execute when traced values change
 * - Create custom trace sources for your own classes
 * 
 * The tracing system is essential for:
 * - Debugging simulations
 * - Collecting statistics and measurements
 * - Creating event-driven responses to value changes
 * - Logging simulation behavior without modifying application code
 */

// Include ns-3 headers for the core tracing framework
#include "ns3/object.h"                    // Base class for ns-3 objects
#include "ns3/simulator.h"                 // Simulation kernel
#include "ns3/trace-source-accessor.h"   // Helper to register trace sources
#include "ns3/traced-value.h"             // Template for traced value attributes
#include "ns3/uinteger.h"                 // Type conversion for unsigned integers

#include <iostream>  // Standard output stream for printing

using namespace ns3;  // Use ns3 namespace

// ============================================================================
// Custom Class with Traced Values
// ============================================================================
/**
 * A simple Object to show how to hook a trace.
 * 
 * MyObject inherits from ns3::Object, which is the base class for all
 * objects in ns-3 that support attributes and tracing.
 */
class MyObject : public Object
{
  public:
    // ========================================================================
    // TypeId Registration
    // ========================================================================
    /**
     * Register this object type with the ns-3 type system.
     * 
     * The TypeId system provides:
     * - Runtime type information (reflection)
     * - Attribute registration and access
     * - Trace source registration
     * - Default constructor/factory support
     * 
     * @return The TypeId for MyObject class
     */
    static TypeId GetTypeId()
    {
        // Create a static TypeId for this class (created once, reused thereafter)
        static TypeId tid = TypeId("MyObject")              // Give the type a name
                                .SetParent<Object>()         // Inherit from Object
                                .SetGroupName("Tutorial")    // Group this type with other tutorial types
                                .AddConstructor<MyObject>()  // Register default constructor for factory instantiation
                                // ====== Trace Source Registration ======
                                // Register a trace source named "MyInteger"
                                .AddTraceSource("MyInteger",
                                                "An integer value to trace.",
                                                MakeTraceSourceAccessor(&MyObject::m_myInt),
                                                "ns3::TracedValueCallback::Int32");
        return tid;
    }

    // ========================================================================
    // Constructor
    // ========================================================================
    /**
     * Constructor for MyObject.
     * Note: TracedValue members are automatically initialized to their default values.
     */
    MyObject()
    {
    }

    // ========================================================================
    // Member Variables
    // ========================================================================
    /**
     * A TracedValue<int32_t> member variable.
     * 
     * TracedValue is a template class that wraps a regular value and:
     * - Automatically detects when the value changes
     * - Automatically calls all registered callback functions with (oldValue, newValue)
     * - Maintains backward compatibility with regular variable access
     * 
     * You can use m_myInt like a normal int32_t:
     *   m_myInt = 5;           // Assignment
     *   int x = m_myInt;       // Reading
     *   m_myInt++;             // Increment
     *   std::cout << m_myInt;  // Output
     * 
     * But each change triggers all connected trace callbacks!
     */
    TracedValue<int32_t> m_myInt; //!< The traced value.
};

// ============================================================================
// Trace Callback Function
// ============================================================================
/**
 * Callback function that gets invoked when a traced value changes.
 * 
 * Callback Signature:
 * - Parameter 1: oldValue (int32_t) - the previous value
 * - Parameter 2: newValue (int32_t) - the new value
 * 
 * The callback signature must match the one registered in TypeId:
 * "ns3::TracedValueCallback::Int32" means:
 * - Handles int32_t values
 * - Called with (oldValue, newValue) parameters
 * 
 * This function will be called EVERY TIME the traced value changes,
 * allowing you to react to or log the changes.
 * 
 * @param oldValue The previous value of the traced variable
 * @param newValue The new value of the traced variable
 */
void
IntTrace(int32_t oldValue, int32_t newValue)
{
    // Print both old and new values to show the change
    std::cout << "Traced " << oldValue << " to " << newValue << std::endl;
}

// ============================================================================
// Main Simulation Program
// ============================================================================
int
main(int argc, char* argv[])
{
    // ========================================================================
    // Create an Instance of MyObject
    // ========================================================================
    /**
     * CreateObject<MyObject>() is an ns-3 factory function that:
     * - Invokes the registered constructor
     * - Initializes all TracedValue members with their default values (0 for int32_t)
     * - Returns a reference-counted smart pointer (Ptr<>) to the object
     * 
     * Ptr<MyObject> is a smart pointer that:
     * - Automatically manages object lifetime
     * - Deletes the object when no references remain
     * - Prevents memory leaks
     */
    Ptr<MyObject> myObject = CreateObject<MyObject>();
    
    // ========================================================================
    // Connect Trace Callback
    // ========================================================================
    /**
     * Connect the IntTrace callback function to the "MyInteger" trace source.
     * 
     * TraceConnectWithoutContext() parameters:
     * - "MyInteger": Name of the trace source (must match the name in TypeId)
     * - MakeCallback(&IntTrace): Callback function to invoke on value changes
     * 
     * "WithoutContext" means:
     * - The callback is invoked WITHOUT context information (just oldValue/newValue)
     * - Alternative: TraceConnect() passes (context, oldValue, newValue)
     * - Context would be useful in simulations with many objects
     * 
     * After this line, every change to m_myInt will call IntTrace(oldValue, newValue).
     */
    myObject->TraceConnectWithoutContext("MyInteger", MakeCallback(&IntTrace));

    // ========================================================================
    // Modify the Traced Value
    // ========================================================================
    /**
     * Assign a new value to the traced value member.
     * 
     * This operation:
     * 1. Detects that m_myInt is a TracedValue
     * 2. Records the old value (0 - default initialized)
     * 3. Changes m_myInt to 1234
     * 4. Calls all registered callbacks: IntTrace(0, 1234)
     * 5. Returns the new value
     * 
     * Output:
     *   Traced 0 to 1234
     * 
     * This is the power of tracing - you didn't have to manually call IntTrace()!
     * The framework handled it automatically.
     */
    myObject->m_myInt = 1234;

    return 0;  // Exit the program
}
