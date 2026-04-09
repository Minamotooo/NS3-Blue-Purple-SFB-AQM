#include <cmath>
#include "ns3/queue.h"
#include "blue-queue-disc.h"
#include "ns3/drop-tail-queue.h"
#include "ns3/log.h"
#include "ns3/simulator.h"

namespace ns3 {

NS_LOG_COMPONENT_DEFINE ("BlueQueueDisc");
NS_OBJECT_ENSURE_REGISTERED (BlueQueueDisc);

TypeId BlueQueueDisc::GetTypeId (void)
{
  static TypeId tid = TypeId ("ns3::BlueQueueDisc")
    .SetParent<QueueDisc> ()
    .SetGroupName ("TrafficControl")
    .AddConstructor<BlueQueueDisc> ()
    .AddAttribute ("Increment", "d1: Increment value for Pm on packet loss",
                   DoubleValue (0.0025),
                   MakeDoubleAccessor (&BlueQueueDisc::m_increment),
                   MakeDoubleChecker<double> (1e-6, 1.0))
    .AddAttribute ("Decrement", "d2: Decrement value for Pm on link idle",
                   DoubleValue (0.00025),
                   MakeDoubleAccessor (&BlueQueueDisc::m_decrement),
                   MakeDoubleChecker<double> (1e-6, 1.0))
    .AddAttribute ("FreezeTime", "Minimum time interval between Pm updates",
                   TimeValue (MilliSeconds (10)),
                   MakeTimeAccessor (&BlueQueueDisc::m_freezeTime),
                   MakeTimeChecker ())
    .AddTraceSource ("Pm",
                     "The current marking probability",
                     MakeTraceSourceAccessor (&BlueQueueDisc::m_pMark),
                     "ns3::TracedValueCallback::Double")
  ;
  return tid;
}

BlueQueueDisc::BlueQueueDisc ()
  : QueueDisc (QueueDiscSizePolicy::SINGLE_INTERNAL_QUEUE)
{
  NS_LOG_FUNCTION (this);
  m_uv = CreateObject<UniformRandomVariable> ();
}

BlueQueueDisc::~BlueQueueDisc ()
{
  NS_LOG_FUNCTION (this);
}

void BlueQueueDisc::InitializeParams (void)
{
  NS_LOG_FUNCTION (this);
  m_pMark          = 0.0;
  m_lastUpdateTime = Simulator::Now ();
}

bool BlueQueueDisc::DoEnqueue (Ptr<QueueDiscItem> item)
{
  NS_LOG_FUNCTION (this << item);

  // FIX: Query the internal queue directly so we compare against the
  //      actual 100p DropTail limit, not the QueueDisc's own (unconfigured)
  //      MaxSize which can default to a very large value.
  Ptr<InternalQueue> iq       = GetInternalQueue (0);
  bool               qFull    = (iq->GetCurrentSize () >= iq->GetMaxSize ());

  if (qFull)
    {
      DropBeforeEnqueue (item, "QueueFull");

      Time now = Simulator::Now ();
      if (now - m_lastUpdateTime > m_freezeTime)
        {
          m_pMark += m_increment;
          if (m_pMark > 1.0) m_pMark = 1.0;
          m_lastUpdateTime = now;
          NS_LOG_INFO ("Queue Full! Increased Pm to " << m_pMark);
        }
      return false;
    }

  double r = m_uv->GetValue ();
  if (r < m_pMark)
    {
      DropBeforeEnqueue (item, "BlueProbabilisticDrop");
      return false;
    }

  bool retval = iq->Enqueue (item);
  if (retval)
    NS_LOG_LOGIC ("Packet Enqueued. Queue Size: " << iq->GetCurrentSize ());

  return retval;
}

Ptr<QueueDiscItem> BlueQueueDisc::DoDequeue (void)
{
  NS_LOG_FUNCTION (this);

  Ptr<InternalQueue> iq = GetInternalQueue (0);
  Ptr<QueueDiscItem> item = iq->Dequeue ();

  if (!item)
    {
      Time now = Simulator::Now ();
      if (now - m_lastUpdateTime > m_freezeTime)
        {
          if (m_pMark > 0.0)
            {
              m_pMark -= m_decrement;
              if (m_pMark < 0.0) m_pMark = 0.0;
              m_lastUpdateTime = now;
              NS_LOG_INFO ("Link Idle! Decreased Pm to " << m_pMark);
            }
        }
      return nullptr;
    }

  return item;
}

void BlueQueueDisc::DoDispose (void)
{
  NS_LOG_FUNCTION (this);
  m_uv = nullptr;
  QueueDisc::DoDispose ();
}

bool BlueQueueDisc::CheckConfig (void)
{
  NS_LOG_FUNCTION (this);

  if (GetNQueueDiscClasses () > 0)
    {
      NS_LOG_ERROR ("BlueQueueDisc cannot have classes");
      return false;
    }

  if (GetNPacketFilters () > 0)
    {
      NS_LOG_ERROR ("BlueQueueDisc cannot have packet filters");
      return false;
    }

  if (GetNInternalQueues () == 0)
    {
      AddInternalQueue (CreateObjectWithAttributes<DropTailQueue<QueueDiscItem>> (
        "MaxSize", QueueSizeValue (GetMaxSize ())));
    }

  if (GetNInternalQueues () != 1)
    {
      NS_LOG_ERROR ("BlueQueueDisc needs exactly one internal queue");
      return false;
    }

  return true;
}

} // namespace ns3