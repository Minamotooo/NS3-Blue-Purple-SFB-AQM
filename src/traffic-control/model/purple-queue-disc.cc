#include <cmath>
#include "ns3/queue.h"
#include "purple-queue-disc.h"
#include "ns3/boolean.h"
#include "ns3/drop-tail-queue.h"
#include "ns3/log.h"
#include "ns3/simulator.h"

namespace ns3 {

NS_LOG_COMPONENT_DEFINE ("PurpleQueueDisc");
NS_OBJECT_ENSURE_REGISTERED (PurpleQueueDisc);

TypeId PurpleQueueDisc::GetTypeId (void)
{
  static TypeId tid = TypeId ("ns3::PurpleQueueDisc")
    .SetParent<QueueDisc> ()
    .SetGroupName ("TrafficControl")
    .AddConstructor<PurpleQueueDisc> ()
    .AddAttribute ("Increment", "d1: Increment value for Pm on packet loss",
                   DoubleValue (0.0025),
                   MakeDoubleAccessor (&PurpleQueueDisc::m_increment),
                   MakeDoubleChecker<double> (1e-6, 1.0))
    .AddAttribute ("Decrement", "d2: Decrement value for Pm on link idle",
                   DoubleValue (0.00025),
                   MakeDoubleAccessor (&PurpleQueueDisc::m_decrement),
                   MakeDoubleChecker<double> (1e-6, 1.0))
    .AddAttribute ("FreezeTime", "Initial freeze time (randomized at runtime)",
                   TimeValue (MilliSeconds (10)),
                   MakeTimeAccessor (&PurpleQueueDisc::m_freezeTime),
                   MakeTimeChecker ())
    .AddAttribute ("Threshold", "Queue fill level (0.0-1.0) to trigger early Pm increase",
                   DoubleValue (0.8),
                   MakeDoubleAccessor (&PurpleQueueDisc::m_threshold),
                   MakeDoubleChecker<double> (0.0, 1.0))
    .AddAttribute ("Verbose", "If true, prints detailed PURPLE event lines",
                   BooleanValue (false),
                   MakeBooleanAccessor (&PurpleQueueDisc::m_verbose),
                   MakeBooleanChecker ())
    .AddTraceSource ("Pm",
                     "The current marking probability",
                     MakeTraceSourceAccessor (&PurpleQueueDisc::m_pMark),
                     "ns3::TracedValueCallback::Double")
  ;
  return tid;
}

PurpleQueueDisc::PurpleQueueDisc ()
  : QueueDisc (QueueDiscSizePolicy::SINGLE_INTERNAL_QUEUE)
{
  NS_LOG_FUNCTION (this);
  m_uv = CreateObject<UniformRandomVariable> ();
}

PurpleQueueDisc::~PurpleQueueDisc ()
{
  NS_LOG_FUNCTION (this);
}

void PurpleQueueDisc::InitializeParams (void)
{
  NS_LOG_FUNCTION (this);
  m_pMark           = 0.0;
  m_lastUpdateTime  = Simulator::Now ();
  m_consecutiveLoss = 0;
  // Randomized freeze time: 5–15 ms (avoids global synchronisation)
  m_freezeTime = MilliSeconds (5 + m_uv->GetInteger (0, 10));
}

bool PurpleQueueDisc::DoEnqueue (Ptr<QueueDiscItem> item)
{
  NS_LOG_FUNCTION (this << item);

  // FIX: Always query the internal DropTail queue for size checks.
  //      QueueDisc::GetMaxSize() returns its own (unconfigured) limit
  //      which defaults to a very large value, making the threshold
  //      comparison "currentSize > maxSize * 0.8" never true.
  Ptr<InternalQueue> iq          = GetInternalQueue (0);
  if (!iq)
    {
      DropBeforeEnqueue (item, "NoInternalQueue");
      return false;
    }
  uint32_t           currentSize = iq->GetCurrentSize ().GetValue ();
  uint32_t           maxSize     = iq->GetMaxSize ().GetValue ();

  // ====================================================================
  // 1. PURPLE: Threshold early-warning (The key difference from BLUE)
  // ====================================================================
  if (currentSize > static_cast<uint32_t> (maxSize * m_threshold))
    {
      Time now = Simulator::Now ();
      if (now - m_lastUpdateTime >= m_freezeTime)
        {
          m_pMark += m_increment;
          if (m_pMark > 1.0) m_pMark = 1.0;
          m_lastUpdateTime = now;
          m_freezeTime = MilliSeconds (5 + m_uv->GetInteger (0, 10));

          if (m_verbose)
            {
              NS_LOG_UNCOND ("[" << Simulator::Now ().GetSeconds () << "s] "
                             << "PURPLE ALERT: Threshold Exceeded ("
                             << currentSize << "/" << maxSize
                             << "). Increased Pm to " << m_pMark.Get ());
            }
        }
    }

  // ====================================================================
  // 2. BLUE base: Queue overflow + adaptive delta
  // ====================================================================
  if (currentSize >= maxSize)
    {
      DropBeforeEnqueue (item, "QueueFull");

      Time now = Simulator::Now ();
      if (now - m_lastUpdateTime >= m_freezeTime)
        {
          m_consecutiveLoss++;
          // Cap exponent to avoid excessive numeric growth while preserving
          // the intended escalating-penalty behavior.
          uint32_t exponent = std::min<uint32_t> (m_consecutiveLoss - 1, 12);
          double adaptiveDelta = m_increment
                                 * std::pow (2.0, static_cast<double> (exponent));
          m_pMark += adaptiveDelta;
          if (m_pMark > 1.0) m_pMark = 1.0;
          m_lastUpdateTime = now;
          m_freezeTime = MilliSeconds (5 + m_uv->GetInteger (0, 10));

          if (m_verbose)
            {
              NS_LOG_UNCOND ("[" << Simulator::Now ().GetSeconds () << "s] "
                             << "QUEUE FULL (streak=" << m_consecutiveLoss
                             << ", delta=" << adaptiveDelta
                             << "). Pm=" << m_pMark.Get ());
            }
        }
      return false;
    }

  // ====================================================================
  // 3. Probabilistic drop
  // ====================================================================
  double r = m_uv->GetValue ();
  if (r < m_pMark)
    {
      DropBeforeEnqueue (item, "PurpleProbabilisticDrop");
      return false;
    }

  // Packet accepted — reset consecutive loss streak
  m_consecutiveLoss = 0;
  return iq->Enqueue (item);
}

Ptr<QueueDiscItem> PurpleQueueDisc::DoDequeue (void)
{
  NS_LOG_FUNCTION (this);

  Ptr<InternalQueue> iq = GetInternalQueue (0);
  if (!iq)
    {
      return nullptr;
    }
  Ptr<QueueDiscItem> item = iq->Dequeue ();

  if (!item)
    {
      Time now = Simulator::Now ();
      if (now - m_lastUpdateTime >= m_freezeTime)
        {
          if (m_pMark > 0.0)
            {
              m_pMark -= m_decrement;
              if (m_pMark < 0.0) m_pMark = 0.0;
              m_consecutiveLoss = 0;
              m_lastUpdateTime  = now;
              m_freezeTime = MilliSeconds (5 + m_uv->GetInteger (0, 10));

              if (m_verbose)
                {
                  NS_LOG_UNCOND ("[" << Simulator::Now ().GetSeconds () << "s] "
                                 << "LINK IDLE. Decreased Pm to "
                                 << m_pMark.Get ());
                }
            }
        }
      return nullptr;
    }

  return item;
}

void PurpleQueueDisc::DoDispose (void)
{
  NS_LOG_FUNCTION (this);
  m_uv = nullptr;
  QueueDisc::DoDispose ();
}

bool PurpleQueueDisc::CheckConfig (void)
{
  NS_LOG_FUNCTION (this);

  if (GetNQueueDiscClasses () > 0)
    {
      NS_LOG_ERROR ("PurpleQueueDisc cannot have classes");
      return false;
    }

  if (GetNPacketFilters () > 0)
    {
      NS_LOG_ERROR ("PurpleQueueDisc cannot have packet filters");
      return false;
    }

  if (GetNInternalQueues () == 0)
    {
      AddInternalQueue (CreateObjectWithAttributes<DropTailQueue<QueueDiscItem>> (
        "MaxSize", QueueSizeValue (GetMaxSize ())));
    }

  if (GetNInternalQueues () != 1)
    {
      NS_LOG_ERROR ("PurpleQueueDisc needs exactly one internal queue");
      return false;
    }

  return true;
}

} // namespace ns3