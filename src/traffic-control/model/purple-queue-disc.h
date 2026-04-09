#ifndef PURPLE_QUEUE_DISC_H
#define PURPLE_QUEUE_DISC_H

#include "ns3/queue-disc.h"
#include "ns3/nstime.h"
#include "ns3/random-variable-stream.h"
#include "ns3/traced-value.h"

namespace ns3 {

class PurpleQueueDisc : public QueueDisc {
public:
  static TypeId GetTypeId (void);

  PurpleQueueDisc ();
  virtual ~PurpleQueueDisc ();

protected:
  virtual void DoDispose (void);
  // The magic happens in these two functions
  virtual bool DoEnqueue (Ptr<QueueDiscItem> item);
  virtual Ptr<QueueDiscItem> DoDequeue (void);
  
  virtual bool CheckConfig (void);
  virtual void InitializeParams (void);

private:
  // --- Parameters ---
  double m_increment; 
  double m_decrement;
  Time m_freezeTime; 
  
  // *** Additional parameter for PURPLE ***
  double m_threshold; // e.g., 0.8 for 80%
  bool m_verbose;

  // --- State ---
  uint32_t m_consecutiveLoss;
  TracedValue<double> m_pMark; // Kept as TracedValue for easy plotting
  Time m_lastUpdateTime;
  Ptr<UniformRandomVariable> m_uv;
};

} // namespace ns3

#endif