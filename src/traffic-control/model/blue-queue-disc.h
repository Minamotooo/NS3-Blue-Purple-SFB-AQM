#ifndef BLUE_QUEUE_DISC_H
#define BLUE_QUEUE_DISC_H

#include "ns3/queue-disc.h"
#include "ns3/nstime.h"
#include "ns3/random-variable-stream.h"
#include "ns3/traced-value.h"

namespace ns3 {

class BlueQueueDisc : public QueueDisc {
public:
  static TypeId GetTypeId (void);

  BlueQueueDisc ();
  virtual ~BlueQueueDisc ();

protected:
  virtual void DoDispose (void);
  virtual bool DoEnqueue (Ptr<QueueDiscItem> item);
  virtual Ptr<QueueDiscItem> DoDequeue (void);
  virtual bool CheckConfig (void);
  virtual void InitializeParams (void);

private:
  double m_increment; 
  double m_decrement;
  Time m_freezeTime; 
  
  TracedValue<double> m_pMark; 
  
  Time m_lastUpdateTime;
  Ptr<UniformRandomVariable> m_uv;
};

} // namespace ns3

#endif