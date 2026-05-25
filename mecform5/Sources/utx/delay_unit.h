#ifndef MECFORM_UTX_DELAY_UNIT_H
#define MECFORM_UTX_DELAY_UNIT_H

#include "common.h"
#include "queue.h"

namespace mecbase {
namespace utx {

// Die Klasse wird verwendet, um Verzögerungen zu implementieren.
template<typename t_Type, size_t t_max_delay>
class DelayUnit {
public:
  void init(size_t delay, const t_Type& init_value) {
    assert(delay <= t_max_delay);
    for(size_t i = 0; i < delay; i++) {
      m_queue.push_back(init_value);
    }
  }

  t_Type update(const t_Type& value) {
    t_Type delayed_value = m_queue.get_front();
    m_queue.pop_front();
    m_queue.push_back(value);
  }

private:
  utx::Queue<t_Type, t_max_delay> m_queue;
};

} // namespace utx
} // namespace mecbase

#endif // MECFORM_UTX_DELAY_UNIT_H
