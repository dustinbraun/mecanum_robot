#ifndef MECFORM_UTX_QUEUE_H
#define MECFORM_UTX_QUEUE_H

#include "common.h"

namespace mecbase {
namespace utx {

// Eine allgemeine Warteschlange, jedoch im gegensatz zu utx::Queue kann diese Queue von einem Task befüllt werden,
// während sie von einem anderen Task geleert wird, ohne das weitere Synchronisationsmechanismen verwendet werden müssen.
template<typename t_Type, int t_capacity>
class LockFreeQueue {
public:
  LockFreeQueue() : m_size(0), m_front(1), m_back(0) {
  }

  static int get_capacity() {
    return t_capacity;
  }

  int get_size() const {
    return m_size;
  }

  int get_reserve() const {
    return t_capacity - m_size;
  }

  bool is_empty() const {
    return m_size == 0;
  }

  bool is_full() const {
    return m_size == t_capacity;
  }

  void clear() {
    m_size = 0;
    m_front = 1;
    m_back = 0;
  }

  void push_back(t_Type item) {
    m_back++;
    if(m_back == t_capacity) {
      m_back = 0;
    }
    m_items[m_back] = item;
    m_size++;
  }

  void push_back(const t_Type* bytes, int size) {
    assert(size >= 0);
    while(size) {
      assert(!is_full());
      push_back(*bytes);
      bytes++;
      size--;
    }
  }

  void pop_front() {
    m_front++;
    if(m_front == t_capacity) {
      m_front = 0;
    }
    m_size--;
  }

  const t_Type& get_front() const {
    return m_items[m_front];
  }

  t_Type& get_front() {
    return m_items[m_front];
  }

  const t_Type& get_back() const {
    return m_items[m_back];
  }

private:
  std::atomic<int> m_size;
  int m_front;
  int m_back;
  t_Type m_items[t_capacity];
};

} // utx
} // mecbase

#endif // MECFORM_UTX_QUEUE_H
