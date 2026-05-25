#ifndef MECFORM_UTX_QUEUE_H
#define MECFORM_UTX_QUEUE_H

#include "common.h"

namespace mecbase {
namespace utx {

// Allgemeine Warteschlange.
// t_Type: Der Typ der in die Warteschlange eingereiht werden soll, z.b. int, float, etc ...
// Die maximale Anzahl an Elementen, die in die Warteschlange eingereiht seien können.
template<typename t_Type, int t_capacity>
class Queue {
public:
  Queue() : m_size(0), m_front(1), m_back(0) {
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

  void clr() {
    m_size = 0;
    m_front = 1;
    m_back = 0;
  }

  void push_back(t_Type item) {
    assert(!is_full());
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
      push_back(*bytes);
      bytes++;
      size--;
    }
  }

  void pop_front() {
    assert(!is_empty());
    m_front++;
    if(m_front == t_capacity) {
      m_front = 0;
    }
    m_size--;
  }

  const t_Type& get_front() const {
    assert(!is_empty());
    return m_items[m_front];
  }

  t_Type& get_front() {
    assert(!is_empty());
    return m_items[m_front];
  }

  const t_Type& get_back() const {
    assert(!is_empty());
    return m_items[m_back];
  }

private:
  // Die aktuelle Größe der Warteschlange.
  int m_size;
  // Index des vordersten Elements.
  int m_front;
  // Index des hintersten Elements.
  int m_back;
  // Speichert die Elemente.
  t_Type m_items[t_capacity];
};

} // namespace utx
} // namespace mecbase

#endif // MECFORM_QUEUE_H
