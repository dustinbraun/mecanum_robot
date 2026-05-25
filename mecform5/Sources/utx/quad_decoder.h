#ifndef UTX_QUAD_DECODER_H
#define UTX_QUAD_DECODER_H

#include "common.h"

namespace mecbase {
namespace utx {

// Ein einfacher Quadrature-Decoder
class QuadDecoder {
public:
  QuadDecoder() : m_position(0), m_phase_a(false), m_phase_b(false) {
  }

  void init(bool phase_a, bool phase_b) {
    m_phase_a = phase_a;
    m_phase_b = phase_b;
  }

  void update(bool phase_a, bool phase_b) {
    if(phase_a) {
      if(!m_phase_a) {
        m_phase_a = phase_a;
        on_phase_a_to_1(phase_b);
      }
    }
    else {
      if(m_phase_a) {
        m_phase_a = phase_a;
        on_phase_a_to_0(phase_b);
      }
    }
    if(phase_b) {
      if(!m_phase_b) {
        m_phase_b = phase_b;
        on_phase_b_to_1(phase_a);
      }
    }
    else {
      if(m_phase_b) {
        m_phase_b = phase_b;
        on_phase_b_to_0(phase_a);
      }
    }
  }

  int get_position() const {
    return m_position;
  }

private:
  int m_position;

  bool m_phase_a;
  bool m_phase_b;

  void on_phase_a_to_0(bool phase_b) {
    phase_b ? m_position++ : m_position--;
  }
  void on_phase_a_to_1(bool phase_b) {
    phase_b ? m_position-- : m_position++;
  }
  void on_phase_b_to_0(bool phase_a) {
    phase_a ? m_position-- : m_position++;
  }
  void on_phase_b_to_1(bool phase_a) {
    phase_a ? m_position++ : m_position--;
  }
};

} // utx
} // mecbase

#endif // UTX_QUAD_DECODER_H
