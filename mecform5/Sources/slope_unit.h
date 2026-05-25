#ifndef MECFORM_SLOPE_UNIT_H
#define MECFORM_SLOPE_UNIT_H

#include "common.h"

namespace mecbase {

class SlopeUnit {
public:
  SlopeUnit() : m_current(0.0f) {
  }

  void reset() {
    m_current = 0.0f;
  }

  float update(float slope, float in) {
    if(in > m_current) {
      m_current += slope;
      if(m_current > in) {
        m_current = in;
      }
    }
    else {
      m_current -= slope;
      if(m_current < in) {
        m_current = in;
      }
    }
    return m_current;
  }

private:
  float m_current;
};

} // namespace mecbase

#endif // MECFORM_SLOPE_UNIT_H
