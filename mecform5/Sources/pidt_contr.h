#ifndef MECFORM_PIDT_CONTR_H
#define MECFORM_PIDT_CONTR_H

#include "common.h"

namespace mecbase {

class IContr {
public:
  IContr() : m_sum(0.0f) {
  }

  void reset() {
    m_sum = 0.0f;
  }

  float update(float coeff, float err, float max_out) {
    m_sum += coeff*err;
    if(m_sum > +max_out) m_sum = +max_out;
    if(m_sum < -max_out) m_sum = -max_out;
    return m_sum;
  }

private:
  // Ladung des I-Reglers.
  float m_sum;
};

class DContr {
public:
  DContr() : m_last_err(0.0f) {
  }

  void reset() {
    m_last_err = 0.0f;
  }

  float update(float coeff, float err) {
    float out = coeff*(err - m_last_err);
    m_last_err = err;
    return out;
  }

private:
  float m_last_err;
};

class TContr {
public:
  TContr() : m_last_out(0.0f) {
  }

  void reset() {
    m_last_out = 0.0f;
  }

  float update(float coeff, float err) {
    float out = (err + coeff*m_last_out)/(coeff + 1.0f);
    m_last_out = out;
    return out;
  }

private:
  float m_last_out;
};

struct PIDTContrParams {
  float p_coeff;
  float i_coeff;
  float d_coeff;
  float t_coeff;
  float max_i_out;
  float max_out;
};

class PIDTContr {
public:
  void reset() {
    m_i_contr.reset();
    m_d_contr.reset();
    m_t_contr.reset();
  }

  float update(const PIDTContrParams& params, float err) {
    float p_val = err*params.p_coeff;
    float i_val = m_i_contr.update(params.i_coeff, err, params.max_i_out);
    float d_val = m_d_contr.update(params.d_coeff, err);
    float t_val = m_t_contr.update(params.t_coeff, err);
    float out = p_val + i_val + d_val*t_val;
    if(out > +params.max_out) out = +params.max_out;
    if(out < -params.max_out) out = -params.max_out;
    return out;
  }

private:
  IContr m_i_contr;
  DContr m_d_contr;
  TContr m_t_contr;
};

} // namespace mecbase

#endif // MECFORM_PIDT_CONTR_H
