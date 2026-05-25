#ifndef MECFORM_POSITION_CONTR_H
#define MECFORM_POSITION_CONTR_H

/*
#include "common.h"
#include "queue.h"
#include "twist.h"

namespace mecbase {

class PositionContr {
public:

  void update(const Twist& odom, Twist& vel) {
    if(m_pos_queue.is_empty()) {
      vel.trans.x = 0.0f;
      vel.trans.y = 0.0f;
      vel.rot = 0.0f;
    }
    else {
      const Twist& dest = m_pos_queue.get_front();
      Twist dif;
      dif.rot = dest.rot - odom.rot;
      while(dif.rot > +k_pi) {
        dif.rot -= k_pi2;
      }
      while(dif.rot < -k_pi) {
        dif.rot += k_pi2;
      }
      float tx = dest.trans.x - odom.trans.x;
      float ty = dest.trans.y - odom.trans.y;
      dif.trans.x = ty*sinf(odom.rot) + tx*cosf(odom.rot);
      dif.trans.y = ty*cosf(odom.rot) - tx*sinf(odom.rot);
      float dist = sqrtf(tx*tx + ty*ty);

      float v_trans = 0.3f;
      float v_rot = 0.6f;

      v_trans = 0.5f * sqrtf(2.0f*dist/0.5f);
      if(v_trans > 0.3f) {
        v_trans = 0.3f;
      }
      if(v_trans < 0.05f) {
        v_trans = 0.05f;
      }

      v_rot = 1.0f*sqrtf(2.0f*fabs(dif.rot)/1.0f);
      if(v_rot > 0.6f) {
        v_rot = 0.6f;
      }
      if(v_rot < 0.1f) {
        v_rot = 0.1f;
      }



      float t_trans = dist/v_trans;
      float t_rot = fabs(dif.rot)/v_rot;

      if(t_trans > t_rot) {
        v_rot = v_rot*t_rot/t_trans;
      }
      else {
        v_trans = v_trans*t_trans/t_rot;
      }

      if(dist > 0.005f) {
        vel.trans.x = dif.trans.x/dist*v_trans;
        vel.trans.y = dif.trans.y/dist*v_trans;
      }
      else {
        vel.trans.x = 0.0f;
        vel.trans.y = 0.0f;
      }

      if(dif.rot > 0.05f) {
        vel.rot = v_rot;
      }
      else if(dif.rot < -0.05f) {
        vel.rot = -v_rot;
      }
      else {
        vel.rot = 0.0f;
      }

      if(fabs(dif.rot) <= 0.05f && dist <= 0.005f) {
        m_pos_queue.pop_front();
      }
    }
  }

  void enqueue_pos(const Twist& pos) {
    if(!m_pos_queue.is_full()) {
      m_pos_queue.push_back(pos);
    }
  }

  void clr() {
    m_pos_queue.clr();
  }

private:
  Queue<Twist, 200> m_pos_queue;
};

} // namespace mecbase
*/

#endif // MECFORM_POSTION_CONTR_H
