#ifndef MECFORM_TWIST_H
#define MECFORM_TWIST_H

#include "common.h"

namespace mecbase {

// Wird verwendet um Translationen entlang der x- und y-Achse sowie Rotationen um die z-Achse zu speichern.
struct Twist {
  struct {
    float x;
    float y;
  } trans;
  float rot;
};

} // mecbase

#endif // MECFORM_TWIST_H
