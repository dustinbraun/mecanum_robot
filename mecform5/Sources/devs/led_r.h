#ifndef MECFORM_DEVS_LED_R_H
#define MECFORM_DEVS_LED_R_H

namespace mecbase {
namespace devs {
namespace led_r {

void init();

void on();
void off();
void tog();

bool is_on();

} // namespace led_r
} // namespace devs
} // namespace mecbase

#endif // MECFORM_DEVS_LED_R_H
