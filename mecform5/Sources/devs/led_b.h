#ifndef MECFORM_DEVS_LED_B_H
#define MECFORM_DEVS_LED_B_H

namespace mecbase {
namespace devs {
namespace led_b {

void init();

void on();
void off();
void tog();

bool is_on();

} // namespace led_b
} // namespace devs
} // namespace mecbase

#endif // MECFORM_DEVS_LED_B_H
