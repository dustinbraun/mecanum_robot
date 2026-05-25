#ifndef MECFORM_DEVS_LED_G_H
#define MECFORM_DEVS_LED_G_H

namespace mecbase {
namespace devs {
namespace led_g {

void init();

void on();
void off();
void tog();

bool is_on();

} // namespace led_g
} // namespace devs
} // namespace mecbase

#endif // MECFORM_DEVS_LED_G_H
