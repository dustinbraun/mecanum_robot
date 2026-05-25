#include "common.h"
#include "devs/led_r.h"
#include "devs/led_b.h"
#include "devs/led_g.h"
#include "devs/motor_pwms.h"
#include "devs/uart.h"

#include "MK64F12.h"

#include <stdio.h>

namespace mecbase {
namespace assert_impl {
namespace {

bool g_is_enabled = false;

void on_assert(const char* file, int line, const char* function, const char* expression) {
  if(g_is_enabled) {
    // Rote LED zum signalisieren, dass eine Asserion ausgelöst wurde, einschalten.
    devs::led_r::on();
    devs::led_g::off();
    devs::led_b::off();
    // Motoren bremsen.
    devs::motor_pwms::brake();

    // Datei, Zeile, Funktion und Ausdruck, in dem die Assertion ausgelöst wurde, an den PC senden.
    devs::uart::Packet packet;
    packet.header.sequence = 0;
    packet.header.type = devs::uart::k_text;
    int packet_size = sprintf(packet.body.text.data, "Eine Assertion wurde ausgeloest:");
    devs::uart::tx_packet_blocking(packet, packet_size + 4);
    packet_size = sprintf(packet.body.text.data, "File: %s", file);
    devs::uart::tx_packet_blocking(packet, packet_size + 4);
    packet_size = sprintf(packet.body.text.data, "Line: %i", line);
    devs::uart::tx_packet_blocking(packet, packet_size + 4);
    packet_size = sprintf(packet.body.text.data, "Func: %s", function);
    devs::uart::tx_packet_blocking(packet, packet_size + 4);
    packet_size = sprintf(packet.body.text.data, "Expr: %s", expression);
    devs::uart::tx_packet_blocking(packet, packet_size + 4);

  }
}

} // namespace

// assert_impl darf erst nach der Initialisierung von led_r, led_g, led_b und motor_pwms aktiviert werden,
// sonst kann das Auslösen einer Assertion selbst zu undefinierten Verhalten führen.
void enable() {
  g_is_enabled = true;
  mem_fence();
}



} // namespace assert_impl
} // namespace mecbase


// Diese Funktion implementiert die Assertion. Siehe assert.h.
extern "C" void __assert_func(const char* file, int line, const char* function, const char* expression) {
  // Sofort alle Interrupts abschalten.
  __disable_irq();
  mecbase::assert_impl::on_assert(file, line, function, expression);
  // Programm anhalten.
  for(;;) {
    __NOP();
  }
}
