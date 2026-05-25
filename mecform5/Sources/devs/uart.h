#ifndef MECFORM_DEVS_UART_H
#define MECFORM_DEVS_UART_H

#include "common.h"

namespace mecbase {
namespace devs {
namespace uart {

const uint8_t k_ping               =  0;
const uint8_t k_stop               =  1;
const uint8_t k_start              =  2;
const uint8_t k_cmd_vel            =  3;
const uint8_t k_odom_fb            =  4;
const uint8_t k_init               =  5;
const uint8_t k_text               =  6;
const uint8_t k_config_digital_ios =  7;
const uint8_t k_set_digital_ios    =  8;
const uint8_t k_clr_digital_ios    =  9;
const uint8_t k_tog_digital_ios    = 10;
const uint8_t k_digital_ios_fb     = 11;
const uint8_t k_status_fb          = 12;

struct SetDigitalIOsPacketBody {
  uint32_t mask;
};

struct Packet {
  struct PacketHeader {
    uint32_t sequence : 24;
    uint32_t type     :  8;
  } header;

  union {
    struct ConfigDigitalIOsPacketBody{
      uint32_t mask;
    } config_digital_ios;

    struct SetDigitalIOsPacketBody{
      uint32_t mask;
    } set_digital_ios;

    struct ClrDigitalIOsPacketBody {
      uint32_t mask;
    } clr_digital_ios;

    struct TogDigitalIOsPacketBody {
      uint32_t mask;
    } tog_digital_ios;

    struct DigitalIOsFbPacketBody{
      uint32_t mask;
    } digital_ios_fb;

    struct CmdVelPacketBody {
      struct {
        float x;
        float y;
      } trans;
      float rot;
    } cmd_vel;

    struct OdomFbPacketBody {
      struct {
        struct {
          float x;
          float y;
        } trans;
        float rot;
      } pos;
      struct {
        struct {
          float x;
          float y;
        } trans;
        float rot;
      } vel;
    } odom_fb;

    struct TextPacketBody {
      char data[248];
    } text;

    struct InitPacketBody {
      float wheel_distance_x;
      float wheel_distance_y;
      float wheel_radius;
      float encoder_steps_per_rev;
      float motor_contr_p_coeff;
      float motor_contr_i_coeff;
      float motor_contr_d_coeff;
      float motor_contr_t_coeff;
      float motor_contr_max_i_value;
      float motor_contr_max_out_value;
      float motor_contr_slope;
    } init;

    struct StatusFbPacketBody {
      int status;
    } status_fb;
  } body;
};

void init(int baudrate);

bool tx_packet(const Packet& packet, int packet_size);

int rx_packet(Packet& packet, int max_packet_size);

void tx_packet_blocking(const Packet& packet, int packet_size);

} // namespace uart
} // namespace devs
} // namespace mecbase

#endif // MECFORM_DEVS_UART_H
