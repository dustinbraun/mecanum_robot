#include "uart.h"
#include "utx/lock_free_queue.h"
#include "utx/ccp.h"

#include "../common.h"

#include "led_r.h"
#include "led_g.h"
#include "led_b.h"

#include "FreeRTOS/FreeRTOS.h"
#include "FreeRTOS/task.h"
#include "FreeRTOS/semphr.h"



namespace mecbase {
namespace devs {
namespace uart {
namespace {

// Der verwendete UART.
// Wird beim Empfang über ein UART aktalisiert.
UART_Type* g_tx_uart_base = UART0;

// Die Sende- und Empfangs-Queues.
utx::LockFreeQueue<uint8_t, 4096> g_rx_queue;
utx::LockFreeQueue<uint8_t, 4096> g_tx_queue;

SemaphoreHandle_t g_rx_semaphore = NULL;
SemaphoreHandle_t g_tx_semaphore = NULL;

// Wird beim Empfangen eines Bytes aufgerufen.
void on_rx_irq(UART_Type* uart_base) {
  signed portBASE_TYPE xHigherPriorityTaskWoken = pdFALSE;
  if(!g_rx_queue.is_full()) {
    uint8_t byte = uart_base->D;
    g_rx_queue.push_back(byte);
    if(byte == 0) {
      // Das Ende eines Pakets wurde empfangen (0-Byte).
      // Signalisiere dem aktuell Wartenden Task, dass ein Paket empfangen wurde.
      xSemaphoreGiveFromISR(g_rx_semaphore, &xHigherPriorityTaskWoken);
    }
  }
  // Den Scheduler starten.
  // Dadurch kann der auf ein Paket wartende Task sofort nach dem Verlassen des Interrupts fortgesetzt werden, sofern dieser die aktuell höchste Priorität hat.
  portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

// Die Funktion wird aufgerufen, wenn der aktuelle UART bereit zum senden ist.
void on_tx_irq(UART_Type* uart_base) {
  // Wenn keine Bytes in der Sende-Queue vorliegen, wird der Sende-Interrupt abgeschaltet.
  if(g_tx_queue.is_empty()) {
    // Sende-Interrupt abschalten.
    uart_base->C2 = UART_C2_TE_MASK|UART_C2_RE_MASK|UART_C2_RIE_MASK;
  }
  else {
    // Das zu sendende Byte aus der Queue auslesen und senden.
    uart_base->D = g_tx_queue.get_front();
    g_tx_queue.pop_front();
    // Wenn die Sende-Queue nun leer ist, wird der Sende-Interrupt abgeschaltet.
    if(g_tx_queue.is_empty()) {
      // Sende-Interrupt abschalten.
      uart_base->C2 = UART_C2_TE_MASK|UART_C2_RE_MASK|UART_C2_RIE_MASK;
    }
  }

  // Bemerkung:
  // Der Sende-Interrupt wird immer dann wieder eingeschaltet, wenn Bytes in die Sende-Queue eingetrage werden.
}

// Die Funktion wird bei einem Sende- bzw. Empfangs-Interrupt des UART0 aufgerufen.
void on_uart0_rx_tx_irq() {
  // RX-Interrupt?
  if(UART0->S1&UART_S1_RDRF_MASK) {
    // Es wurde ein Byte über UART0 empfangen, d.h. es soll zukünftig auch über UART0 gesendet werden.
    g_tx_uart_base = UART0;
    on_rx_irq(UART0);
  }
  // TX-Interrupt?
  else if((UART0->S1&UART_S1_TDRE_MASK) && (UART0->C2&UART_C2_TIE_MASK)) {
    on_tx_irq(UART0);
  }
}

// Die Funktion wird bei einem Sende- bzw. Empfangs-Interrupt des UART4 aufgerufen.
void on_uart4_rx_tx_irq() {
  // RX-Interrupt?
  if(UART4->S1&UART_S1_RDRF_MASK) {
    // Es wurde ein Byte über UART4 empfangen, d.h. es soll zukünftig auch über UART4 gesendet werden.
    g_tx_uart_base = UART4;
    on_rx_irq(UART4);
  }
  // TX-Interrupt?
  else if((UART4->S1&UART_S1_TDRE_MASK) && (UART4->C2&UART_C2_TIE_MASK)) {
    on_tx_irq(UART4);
  }
}

} // namespace

// Initialisiert UART0 mit der durch den Parameter baudrate angegebenen Baudrate.
void init_uart0(int baudrate) {
  // Taktung auf UART0 einschalten.
  SIM->SCGC4 |= SIM_SCGC4_UART0_MASK;
  // Den Wert für die BD-Register berechnen. Mit den Registern wird die Baudrate eingestellt.
  uint16_t bd = SystemCoreClock/(16*baudrate);
  UART0->BDH = UART_BDH_SBR(reinterpret_cast<uint8_t*>(&bd)[1]);
  UART0->BDL = UART_BDL_SBR(reinterpret_cast<uint8_t*>(&bd)[0]);
  UART0->C2 = UART_C2_TE_MASK|UART_C2_RE_MASK|UART_C2_RIE_MASK;
  SIM->SCGC5 |= SIM_SCGC5_PORTB_MASK;
  PORTB->PCR[16] = PORT_PCR_MUX(3); // RX
  PORTB->PCR[17] = PORT_PCR_MUX(3); // TX
  // Interrupt einschalten und Priotität setzen.
  NVIC_SetPriority(UART0_RX_TX_IRQn, 5);
  mem_fence();
  NVIC_EnableIRQ(UART0_RX_TX_IRQn);
}

// Initialisiert UART4 mit der durch den Parameter baudrate angegebenen Baudrate.
void init_uart4(int baudrate) {
  SIM->SCGC1 |= SIM_SCGC1_UART4_MASK;
  UART4->PFIFO = UART_PFIFO_TXFE(1)|UART_PFIFO_RXFE(1);
  uint16_t bd = SystemCoreClock/2/(16*baudrate);
  UART4->BDH = UART_BDH_SBR(reinterpret_cast<uint8_t*>(&bd)[1]);
  UART4->BDL = UART_BDL_SBR(reinterpret_cast<uint8_t*>(&bd)[0]);
  UART4->C2 = UART_C2_TE_MASK|UART_C2_RE_MASK|UART_C2_RIE_MASK;
  SIM->SCGC5 |= SIM_SCGC5_PORTC_MASK;
  PORTC->PCR[14] = PORT_PCR_MUX(3); // RX
  PORTC->PCR[15] = PORT_PCR_MUX(3); // TX
  NVIC_SetPriority(UART4_RX_TX_IRQn, 5);
  mem_fence();
  NVIC_EnableIRQ(UART4_RX_TX_IRQn);
}

// Initialisiert UART0 und UART4 mit der durch den Parameter baudrate angegebenen Baudrate.
void init(int baudrate) {
  g_rx_semaphore = xSemaphoreCreateCounting(50, 0);
  g_tx_semaphore = xSemaphoreCreateMutex();
  assert(g_rx_semaphore != NULL);
  assert(g_tx_semaphore != NULL);

  init_uart0(baudrate);
  init_uart4(baudrate);
}

// Mit der Funktion wird ein zu sendendes Paket kodiert und die kodierten Bytes in die Sende-Queue eingereiht.
// Im Fehlerfall wird der Wert false zurückgegeben.
bool tx_packet(const Packet& packet, int packet_size) {
  // Puffert die kodierten Bytes.
  uint8_t encoded_packet[257];
  int encoded_packet_size = utx::ccp_encode((uint8_t*)&packet, packet_size, encoded_packet);
  // Ist bei der Kodierung kein Fehler aufgetreten?
  if(encoded_packet_size > 0) {
    // Falls ein anderer Task gerade ein Paket in die Sende-Queue einreiht, soll gewartet werden, bis dieser fertig ist.
    if(xSemaphoreTake(g_tx_semaphore, 100000)) {
      // Ist genug Platz in der Sende-Queue?
      if(g_tx_queue.get_reserve() >= encoded_packet_size) {
        g_tx_queue.push_back(encoded_packet, encoded_packet_size);
        mem_fence();
        // Sende-Interrupt einschalten.
        g_tx_uart_base->C2 = UART_C2_TE_MASK|UART_C2_RE_MASK|UART_C2_RIE_MASK|UART_C2_TIE_MASK;
        // Mutex wieder freigeben.
        xSemaphoreGive(g_tx_semaphore);
        return true;
      }
      else {
        // Mutex wieder freigeben.
        xSemaphoreGive(g_tx_semaphore);
      }
    }
  }
  return false;
}

// Die Funktion blockiert den aufrufenden Task solange, bis ein komplettes Paket empfangen wurde.
// Wenn ein komplettes Paket empfangen wurde, wird der Task wieder forgesetzt. Die Dekodierung des Pakets
// findet in durch den aufrufenden Task statt. So wird die Interrupt-Routine so weit wie möglich entlastet.
// Der Parameter max_packet_size hat derzeit keine verwendung.
// Die Funktion gibt die Größe des dekodierten Pakets zurück. Im Fehlerfall wird der Wert -1 zurückgegeben.
int rx_packet(Packet& packet, int max_packet_size) {
  // Warten, bis ein Paket empfangen wurde.
  if(xSemaphoreTake(g_rx_semaphore, 10000)) {
    // Puffert die kodierten Bytes.
    uint8_t buffer[255];
    for(int buffer_size = 0;; buffer_size++) {
      // Byte aus der Queue auslesen.
      uint8_t dequeued_byte = g_rx_queue.get_front();
      g_rx_queue.pop_front();
      // Paketende?
      if(dequeued_byte == 0) {
        // Paket ist unterhalb der Maximalgröße?
        if(buffer_size <= 255) {
          // Es ist kein leeres Paket (nur 0-Byte)?
          if(buffer_size != 0) {
            // Paket dekodieren und die Größe des dekodierten Pakets zurückgeben.
            int packet_size = utx::ccp_decode(buffer, buffer_size, reinterpret_cast<uint8_t*>(&packet));
            return packet_size;
          }
        }
        else {
          return -1;
        }
      }
      else {
        // Bytes aus der Warteschlange auf den Zwischenpuffer übertragen, sofern der Zwischenpuffer nicht voll ist.
        if(buffer_size < 255) {
          buffer[buffer_size] = dequeued_byte;
        }
      }
    }
  }
  // Fehler ...
  return -1;
}

// Die Funktion sendet ein Paket blockierend, d.h. es wird nicht die Sende-Warteschlange verwendet, sonder die Bytes direkt gesendet.
// Diese Funktion sollte nicht verwendet werden, sie wurde nur implementiert, damit der Assertion-Implementierung auch bei abgeschalteten Interrupts in der Lage ist Daten zu senden.
void tx_packet_blocking(const Packet& packet, int packet_size) {
  uint8_t encoded_packet[257];
  int encoded_packet_size = utx::ccp_encode((uint8_t*)&packet, packet_size, encoded_packet);
  if(encoded_packet_size > 0) {
    for(int i = 0; i < encoded_packet_size; i++) {
      while(!(g_tx_uart_base->S1&UART_S1_TDRE_MASK)) {
      }
      g_tx_uart_base->D = encoded_packet[i];
    }
  }
}

} // namespase uart
} // namespace devs
} // namespace mecbase

// Interrupt-Routinge von UART0
extern "C" void UART0_RX_TX_IRQHandler() {
  mecbase::devs::uart::on_uart0_rx_tx_irq();
}

// Interrupt-Routine von UART4
extern "C" void UART4_RX_TX_IRQHandler() {
  mecbase::devs::uart::on_uart4_rx_tx_irq();
}

