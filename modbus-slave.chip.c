#include "wokwi-api.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define SLAVE_ADDR 0x01

typedef struct {
  uart_dev_t uart;
  pin_t coil_led;
  uint32_t temp_attr;
  uint32_t press_attr;
  uint8_t rx_buf[32];
  uint8_t rx_len;
  uint64_t last_rx_time;
  bool coil_state;
} chip_state_t;

static uint16_t modbus_crc16(const uint8_t *buf, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= buf[i];
    for (int bit = 0; bit < 8; bit++) {
      if (crc & 0x0001) crc = (crc >> 1) ^ 0xA001;
      else crc >>= 1;
    }
  }
  return crc;
}

static void process_frame(chip_state_t *chip) {
  if (chip->rx_len < 8) return;

  uint16_t rx_crc = chip->rx_buf[chip->rx_len - 2] | (chip->rx_buf[chip->rx_len - 1] << 8);
  uint16_t calc_crc = modbus_crc16(chip->rx_buf, chip->rx_len - 2);
  if (rx_crc != calc_crc) return; // Drop corrupted frame
  if (chip->rx_buf[0] != SLAVE_ADDR) return; // Ignore other slaves

  uint8_t func = chip->rx_buf[1];
  uint16_t reg_addr = (chip->rx_buf[2] << 8) | chip->rx_buf[3];
  uint16_t reg_val  = (chip->rx_buf[4] << 8) | chip->rx_buf[5];
  uint8_t tx_buf[16];
  size_t tx_len = 0;

  if (func == 0x04 && reg_addr == 0x0000 && reg_val == 0x0002) {
    // FC 0x04: Read 2 Input Registers (Temp & Pressure)
    uint16_t temp = (uint16_t)attr_read(chip->temp_attr);
    uint16_t press = (uint16_t)attr_read(chip->press_attr);

    tx_buf[0] = SLAVE_ADDR;
    tx_buf[1] = 0x04;
    tx_buf[2] = 0x04; // Byte count
    tx_buf[3] = (temp >> 8) & 0xFF;
    tx_buf[4] = temp & 0xFF;
    tx_buf[5] = (press >> 8) & 0xFF;
    tx_buf[6] = press & 0xFF;
    tx_len = 7;
  } else if (func == 0x05 && reg_addr == 0x0000) {
    // FC 0x05: Write Single Coil (0xFF00 = ON, 0x0000 = OFF)
    chip->coil_state = (reg_val == 0xFF00);
    pin_write(chip->coil_led, chip->coil_state ? HIGH : LOW);
    memcpy(tx_buf, chip->rx_buf, 6); // Echo request per Modbus spec
    tx_len = 6;
  } else {
    // Exception Response: Illegal Data Address (0x02)
    tx_buf[0] = SLAVE_ADDR;
    tx_buf[1] = func | 0x80;
    tx_buf[2] = 0x02;
    tx_len = 3;
  }

  uint16_t crc = modbus_crc16(tx_buf, tx_len);
  tx_buf[tx_len++] = crc & 0xFF;        // CRC Low Byte first
  tx_buf[tx_len++] = (crc >> 8) & 0xFF; // CRC High Byte
  uart_write(chip->uart, tx_buf, tx_len);
}

static void on_uart_rx(void *user_data, uint8_t byte) {
  chip_state_t *chip = (chip_state_t *)user_data;
  uint64_t now = get_sim_nanos();
  // Reset buffer if inter-character silence > 5ms (t3.5 frame boundary at 9600 baud)
  if (now - chip->last_rx_time > 5000000ULL) {
    chip->rx_len = 0;
  }
  chip->last_rx_time = now;

  if (chip->rx_len < sizeof(chip->rx_buf)) {
    chip->rx_buf[chip->rx_len++] = byte;
  }
  if (chip->rx_len == 8) {
    process_frame(chip);
    chip->rx_len = 0;
  }
}

void chip_init(void) {
  chip_state_t *chip = malloc(sizeof(chip_state_t));
  memset(chip, 0, sizeof(chip_state_t));

  chip->coil_led = pin_init("COIL_LED", OUTPUT);
  chip->temp_attr = attr_init("temp", 325);     // Default 32.5 C
  chip->press_attr = attr_init("pressure", 101); // Default 101 kPa

  const uart_config_t uart_cfg = {
    .tx = pin_init("TX", INPUT_PULLUP),
    .rx = pin_init("RX", INPUT),
    .baud_rate = 9600,
    .rx_data = on_uart_rx,
    .user_data = chip,
  };
  chip->uart = uart_init(&uart_cfg);
  printf("Modbus RTU Slave (ID 0x01) Initialized!\n");
}
