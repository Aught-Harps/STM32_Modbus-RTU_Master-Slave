#include <Arduino.h>

// HardwareSerial(RX, TX) -> USART1 on STM32 Nucleo-C031C6: PB7 (RX), PB6 (TX)
// Leaves USART2 (PA2/PA3) completely free for the Wokwi Serial Monitor!
HardwareSerial ModbusSerial(PB7, PB6);

#define RS485_DE_RE_PIN PA8
#define SLAVE_ID        0x01
#define TEMP_ALARM_RAW  450  // 45.0 C

enum ModbusState {
  MB_IDLE,
  MB_RX_WAIT,
  MB_PARSE
};

ModbusState mbState = MB_IDLE;
uint8_t txFrame[8];
uint8_t rxFrame[32];
uint8_t rxIdx = 0;
uint32_t stateTimer = 0;
uint32_t pollTimer = 0;
bool pollSensorsNext = true;
bool desiredCoilState = false;

// Standard Modbus CRC-16 (Polynomial 0xA001, Init 0xFFFF)
uint16_t calcModbusCRC(const uint8_t *buf, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= buf[i];
    for (uint8_t bit = 0; bit < 8; bit++) {
      if (crc & 0x0001) crc = (crc >> 1) ^ 0xA001;
      else crc >>= 1;
    }
  }
  return crc;
}

void printHexFrame(const char *label, const uint8_t *buf, size_t len) {
  Serial.print(label);
  for (size_t i = 0; i < len; i++) {
    if (buf[i] < 0x10) Serial.print("0");
    Serial.print(buf[i], HEX);
    Serial.print(" ");
  }
  Serial.println();
}

void sendModbusRequest(uint8_t slaveAddr, uint8_t funcCode, uint16_t regAddr, uint16_t valueOrCount) {
  txFrame[0] = slaveAddr;
  txFrame[1] = funcCode;
  txFrame[2] = (regAddr >> 8) & 0xFF;
  txFrame[3] = regAddr & 0xFF;
  txFrame[4] = (valueOrCount >> 8) & 0xFF;
  txFrame[5] = valueOrCount & 0xFF;

  uint16_t crc = calcModbusCRC(txFrame, 6);
  txFrame[6] = crc & 0xFF;        // Little-endian CRC Low
  txFrame[7] = (crc >> 8) & 0xFF; // Little-endian CRC High

  // Flush stale RX bytes
  while (ModbusSerial.available()) ModbusSerial.read();
  rxIdx = 0;

  // Assert DE/RE HIGH for RS-485 Transmit Mode
  digitalWrite(RS485_DE_RE_PIN, HIGH);
  delayMicroseconds(100);
  ModbusSerial.write(txFrame, 8);
  ModbusSerial.flush();
  delayMicroseconds(100);
  // Release DE/RE LOW for RS-485 Receive Mode
  digitalWrite(RS485_DE_RE_PIN, LOW);

  printHexFrame("[TX] ", txFrame, 8);
  stateTimer = millis();
  mbState = MB_RX_WAIT;
}

void setup() {
  Serial.begin(115200);
  ModbusSerial.begin(9600);

  pinMode(RS485_DE_RE_PIN, OUTPUT);
  digitalWrite(RS485_DE_RE_PIN, LOW);

  Serial.println("=== STM32 Nucleo Modbus RTU Master Initialized ===");
}

void loop() {
  switch (mbState) {
    case MB_IDLE:
      if (millis() - pollTimer >= 1500) {
        pollTimer = millis();
        if (pollSensorsNext) {
          // FC 0x04: Read 2 Input Registers starting at 0x0000
          sendModbusRequest(SLAVE_ID, 0x04, 0x0000, 0x0002);
        } else {
          // FC 0x05: Write Single Coil 0x0000 based on temperature threshold
          sendModbusRequest(SLAVE_ID, 0x05, 0x0000, desiredCoilState ? 0xFF00 : 0x0000);
        }
        pollSensorsNext = !pollSensorsNext;
      }
      break;

    case MB_RX_WAIT:
      while (ModbusSerial.available() && rxIdx < sizeof(rxFrame)) {
        rxFrame[rxIdx++] = ModbusSerial.read();
        stateTimer = millis();
      }
      if (rxIdx > 0 && (millis() - stateTimer >= 10)) {
        mbState = MB_PARSE;
      } else if (rxIdx == 0 && (millis() - stateTimer >= 250)) {
        Serial.println("[ERR] Slave Response Timeout!");
        mbState = MB_IDLE;
      }
      break;

    case MB_PARSE:
      printHexFrame("[RX] ", rxFrame, rxIdx);
      if (rxIdx >= 5) {
        uint16_t rxCrc = rxFrame[rxIdx - 2] | (rxFrame[rxIdx - 1] << 8);
        uint16_t calcCrc = calcModbusCRC(rxFrame, rxIdx - 2);

        if (rxCrc != calcCrc) {
          Serial.println("[ERR] CRC-16 Checksum Mismatch!");
        } else if (rxFrame[1] == 0x04 && rxIdx == 9) {
          uint16_t rawTemp  = (rxFrame[3] << 8) | rxFrame[4];
          uint16_t rawPress = (rxFrame[5] << 8) | rxFrame[6];
          Serial.print("[DATA] Temp: ");
          Serial.print(rawTemp / 10.0, 1);
          Serial.print(" C | Pressure: ");
          Serial.print(rawPress);
          Serial.println(" kPa");

          desiredCoilState = (rawTemp >= TEMP_ALARM_RAW);
        } else if (rxFrame[1] == 0x05 && rxIdx == 8) {
          Serial.print("[COIL] Cooling Fan Actuator: ");
          Serial.println(desiredCoilState ? "ON (ALARM)" : "OFF (NORMAL)");
        }
      }
      mbState = MB_IDLE;
      break;
  }
}
