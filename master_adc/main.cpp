// Master-arm pot reader for the 30-pin ESP32 (docs/context/hinh/09_mach_ESP32_30.png).
// Build: pio run -e master_adc -t upload
//
// For testing the pots only. Speaks the same protocol as the arm firmware (src/master_pots.cpp):
// "MIMIC 1" -> "A j1 j2 j3 j4 j5 sw vref" 50 times a second, in ADS1115 units (26400 = 3.3 V),
// so the same PC tools work. It never drives a pin: servo, stepper and pump pins stay inputs.
#include <Arduino.h>

constexpr uint8_t kPins[] = {36, 39, 34, 35, 32, 33};  // J1 J2 J3 J4 J5, suction switch (all ADC1)
constexpr int kNum = sizeof(kPins);
constexpr uint8_t PUMP_PIN = 4;             // HW-517: held low by the pull-down, so the pump stays off
constexpr uint32_t kReportMs = 20;          // 50 lines per second, each the average of that 20 ms
constexpr uint32_t kCountsPerMilliVolt = 8;  // 26400 / 3300

static bool on = false;
static uint32_t sum[kNum];
static uint32_t samples = 0;
static uint32_t lastReportMs = 0;
static char line[32];
static size_t lineLen = 0;

static void clearSums() {
  memset(sum, 0, sizeof(sum));
  samples = 0;
}

static void command(const char *cmd) {
  if (!strcasecmp(cmd, "MIMIC 1") || !strcasecmp(cmd, "MIMIC 0")) {
    on = cmd[6] == '1';
    clearSums();
    lastReportMs = millis();
    Serial.print(on ? "mimic on\r\n" : "mimic off\r\n");
  } else if (!strcasecmp(cmd, "I2C")) {
    Serial.print("I2C lines: không dùng (chiết áp nối thẳng vào ESP32)\r\n");
  } else if (cmd[0]) {
    Serial.print("master_adc: pot reader only. Commands: MIMIC 1, MIMIC 0\r\n");
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(PUMP_PIN, INPUT_PULLDOWN);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);  // ~0.14 to 3.1 V
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      line[lineLen] = 0;
      lineLen = 0;
      command(line);
    } else if (lineLen < sizeof(line) - 1) {
      line[lineLen++] = c;
    }
  }
  if (!on) {
    return;
  }
  for (int i = 0; i < kNum; i++) {
    sum[i] += analogReadMilliVolts(kPins[i]);
  }
  samples++;
  if (millis() - lastReportMs >= kReportMs) {
    lastReportMs += kReportMs;
    if (millis() - lastReportMs >= kReportMs) {
      lastReportMs = millis();  // fell behind: no burst to catch up
    }
    Serial.print("A");
    for (int i = 0; i < kNum; i++) {
      Serial.printf(" %lu", (unsigned long)(sum[i] * kCountsPerMilliVolt / samples));
    }
    Serial.print(" 0\r\n");  // vref: not wired on this board
    clearSums();
  }
}
