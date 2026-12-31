/*
  probe_daq_fw - firmware for the probe_daq board, rev D
  XIAO ESP32-C6 + MAX1032 14-bit ADC, two channels:
      CH0 = Statiron DSF601   (halved by R2/R3, then buffered)
      CH1 = AlphaLab USSVM2   (buffered)

  Arduino IDE: board "XIAO_ESP32C6", USB CDC On Boot = Enabled (its default).
  No libraries needed beyond the ESP32 core.

  Streams one line per frame over USB:
      D,seq,t_us,r0,avg0,min0,max0,avg1,min1,max1,n*XX
    t_us   middle of the averaging window, microseconds since boot
    r0     CH0 range code: 1 = +/-3.072 V (JP1 on BUF), 4 = +/-6.144 V (JP1 on RAW)
    avgN   mean ADC code over the frame (0-16383, 8192 = 0 V)
    minN   lowest and maxN highest single code in the frame, to catch clipping
    n      conversions averaged per channel
    XX     XOR checksum of everything before the '*', hex
  Lines starting with '#' are for humans.

  Commands (single characters):
      ?   identify and re-run the self-test
      b   Statiron through the buffer (JP1 on BUF) - default
      r   Statiron raw, buffer bypassed (JP1 on RAW)
  The AlphaLab uses the same range either way, so JP2 needs no command.
*/

#include <SPI.h>

// SPI pins as routed on rev D. These are NOT the XIAO's default SPI pins.
const int PIN_CS   = D7;
const int PIN_MOSI = D8;
const int PIN_SCK  = D9;
const int PIN_MISO = D10;

const uint32_t SCK_HZ   = 3000000;  // MAX1032 limit is 3.67 MHz in this clock mode
const uint32_t FRAME_US = 10000;    // 100 frames/s. 16667 averages over exactly one
                                    // 60 Hz mains cycle, if hum is a problem.
const uint32_t REST_US  = 1000;     // time per frame left for USB and the idle task

// MAX1032 single-ended range codes
const uint8_t RANGE_3V    = 0b001;  // -3.072 to +3.072 V
const uint8_t RANGE_6V    = 0b100;  // -6.144 to +6.144 V
const uint8_t RANGE_NEG   = 0b010;  // -6.144 to 0 V   (self-test)
const uint8_t RANGE_POS   = 0b011;  //  0 to +6.144 V  (self-test)

const uint8_t CH_STATIRON = 0;
const uint8_t CH_ALPHALAB = 1;
const uint8_t CH_GND      = 2;      // CH2-CH7 are tied to ground on the board

SPISettings adcSpi(SCK_HZ, MSBFIRST, SPI_MODE0);
uint8_t  statironRange = RANGE_3V;
uint32_t seq = 0;
bool     adcOk = false;

void adcCommand(uint8_t b) {
  digitalWrite(PIN_CS, LOW);
  SPI.transfer(b);
  digitalWrite(PIN_CS, HIGH);
}

void adcSetRange(uint8_t ch, uint8_t range) {
  adcCommand(0x80 | (ch << 4) | range);      // start, channel, single-ended, range
}

// One external-clock conversion: start byte, then three zero bytes.
// The last 16 clocks carry B13..B0 followed by two filler bits.
uint16_t adcRead(uint8_t ch) {
  uint8_t tx[4] = { (uint8_t)(0x80 | (ch << 4)), 0, 0, 0 };
  uint8_t rx[4] = { 0, 0, 0, 0 };
  digitalWrite(PIN_CS, LOW);
  SPI.transferBytes(tx, rx, 4);
  digitalWrite(PIN_CS, HIGH);
  return (uint16_t)(((uint16_t)rx[2] << 8) | rx[3]) >> 2;
}

void adcConfigure() {
  adcCommand(0b11001000);                    // reset to defaults
  delay(1);
  adcCommand(0b10001000);                    // external clock mode
  adcSetRange(CH_STATIRON, statironRange);
  adcSetRange(CH_ALPHALAB, RANGE_3V);
}

// A grounded input must read all ones on a "negative to 0" range and all
// zeros on a "0 to positive" range, and sit mid-scale on a +/- range. A dead
// chip, a swapped or open SPI line or shifted bits cannot pass all three.
void selfTest() {
  SPI.beginTransaction(adcSpi);
  adcConfigure();
  adcSetRange(CH_GND, RANGE_NEG);
  adcRead(CH_GND);                           // throw away the first after a change
  uint16_t hi = adcRead(CH_GND);
  adcSetRange(CH_GND, RANGE_POS);
  adcRead(CH_GND);
  uint16_t lo = adcRead(CH_GND);
  adcSetRange(CH_GND, RANGE_3V);
  adcRead(CH_GND);
  uint16_t mid = adcRead(CH_GND);
  SPI.endTransaction();

  adcOk = (hi >= 16383 - 64) && (lo <= 64) && (mid >= 8192 - 64) && (mid <= 8192 + 64);
  Serial.printf("# probe_daq fw1 selftest=%s high=%u (want ~16383) low=%u (want ~0) mid=%u (want ~8192)\n",
                adcOk ? "ok" : "FAIL", hi, lo, mid);
}

void handleCommands() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '?') {
      selfTest();
    } else if (c == 'b' || c == 'r') {
      statironRange = (c == 'r') ? RANGE_6V : RANGE_3V;
      SPI.beginTransaction(adcSpi);
      adcSetRange(CH_STATIRON, statironRange);
      SPI.endTransaction();
      Serial.printf("# statiron %s\n", c == 'r' ? "raw (JP1 on RAW)" : "buffered (JP1 on BUF)");
    }
  }
}

struct Stats {
  uint32_t sum = 0;
  uint16_t lo = 0xFFFF, hi = 0;
  void add(uint16_t v) { sum += v; if (v < lo) lo = v; if (v > hi) hi = v; }
};

void setup() {
  pinMode(PIN_CS, OUTPUT);
  digitalWrite(PIN_CS, HIGH);
  pinMode(LED_BUILTIN, OUTPUT);
  Serial.setTxBufferSize(2048);
  Serial.begin(115200);                      // USB, the number is ignored
  Serial.setTxTimeoutMs(0);                  // never stall sampling if nobody listens
  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, -1);
  delay(200);                                // supplies and the ADC reference settle
  selfTest();
}

void loop() {
  static int64_t next = esp_timer_get_time();
  handleCommands();

  int64_t t0 = esp_timer_get_time();
  int64_t end = next + FRAME_US - REST_US;
  if (end <= t0 || end - t0 > FRAME_US) {    // fell behind, or a self-test ran
    next = t0;
    end = next + FRAME_US - REST_US;
  }

  Stats s0, s1;
  uint32_t n = 0;
  SPI.beginTransaction(adcSpi);
  do {
    s0.add(adcRead(CH_STATIRON));
    s1.add(adcRead(CH_ALPHALAB));
    n++;
  } while (esp_timer_get_time() < end);
  SPI.endTransaction();
  int64_t tMid = (t0 + esp_timer_get_time()) / 2;

  char line[128];
  int len = snprintf(line, sizeof line, "D,%lu,%lld,%u,%.2f,%u,%u,%.2f,%u,%u,%lu",
                     (unsigned long)seq++, (long long)tMid, statironRange,
                     (double)s0.sum / n, s0.lo, s0.hi,
                     (double)s1.sum / n, s1.lo, s1.hi, (unsigned long)n);
  uint8_t x = 0;
  for (int i = 0; i < len; i++) x ^= (uint8_t)line[i];
  len += snprintf(line + len, sizeof line - len, "*%02X\n", x);
  if (Serial.availableForWrite() >= len) Serial.write((const uint8_t *)line, len);

  // Slow blink = good. Fast blink = the self-test failed. The LED is active low.
  digitalWrite(LED_BUILTIN, (seq / (adcOk ? 50 : 8)) % 2 ? HIGH : LOW);

  next += FRAME_US;
  int64_t wait = next - esp_timer_get_time();
  if (wait > 0) delay((wait + 999) / 1000);  // also lets the idle task run
  else delay(1);
}
