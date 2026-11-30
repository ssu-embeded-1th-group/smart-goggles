#include <Arduino.h>
#include <Arduino_RouterBridge.h>

// Waveshare 1.51-inch transparent SSD1309, 4-wire SPI on Arduino UNO Q.
constexpr uint8_t OLED_CS = 10;
constexpr uint8_t OLED_DC = 7;
constexpr uint8_t OLED_RESET = 8;
constexpr uint8_t OLED_DIN = 11;
constexpr uint8_t OLED_CLK = 13;
constexpr uint8_t WIDTH = 128;
constexpr uint8_t HEIGHT = 64;
constexpr unsigned long DISPLAY_MS = 20000;
constexpr uint8_t SIGNAL_PINS[] = {OLED_CS, OLED_DC, OLED_DIN, OLED_CLK};

uint8_t pixels[HEIGHT / 8][WIDTH];

void writeByte(uint8_t value, bool data) {
  digitalWrite(OLED_DC, data ? HIGH : LOW);
  digitalWrite(OLED_CS, LOW);
  for (uint8_t mask = 0x80; mask != 0; mask >>= 1) {
    digitalWrite(OLED_CLK, LOW);
    digitalWrite(OLED_DIN, (value & mask) ? HIGH : LOW);
    delayMicroseconds(2);
    digitalWrite(OLED_CLK, HIGH);
    delayMicroseconds(2);
  }
  digitalWrite(OLED_CS, HIGH);
}

void pixel(uint8_t x, uint8_t y) {
  pixels[y / 8][x] |= 1u << (y % 8);
}

void drawTestPattern() {
  for (uint8_t x = 0; x < WIDTH; x++) {
    pixel(x, 0);
    pixel(x, HEIGHT - 1);
  }
  for (uint8_t y = 0; y < HEIGHT; y++) {
    pixel(0, y);
    pixel(WIDTH - 1, y);
  }

  // Each glyph stores five columns, with the top pixel in the low bit.
  constexpr uint8_t text[][5] = {
    {0x3e, 0x41, 0x41, 0x41, 0x3e},  // O
    {0x7f, 0x40, 0x40, 0x40, 0x40},  // L
    {0x7f, 0x49, 0x49, 0x49, 0x41},  // E
    {0x7f, 0x41, 0x41, 0x22, 0x1c},  // D
    {0x00, 0x00, 0x00, 0x00, 0x00},
    {0x3e, 0x41, 0x41, 0x41, 0x3e},  // O
    {0x7f, 0x08, 0x14, 0x22, 0x41},  // K
  };
  constexpr uint8_t scale = 3;
  constexpr uint8_t left = (WIDTH - (7 * 6 - 1) * scale) / 2;
  constexpr uint8_t top = (HEIGHT - 7 * scale) / 2;
  for (uint8_t letter = 0; letter < 7; letter++) {
    for (uint8_t col = 0; col < 5; col++) {
      for (uint8_t row = 0; row < 7; row++) {
        if (!(text[letter][col] & (1u << row))) continue;
        for (uint8_t dy = 0; dy < scale; dy++) {
          for (uint8_t dx = 0; dx < scale; dx++) {
            pixel(left + (letter * 6 + col) * scale + dx, top + row * scale + dy);
          }
        }
      }
    }
  }
}

bool probeSignal(int selectedPin) {
  if (selectedPin != OLED_CS && selectedPin != OLED_DC &&
      selectedPin != OLED_DIN && selectedPin != OLED_CLK) return false;

  digitalWrite(OLED_RESET, LOW);  // Keep the panel in reset during voltage measurements.
  for (uint8_t pin : SIGNAL_PINS) {
    digitalWrite(pin, pin == selectedPin ? HIGH : LOW);
  }
  return true;
}

void setup() {
  pinMode(OLED_RESET, OUTPUT);
  for (uint8_t pin : SIGNAL_PINS) pinMode(pin, OUTPUT);
  digitalWrite(OLED_CS, HIGH);
  digitalWrite(OLED_CLK, HIGH);  // SPI mode 3 idles high and samples on the rising edge.
  digitalWrite(OLED_RESET, HIGH);
  delay(100);
  digitalWrite(OLED_RESET, LOW);
  delay(100);
  digitalWrite(OLED_RESET, HIGH);
  delay(100);

  // Waveshare panel timing and voltage settings, with page addressing for this pattern.
  const uint8_t config[] = {
    0xae, 0x20, 0x02, 0xa6, 0xa4, 0xa8, 0x3f, 0xd3, 0x00, 0x40,
    0xd5, 0x80, 0xd9, 0x22, 0xda, 0x12, 0xdb, 0x40, 0xa1, 0xc8, 0x81, 0x7f,
  };
  for (uint8_t command : config) writeByte(command, false);
  drawTestPattern();
  for (uint8_t page = 0; page < HEIGHT / 8; page++) {
    writeByte(0xb0 | page, false);
    writeByte(0x00, false);
    writeByte(0x10, false);
    for (uint8_t value : pixels[page]) writeByte(value, true);
  }
  delay(200);
  writeByte(0xaf, false);
  delay(DISPLAY_MS);
  writeByte(0xae, false);

  Bridge.begin();
  Bridge.provide_safe("oled_probe_signal", probeSignal);
}

void loop() {
  delay(10);
}
