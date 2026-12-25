// IDH bracelet bring-up test: add one module at a time, watch Serial Monitor (115200)
#include <Wire.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>

#define TFT_RST  2          // D0 (GPIO2) to TFT RES (-1 if RES is jumpered to VCC)
#define TFT_MODE SPI_MODE3  // try SPI_MODE0 if the screen stays blank

Adafruit_ST7789 tft(&SPI, -1, 20, TFT_RST);  // no CS, DC = D7 (GPIO20)
bool lastBtn = false;
unsigned long lastScan = 0, lastDraw = 0;
uint8_t colourIdx = 0;

uint8_t readReg(uint8_t addr, uint8_t reg) {
  Wire.beginTransmission(addr); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return 0;
  if (Wire.requestFrom(addr, (uint8_t)1) != 1) return 0;
  return Wire.read();
}

void setup() {
  pinMode(10, OUTPUT); digitalWrite(10, LOW);       // buzzer off
  pinMode(5, INPUT_PULLUP);                         // D3 (GPIO5): button to GND
  pinMode(8, INPUT);                                // D8 (GPIO8): USB sense divider
  Serial.begin(115200);
  delay(1500);
  Wire.begin(6, 7); Wire.setClock(100000);          // D4 SDA (GPIO6), D5 SCL (GPIO7)
  SPI.begin(3, -1, 4, -1);                          // D1 SCK (GPIO3), D2 MOSI (GPIO4)
  tft.init(240, 240, TFT_MODE);
  tft.setSPISpeed(10000000);
  Serial.println("=== bring-up test ===");
}

void loop() {
  unsigned long now = millis();
  bool btn = digitalRead(5) == LOW;
  static bool lastUsb = true;
  bool usbIn = digitalRead(8) == HIGH;
  if (usbIn != lastUsb) { lastUsb = usbIn; Serial.println(usbIn ? "USB sense: HIGH (cable in)" : "USB sense: LOW (cable out, or divider not fitted)"); }
  if (btn != lastBtn) { lastBtn = btn; Serial.println(btn ? "BUTTON down (buzzer on)" : "BUTTON up"); }
  digitalWrite(10, btn ? HIGH : LOW);               // buzzer sounds only while the button is held

  if (now - lastScan >= 3000) {
    lastScan = now;
    Serial.print("t="); Serial.print(now / 1000); Serial.print("s  I2C:");
    uint8_t found = 0;
    for (uint8_t a = 1; a < 127; a++) {
      Wire.beginTransmission(a);
      if (Wire.endTransmission() == 0) {
        found++;
        Serial.print(" 0x"); Serial.print(a, HEX);
        if (a == 0x68 || a == 0x69) { Serial.print(" BMI160 id=0x"); Serial.print(readReg(a, 0x00), HEX); Serial.print(" (want D1)"); }
        else if (a == 0x57) { Serial.print(" MAX30102 id=0x"); Serial.print(readReg(a, 0xFF), HEX); Serial.print(" (want 15)"); }
      }
    }
    if (!found) Serial.print(" none");
    Serial.println();
  }

  if (now - lastDraw >= 1000) {
    lastDraw = now;
    const uint16_t c[] = { ST77XX_RED, ST77XX_GREEN, ST77XX_BLUE, ST77XX_WHITE };
    tft.fillScreen(c[colourIdx]); colourIdx = (colourIdx + 1) % 4;
    tft.setTextSize(3); tft.setTextColor(ST77XX_BLACK); tft.setCursor(20, 100);
    tft.print(btn ? "BUTTON DOWN" : "SCREEN OK");
  }
}
