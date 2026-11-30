// SH1106 128x64, same page addressing / column offset as Adafruit_SH1106G. Each call sends 32 bytes
// of the frame buffer only (never a whole blocking refresh): the display goes out between radio
// packets and never delays one (needs nextSendMs / txBusy from TX.ino).
void queueDisplay() {
  if (oledReady) { oledPage = 0; oledColumn = 0; oledPending = true; }
}
void serviceDisplay() {
  if (!oledReady || !oledPending || (int32_t)(nextSendMs - millis()) < 6) return;
  if (txBusy) return;
  uint8_t* buffer = display.getBuffer();
  if (!buffer) { oledReady = false; return; }
  Wire.beginTransmission(OLED_ADDR);
  Wire.write((uint8_t)0);
  Wire.write((uint8_t)(0xB0 + oledPage));
  Wire.write((uint8_t)(0x10 + ((oledColumn + 2) >> 4)));
  Wire.write((uint8_t)((oledColumn + 2) & 15));
  if (Wire.endTransmission() != 0) { oledPending = false; return; }
  Wire.beginTransmission(OLED_ADDR);
  Wire.write((uint8_t)0x40);
  Wire.write(buffer + oledPage * 128 + oledColumn, 32);
  if (Wire.endTransmission() != 0) { oledPending = false; return; }
  oledColumn += 32;
  if (oledColumn >= 128) { oledColumn = 0; ++oledPage; }
  if (oledPage >= 8) oledPending = false;
}
