/*
 * rotary_encoder_tree — on-device control for the TREE-32 board
 *
 * Encoder turn     shift hue of primary and secondary color
 * Encoder click    preset 1      double: random effect    long: on/off
 * Right click      preset +1     double: speed up         long: preset 3
 * Left  click      preset -1     double: slow down        long: preset 2
 *
 * Enabled per build env with  custom_usermods = rotary_encoder_tree
 */

#include "wled.h"
#include <PinButton.h>

// TREE-32 wiring
static constexpr uint8_t PIN_ENC_A   = 26; // encoder CLK
static constexpr uint8_t PIN_ENC_B   = 18; // encoder DT
static constexpr uint8_t PIN_ENC_BTN = 19; // encoder switch
static constexpr uint8_t PIN_BTN_L   = 5;  // left button
static constexpr uint8_t PIN_BTN_R   = 23; // right button

class RotaryEncoderTree : public Usermod
{
private:
  PinButton *encBtn = nullptr, *btnL = nullptr, *btnR = nullptr;
  bool lastA = HIGH;

  // shift the hue of an RGB triple by delta (8-bit hue steps)
  static void shiftHue(byte *col, int delta)
  {
    CHSV32 hsv;
    rgb2hsv(CRGBW(col[0], col[1], col[2]), hsv);
    hsv.h += delta * 256; // CHSV32 hue is 16-bit
    CRGBW rgb;
    hsv2rgb_spectrum(hsv, rgb);
    col[0] = rgb.r;
    col[1] = rgb.g;
    col[2] = rgb.b;
  }

public:
  void setup() override
  {
    pinMode(PIN_ENC_A, INPUT_PULLUP);
    pinMode(PIN_ENC_B, INPUT_PULLUP);
    encBtn = new PinButton(PIN_ENC_BTN);
    btnL   = new PinButton(PIN_BTN_L);
    btnR   = new PinButton(PIN_BTN_R);
    lastA  = digitalRead(PIN_ENC_A);
  }

  void loop() override
  {
    // encoder: rising edge on A, direction from B
    bool a = digitalRead(PIN_ENC_A);
    if (a && !lastA)
    {
      int dir = digitalRead(PIN_ENC_B) == LOW ? 10 : -10;
      shiftHue(colPri, dir);
      shiftHue(colSec, dir);
      colorUpdated(CALL_MODE_BUTTON);
    }
    lastA = a;

    encBtn->update();
    btnL->update();
    btnR->update();

    if (encBtn->isSingleClick()) {
      applyPreset(1, CALL_MODE_DIRECT_CHANGE);
      colorUpdated(CALL_MODE_FX_CHANGED);
    }
    if (encBtn->isDoubleClick()) {
      effectCurrent = random(MODE_COUNT);
      colorUpdated(CALL_MODE_FX_CHANGED);
    }
    if (encBtn->isLongClick()) {
      toggleOnOff();
      colorUpdated(CALL_MODE_BUTTON);
    }

    if (btnR->isDoubleClick()) {
      effectSpeed = min((int)effectSpeed + 10, 255);
      colorUpdated(CALL_MODE_FX_CHANGED);
    }
    if (btnL->isDoubleClick()) {
      effectSpeed = max((int)effectSpeed - 10, 0);
      colorUpdated(CALL_MODE_FX_CHANGED);
    }

    // preset cycling 1-10, wrapping; unset target falls back to the far end
    if (btnR->isSingleClick()) {
      byte target = currentPreset >= 10 ? 1 : currentPreset + 1;
      if (!applyPreset(target, CALL_MODE_DIRECT_CHANGE)) applyPreset(10, CALL_MODE_DIRECT_CHANGE);
      colorUpdated(CALL_MODE_FX_CHANGED);
    }
    if (btnL->isSingleClick()) {
      byte target = currentPreset <= 1 ? 10 : currentPreset - 1;
      if (!applyPreset(target, CALL_MODE_DIRECT_CHANGE)) applyPreset(1, CALL_MODE_DIRECT_CHANGE);
      colorUpdated(CALL_MODE_FX_CHANGED);
    }

    if (btnL->isLongClick()) {
      applyPreset(2, CALL_MODE_DIRECT_CHANGE);
      colorUpdated(CALL_MODE_FX_CHANGED);
    }
    if (btnR->isLongClick()) {
      applyPreset(3, CALL_MODE_DIRECT_CHANGE);
      colorUpdated(CALL_MODE_FX_CHANGED);
    }
  }
};

static RotaryEncoderTree rotaryEncoderTree;
REGISTER_USERMOD(rotaryEncoderTree);
