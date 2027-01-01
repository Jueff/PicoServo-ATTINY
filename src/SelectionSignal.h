#pragma once
// Signal on the status LED for the servo selection (MLLServoConfigurator 1.4.0)
//   green  2x : servo selection accepted
//   orange 2x : command rejected by the jump check, at most once per second

#include "ServoConfigurator.h"

#ifndef SERVO_JUMP_CHECK
#define SERVO_JUMP_CHECK 1      // 0: compatible with older servo configurators (behaviour like 1.3.1)
#endif

const uint32_t SEL_SIGNAL_PHASE = 120;       // [ms] on and off time
const uint32_t SEL_SIGNAL_DURATION = 4 * SEL_SIGNAL_PHASE;
const uint32_t SEL_REJECT_INTERVAL = 1000;   // [ms]

// replaces FastLED.show() in loop(), the content of led is restored afterwards
void showLedsWithSelectionSignal(CRGB& led, ServoConfigurator** pConfig, uint8_t count)
{
  static uint32_t lastSelections = 0;
  static uint32_t lastRejected = 0;
  static uint32_t lastRejectSignal = 0;
  static uint32_t signalStart = 0;
  static bool active = false;
  static CRGB color;

  uint32_t selections = 0;
  uint32_t rejected = 0;
  for (uint8_t i = 0; i < count; i++)
  {
    selections += pConfig[i]->getSelections();
    rejected += pConfig[i]->getRejectedCommands();
  }

  uint32_t now = millis();
  if (selections != lastSelections)
  {
    color = CRGB(0, 100, 0);
    signalStart = now;
    active = true;
  }
  else if (rejected != lastRejected && !active && now - lastRejectSignal >= SEL_REJECT_INTERVAL)
  {
    color = CRGB(100, 20, 0);
    signalStart = now;
    lastRejectSignal = now;
    active = true;
  }
  lastSelections = selections;
  lastRejected = rejected;

  if (active && now - signalStart >= SEL_SIGNAL_DURATION) active = false;

  CRGB saved = led;
  if (active) led = ((now - signalStart) / SEL_SIGNAL_PHASE) % 2 == 0 ? color : CRGB(0, 0, 0);
  FastLED.show();
  led = saved;
}
