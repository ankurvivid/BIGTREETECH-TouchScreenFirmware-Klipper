#ifndef _PIN_MKS_TFT32L_V3_0_H_  // modify to actual filename !!!
#define _PIN_MKS_TFT32L_V3_0_H_  // modify to actual filename !!!

// Hardware version config
#ifndef HARDWARE_VERSION
  #define HARDWARE_VERSION "TFT32L_V3.0"
#endif

// Update folder for fonts and icons
#ifndef UPDATE_DIR
  #define UPDATE_DIR "TFT28"
#endif

#include "pin_MKS_TFT32_V1_3.h"

// Dual-tool filament runout inputs for MKS TFT32L V3.0.
// PB0 is reassigned from PS_ON_PIN (power supply auto-shutdown) to T0 runout.
// PB1 remains available as the independent T1 runout input.
// Klipper handles power-loss recovery; TFT PS_ON control is intentionally disabled.
#if !defined(ST7920_EMULATOR) || defined(SPI3_PIN_SMART_USAGE)
  #undef PS_ON_PIN

  #undef FIL_RUNOUT_PIN
  #define FIL_RUNOUT_PIN PB0       // T0 filament sensor

  #undef FIL_RUNOUT_PIN_1
  #define FIL_RUNOUT_PIN_1 PB1    // T1 filament sensor
#endif

#endif
