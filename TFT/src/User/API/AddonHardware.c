#include "AddonHardware.h"
#include "includes.h"
#include "GPIO_Init.h"

//
// power supply
//

#ifdef PS_ON_PIN

void PS_ON_Init(void)
{
  GPIO_InitSet(PS_ON_PIN, MGPIO_MODE_OUT_PP, 0);
  GPIO_SetLevel(PS_ON_PIN, infoSettings.ps_active_high);
}

void PS_ON_On(void)
{
  GPIO_SetLevel(PS_ON_PIN, infoSettings.ps_active_high);
}

void PS_ON_Off(void)
{
  GPIO_SetLevel(PS_ON_PIN, !infoSettings.ps_active_high);
}

#endif  // PS_ON_PIN

//
// filament runout detection
//

#ifdef FIL_RUNOUT_PIN

#define FIL_POS_E_REFRESH_TIME  2000
#define FIL_ALARM_REMINDER_TIME 10000
#define FIL_STATUS_REFRESH_TIME 1000

enum
{
  FILAMENT_SENSOR_NORMAL,
  FILAMENT_SENSOR_SMART,
};

static bool posE_sendingWaiting = false;
static bool sfs_alive = false;  // use an encoder disc to toggles the runout. Suitable for BigTreeTech Smart Filament Sensor

void FIL_Runout_Init(void)
{
  GPIO_MODE pull =
    #if defined(MKS_TFT)
      MGPIO_MODE_IPN;  // MKS TFTs already have an external pull-up resistor on PB0 and PB1 pins
    #else
      (GET_BIT(infoSettings.runout, RUNOUT_INVERTED) ^ GET_BIT(infoSettings.runout, RUNOUT_NO_NC)) ? MGPIO_MODE_IPD : MGPIO_MODE_IPU;
    #endif

  GPIO_InitSet(FIL_RUNOUT_PIN, pull, 0);

  #ifdef FIL_RUNOUT_PIN_1
    GPIO_InitSet(FIL_RUNOUT_PIN_1, pull, 0);
  #endif
  #ifdef FIL_RUNOUT_PIN_2
    GPIO_InitSet(FIL_RUNOUT_PIN_2, pull, 0);
  #endif
  #ifdef FIL_RUNOUT_PIN_3
    GPIO_InitSet(FIL_RUNOUT_PIN_3, pull, 0);
  #endif
  #ifdef FIL_RUNOUT_PIN_4
    GPIO_InitSet(FIL_RUNOUT_PIN_4, pull, 0);
  #endif
  #ifdef FIL_RUNOUT_PIN_5
    GPIO_InitSet(FIL_RUNOUT_PIN_5, pull, 0);
  #endif
}

void FIL_PosE_ClearSendingWaiting(void)
{
  posE_sendingWaiting = false;
}

void FIL_SFS_SetAlive(bool alive)
{
  sfs_alive = alive;
}

static bool FIL_NormalRunoutDetect(void)
{
  static bool runout = false;
  static int32_t trigBalance = 0;
  static uint32_t nextUpdateTime = 0;

  if (PENDING(nextUpdateTime))
  {
    bool pinState = false;
    uint8_t toolNum = heatGetToolIndex();

    switch (toolNum)
    {
      case 0:
        pinState = GPIO_GetLevel(FIL_RUNOUT_PIN);
        break;

      #ifdef FIL_RUNOUT_PIN_1
        case 1:
          pinState = GPIO_GetLevel(FIL_RUNOUT_PIN_1);
          break;
      #endif

      #ifdef FIL_RUNOUT_PIN_2
        case 2:
          pinState = GPIO_GetLevel(FIL_RUNOUT_PIN_2);
          break;
      #endif

      #ifdef FIL_RUNOUT_PIN_3
        case 3:
          pinState = GPIO_GetLevel(FIL_RUNOUT_PIN_3);
          break;
      #endif

      #ifdef FIL_RUNOUT_PIN_4
        case 4:
          pinState = GPIO_GetLevel(FIL_RUNOUT_PIN_4);
          break;
      #endif

      #ifdef FIL_RUNOUT_PIN_5
        case 5:
          pinState = GPIO_GetLevel(FIL_RUNOUT_PIN_5);
          break;
      #endif

      default:
        pinState = GPIO_GetLevel(FIL_RUNOUT_PIN);
        break;
    }

    trigBalance += (pinState == GET_BIT(infoSettings.runout, RUNOUT_INVERTED)) ? 1: -1;  // if triggered add 1 else substract 1

    return runout;
  }

  // if OS_GetTimeMs() >= nextUpdateTime

  runout = (trigBalance > 0);
  trigBalance = 0;
  nextUpdateTime = OS_GetTimeMs() + infoSettings.runout_noise;

  return runout;
}

// Report the two physical TFT inputs independently to the host bridge.
// M990 P0/P1 S1 means filament present; S0 means filament runout.
// The regular refresh also re-synchronizes Mainsail after a bridge reconnect.
static void FIL_ReportSensorStates(void)
{
  static uint32_t nextReportTime = 0;

  if (PENDING(nextReportTime))
    return;

  nextReportTime = OS_GetTimeMs() + FIL_STATUS_REFRESH_TIME;

  bool inverted = GET_BIT(infoSettings.runout, RUNOUT_INVERTED);
  bool t0Detected = (GPIO_GetLevel(FIL_RUNOUT_PIN) != inverted);

  storeCmd(t0Detected ? "M990 P0 S1\n" : "M990 P0 S0\n");

  #ifdef FIL_RUNOUT_PIN_1
    bool t1Detected = (GPIO_GetLevel(FIL_RUNOUT_PIN_1) != inverted);
    storeCmd(t1Detected ? "M990 P1 S1\n" : "M990 P1 S0\n");
  #endif
}

static inline bool FIL_SmartRunoutDetect(void)
{
  static float lastPosE = 0.0f;
  static bool lastRunout = false;
  static uint32_t nextUpdateTime = FIL_ALARM_REMINDER_TIME;  // give TFT time to connect to mainboard first before polling for runout

  float posE = coordinateGetExtruderActual();
  bool runout = FIL_NormalRunoutDetect();

  do
  { // send M114 E to query extrude position continuously

    if (PENDING(nextUpdateTime))  // if next check time not yet elapsed, do nothing
      break;

    nextUpdateTime = OS_GetTimeMs() + FIL_POS_E_REFRESH_TIME;  // extend next check time

    // if M114 previously enqueued and not yet sent or pending command
    // (to avoid collision in gcode response processing), do nothing
    if (posE_sendingWaiting || requestCommandInfoIsRunning())
      break;

    posE_sendingWaiting = storeCmd("M114 E\n");
  } while (0);

  if (!sfs_alive && lastRunout != runout)
    sfs_alive = true;

  if (ABS(posE - lastPosE) >= infoSettings.runout_distance)
  {
    lastPosE = posE;

    if (sfs_alive)
    {
      sfs_alive = false;
      lastRunout = runout;
    }
    else
    {
      return true;
    }
  }

  return false;
}

static inline bool FIL_IsRunout(void)
{
  switch (GET_BIT(infoSettings.runout, RUNOUT_SENSOR_TYPE))
  {
    case FILAMENT_SENSOR_NORMAL:
      return FIL_NormalRunoutDetect();

    case FILAMENT_SENSOR_SMART:
      return FIL_SmartRunoutDetect();

    default:
      return false;
  }
}

void FIL_BE_CheckRunout(void)
{
  // Publish PB0/PB1 status even when runout pausing is disabled in TFT settings.
  FIL_ReportSensorStates();

  if (!GET_BIT(infoSettings.runout, RUNOUT_ENABLED))  // filament runout turned off
    return;

  setPrintRunout(FIL_IsRunout());  // need constant scanning to filter interference
}

void FIL_FE_CheckRunout(void)
{
  static uint32_t nextCheck = 0;
  static uint32_t nextSend[2] = {0, 0};
  static uint8_t count[2] = {0, 0};
  static uint8_t reported[2] = {2, 2};  // 2 = nothing sent yet

  if (PENDING(nextCheck))
    return;

  nextCheck = OS_GetTimeMs() + 100;

  uint8_t level[2] = {GPIO_GetLevel(FIL_RUNOUT_PIN), GPIO_GetLevel(FIL_RUNOUT_PIN_1)};

  for (uint8_t i = 0; i < 2; i++)
  {
    uint8_t runout = (level[i] == GET_BIT(infoSettings.runout, RUNOUT_INVERTED));

    count[i] = runout ? (count[i] < 10 ? count[i] + 1 : 10) : 0;

    if (runout && count[i] < 10)  // wait about 1 s before reporting runout
      continue;

    uint8_t present = !runout;

    if ((reported[i] != present || !PENDING(nextSend[i])) && storeCmd("M990 P%d S%d\n", i, present))
    {
      reported[i] = present;
      nextSend[i] = OS_GetTimeMs() + 5000;
    }
  }
}

#endif  // FIL_RUNOUT_PIN
