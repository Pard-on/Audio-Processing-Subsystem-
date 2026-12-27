/*
  Audio subsystem controller for the disaster-scenario victim detection robot
  Arduino Nano (ATmega328P, 5 V, 16 MHz)

  What this sketch does
    - Sets up the TI TAA5212 voice activity detector (VAD) over I2C.
    - Reads the TAA5212 interrupt line (INT), the KY-037 digital output (DO),
      and the KY-037 analog output (AO, peak-to-peak over a 20 ms window).
    - Classifies each measurement into one of five categories.
    - Talks to the BeagleBone Blue (BBB) over the Nano's hardware UART
      (D0/D1 -> BBB UART1, /dev/ttyS1), 115200 baud, 8N1, text lines.

  Wiring (see Wiring Diagram and the electrical-connections table in the report)
    KY-037 DO                  -> D3  (through the logic-level converter)
    TAA5212 GPIO1 (pin 9, INT) -> D2  (through the converter, 100 k pulldown to GND)
    KY-037 AO                  -> A0  (and to TAA5212 IN1P through a 1 uF capacitor)
    TAA5212 SDA (pin 8)        -> A4  (through the converter, 4.7 k pull-up to 3.3 V)
    TAA5212 SCL (pin 7)        -> A5  (through the converter, 4.7 k pull-up to 3.3 V)
    TAA5212 ADDR (pin 13)      -> GND (I2C address 0x50; see TAA_ADDR below)
    Nano TX (D1) -> BBB UART1 RX (through a 1 k / 2 k divider to reach 3.3 V)
    Nano RX (D0) <- BBB UART1 TX
    All grounds common.

  Commands from the BBB (one per line, ending in a newline, not case sensitive)
    MEAS         take one measurement now and reply with one AUD line
    ON           power the voice detector and start continuous reporting
    OFF          power down the voice detector and stop continuous reporting
    RATE n       report every n ms (200 to 10000; default 1000)
    MOT 0|1      tell the subsystem whether the drive motors are off (0) or on (1)
    CAL          record the motor-noise baseline (motors running, 1 s)

  Replies from the Nano (one per line, ending in a newline)
    AUD,<AUD_SEQ>,<AUD_CAT>,<AUD_VOICE>,<AUD_LEVEL>,<AUD_DO>,<AUD_MOT>
      AUD_SEQ    report counter, 0 to 65535, wraps around
      AUD_CAT    0 silence, 1 low-intensity noise, 2 high-intensity noise,
                 3 human voice, 4 own motors
      AUD_VOICE  1 if the TAA5212 interrupt line is high, else 0
      AUD_LEVEL  peak-to-peak analog level over 20 ms, in ADC counts (0 to 1023)
      AUD_DO     state of the KY-037 digital output, 0 or 1
      AUD_MOT    motor flag in effect for this measurement
      Other lines the BBB should ignore unless it wants them:
        READY,<ok>       sent once at start-up; ok = 1 if every TAA5212 write was
                        acknowledged, 0 if setup failed
        OK,<command>     command accepted (CAL reply also gives the stored baseline)
        ERR,<reason>     command rejected

  Notes
    - The Nano's UART shares pins with its USB port. Disconnect the BBB cable
      while programming, and do not use the Serial Monitor while the BBB is attached.
    - The TAA5212 may keep INT low during its initial learning period (2.5 s with
      the settings below), so voice cannot be detected right after power-up.
    - Registers written in taa5212Init() follow TI application report SBAA600
      (Example 1). The CH1 input-type write is the one line that is NOT from
      TI's example: check it against the register map in the TAA5212 datasheet.
*/

#include <Wire.h>

// ---------------------------------------------------------------- pins
const uint8_t PIN_VAD_INT  = 2;    // TAA5212 interrupt output
const uint8_t PIN_KY037_DO = 3;    // KY-037 digital output
const uint8_t PIN_KY037_AO = A0;   // KY-037 analog output

// ---------------------------------------------------------------- TAA5212 settings
const uint8_t TAA_ADDR = 0x50;     // 7-bit form of TI's 0xA0 (ADDR pin tied to GND)

// Set to 1 to switch the converter off after setup (page 0, register 0x78 = 0x24).
// TI's table shows about 4.7 mA with the ADC off and voice detection still on.
// Leave at 0 to follow TI's Example 1 exactly (register 0x78 = 0xA4).
#define ADC_OFF_AFTER_INIT 0

const uint8_t PWR_REG   = 0x78;    // page 0
const uint8_t PWR_ON    = 0xA4;    // ADC, MICBIAS, VAD on
const uint8_t PWR_LOW   = 0x24;    // MICBIAS and VAD on, ADC off
const uint8_t PWR_OFF   = 0x00;    // everything in this register off

// ---------------------------------------------------------------- tuning
const uint16_t WINDOW_MS        = 20;     // analog window: about 2.5 cycles of a 125 Hz voice
const uint16_t LEVEL_THRESHOLD  = 10;     // counts; set from the quiet-room baseline (4.9 mV per count)
const uint16_t MOTOR_MARGIN     = 3;      // counts above the motor baseline still called "own motors"
const uint16_t CAL_MS           = 1000;   // motor calibration length
const uint16_t RATE_MIN_MS      = 200;
const uint16_t RATE_MAX_MS      = 10000;
const uint16_t RATE_DEFAULT_MS  = 1000;

const int DO_ACTIVE_LEVEL  = HIGH;   // flip if your KY-037 clone is active-low
const int INT_ACTIVE_LEVEL = HIGH;   // TAA5212 interrupt is set active-high below

// ---------------------------------------------------------------- categories
enum Category : uint8_t {
  CAT_SILENCE = 0,
  CAT_LOW     = 1,   // low-intensity noise
  CAT_HIGH    = 2,   // high-intensity noise (other mechanical / environmental)
  CAT_VOICE   = 3,
  CAT_MOTORS  = 4
};

// ---------------------------------------------------------------- state
bool     reporting     = true;            // continuous reporting on/off
uint16_t rateMs        = RATE_DEFAULT_MS;
uint16_t seqNum        = 0;
bool     motorOn       = false;           // flag supplied by the BBB
bool     motorCalDone  = false;
uint16_t motorBaseline = 0;               // counts, peak-to-peak with motors running
bool     taaInitOk     = false;
unsigned long lastReport = 0;

char    lineBuf[24];
uint8_t lineLen  = 0;
bool    lineOver = false;

// ================================================================ I2C helpers
bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(TAA_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;      // 0 = acknowledged
}

// 32-bit coefficient write (VAD parameters), most significant byte first
bool writeReg32(uint8_t reg, uint32_t val) {
  Wire.beginTransmission(TAA_ADDR);
  Wire.write(reg);
  Wire.write((uint8_t)(val >> 24));
  Wire.write((uint8_t)(val >> 16));
  Wire.write((uint8_t)(val >> 8));
  Wire.write((uint8_t)val);
  return Wire.endTransmission() == 0;
}

bool setPage(uint8_t page) { return writeReg(0x00, page); }

// ================================================================ TAA5212 setup
bool taa5212Init() {
  bool ok = true;
  ok &= setPage(0x00);
  ok &= writeReg(0x01, 0x01);        // software reset
  delay(20);                         // TI: wait 16 ms
  ok &= setPage(0x00);
  ok &= writeReg(0x02, 0x09);        // wake up; power VREF and DREG
  delay(10);                         // VREF settles in about 3.5 ms with 1 uF
  ok &= writeReg(0x42, 0xA0);        // interrupt on live events, active high
  ok &= writeReg(0x0A, 0x31);        // GPIO1 = interrupt output, drives high and low
  ok &= writeReg(0x50, 0x90);        // CH1 input: single-ended on IN1P, 10 k (VERIFY in datasheet)

  ok &= setPage(0x01);
  ok &= writeReg(0x33, 0xDF);        // unmask VAD power-up detect
  ok &= writeReg(0x1E, 0x02);        // user mode, VAD on CH1, VAD runs during recording

  ok &= setPage(0x0D);
  ok &= writeReg32(0x0D, 0x008F4735UL);  // detection threshold -5 dB
  ok &= writeReg32(0x70, 0x004E2000UL);  // initial learning period 2.5 s

  ok &= setPage(0x00);
  ok &= writeReg(0x76, 0x80);        // enable CH1
  ok &= writeReg(PWR_REG, PWR_ON);   // ADC, MICBIAS and VAD power on
#if ADC_OFF_AFTER_INIT
  ok &= writeReg(PWR_REG, PWR_LOW);  // ADC off, voice detection stays on
#endif
  return ok;
}

// ON / OFF commands: switch the detector's power register
bool setDetectorPower(bool on) {
  if (!taaInitOk) return false;
  bool ok = setPage(0x00);
#if ADC_OFF_AFTER_INIT
  ok &= writeReg(PWR_REG, on ? PWR_LOW : PWR_OFF);
#else
  ok &= writeReg(PWR_REG, on ? PWR_ON : PWR_OFF);
#endif
  return ok;
}

// ================================================================ measurements
// Peak-to-peak of the KY-037 analog output over the given time, in ADC counts.
// The signal is an AC wave on a DC baseline (and inverted), so peak-to-peak
// ignores both the baseline and the polarity.
uint16_t analogPeakToPeak(uint16_t ms) {
  uint16_t lo = 1023;
  uint16_t hi = 0;
  unsigned long start = millis();
  while (millis() - start < ms) {
    uint16_t v = analogRead(PIN_KY037_AO);
    if (v < lo) lo = v;
    if (v > hi) hi = v;
  }
  return hi - lo;
}

// Decision rules, evaluated in this order (report, Decision Rules table)
uint8_t classify(bool voice, bool doActive, uint16_t level) {
  if (voice)                                                   return CAT_VOICE;   // 1
  if (motorOn && motorCalDone &&
      level <= (uint16_t)(motorBaseline + MOTOR_MARGIN))       return CAT_MOTORS;  // 2
  if (doActive)                                                return CAT_HIGH;    // 3
  if (level > LEVEL_THRESHOLD)                                 return CAT_LOW;     // 4
  return CAT_SILENCE;                                                              // 5
}

void sendReport() {
  // Read the digital lines at the start, then sample the analog window.
  bool voice    = (digitalRead(PIN_VAD_INT)  == INT_ACTIVE_LEVEL);
  bool doActive = (digitalRead(PIN_KY037_DO) == DO_ACTIVE_LEVEL);
  uint16_t level = analogPeakToPeak(WINDOW_MS);
  // Voice flag may have risen during the window; read it once more.
  if (!voice) voice = (digitalRead(PIN_VAD_INT) == INT_ACTIVE_LEVEL);
  if (!doActive) doActive = (digitalRead(PIN_KY037_DO) == DO_ACTIVE_LEVEL);

  uint8_t cat = classify(voice, doActive, level);

  Serial.print(F("AUD,"));
  Serial.print(seqNum);        Serial.print(',');
  Serial.print(cat);           Serial.print(',');
  Serial.print(voice ? 1 : 0); Serial.print(',');
  Serial.print(level);         Serial.print(',');
  Serial.print(doActive ? 1 : 0); Serial.print(',');
  Serial.print(motorOn ? 1 : 0);
  Serial.print('\n');
  seqNum++;                    // uint16_t wraps from 65535 to 0
  lastReport = millis();
}

// ================================================================ BBB commands
void handleCommand(char *line) {
  // Split "CMD arg" at the first space
  char *arg = strchr(line, ' ');
  if (arg) {
    *arg++ = '\0';
    while (*arg == ' ') arg++;
  }

  if (strcmp(line, "MEAS") == 0) {
    sendReport();

  } else if (strcmp(line, "ON") == 0) {
    bool ok = setDetectorPower(true);
    reporting = true;
    lastReport = millis();
    Serial.print(ok ? F("OK,ON\n") : F("ERR,TAA5212\n"));

  } else if (strcmp(line, "OFF") == 0) {
    bool ok = setDetectorPower(false);
    reporting = false;
    Serial.print(ok ? F("OK,OFF\n") : F("ERR,TAA5212\n"));

  } else if (strcmp(line, "RATE") == 0) {
    bool digitsOnly = arg && *arg;
    for (char *p = arg; digitsOnly && *p; p++) if (*p < '0' || *p > '9') digitsOnly = false;
    long n = digitsOnly ? atol(arg) : -1;
    if (n >= RATE_MIN_MS && n <= RATE_MAX_MS) {
      rateMs = (uint16_t)n;
      Serial.print(F("OK,RATE\n"));
    } else {
      Serial.print(F("ERR,RATE\n"));
    }

  } else if (strcmp(line, "MOT") == 0) {
    if (arg && (strcmp(arg, "0") == 0 || strcmp(arg, "1") == 0)) {
      motorOn = (arg[0] == '1');
      Serial.print(F("OK,MOT\n"));
    } else {
      Serial.print(F("ERR,MOT\n"));
    }

  } else if (strcmp(line, "CAL") == 0) {
    motorBaseline = analogPeakToPeak(CAL_MS);
    motorCalDone  = true;
    Serial.print(F("OK,CAL,"));
    Serial.print(motorBaseline);
    Serial.print('\n');

  } else {
    Serial.print(F("ERR,CMD\n"));
  }
}

// Collect characters from the BBB; run a command when a full line arrives
void pollSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (lineOver) {
        Serial.print(F("ERR,CMD\n"));
      } else if (lineLen > 0) {
        lineBuf[lineLen] = '\0';
        handleCommand(lineBuf);
      }
      lineLen = 0;
      lineOver = false;
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = (char)toupper(c);
    } else {
      lineOver = true;                 // too long: discard until the newline
    }
  }
}

// ================================================================ Arduino entry points
void setup() {
  pinMode(PIN_VAD_INT,  INPUT);        // external 100 k pulldown keeps it from floating
  pinMode(PIN_KY037_DO, INPUT);
  pinMode(PIN_KY037_AO, INPUT);

  Serial.begin(115200);

  Wire.begin();
  Wire.setClock(100000);               // 100 kHz is the safe starting speed
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000, true);     // do not hang if the bus is stuck
#endif

  taaInitOk = taa5212Init();
  Serial.print(F("READY,"));
  Serial.print(taaInitOk ? 1 : 0);
  Serial.print('\n');
  lastReport = millis();
}

void loop() {
  pollSerial();
  if (reporting && (millis() - lastReport >= rateMs)) {
    sendReport();
  }
}