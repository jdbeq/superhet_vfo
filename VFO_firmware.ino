// jimbzy 2026
// Ardunio NANO V2 Firmware
// Outputs to TM1638 7-segment LED board
// Input controlled by KY-040 rotary encoder

#include <TM1638plus.h>

// TM1638 Pins
#define TM_STB 12
#define TM_CLK 11
#define TM_DIO 10

// Rotary Encoder Pins
#define ENC_CLK 2
#define ENC_DT  3
#define ENC_SW  4 

// CB Frequencies
const long cbChannels[40] = {
  26965000L, 26975000L, 26985000L, 27005000L, 27015000L, // Ch  1 -  5 
  27025000L, 27035000L, 27055000L, 27065000L, 27075000L, // Ch  6 - 10 
  27085000L, 27105000L, 27115000L, 27125000L, 27135000L, // Ch 11 - 15 
  27155000L, 27165000L, 27175000L, 27185000L, 27205000L, // Ch 16 - 20 
  27215000L, 27225000L, 27255000L, 27235000L, 27245000L, // Ch 21 - 25 
  27265000L, 27275000L, 27285000L, 27295000L, 27305000L, // Ch 26 - 30
  27315000L, 27325000L, 27335000L, 27345000L, 27355000L, // Ch 31 - 35
  27365000L, 27375000L, 27385000L, 27395000L, 27405000L  // Ch 36 - 40
};

// Bands
#define BAND_40M 0
#define BAND_20M 1
#define BAND_11M 2
#define BAND_10M 3

struct Band {
  const char* name;
  long minFreq;
  long maxFreq;
  long currentFreq;  // Last tuned frequency per band
  uint8_t ledIndex;  // TM1638 LED position (0 to 7)
};

// 40m LED 1, 20m LED 2, 11m LED 3, 10m LED 4 
Band bands[] = {
  { "40m",  7000000L,  7300000L,  7000000L, 0 }, 
  { "20m", 14000000L, 14350000L, 14000000L, 1 }, 
  { "11m", 26965000L, 27405000L, 26965000L, 2 }, 
  { "10m", 28000000L, 29700000L, 28000000L, 3 } 
};

const uint8_t NUM_BANDS = sizeof(bands) / sizeof(bands[0]);
const long FREQ_STEP    = 10000L;  // 10 kHz step for ham bands

volatile uint8_t currentBand = BAND_40M; // Starts on 40m
volatile int8_t currentCbIdx = 0; 

long lastDisplayedFreq       = -1;
uint8_t lastDisplayedBand    = 255;

// Button debounce variables
int lastButtonState             = HIGH;
int stableButtonState           = HIGH;
unsigned long lastDebounceTime  = 0;
const unsigned long DEBOUNCE_MS = 50;

TM1638plus tm(TM_STB, TM_CLK, TM_DIO, false);

// ISR for KY-040
void readEncoderISR() {
  static unsigned long lastInterruptTime = 0;
  unsigned long interruptTime = millis();

  // 5ms debounce for rotary contacts
  if (interruptTime - lastInterruptTime > 5) {
    bool cw = (digitalRead(ENC_DT) != digitalRead(ENC_CLK));

    if (currentBand == BAND_11M) {
      if (cw) {
        if (currentCbIdx < 39) currentCbIdx++;
      } else {
        if (currentCbIdx > 0) currentCbIdx--;
      }
      bands[BAND_11M].currentFreq = cbChannels[currentCbIdx];
    } else {
      // Step by 10 kHz on ham bands (40m, 20m, 10m)
      uint8_t b = currentBand;
      bands[b].currentFreq += cw ? FREQ_STEP : -FREQ_STEP;

      if (bands[b].currentFreq > bands[b].maxFreq) {
        bands[b].currentFreq = bands[b].maxFreq;
      }
      if (bands[b].currentFreq < bands[b].minFreq) {
        bands[b].currentFreq = bands[b].minFreq;
      }
    }

    lastInterruptTime = interruptTime;
  }
}

void setup() {
  Serial.begin(115200);

  pinMode(ENC_CLK, INPUT_PULLUP);
  pinMode(ENC_DT,  INPUT_PULLUP);
  pinMode(ENC_SW,  INPUT_PULLUP);

  // Prevents boot jump
  delay(10);
  lastButtonState   = digitalRead(ENC_SW);
  stableButtonState = lastButtonState;
  lastDebounceTime  = millis();

  attachInterrupt(digitalPinToInterrupt(ENC_CLK), readEncoderISR, FALLING);

  // Low brightness to avoid RF noise
  tm.displayBegin();
  tm.brightness(2);

  Serial.println(F("VFO Initialized"));
}

void loop() {
  // Check encoder push-button to cycle bands
  checkBandButton();

  // Copy volatile variables updated by the interrupt
  noInterrupts();
  uint8_t activeBand = currentBand;
  int8_t activeCbIdx = currentCbIdx;
  long activeFreq    = bands[activeBand].currentFreq;
  interrupts();

  // Update only when frequency or band changes
  if (activeFreq != lastDisplayedFreq || activeBand != lastDisplayedBand) {
    updateDisplay(activeBand, activeFreq, activeCbIdx);
    updateBandLED(bands[activeBand].ledIndex);
    printSerialStatus(activeBand, activeFreq, activeCbIdx);

    lastDisplayedFreq = activeFreq;
    lastDisplayedBand = activeBand;

    // TODO: Update Si5351 output frequency here.

  }
}

// Debounve encoder button
void checkBandButton() {
  int reading = digitalRead(ENC_SW);

  if (reading != lastButtonState) {
    lastDebounceTime = millis();
  }

  if ((millis() - lastDebounceTime) > DEBOUNCE_MS) {
    if (reading != stableButtonState) {
      stableButtonState = reading;

      // trigger when button transitions from HIGH to LOW
      if (stableButtonState == LOW) {
        noInterrupts();
        currentBand = (currentBand + 1) % NUM_BANDS;
        interrupts();
      }
    }
  }
  lastButtonState = reading;
}


// Format and update TM1638 display
void updateDisplay(uint8_t band, long freq, int8_t cbIdx) {
  char buf[12];

  if (band == BAND_11M) {
    // Displays right-aligned channel number
    snprintf(buf, sizeof(buf), "   CH %02d", cbIdx + 1);
  } else {
    // Display frequency in MHz with decimal point
    long mhz = freq / 1000000L;
    long hz  = freq % 1000000L;
    snprintf(buf, sizeof(buf), "%2ld.%06ld", mhz, hz);
  }

  tm.displayText(buf);
}

// Print actual frequency to serial console
void printSerialStatus(uint8_t band, long freq, int8_t cbIdx) {
  long mhz = freq / 1000000L;
  long hz  = freq % 1000000L;

  char freqStr[16];
  snprintf(freqStr, sizeof(freqStr), "%ld.%06ld", mhz, hz);

  Serial.print(F("Band: "));
  Serial.print(bands[band].name);

  if (band == BAND_11M) {
    Serial.print(F(" | CH "));
    if (cbIdx + 1 < 10) Serial.print('0');
    Serial.print(cbIdx + 1);
  }

  Serial.print(F(" | Frequency: "));
  Serial.print(freqStr);
  Serial.print(F(" MHz ("));
  Serial.print(freq);
  Serial.println(F(" Hz)"));
}

void updateBandLED(uint8_t activeLed) {
  for (uint8_t i = 0; i < 8; i++) {
    tm.setLED(i, (i == activeLed) ? 1 : 0);
  }
}