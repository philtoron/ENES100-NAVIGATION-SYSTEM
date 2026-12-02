
#include "FspTimer.h"

//Duty Cycle Def.
#define PrintLoopMS 5000
#define TestClkOutPin 7
#define SignalInPin 6
#define TestHighMS 9
#define TestLowMS (10-TestHighMS)

float SignalCount = 0.0;
float SignalTotal = 100.0;
float SignalAccum = 0.0;
float DutyCycle;
int DutyCycleRounded;

static bool SignalIn;
static bool TestClkOut;
static unsigned long PreviousMillis = 0;
static unsigned long PreviousMillis2 = 0;

// Define the timer instance
FspTimer myTimer;

// Flag to indicate ISR has fired
volatile bool timerFlag = false;

// ISR function
void timerISR(timer_callback_args_t *args) {
  timerFlag = true;
  // Your 0.1ms routine code here
  // Note: Keep ISR code as short as possible
}

void setup() {
  //Define Pins
  pinMode(TestClkOutPin, OUTPUT);
  pinMode(SignalInPin, INPUT);
  
  //
  digitalWrite(TestClkOutPin, HIGH);
  PreviousMillis = millis();
  PreviousMillis2 = millis();

  Serial.begin(9600);

  /////////////////
  //*Timer Setup*//
  /////////////////

  // Get an available GPT timer
  uint8_t timerType = GPT_TIMER;
  int8_t timerIndex = FspTimer::get_available_timer(timerType);
  
  if (timerIndex < 0) {
    Serial.println("No available timer");
    return;
  }

  // Configure timer: 100 Hz = 10 ms period. 
  // For 0.1 ms (100 µs), use 10000 Hz.
  // Note: 0.1ms = 10000 Hz. 
  myTimer.begin(TIMER_MODE_PERIODIC, timerType, timerIndex, 
                10000.0f, // Frequency in Hz (10000 Hz = 0.1 ms period)
                0.0f, 
                timerISR);
  
  // Setup overflow interrupt
  myTimer.setup_overflow_irq();
  
  // Open and start the timer
  myTimer.open();
  myTimer.start();
}

void loop() {
  //Printout
  unsigned long CurrentMillis2 = millis();

  if (CurrentMillis2 - PreviousMillis2 >= PrintLoopMS) {
    Serial.print("The Duty Cycle is Approx. ");
    Serial.println(DutyCycleRounded);
    PreviousMillis2 = CurrentMillis2;
  }

  //ISR - Timer Flag (Every 100 Microseconds)
  if (timerFlag) {
    timerFlag = false;
    SignalCount++;
    SignalIn = digitalRead(SignalInPin);
    if (SignalIn) { //Add Up High Signals
      SignalAccum++;
    }
    if (SignalCount >= SignalTotal) { //Final Calculation
      DutyCycle = (SignalAccum / SignalCount) * 100.0;
      DutyCycleRounded = round(DutyCycle / 10.0) * 10;
      SignalAccum = 0;
      SignalCount = 0;
    }
  }

  //Test Circut
  unsigned long CurrentMillis = millis();

  if (TestClkOut) { //Duty Cycle Creator
      if (CurrentMillis - PreviousMillis >= TestHighMS) {
          digitalWrite(TestClkOutPin, LOW);
          TestClkOut = false;
          PreviousMillis = CurrentMillis;
      }
  } else {
      if (CurrentMillis - PreviousMillis >= TestLowMS) {
          digitalWrite(TestClkOutPin, HIGH);
          TestClkOut = true;
          PreviousMillis = CurrentMillis;
      }
  }
  // Other code can run here
}   