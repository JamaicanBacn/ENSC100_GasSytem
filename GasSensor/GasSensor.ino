/*
 The board wakes every 20 seconds, only to keep the power bank from switching off 
 Every 15th wake (about every 5 minutes) it does a full gas check:
   1. Turns on the MQ-2, waits for it to warm up, and reads it
   2. If the MQ-2 reads high, turns on the MQ-5 and reads it too
   3. If both read high, it sounds the alarm
   4. Turns everything off and goes back to deep sleep
*/

// ---------- Pins (GPIO numbers) ----------
const int MQ2_POWER_PIN  = 16;  // HIGH = MQ-2 heater on
const int MQ5_POWER_PIN  = 17;  // HIGH = MQ-5 heater on
const int MQ2_SIGNAL_PIN = 34;  // MQ-2 analog output (through the 10k/15k divider)
const int MQ5_SIGNAL_PIN = 35;  // MQ-5 analog output (through the 10k/15k divider)
const int LED_PIN        = 2;
const int BUZZER_PIN     = 4;

// ---------- Settings ----------
const unsigned long SLEEP_SECONDS = 300;     // about 5 minutes between gas checks
const unsigned long WARMUP_MS     = 300000;  // heater warm-up before reading (5 min)

const int MQ2_TRIGGER = 1000;  // MQ-2 above this = possible gas
const int MQ5_CONFIRM = 400;   // MQ-5 above this = gas confirmed

const int SAMPLES         = 20;  // readings averaged per measurement
const int SAMPLE_DELAY_MS = 50;  // pause between readings
const int ALARM_BEEPS     = 25;  // number of beeps when gas is confirmed

// Keep-alive (stops the power bank from switching off)
const unsigned long KEEPALIVE_INTERVAL_SECONDS = 20;    // time between wakes
const unsigned long KEEPALIVE_PULSE_MS         = 1000;  // how long the MQ-2 is on
const unsigned long WAKES_PER_CHECK = SLEEP_SECONDS / KEEPALIVE_INTERVAL_SECONDS;  // 15

// For deep sleep: this keeps its value between wakes
RTC_DATA_ATTR unsigned long wakeCount = 0;

// --------- Functions ----------
// Average several readings
int readAverage(int pin) {
  long total = 0;
  for (int i = 0; i < SAMPLES; i++) {
    total += analogRead(pin);
    delay(SAMPLE_DELAY_MS);
  }
  return total / SAMPLES;
}

// sensor initalize
int warmUpAndRead(const char* name, int powerPin, int signalPin) {
  Serial.print("Warming up ");
  Serial.print(name);
  Serial.println("...");
  digitalWrite(powerPin, HIGH);
  delay(WARMUP_MS);

  int value = readAverage(signalPin);
  Serial.print(name);
  Serial.print(" reading: ");
  Serial.println(value);
  return value;
}

// LED and buzzer
void soundAlarm() {
  Serial.println("!!! GAS DETECTED !!!");
  digitalWrite(LED_PIN, HIGH);
  for (int i = 0; i < ALARM_BEEPS; i++) {
    digitalWrite(BUZZER_PIN, HIGH);
    delay(250);
    digitalWrite(BUZZER_PIN, LOW);
    delay(250);
  }
}

// to avoid the powerbank from auto turning off when drawing too little current(turns on mq2 for a sec)
void sendKeepAlivePulse() {
  digitalWrite(MQ2_POWER_PIN, HIGH);
  delay(KEEPALIVE_PULSE_MS);
  digitalWrite(MQ2_POWER_PIN, LOW);
}

// turns all components off
void allOff() {
  digitalWrite(MQ2_POWER_PIN, LOW);
  digitalWrite(MQ5_POWER_PIN, LOW);
  digitalWrite(LED_PIN, LOW);
  digitalWrite(BUZZER_PIN, LOW);
}

// Always sleeps for the short keep-alive interval
void goToSleep() {
  allOff();
  esp_sleep_enable_timer_wakeup((uint64_t)KEEPALIVE_INTERVAL_SECONDS * 1000000ULL);
  esp_deep_sleep_start();
}

// Returns true only if both sensors agree there is gas
bool checkForGas() {
  int mq2 = warmUpAndRead("MQ-2", MQ2_POWER_PIN, MQ2_SIGNAL_PIN);
  if (mq2 <= MQ2_TRIGGER) {
    Serial.println("MQ-2 is normal. Air is clear.");
    return false;
  }

  Serial.println("MQ-2 is high. Checking with the MQ-5...");
  int mq5 = warmUpAndRead("MQ-5", MQ5_POWER_PIN, MQ5_SIGNAL_PIN);
  if (mq5 <= MQ5_CONFIRM) {
    Serial.println("MQ-5 did not confirm. No alarm.");
    return false;
  }

  return true;
}

//full check
void runGasCheck() {
  Serial.begin(115200);
  delay(1000);

  analogReadResolution(12);        // readings 0 to 4095
  analogSetAttenuation(ADC_11db);  // measure up to about 3.1 V

  Serial.print("\n=== Gas check, wake #");
  Serial.print(wakeCount);
  Serial.println(" ===");

  if (checkForGas()) {
    soundAlarm();
  }

  Serial.println("Done. Back to short sleeps.");
  Serial.flush();
}

// ---------- Main program ----------

void setup() {
  wakeCount++;

  pinMode(MQ2_POWER_PIN, OUTPUT);
  pinMode(MQ5_POWER_PIN, OUTPUT);
  pinMode(LED_PIN, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  allOff();  // start with everything off

  // Wake 1 (first power-up) checks right away, then every 15th wake after
  bool timeForGasCheck = ((wakeCount - 1) % WAKES_PER_CHECK == 0);

  if (timeForGasCheck) {
    runGasCheck();
  } else {
    sendKeepAlivePulse();
  }

  goToSleep();
}

void loop() {
  // Not need
}
