#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Adafruit_Sensor.h>
#include "Adafruit_BME680.h"
#include <Preferences.h>
#include <ESP32Servo.h>
const int LOCKED_PERCENT = 20;
const int UNLOCKED_PERCENT = 0;
const int BUTTON_PIN = 21;
const int SERVO_PIN = 9;
const int RED_PIN = 18; // pins for the RGB led, don't need a blue pin since we only need red and green for the reaction test.
const int GREEN_PIN = 19;
int positionPercent = 0;
bool reactionSet = false;
bool reactionPassed = false; // vars for passed tests.
bool breathalyzerPassed = false;
bool horizontalNystagmusPassed = false;
const unsigned long MIN_REACTION_TIME = 100.0; // Almost noone has a reaction time under 100ms
const float MIN_HUM_RISE = 20.0; // var to check if the humidity doesn't rise by at least 20, then nobody blew into the breathalyzer.
const float ALCOHOL_RATIO = 0.10; // VOC drops to around 3-5% with alcohol in your breath vs 25% of its previous value without.
const unsigned long BLOW_TIME = 5000; // User breaths into the breathalyzer for 5 seconds.
const unsigned long SAMPLE_TIME = 3000; // BME680 VOC sensor is sampled for 3 seconds.
const int BREATH_ATTEMPTS = 3; // If humidity doesn't rise during test, then no breath was taken so it redoes up to 3 times.
const unsigned long WARMUP_TIME = 5UL * 60UL * 1000UL; // The VOC sensor needs around 10 minutes to fully warm up the heating element to stabalize its measurements. Only wait 5 mins for demo.
const float STABLE_DEVIATION = 2.0; // If two measurements from the VOC sensor are within 2% of one another, then they are considered stable measurements.
const float RECOVERY_PERCENT = 90.0; // After each breath test, the sensor needs time to recover to its baseline. So we only test after it reaches 90% of the baseline.
float cleanAirBaseline = 0;
bool bmeReadingAvailable = false;
const int BASELINE_CHANGED_SAMPLE_WINDOWS = 5; // If the VOC reading stabalizes for 5 30 second windows, then the baseline itself will change.
bool heaterOn = false; //checks if the heating element is active for the BME680
unsigned long bmeRetryTime = 0;
unsigned long bmeReadyTime = 0;
float lastVOCMeasurement = 0; // var to keep track of the last VOC reading
unsigned long warmupStart = 0; // var to keep the timestamp when the warmup started
unsigned long windowStart = 0; // keeps track of when the window first starts
unsigned long windowCount = 0;
double windowSum = 0; // sum of the readings in the current window
float windowAverage = 0; // average of window readings
float prevWindowAverage = 0;
float steadyStart = 0; // keeps track of the first steady window in a steady streak.
int steadyStreak = 0; // number of windows steady in a row
const unsigned long WINDOW_TIME = 30000; // 30 second window
bool boxLocked = false; // keeps track in the flash if the box should remained lock on boot.
bool statusLedEnabled = true; // When RGB LED is used for reaction test, this bool indicates that it shouldn't be used to show whether the box is locked or open.
const unsigned long REACTION_MAX_TIME = 3000; // if user takes more than 3 seconds to react, count as auto fail.
const int TEST_TRIALS = 3; // 3 trials taken for reaction test, median is used.
const unsigned long LONG_PRESS_TIME = 3000; // hold button for 3s on the idle screen to reset the average reaction time
const unsigned long OVERRIDE_PRESS_TIME = 10000; // hold button for 10s while powering on to force the box open
const bool ALLOW_SENSOR_SKIP = true; // NEW: allow holding the button to skip the BME680 warm-up/settling and recovery waits. Set to false after the demo.
const unsigned long SKIP_PRESS_TIME = 1000; // NEW: hold this long (while the sensor is warming/settling/recovering) to skip the wait
bool sensorWaitSkipped = false; // NEW: true after a skip, until the next breath test resets the windows
// variables for eye tracking client side (the eye tracker sends "x,y" lines to UART0 / COM3)
const size_t LINE_BUFFER_SIZE = 64;
char lineBuffer[LINE_BUFFER_SIZE];
size_t lineLength = 0;
// variables for eye tracking gaze analysis
const unsigned long ANALYSIS_DURATION_MS = 8000;
const bool EYE_TEST_ENABLED = true;        // set to false to skip the eye test, e.g. when the eye tracker isn't connected
const int NYSTAGMUS_PASS_SCORE = 4;        // smoothness score (1-5) needed to pass. Tune this with a few sober test runs.
const unsigned int MIN_GAZE_SAMPLES = 20;  // fewer valid gaze samples than this during the test = not enough data
const bool GAZE_DEBUG = false;             // true prints every gaze sample to the Serial Monitor
float previousX = 0.0f;
float averageSpeed = 0.0f;
unsigned long previousSampleTime = 0;
int motionScore = 3;
bool hasPreviousSample = false;
bool hasSpeedBaseline = false;
bool analysisStarted = false;
bool analysisFinished = false;
unsigned long analysisStartTime = 0;
unsigned long scoreTotal = 0;
unsigned int scoreSamples = 0;
unsigned int lostSamples = 0;   // gaze samples where the tracker couldn't see the eyes
int finalGazeScore = -1;        // result of the last eye test, -1 = not enough data
LiquidCrystal_I2C lcd(0x27, 16, 2);
Adafruit_BME680 bme(&Wire);
bool bmeWorking = false;
unsigned long avgReactionTime = 0; // var to store reaction average
Preferences prefs; // stores the reaction average and lock state in flash
Servo servo; // Servo library makes sure the servo arm recieves input to stay locked in parallel with the rest of the code.

void setup() {
  pinMode(GREEN_PIN, OUTPUT); // GREEN LED pin (Reaction time)
  pinMode(BUTTON_PIN, INPUT); // Reaction time button
  pinMode(SERVO_PIN, OUTPUT);
  pinMode(RED_PIN, OUTPUT); // RED LED pin (reaction time)
  changeLED(false, false); // start with the LED off.
  Wire.begin(4, 5); // sda = 4, sdk = 5
  bmeWorking = bme.begin(0x77); // start bme
  lcd.init();          // Initialize the LCD
  lcd.backlight();     // Turn on the backlight
  Serial.begin(115200);   // Native USB, shown as COM4
  Serial0.begin(115200);  // UART0, connected to the other USB port / COM3: eye tracker data arrives here
  Serial.println("Listening for gaze data on UART0...");
  prefs.begin("lockbox");
  avgReactionTime = prefs.getULong("avgReactionTime", 0); //recall reaction time from flash
  reactionSet = avgReactionTime > 0; // If reaction is not zero then it has already been set
  boxLocked = prefs.getBool("locked", false); //recall if box is locked in flash
  servo.setPeriodHertz(50); // move servo to its previous position
  servo.attach(SERVO_PIN, 1000, 2000);
  moveServo(boxLocked ? LOCKED_PERCENT : UNLOCKED_PERCENT);
  if (bmeWorking) { // setup bme sensor
    bme.setTemperatureOversampling(BME680_OS_8X);
    bme.setHumidityOversampling(BME680_OS_2X);
    bme.setPressureOversampling(BME680_OS_4X);
    bme.setIIRFilterSize(BME680_FILTER_SIZE_3);
    bme.setGasHeater(320, 150);
  } else {
    lcd.setCursor(0, 0);
    Serial.println("BME Missing");
    lcd.print("BME Missing");
    delay(3000);
    lcd.clear();
  }
  tenSecondOverride(); // unlock if button is held on startup
  warmupStart = millis();
  resetWindows();
}
void tenSecondOverride() { // hold the button for 10s during startup on to force unlock
  if (!digitalRead(BUTTON_PIN)) return;
  unsigned long start = millis();
  while (digitalRead(BUTTON_PIN)) {
    if (millis() - start >= OVERRIDE_PRESS_TIME) {
      unlockServo();
      lcdLine(0, "Emergency unlock");
      lcdLine(1, "Release button");
      while (digitalRead(BUTTON_PIN)) delay(10);
      delay(1000);
      lcd.clear();
      return;
    }
    delay(10);
  }
}
unsigned long switchDebouncedClick() { // waits for a press and release, returns how long it was held in ms
  while (!digitalRead(BUTTON_PIN)) {
    heaterCycle();
    delay(1); 
  }  
  return waitForRelease();
}
unsigned long waitForRelease() { // call when the button is already down
  unsigned long start = millis();
  delay(40);
  while (digitalRead(BUTTON_PIN)) {
      heaterCycle();
      delay(1);
  }
  unsigned long end = millis() - start;
  delay(40);
  return end;
}
void changeLED(bool red, bool green) {
  digitalWrite(RED_PIN, !red);
  digitalWrite(GREEN_PIN, !green);
}
void updateStatusLED() { //Three colors: red = locked, green = unlocked, blinking yellow = breath sensor not warmed up
  if (!statusLedEnabled) return;
  if (bmeWorking && !sensorAvailable()) {
    bool on = (millis() / 500) % 2;
    changeLED(on, on);
  } else {
    changeLED(boxLocked, !boxLocked);
  }
}
void resetWindows() {
  windowStart = millis(); 
  windowCount = 0;
  windowSum = 0; 
  windowAverage = 0; 
  prevWindowAverage = 0;
  steadyStreak = 0;
  sensorWaitSkipped = false; // NEW: after a breath test, the normal recovery rules apply again
}
void checkWindows(float reading) { // add a reading to the window
  windowSum += reading;
  windowCount++;
  if (millis() - windowStart < WINDOW_TIME) return;
  prevWindowAverage = windowAverage; //start new window
  windowAverage = windowSum / windowCount;
  windowStart = millis();
  windowSum = 0;
  windowCount = 0;
  if (prevWindowAverage > 0 && fabs(windowAverage - prevWindowAverage) / prevWindowAverage * 100.0 < STABLE_DEVIATION) {
    if (steadyStreak == 0) steadyStart = prevWindowAverage;
    steadyStreak++;
  } else {
    steadyStreak = 0;
  }

  if (!heaterOn) {
    unsigned long warmFor = millis() - warmupStart;
    if ((steadyStreak >= 3 && warmFor >= WARMUP_TIME) || warmFor >= 3UL*WARMUP_TIME) {
      heaterOn = true;
      cleanAirBaseline = windowAverage;
      Serial.print("Sensor warmed-up. Clean-air reading: ");
      Serial.print(cleanAirBaseline, 0);
      Serial.println(" ohm");
    }
  } else if (steadyStreak >= 1 && windowAverage > cleanAirBaseline) {
    cleanAirBaseline = windowAverage;  // the sensor still creeps up slowly: follow it
  } else if (steadyStreak >= BASELINE_CHANGED_SAMPLE_WINDOWS && windowAverage < cleanAirBaseline &&
             fabs(windowAverage - steadyStart) / steadyStart * 100.0 < 3.0) {
    cleanAirBaseline = windowAverage;  // steady for 5 min at a lower level: the air in the room changed
    Serial.print("Room air changed. New clean-air reading: ");
    Serial.print(cleanAirBaseline, 0);
    Serial.println(" ohm");
  }
}
void heaterCycle() { // makes sure the heater runs without blocking
  updateStatusLED();
  if (!bmeWorking) return;
  unsigned long time = millis();
  if (!bmeReadingAvailable) {
    if ((long)(time - bmeRetryTime) < 0) return;
    unsigned long end = bme.beginReading();
    if (end == 0) { // if bme doesn't start then wait 1 second then retry
      bmeRetryTime = time + 1000;
      return;
    }
    long duration = (long)(end - time);
    if (duration < 0) duration = 0;
    bmeReadyTime = time + 2 * duration + 10;
    bmeReadingAvailable = true;
  } else if ((long)(time - bmeReadyTime) >= 0) {
    bmeReadingAvailable = false;
    if (bme.endReading() && bme.gas_resistance > 0) {
      lastVOCMeasurement = bme.gas_resistance;
      checkWindows(lastVOCMeasurement);
    }
  }
}
void delayWithHeater(unsigned long ms) {
  unsigned long start = millis();
  while (millis() - start < ms) {
    heaterCycle();
    delay(1);
  }
}
void finishSensorReading() { // before the breath test starts, finish the current gas reading.
  if (!bmeReadingAvailable) return;
  while ((long)(millis() - bmeReadyTime) < 0) delay(1);
  bme.endReading();
  bmeReadingAvailable = false;
}
bool sensorWarming() { // NEW: true while the sensor is still in its warm-up/settling phase
  return bmeWorking && !heaterOn;
}
bool skipSettling() { // NEW: skip the warm-up/settling wait and use the current reading as the clean-air baseline
  float reading = (lastVOCMeasurement > 0) ? lastVOCMeasurement : windowAverage; // latest reading: it's still rising while warming
  if (reading <= 0) return false; // no reading yet (only in the first second after power-on)
  heaterOn = true;
  sensorWaitSkipped = true;
  cleanAirBaseline = reading;
  Serial.print("Settling skipped. Clean-air reading set to ");
  Serial.print(cleanAirBaseline, 0);
  Serial.println(" ohm");
  lcdLine(0, "Settling skipped");
  lcdLine(1, "");
  delayWithHeater(1000);
  return true;
}
void skipRecovery() { // NEW: skip the 90% recovery wait. The next test starts from wherever the sensor is now.
  sensorWaitSkipped = true;
  Serial.println("Recovery skipped: the next breath test may show a smaller drop than normal");
  lcdLine(0, "Recovery skipped");
  lcdLine(1, "");
  delayWithHeater(1000);
}
bool sensorAvailable() {
  if (sensorWaitSkipped) return true; // NEW: skipped by holding the button
  return heaterOn && steadyStreak >= 1 && windowAverage >= cleanAirBaseline * RECOVERY_PERCENT / 100.0; //checks if sensor is 90% returned to baseline, if the heater is on and if the windows need to be reset
}
void waitForSensor() { // locks box and shows how far along the sensor is recovered
  if (sensorAvailable()) return;
  Serial.println(heaterOn ? "Waiting for the gas sensor to recover..." : "Waiting for the gas sensor to warm up...");
  unsigned long lastLcd = 0;
  bool holding = false;       // NEW
  unsigned long holdStart = 0; // NEW
  while (!sensorAvailable()) {
    heaterCycle();
    if (ALLOW_SENSOR_SKIP && bmeWorking && digitalRead(BUTTON_PIN)) { // NEW: hold to skip the warm-up/settling or recovery wait
      if (!holding) {
        holding = true;
        holdStart = millis();
      } else if (millis() - holdStart >= SKIP_PRESS_TIME) {
        while (digitalRead(BUTTON_PIN)) { heaterCycle(); delay(1); } // wait for release
        delay(40);
        if (!heaterOn) {
          if (skipSettling()) break;
        } else {
          skipRecovery();
          break;
        }
        holding = false;
      }
    } else {
      holding = false;
    }
    if (millis() - lastLcd >= 500) {
      lastLcd = millis();
      if (!heaterOn) {
        unsigned long elapsed = millis() - warmupStart;
        lcdLine(0, "Breath sensor");
        if (ALLOW_SENSOR_SKIP && (millis() / 2000) % 2) { // NEW: every other 2 s, show how to skip
          lcdLine(1, "Hold 1s = skip");
        } else if (elapsed < WARMUP_TIME){
          lcdLine(1, "ready in " + formatTime(WARMUP_TIME - elapsed));
        } else {
          lcdLine(1, "settling...");
        }
      } else {
        int percent = (cleanAirBaseline > 0) ? (int)(lastVOCMeasurement / cleanAirBaseline * 100.0) : 0;
        if (percent > 999) percent = 999;
        lcdLine(0, "Sensor recovery");
        if (ALLOW_SENSOR_SKIP && (millis() / 2000) % 2) { // NEW: every other 2 s, show how to skip
          lcdLine(1, "Hold 1s = skip");
        } else if (percent >= RECOVERY_PERCENT) {
          lcdLine(1, "Stabilizing...");
        } else {
          lcdLine(1, "Please wait " + String(percent) + "%");
        }
      }
    }
    delay(1);
  }
  lcd.clear();
}
void lcdLine(uint8_t row, String line) { // make sure that lines do not exceed the max of 16 chars.
  while (line.length() < 16) line += ' ';
  lcd.setCursor(0, row);
  lcd.print(line.substring(0, 16));
}
String formatTime(unsigned long ms) { // reformats ms into minutes and seconds.
  unsigned long s = ms / 1000;
  return String(s / 60) + ":" + (s % 60 < 10 ? "0" : "") + String(s % 60);
}
void showIdleScreen() { // idle screen, also shows if the breath sensor is ready
  lcdLine(0, "Put item in box");
  if (!bmeWorking) {
    lcdLine(1, "Sensor missing!");
  } else if (!heaterOn) {
    unsigned long elapsed = millis() - warmupStart;
    if (ALLOW_SENSOR_SKIP && (millis() / 2000) % 2) lcdLine(1, "Hold 1s = skip"); // NEW: every other 2 s, show how to skip
    else if (elapsed < WARMUP_TIME) lcdLine(1, "Warming up " + formatTime(WARMUP_TIME - elapsed));
    else lcdLine(1, "Sensor settling");
  } else {
    lcdLine(1, "Click to lock");
  }
}
// ------------------------------------------------------------------------------------------------
unsigned long reactionTrial() { // one trial: returns the reaction time in ms, or 0 for a false start
  while (digitalRead(BUTTON_PIN)) {
    heaterCycle(); delay(1);
  } // button must be let go first
  changeLED(true, false); // red: don't press yet
  unsigned long redMs = 1000 + random(2000), t0 = millis(); // wait 1-2.999 seconds
  while (millis() - t0 < redMs) {
    heaterCycle();
    if (digitalRead(BUTTON_PIN)) {
      changeLED(false, false); return 0; 
    } // pressed on red
    delay(1);
  }
  changeLED(false, true);
  unsigned long start = millis();
  while (!digitalRead(BUTTON_PIN) && millis() - start < REACTION_MAX_TIME) {
    // do nothing
  }
  unsigned long t = millis() - start;
  changeLED(false, false);
  return (t < MIN_REACTION_TIME) ? 0 : t;
}
unsigned long timedTrial() { // repeats the trial after a false start
  unsigned long t;
  while ((t = reactionTrial()) == 0) {
    lcdLine(1, "Too early! Again");
    delayWithHeater(1500);
  }
  return t;
}
void setReactionTime() {
  statusLedEnabled = false;
  changeLED(false, false);
  lcdLine(0, "Reaction setup");
  lcdLine(1, "Click to start");
  switchDebouncedClick();
  lcdLine(0, "Press on GREEN");
  lcdLine(1, "");
  delayWithHeater(1500);
  avgReactionTime = 0;
  for (int i = 0; i < 5; i++) { // 5 trials taken to average reaction time
    lcdLine(1, "Trial " + String(i + 1) + "/5");
    unsigned long t = timedTrial();
    if (t >= REACTION_MAX_TIME) { // ignore trials where nobody pressed
      lcdLine(1, "Too slow! Again");
      delayWithHeater(1500);
      i--;
      continue;
    }
    avgReactionTime += t;
    lcdLine(1, "Trial " + String(i + 1) + "/5 " + String(t) + "ms");
    delayWithHeater(1000);
  }
  avgReactionTime /= 5; //actually average the reaction time;
  prefs.putULong("avgReactionTime", avgReactionTime); // save it so a reboot doesn't redo the setup
  reactionSet = true; // set reactionSet to true so it doesn't run multiple times.
  lcdLine(0, "Your average:");
  lcdLine(1, String(avgReactionTime) + "ms");
  delayWithHeater(3000);
  lcd.clear();
  statusLedEnabled = true;
}
// ------------------------------------------------------------------------------------------------
void testReactionTime() {
  statusLedEnabled = false;
  changeLED(false, false);
  lcdLine(0, "Reaction test");
  lcdLine(1, "Press on GREEN");
  delayWithHeater(2000);
  unsigned long limit = avgReactionTime * 5 / 4; // alcohol at legal limit slows ur reaction time by about 15-20%, so the limit is 1.25*avgReactionTime.
  unsigned long times[TEST_TRIALS];
  for (int i = 0; i < TEST_TRIALS; i++) {
    lcdLine(0, "Trial " + String(i + 1) + "/" + String(TEST_TRIALS));
    lcdLine(1, "");
    times[i] = timedTrial();
    lcdLine(1, String(times[i]) + "ms");
    delayWithHeater(1000);
  }
  for (int i = 1; i < TEST_TRIALS; i++) { // sort the times so the middle one is the median
    for (int j = i; j > 0 && times[j] < times[j - 1]; j--) {
      unsigned long tmp = times[j];
      times[j] = times[j - 1];
      times[j - 1] = tmp;
    }
  }
  unsigned long median = times[TEST_TRIALS / 2];
  reactionPassed = median <= limit;
  lcdLine(0, reactionPassed ? "Reaction PASS" : "Reaction FAIL");
  lcdLine(1, String(median) + "ms (max " + String(limit) + ")");
  delayWithHeater(3000);
  lcd.clear();
  statusLedEnabled = true;
}
// ------------------------------------------------------------------------------------------------
bool measureBaseline(float &gasBase, float &humBase, int attempt) { //take 15 readings but only average the last 5
  finishSensorReading();  // take the sensor over from the background heating
  lcdLine(0, "Breath test " + String(attempt) + "/" + String(BREATH_ATTEMPTS));
  lcdLine(1, "Don't blow yet");
  float gas;
  float hum;
  float gasSum = 0;
  float humSum = 0;
  int count = 0;
  for (int i = 0; i < 15; i++) {
    if (senseGas(gas, hum) && i >= 10) {
      gasSum += gas;
      humSum += hum;
      count++;
    }
  }
  if (count == 0) return false;
  gasBase = gasSum / count;
  humBase = humSum / count;
  return true;
}
// NEW: like waitForRelease(), but shows what letting go will do on the idle screen
unsigned long idleHold() {
  unsigned long start = millis();
  int shown = 0;
  delay(40);
  while (digitalRead(BUTTON_PIN)) {
    heaterCycle();
    unsigned long held = millis() - start;
    int stage = 0;
    if (held >= LONG_PRESS_TIME) stage = 2;
    else if (held >= SKIP_PRESS_TIME && ALLOW_SENSOR_SKIP && sensorWarming()) stage = 1;
    if (stage != shown) {
      shown = stage;
      if (stage == 1) {
        lcdLine(0, "Let go to skip");
        lcdLine(1, "sensor settling");
      } else if (stage == 2) {
        lcdLine(0, "Let go to redo");
        lcdLine(1, "reaction setup");
      }
    }
    delay(1);
  }
  unsigned long held = millis() - start;
  delay(40);
  return held;
}
String breathBar(float rise) { // a bar that fills up as the humidity rises from your breath
  if (rise >= MIN_HUM_RISE) return "Breath detected!";
  int blocks = constrain((int)(rise / MIN_HUM_RISE * 16), 0, 16);
  String bar = "";
  for (int i = 0; i < blocks; i++) bar += (char)255; // character 255 is a solid block on these LCDs
  return bar;
}
void testBreathalyzer() {
  breathalyzerPassed = false;
  if (!bmeWorking) {
    lcdLine(0, "Breath sensor");
    lcdLine(1, "missing: FAIL");
    delayWithHeater(2000);
    lcd.clear();
    return;
  }
  for (int attempt = 1; attempt <= BREATH_ATTEMPTS; attempt++) {
    waitForSensor();
    float gasBase, humBase;
    if (!measureBaseline(gasBase, humBase, attempt)) {
      lcdLine(0, "Sensor error");
      lcdLine(1, "");
      delayWithHeater(2000);
      lcd.clear();
      return;
    }
    if (!sensorWaitSkipped && gasBase < cleanAirBaseline * (RECOVERY_PERCENT - 5.0) / 100.0) { // CHANGED: not after a skip
      Serial.println("Baseline too low, waiting for the sensor to recover");
      resetWindows();
      attempt--;
      continue;
    }
    for (int s = 3; s > 0; s--) { // countdown so the user knows when to blow
      lcdLine(0, "Get ready...");
      lcdLine(1, "Blow in " + String(s));
      float g, h;
      unsigned long t0 = millis();
      while (millis() - t0 < 1000) senseGas(g, h); // CHANGED: keep heating back-to-back (was delay), like the calibration did
    }
    float minGas = gasBase, maxHum = humBase;
    float gas, hum;
    bool stop = false;
    unsigned long start = millis();
    while (millis() - start < BLOW_TIME + SAMPLE_TIME) {
      unsigned long time = millis() - start;
      if (time < BLOW_TIME) {
        lcdLine(0, "Keep blowing " + String((BLOW_TIME - time + 999) / 1000)); // countdown from 5
        lcdLine(1, breathBar(maxHum - humBase));
      } else if (!stop) {
        lcdLine(0, "Stop blowing");
        lcdLine(1, "Measuring...");
        stop = true;
      }
      if (senseGas(gas, hum)) {
        if (gas < minGas) minGas = gas;
        if (hum > maxHum) maxHum = hum;
      }
    }
    float ratio = minGas / gasBase; //print out hum and gas values after test
    float humRise = maxHum - humBase;
    Serial.print("Breath test: baseline ");
    Serial.print(gasBase, 0);
    Serial.print(" ohm, lowest ");
    Serial.print(minGas, 0);
    Serial.print(" ohm, ratio ");
    Serial.print(ratio, 3);
    Serial.print(", humidity rise ");
    Serial.println(humRise, 1);

    if (humRise < MIN_HUM_RISE) {   // humidity didn't increase enough, so nobody blew
      lcdLine(0, "No breath,");
      lcdLine(1, "Try again");
      delayWithHeater(2000);
      continue;
    }

    resetWindows();
    if (ratio < ALCOHOL_RATIO) { // fail test if the ratio is under 0.10 of the baseline
      lcdLine(0, "Alcohol detected");
      lcdLine(1, "Breath test FAIL");
    } else {
      lcdLine(0, "Breath test PASS");
      lcdLine(1, "");
      breathalyzerPassed = true;
    }
    delayWithHeater(2000);
    lcd.clear();
    return;
  }
  // print to lcd if user fails all attempts
  lcdLine(0, "No breath, FAIL");
  lcdLine(1, "");
  delayWithHeater(2000);
  lcd.clear();
}
// ------------------------------------------------------------------------------------------------
void resetGazeAnalysis() { // clears everything left over from the previous eye test
  lineLength = 0;
  previousX = 0.0f;
  averageSpeed = 0.0f;
  previousSampleTime = 0;
  motionScore = 3;
  hasPreviousSample = false;
  hasSpeedBaseline = false;
  analysisStarted = false;
  analysisFinished = false;
  scoreTotal = 0;
  scoreSamples = 0;
  lostSamples = 0;
  finalGazeScore = -1;
}
void readGazeData() { // gather eye position from eye tracker
  while (Serial0.available() > 0) {
    char c = static_cast<char>(Serial0.read());
    if (c == '\n') {
      processLine();
    } else if (c != '\r') {
      if (lineLength < LINE_BUFFER_SIZE - 1) {
        lineBuffer[lineLength++] = c;
      } else {
        lineLength = 0;
        Serial.println("Input line too long; discarded");
      }
    }
  }
}
void testNystagmus() {
  horizontalNystagmusPassed = false;
  if (!EYE_TEST_ENABLED) { // eye test switched off: count it as passed
    horizontalNystagmusPassed = true;
    return;
  }
  resetGazeAnalysis();
  lcdLine(0, "Eye test");
  lcdLine(1, "Follow the dot");
  delayWithHeater(2000);
  for (int s = 3; s > 0; s--) {
    lcdLine(1, "Starts in " + String(s));
    delayWithHeater(1000);
  }
  while (Serial0.available() > 0) Serial0.read(); // throw away gaze data from before the test
  lineLength = 0;
  lcdLine(0, "Follow the dot");
  lcdLine(1, "Time left: " + String(ANALYSIS_DURATION_MS / 1000) + "s");
  analysisStarted = true;
  analysisStartTime = millis();
  unsigned long shownSecs = ANALYSIS_DURATION_MS / 1000;
  // no heaterCycle() and almost no LCD writes in this loop: anything slow makes gaze samples
  // pile up and get processed together, which breaks the speed math in updateMotionScore()
  while (!analysisFinished) {
    readGazeData();
    unsigned long elapsed = millis() - analysisStartTime;
    if (elapsed >= ANALYSIS_DURATION_MS) {
      finishAnalysis();
    } else {
      unsigned long secs = (ANALYSIS_DURATION_MS - elapsed + 999) / 1000; // round up, so it shows 8 to 1
      if (secs != shownSecs) { // only redraw the number, which is quick
        shownSecs = secs;
        lcd.setCursor(11, 1);
        lcd.print(String(secs) + "s ");
      }
    }
  }
  if (finalGazeScore < 0) {
    Serial.println("No usable gaze data. Is the eye tracker program running and sending to COM3?");
    lcdLine(0, "No eye data");
    lcdLine(1, "Eye test FAIL");
  } else {
    horizontalNystagmusPassed = finalGazeScore >= NYSTAGMUS_PASS_SCORE;
    lcdLine(0, horizontalNystagmusPassed ? "Eye test PASS" : "Eye test FAIL");
    lcdLine(1, "Score " + String(finalGazeScore) + "/5 need " + String(NYSTAGMUS_PASS_SCORE));
  }
  delayWithHeater(3000);
  lcd.clear();
}
// ------------------------------------------------------------------------------------------------
void moveServo(int percent) { // keeps sending the signal in the background so the servo stays in its position
  servo.writeMicroseconds(map(percent, 0, 100, 1000, 2000));
}
void lockServo() {
  lcd.clear();
  lcdLine(0, "Locking...");
  boxLocked = true;
  prefs.putBool("locked", true);
  moveServo(LOCKED_PERCENT);
  delayWithHeater(1000); // give the servo time to move
  lcd.clear();
}

void unlockServo() {
  lcd.clear();
  lcdLine(0, "Unlocking...");
  boxLocked = false;
  prefs.putBool("locked", false);
  moveServo(UNLOCKED_PERCENT);
  delayWithHeater(1000); // give the servo time to move
  lcd.clear();
}

bool senseGas(float &gasOhms, float &humidity) {
  if (!bme.performReading() || bme.gas_resistance == 0) return false;
  gasOhms = bme.gas_resistance;
  humidity = bme.humidity;
  return true;
}
// used to read a line of info from the eye tracking system
void processLine() {
  lineBuffer[lineLength] = '\0';
  float x, y;
  if (sscanf(lineBuffer, "%f,%f", &x, &y) == 2) {
    if (x == -1.0f && y == -1.0f) {
      if (analysisStarted && !analysisFinished) lostSamples++;
      if (GAZE_DEBUG) Serial.println("Tracking lost");
    } else {
      if (analysisStarted && !analysisFinished) { // only score samples taken during the test
        scoreTotal += updateMotionScore(x);
        scoreSamples++;
      }
      if (GAZE_DEBUG) Serial.printf("Received gaze: X=%.2f, Y=%.2f\n", x, y);
    }
  } else {
    Serial.printf("Invalid data: %s\n", lineBuffer);
  }
  lineLength = 0;
}
int updateMotionScore(float x) {
  unsigned long currentTime = millis();
  if (!hasPreviousSample) {
    previousX = x;
    previousSampleTime = currentTime;
    hasPreviousSample = true;
    return motionScore;
  }
  float elapsedSeconds = (currentTime - previousSampleTime) / 1000.0f;
  float change = x - previousX;
  if (change < 0.0f) {
    change = -change;
  }
  previousX = x;
  previousSampleTime = currentTime;
  if (elapsedSeconds <= 0.0f || elapsedSeconds > 0.5f) {
    hasSpeedBaseline = false;
    motionScore = 3;
    return motionScore;
  }
  float speed = change / elapsedSeconds;
  if (change < 4.0f) {
    speed = 0.0f;
  }
  if (!hasSpeedBaseline) {
    if (speed < 80.0f) {
      motionScore = 3;
      return motionScore;
    }
    averageSpeed = speed;
    hasSpeedBaseline = true;
    motionScore = 5;
    return motionScore;
  }
  float speedDifference = speed - averageSpeed;
  if (speedDifference < 0.0f) {
    speedDifference = -speedDifference;
  }
  float tolerance = averageSpeed * 0.2f + 40.0f;
  if (speedDifference <= tolerance) {
    motionScore = 5;
  } else if (speedDifference <= tolerance * 2.0f) {
    motionScore = 4;
  } else if (speedDifference <= tolerance * 3.0f) {
    motionScore = 3;
  } else if (speedDifference <= tolerance * 4.0f) {
    motionScore = 2;
  } else {
    motionScore = 1;
  }
  averageSpeed = averageSpeed * 0.8f + speed * 0.2f;
  return motionScore;
}
void finishAnalysis() {
  if (analysisFinished) {
    return;
  }
  analysisFinished = true;
  if (scoreSamples >= MIN_GAZE_SAMPLES) {
    finalGazeScore = (scoreTotal + scoreSamples / 2) / scoreSamples;
    Serial.printf("Analysis complete: Smoothness=%d/5 (%u samples, %u lost)\n", finalGazeScore, scoreSamples, lostSamples);
  } else {
    finalGazeScore = -1;
    Serial.printf("Analysis complete: not enough valid position data to score (%u samples)\n", scoreSamples);
  }
}

void loop() {
  // setup raction time on startup once.
  if (!reactionSet) {
    setReactionTime();
  }
  if (!boxLocked) {
    // idle screen: keeps updating while waiting for a click
    unsigned long lastLcd = 0;
    while (!digitalRead(BUTTON_PIN)) {
      heaterCycle();
      if (millis() - lastLcd >= 500) {
        lastLcd = millis();
        showIdleScreen();
      }
      delay(1);
    }
    unsigned long held = idleHold(); // CHANGED: shows what letting go will do
    if (held >= LONG_PRESS_TIME) { // long press: redo the reaction setup
      setReactionTime();
      return;
    }
    if (held >= SKIP_PRESS_TIME && ALLOW_SENSOR_SKIP && sensorWarming()) { // NEW: 1-3 s hold skips the sensor wait
      skipSettling();
      return;
    }
    if (!bmeWorking || !heaterOn) { // don't lock until the breath test can actually run
      lcdLine(0, "Can't lock yet:");
      lcdLine(1, bmeWorking ? "sensor warming" : "sensor missing");
      delayWithHeater(2000);
      return;
    }
    lockServo();
  }
  while (true) { // box is locked: stay here until the tests pass
    lcdLine(0, "Box locked");
    lcdLine(1, "Click to unlock");
    switchDebouncedClick();
    reactionPassed = false;
    breathalyzerPassed = false;
    horizontalNystagmusPassed = false;
    testReactionTime();
    if (reactionPassed) {
      testNystagmus(); // eye test before the breath test, since using a breath test early will need recovery time
    }
    if (reactionPassed && horizontalNystagmusPassed) {
      testBreathalyzer();
    }
    if (reactionPassed && horizontalNystagmusPassed && breathalyzerPassed) break; // go to unlock
    for (int s = 10; s > 0; s--) { // countdown until retry
      lcdLine(0, "Test failed");
      lcdLine(1, "Retry in " + String(s) + "s");
      delayWithHeater(1000);
    }
  }
  unlockServo();
  lcdLine(0, "Unlocked!");
  lcdLine(1, "Take your item");
  delayWithHeater(3000);
}