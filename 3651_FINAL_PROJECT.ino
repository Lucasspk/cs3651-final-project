#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Adafruit_Sensor.h>
#include "Adafruit_BME680.h"

const int SERVO_PIN = 9;
const int RED_PIN = 18; // pins for the RGB led, don't need a blue pin since we only need red and green for the reaction test.
const int GREEN_PIN = 19;
int positionPercent = 0;
bool reactionSet = false;
bool reactionPassed = false; // vars for passed tests.
bool breathalyzerPassed = false;
bool horizontalNystagmusPassed = false;
const unsigned long MIN_REACTION_TIME = 100.0; // Almost noone has a reaction time under 100ms
const float MIN_HUM_RISE = 20.0; // var to check if the humidity doesn't rise by at least 15, then nobody blew into the breathalyzer.
const float ALCOHOL_RATIO = 0.10; // VOC drops to around 3-5% with alcohol in your breath vs 25% of its previous value without.
const unsigned long BLOW_TIME = 5000; // User breaths into the breathalyzer for 5 seconds.
const unsigned long SAMPLE_TIME = 3000; // BME680 VOC sensor is sampled for 3 seconds.
const int BREATH_ATTEMPTS = 3; // If humidity doesn't rise during test, then no breath was taken so it redoes up to 3 times.
const unsigned long WARMUP_TIME = 10UL * 60UL * 1000UL; // The VOC sensor needs around 10 minutes to fully warm up the heating element to stabalize its measurements.
const unsigned long STABLE_DEVIATION = 2.0; // If two measurements from the VOC sensor are within 2% of one another, then they are considered stable measurements.
const unsigned long RECOVERY_PERCENT = 90.0; // After each breath test, the sensor needs time to recover to its baseline. So we only test after it reaches 90% of the baseline.
const int BASELINE_CHANGED_SAMPLE_WINDOWS = 10; // If the VOC reading stabalizes for 10 30 second windows, then the baseline itself will change.
bool heaterOn = false; //checks if the heating element is active for the BME680
float lastVOCMeasurement = 0; // var to keep track of the last VOC reading
unsigned long warmupStart = 0; // var to keep the timestamp when the warmup started

LiquidCrystal_I2C lcd(0x27, 16, 2);
Adafruit_BME680 bme(&Wire);
bool bmeWorking = false;
void setup() {
  pinMode(19, OUTPUT); // GREEN LED pin (Reaction time)
  pinMode(21, INPUT); // Reaction time button
  pinMode(SERVO_PIN, OUTPUT);
  pinMode(RED_PIN, OUTPUT); // RED LED pin (reaction time)
  changeLED(false, false); // start with the LED off.
  Wire.begin(4, 5); // sda = 4, sdk = 5
  bmeWorking = bme.begin(0x77); // start bme
  lcd.init();          // Initialize the LCD
  lcd.backlight();     // Turn on the backlight

  Serial.begin(115200);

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
}
void switchDebouncedClick() { //waits for button to be pressed and released to prevent debounce.
  while (!digitalRead(21)) {
    delay(1);
  }
  delay(40);                             
  while (digitalRead(21)) { 
    delay(1); 
  }  
  delay(40);
}
void changeLED(bool red, bool green) {
  digitalWrite(RED_PIN, !red);
  digitalWrite(GREEN_PIN, !green);
}

// ------------------------------------------------------------------------------------------------
unsigned long avgReactionTime = 0;
void setReactionTime() {
  lcd.clear();
  lcd.setCursor(0, 0); 
  lcd.print("Click to start");
  switchDebouncedClick();
  lcd.clear();
  lcd.print("Testing avg reaction");
  unsigned long startTime; // Var to store the startTime of the LED
  digitalWrite(19, LOW); // intially set LED to low
  for (int i = 0; i < 5; i++) { // 5 trials taken to average reaction time
    lcd.setCursor(0, 1); 
    lcd.print("Trial: " + String(i+1) + "/5");
    changeLED(true, false); // set LED to red to make the user know they shouldn't press yet.
    delay(1000); // wait at least 1 second, random from 1-2.999 seconds.
    delay((uint32_t) random(2000));
    changeLED(false, true); // Turn LED on the first time
    startTime = millis(); // set startTime;
    while(!digitalRead(21)) {
      // do nothing, wait for input
    }
    avgReactionTime += millis() - startTime; // sum differences in time to avgReactionTime;
    digitalWrite(19, LOW);
  }
  changeLED(false, false); //turn off LED
  avgReactionTime /= 5; //actually average the reaction time;
  reactionSet = true; // set reactionSet to true so it doesn't run multiple times.
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Average Reaction:");
  lcd.setCursor(0, 1);
  lcd.print(String(avgReactionTime) + "ms");
  delay(4000);
  lcd.clear();
}
// ------------------------------------------------------------------------------------------------
void testReactionTime() {
  lcd.setCursor(0, 0); 
  lcd.print("Click to start");
  while(!digitalRead(21)){
    // do nothing
  }
  lcd.clear();
  lcd.print("Testing real reaction");
  unsigned long startTime; // Var to store the startTime of the LED
  unsigned long totalTime = 0; // Var to store the total reaction time
  changeLED(true, false); // set LED to red initially
  delay(1000); // wait at least 1 second, random from 1-2.999 seconds.
  delay((uint32_t) random(2000));
  changeLED(false, true); // change LED to green to let user know they can click
    startTime = millis(); // set startTime;
  while(!digitalRead(21)) {
      // do nothing, wait for input
  }
  totalTime = millis() - startTime;
  digitalWrite(19, LOW);
  delay(300);
  lcd.clear();
  if (totalTime <= (1.25 * avgReactionTime)) { // alcohol at legal limit slows ur reaction time by about 15-20%, so the test is passed if the reaction taken is less than 1.25*avgReactionTime.
    lcd.print("Passed reaction test!");
    reactionPassed = true;
    delay(2000);
  } else {
    lcd.print("Failed reaction test!");
    reactionPassed = false;
    delay(2000);

  }
  lcd.clear();
}
// ------------------------------------------------------------------------------------------------
void testBreathalyzer() {
  if (!bmeWorking) {

  }
}
// ------------------------------------------------------------------------------------------------
void testNystagmus() {
  // super implement later
}
// ------------------------------------------------------------------------------------------------
void lockServo() {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Locking...");
  positionPercent = 15;
  int pulseWidth = map(positionPercent, 0, 100, 1000, 2000);
  for (int i = 0; i < 100; i++) {
    digitalWrite(SERVO_PIN, HIGH);
    delayMicroseconds(pulseWidth);
  
    digitalWrite(SERVO_PIN, LOW);
  
    delayMicroseconds(20000 - pulseWidth);
  }
  lcd.clear();
}

void unlockServo() {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Unlocking...");
  positionPercent = 0;
  int pulseWidth = map(positionPercent, 0, 100, 1000, 2000);
  for (int i = 0; i < 100; i++) {
    digitalWrite(SERVO_PIN, HIGH);
    delayMicroseconds(pulseWidth);
  
    digitalWrite(SERVO_PIN, LOW);
  
    delayMicroseconds(20000 - pulseWidth);
  }
  lcd.clear();
}

bool senseGas(float &gasOhms, float &humidity) {
  if (!bme.performReading() || bme.gas_resistance == 0) return false;
  gasOhms = bme.gas_resistance;
  humidity = bme.humidity;
  return true;
}

void loop() {
  // setup raction time on startup once.
  if (!reactionSet) {
    setReactionTime();
  }
  // lcd says to put item inside and click to lock:
  lcd.setCursor(0,0);
  lcd.print("Put item in box");
  lcd.setCursor(0,1);
  lcd.print("Click to lock box");
  while(!digitalRead(21)) {
    // do nothing
  }
  lockServo(); // lock servo and set all tests to false
  reactionPassed = false;
  breathalyzerPassed = false;
  horizontalNystagmusPassed = false;
  lcd.print("Click to unlock");
  while(!digitalRead(21)) {
    // do nothing
  }
  testReactionTime();
  if (reactionPassed) { // if all pass then unlock box
    unlockServo();
  } else {
    delay(10000); // delay 10 seconds until u can try again.
  }
}