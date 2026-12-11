const unsigned long BAUD_RATE = 115200;
const size_t LINE_BUFFER_SIZE = 64;
const unsigned long ANALYSIS_DURATION_MS = 8000;

char lineBuffer[LINE_BUFFER_SIZE];
size_t lineLength = 0;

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

void finishAnalysis() {
  if (analysisFinished) {
    return;
  }

  analysisFinished = true;
  if (scoreSamples > 0) {
    int finalScore = (scoreTotal + scoreSamples / 2) / scoreSamples;
    Serial.printf("Analysis complete: Smoothness=%d/5 (%u samples)\n", finalScore, scoreSamples);
  } else {
    Serial.println("Analysis complete: not enough valid position data to score");
  }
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

void processLine() {
  lineBuffer[lineLength] = '\0';

  float x, y;
  if (sscanf(lineBuffer, "%f,%f", &x, &y) == 2) {
    if (x == -1.0f && y == -1.0f) {
      Serial.println("Tracking lost");
    } else if (!analysisFinished) {
      unsigned long currentTime = millis();
      if (!analysisStarted) {
        analysisStarted = true;
        analysisStartTime = currentTime;
        Serial.println("8-second analysis started");
      }

      if (currentTime - analysisStartTime >= ANALYSIS_DURATION_MS) {
        finishAnalysis();
      } else {
        int score = updateMotionScore(x);
        scoreTotal += score;
        scoreSamples++;
        Serial.printf("Received gaze: X=%.2f, Y=%.2f\n", x, y);
      }
    }
  } else {
    Serial.printf("Invalid data: %s\n", lineBuffer);
  }

  lineLength = 0;
}

void setup() {
  Serial.begin(BAUD_RATE);   // Native USB, shown as COM4
  Serial0.begin(BAUD_RATE);  // UART0, connected to the other USB port / COM3

  Serial.println("Listening for gaze data on UART0...");
}

void loop() {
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

    if (analysisStarted && !analysisFinished && millis() - analysisStartTime >= ANALYSIS_DURATION_MS) {
      finishAnalysis();
    }
  }
}
