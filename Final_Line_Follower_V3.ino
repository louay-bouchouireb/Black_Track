const int qtr[8] = {14, 26, 27, 25, 33, 32, 35, 34};

const int weight[8] = {-40, -30, -20, -10, 10, 20, 30, 40};
const int BitWeights[8] = {1, 2, 4, 8, 16, 32, 64, 128};

int BitWeightSum = 0;
int SensorAnalog[8];
int SensorDigital[8];

const int IN1 = 21;
const int IN2 = 5;
const int IN3 = 2;
const int IN4 = 4;
const int ENA = 19;
const int ENB = 15;

const int MIN_SPEED = 0;
const int MAX_SPEED = 230;

int base_speed = 200;
int turn_speed = 100;
int threshold = 2800;

float kp = 1.25;
float kd = 3.5;
float ki = 0.0;

float last_position = 0;
float previous_error = 0;
float integral = 0;
const float integral_limit = 10000;

bool line_detected = false;
bool was_line_detected = false;

unsigned long turn_end_time = 0;

// Remember the last direction where the line was seen.
enum Direction {
  SEARCH_LEFT,
  SEARCH_RIGHT
};

Direction lastSeen = SEARCH_LEFT;

// Function declarations
void reading_sensor();
float Line_Position();
float pid(float error);
void set_motors(float correction);
void stopm();
bool turn_back();
bool turn_left();
bool turn_right();
bool center_detected();
bool left_detected();
bool right_detected();

void setup() {
  // TB6612FNG STBY connected to GPIO12
  pinMode(12, OUTPUT);
  digitalWrite(12, HIGH);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);

  stopm();
}

void loop() {
  reading_sensor();
  float pos = Line_Position();

  // Recover if all sensors lose the line.
  if (!line_detected) {
    if (!turn_back()) {
      stopm();
      return;
    }

    reading_sensor();
    pos = Line_Position();

    if (!line_detected) {
      stopm();
      return;
    }

    previous_error = pos;
    turn_end_time = millis();
    integral = 0;
    was_line_detected = true;
  }
  // Sharp left turn (90 degrees)
  else if (
    BitWeightSum == 0b10000000 ||
    BitWeightSum == 0b11000000 ||
    BitWeightSum == 0b11100000 ||
    BitWeightSum == 0b11110000 ||
    BitWeightSum == 0b11111000 ||
    BitWeightSum == 0b01111000
  ) {
    stopm();

    if (!turn_left()) {
      stopm();
      return;
    }

    reading_sensor();
    pos = Line_Position();

    if (!line_detected) {
      stopm();
      return;
    }

    previous_error = pos;
    turn_end_time = millis();
    integral = 0;
    was_line_detected = true;
  }
  // Sharp right turn (90 degrees)
  else if (
    BitWeightSum == 0b00011111 ||
    BitWeightSum == 0b00001111 ||
    BitWeightSum == 0b00000111 ||
    BitWeightSum == 0b00000011 ||
    BitWeightSum == 0b00000001 ||
        BitWeightSum == 0b00011110

  ) {
    stopm();

    if (!turn_right()) {
      stopm();
      return;
    }

    reading_sensor();
    pos = Line_Position();

    if (!line_detected) {
      stopm();
      return;
    }

    previous_error = pos;
    turn_end_time = millis();
    integral = 0;
    was_line_detected = true;
  }

  float correction = pid(pos);
  set_motors(correction);
}
void reading_sensor() {
  for (int i = 0; i < 8; i++) {
    SensorAnalog[i] = analogRead(qtr[i]);

    SensorDigital[i] =
      (SensorAnalog[i] > threshold) ? 1 : 0;
  }
}

float Line_Position() {
  long sum = 0;
  int count = 0;

  BitWeightSum = 0;

  for (int i = 0; i < 8; i++) {
    // Remember the latest direction of line detection.
    if (SensorDigital[0] || SensorDigital[1]) {
      lastSeen = SEARCH_RIGHT;
    }

    if (SensorDigital[6] || SensorDigital[7]) {
      lastSeen = SEARCH_LEFT;
    }

    sum += (long)SensorDigital[i] * weight[i];
    count += SensorDigital[i];
    BitWeightSum += SensorDigital[i] * BitWeights[i];
  }

  if (count == 0) {
    line_detected = false;
    return last_position;
  }

  line_detected = true;
  last_position = (float)sum / count;

  return last_position;
}

float pid(float error) {
  if (line_detected) {
    integral += error;
  } else {
    integral = 0;
  }

  integral = constrain(
    integral, -integral_limit, integral_limit
  );

  if (line_detected && !was_line_detected) {
    previous_error = error;
  }

  float p = kp * error;
  float i_term = ki * integral;
  float d = kd * (error - previous_error);

  previous_error = error;
  was_line_detected = line_detected;

  return p + i_term + d;
}

void set_motors(float correction) {
  int speed = base_speed;
  unsigned long t = millis() - turn_end_time;
  if (t < 300) {
    int start_speed = base_speed / 2;
    speed = start_speed + (long)(base_speed - start_speed) * t / 300;
  }

  int left_speed = (int)(speed - correction);
  int right_speed = (int)(speed + correction);

  // PID tracking never commands reverse.
  left_speed = constrain(left_speed, MIN_SPEED, MAX_SPEED);
  right_speed = constrain(right_speed, MIN_SPEED, MAX_SPEED);

  // Left motor forward
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  analogWrite(ENA, left_speed);

  // Right motor forward
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  analogWrite(ENB, right_speed);
}

void stopm() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

bool center_detected() {
  return SensorDigital[3] || SensorDigital[4];
}

bool left_detected() {
  return SensorDigital[5] ||
         SensorDigital[6] ||
         SensorDigital[7];
}

bool right_detected() {
  return SensorDigital[0] ||
         SensorDigital[1] ||
         SensorDigital[2];
}

// Search in the remembered direction until any sensor
// detects the line.
bool turn_back() {
  if (lastSeen == SEARCH_LEFT) {
    // Rotate left
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    analogWrite(ENA, turn_speed);

    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    analogWrite(ENB, turn_speed);
  } else {
    // Rotate right
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    analogWrite(ENA, turn_speed);

    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
    analogWrite(ENB, turn_speed);
  }

  while (true) {
    reading_sensor();

    for (int i = 0; i < 8; i++) {
      if (SensorDigital[i] == 1) {
        stopm();
        return true;
      }
    }
  }
}

bool turn_left() {
  // Left motor backward, right motor forward
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  analogWrite(ENA, turn_speed);

  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  analogWrite(ENB, turn_speed);

  unsigned long start = millis();
  bool found = false;

  while (millis() - start < 3000) {
    reading_sensor();

    if (left_detected()) {
      found = true;
      break;
    }
  }

  if (found) {
    start = millis();

    while (millis() - start < 500) {
      reading_sensor();

      if (center_detected()) {
        stopm();
        return true;
      }
    }
  }

  stopm();
  return false;
}

bool turn_right() {
  // Left motor forward, right motor backward
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  analogWrite(ENA, turn_speed);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  analogWrite(ENB, turn_speed);

  unsigned long start = millis();
  bool found = false;

  while (millis() - start < 5000) {
    reading_sensor();

    if (right_detected()) {
      found = true;
      break;
    }
  }

  if (found) {
    start = millis();

    while (millis() - start < 500) {
      reading_sensor();

      if (center_detected()) {
        stopm();
        return true;
      }
    }
  }

  stopm();
  return false;
}
