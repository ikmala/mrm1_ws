/*
 * MRM1 base firmware -- Arduino Mega + Cytron MDDS10 + PG36 encoders.
 *
 * Firmware ini TIDAK memakai micro-ROS. Jetson menjalankan node ROS 2
 * mega_mdds10_bridge.py dan berkomunikasi via USB serial /dev/ttyACM*.
 * Keuntungan: ringan, mudah di-debug, dan watchdog motor tetap aktif di Mega.
 *
 * MDDS10 harus di mode PWM Independent Both:
 * DIP 1,3,4,6 = ON | DIP 2,5,7,8 = OFF (10110100)
 *
 * Wiring kontrol:
 *   Mega D5  -> MDDS10 AN1  (PWM motor kiri)
 *   Mega D6  -> MDDS10 DIG1 (arah motor kiri)
 *   Mega D7  -> MDDS10 AN2  (PWM motor kanan)
 *   Mega D4  -> MDDS10 DIG2 (arah motor kanan)
 *   Mega GND -> MDDS10 GND
 * JANGAN hubungkan output +5V MDDS10 ke Mega bila Mega diberi USB.
 *
 * Wiring encoder quadrature:
 *   kiri  A/B -> D2/D3, kanan A/B -> D18/D19, GND bersama.
 *
 * Protokol dari Jetson:
 *   M <pwm_kiri> <pwm_kanan>\n    rentang -255..255
 *   Z\n                              reset penghitung encoder
 * Mega mengirim 20Hz:
 *   E <tick_kiri> <tick_kanan>\n
 */

const uint8_t PWM_LEFT = 5;
const uint8_t DIR_LEFT = 6;
const uint8_t PWM_RIGHT = 7;
const uint8_t DIR_RIGHT = 4;

const uint8_t ENC_LEFT_A = 2;
const uint8_t ENC_LEFT_B = 3;
const uint8_t ENC_RIGHT_A = 18;
const uint8_t ENC_RIGHT_B = 19;

// Ubah hanya bila arah mekanis motor terbalik pada test maju.
const bool INVERT_LEFT_MOTOR = false;
const bool INVERT_RIGHT_MOTOR = false;
// Ubah tanda bila tick encoder bergerak berlawanan dengan arah maju ROS.
const int8_t LEFT_ENCODER_SIGN = 1;
const int8_t RIGHT_ENCODER_SIGN = 1;

const unsigned long TELEMETRY_PERIOD_MS = 50;  // 20 Hz
const unsigned long COMMAND_TIMEOUT_MS = 600;  // stop bila Jetson putus

volatile int32_t ticksLeft = 0;
volatile int32_t ticksRight = 0;
volatile uint8_t lastLeftState = 0;
volatile uint8_t lastRightState = 0;

const int8_t QUADRATURE_TABLE[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

int leftPwm = 0;
int rightPwm = 0;
bool armed = false;
unsigned long lastCommandMs = 0;
unsigned long lastTelemetryMs = 0;
char lineBuffer[40];
uint8_t lineLength = 0;

void updateLeftEncoder() {
  const uint8_t state = (digitalRead(ENC_LEFT_A) << 1) | digitalRead(ENC_LEFT_B);
  ticksLeft += LEFT_ENCODER_SIGN * QUADRATURE_TABLE[(lastLeftState << 2) | state];
  lastLeftState = state;
}

void updateRightEncoder() {
  const uint8_t state = (digitalRead(ENC_RIGHT_A) << 1) | digitalRead(ENC_RIGHT_B);
  ticksRight += RIGHT_ENCODER_SIGN * QUADRATURE_TABLE[(lastRightState << 2) | state];
  lastRightState = state;
}

void writeMotor(uint8_t pwmPin, uint8_t dirPin, int value, bool inverted) {
  value = constrain(value, -255, 255);
  bool forward = value >= 0;
  if (inverted) forward = !forward;
  digitalWrite(dirPin, forward ? HIGH : LOW);
  analogWrite(pwmPin, abs(value));
}

void setMotors(int left, int right) {
  leftPwm = constrain(left, -255, 255);
  rightPwm = constrain(right, -255, 255);
  writeMotor(PWM_LEFT, DIR_LEFT, leftPwm, INVERT_LEFT_MOTOR);
  writeMotor(PWM_RIGHT, DIR_RIGHT, rightPwm, INVERT_RIGHT_MOTOR);
}

void stopMotors() {
  setMotors(0, 0);
}

void resetEncoders() {
  noInterrupts();
  ticksLeft = 0;
  ticksRight = 0;
  interrupts();
}

void processLine(char *line) {
  if (line[0] == 'M' || line[0] == 'm') {
    int left = 0;
    int right = 0;
    if (armed && sscanf(line + 1, "%d %d", &left, &right) == 2) {
      setMotors(left, right);
      lastCommandMs = millis();
    }
  } else if (line[0] == 'A' || line[0] == 'a') {
    // Hanya Jetson yang mengirim ini tepat sebelum perintah gerak pertama.
    // Saat boot/reset, motor selalu tetap terkunci di PWM nol.
    armed = true;
    stopMotors();
    lastCommandMs = millis();
    Serial.println(F("# motor armed"));
  } else if (line[0] == 'D' || line[0] == 'd') {
    armed = false;
    stopMotors();
    Serial.println(F("# motor disarmed"));
  } else if (line[0] == 'Z' || line[0] == 'z') {
    resetEncoders();
    Serial.println(F("# encoder reset"));
  } else if (line[0] == 'P' || line[0] == 'p') {
    Serial.println(F("# MRM1 Mega MDDS10 ready"));
  }
}

void readCommands() {
  while (Serial.available() > 0) {
    const char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (lineLength > 0) {
        lineBuffer[lineLength] = '\0';
        processLine(lineBuffer);
        lineLength = 0;
      }
    } else if (lineLength < sizeof(lineBuffer) - 1) {
      lineBuffer[lineLength++] = c;
    } else {
      lineLength = 0;
    }
  }
}

void publishEncoders() {
  int32_t left;
  int32_t right;
  noInterrupts();
  left = ticksLeft;
  right = ticksRight;
  interrupts();
  Serial.print(F("E "));
  Serial.print(left);
  Serial.print(' ');
  Serial.println(right);
}

void setup() {
  // Isi output latch LOW SEBELUM pin menjadi OUTPUT untuk menghindari pulse
  // sesaat ketika bootloader menyerahkan kontrol ke sketch.
  digitalWrite(PWM_LEFT, LOW);
  digitalWrite(DIR_LEFT, LOW);
  digitalWrite(PWM_RIGHT, LOW);
  digitalWrite(DIR_RIGHT, LOW);
  pinMode(PWM_LEFT, OUTPUT);
  pinMode(DIR_LEFT, OUTPUT);
  pinMode(PWM_RIGHT, OUTPUT);
  pinMode(DIR_RIGHT, OUTPUT);
  armed = false;
  stopMotors();

  pinMode(ENC_LEFT_A, INPUT_PULLUP);
  pinMode(ENC_LEFT_B, INPUT_PULLUP);
  pinMode(ENC_RIGHT_A, INPUT_PULLUP);
  pinMode(ENC_RIGHT_B, INPUT_PULLUP);
  lastLeftState = (digitalRead(ENC_LEFT_A) << 1) | digitalRead(ENC_LEFT_B);
  lastRightState = (digitalRead(ENC_RIGHT_A) << 1) | digitalRead(ENC_RIGHT_B);
  attachInterrupt(digitalPinToInterrupt(ENC_LEFT_A), updateLeftEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_LEFT_B), updateLeftEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_RIGHT_A), updateRightEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_RIGHT_B), updateRightEncoder, CHANGE);

  Serial.begin(115200);
  lastCommandMs = millis();
  Serial.println(F("# MRM1 Mega MDDS10 ROS firmware ready (DISARMED)"));
}

void loop() {
  readCommands();
  const unsigned long now = millis();

  if ((leftPwm != 0 || rightPwm != 0) && now - lastCommandMs > COMMAND_TIMEOUT_MS) {
    stopMotors();
    Serial.println(F("# watchdog stop"));
  }

  if (now - lastTelemetryMs >= TELEMETRY_PERIOD_MS) {
    lastTelemetryMs = now;
    publishEncoders();
  }
}
