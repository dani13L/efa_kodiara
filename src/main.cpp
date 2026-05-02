#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>

struct MotorPins {
  uint8_t in1;
  uint8_t in2;
  uint8_t ch1;
  uint8_t ch2;
  const char *name;
};

MotorPins motors[] = {
    {13, 14, 0, 1, "Moteur 1"},
    {16, 17, 2, 3, "Moteur 2"},
    {18, 19, 4, 5, "Moteur 3"},
    {25, 26, 6, 7, "Moteur 4"},
};

enum class Direction {
  Coast,   // roue libre (IN1=0, IN2=0)
  Forward, // sens 1
  Reverse, // sens 2
  Brake    // frein electrique (IN1=1, IN2=1)
};

constexpr uint32_t PWM_FREQ_HZ = 20000;
constexpr uint8_t PWM_RES_BITS = 8; // duty 0..255
constexpr uint8_t TEST_SPEED = 200;
constexpr uint16_t RUN_TIME_MS = 1800;
constexpr uint16_t PAUSE_TIME_MS = 700;

// Speaker test (1 GPIO only)
constexpr uint8_t SPEAKER_PIN = 27;
constexpr uint16_t SPEAKER_HIGH_MS = 50;
constexpr uint16_t SPEAKER_LOW_MS = 200;

// LED test (2 GPIOs)
constexpr uint8_t LED_1_PIN = 2;
constexpr uint8_t LED_2_PIN = 4;
constexpr uint16_t LED_ON_MS = 500;
constexpr uint16_t LED_OFF_MS = 500;

// WiFi UDP control (short commands for low latency)
constexpr const char *AP_SSID = "EFA_ROBOT";
constexpr const char *AP_PASSWORD = "12345678"; // min 8 chars
constexpr uint16_t UDP_PORT = 4210;
constexpr uint16_t UDP_PACKET_MAX = 64;
constexpr uint16_t BATTERY_TELEMETRY_INTERVAL_MS = 2000;

// Mesure batterie (pack Li-ion 2S) via diviseur: R1=20k (haut), R2=10k (bas)
constexpr uint8_t BATTERY_ADC_PIN = 34;
constexpr float ADC_REF_VOLTAGE = 3.3f;
constexpr uint16_t ADC_MAX_READING = 4095;
constexpr float BATTERY_DIVIDER_RATIO = 3.0f; // (R1 + R2) / R2 = 30k/10k
constexpr float BATTERY_EMPTY_VOLTAGE = 6.0f; // 3.0V/cellule
constexpr float BATTERY_FULL_VOLTAGE = 8.4f;  // 4.2V/cellule
constexpr uint8_t BATTERY_AVG_SAMPLES = 12;

enum MotorIndex : uint8_t {
  FRONT_LEFT = 0,
  FRONT_RIGHT = 1,
  REAR_LEFT = 2,
  REAR_RIGHT = 3
};

enum class RobotMotion {
  MoveForward,
  MoveBackward,
  StrafeLeft,
  StrafeRight,
  RotateLeft,
  RotateRight,
  ForwardLeft,
  ForwardRight,
  BackwardLeft,
  BackwardRight,
  Brake,
  Stop
};

WiFiUDP udp;
char udpBuffer[UDP_PACKET_MAX];
uint8_t currentSpeed = TEST_SPEED;
uint8_t turnRatePercent = 50; // 0..100, 100 = virage tres serre
bool connectionBlinkActive = false;
bool blinkStateOn = false;
bool controllerConnected = false;
unsigned long lastBlinkToggleMs = 0;
unsigned long lastBatteryTelemetryMs = 0;
constexpr uint16_t CONNECTION_BLINK_MS = 180;
IPAddress lastControllerIp;
uint16_t lastControllerPort = 0;

float readBatteryVoltage() {
  uint32_t adcSum = 0;
  for (uint8_t i = 0; i < BATTERY_AVG_SAMPLES; ++i) {
    adcSum += static_cast<uint32_t>(analogRead(BATTERY_ADC_PIN));
    delayMicroseconds(350);
  }

  const float adcAverage = static_cast<float>(adcSum) / BATTERY_AVG_SAMPLES;
  const float adcVoltage = (adcAverage / ADC_MAX_READING) * ADC_REF_VOLTAGE;
  return adcVoltage * BATTERY_DIVIDER_RATIO;
}

uint8_t batteryVoltageToPercent(float batteryVoltage) {
  const float clampedVoltage =
      constrain(batteryVoltage, BATTERY_EMPTY_VOLTAGE, BATTERY_FULL_VOLTAGE);
  const float percentFloat =
      ((clampedVoltage - BATTERY_EMPTY_VOLTAGE) * 100.0f) /
      (BATTERY_FULL_VOLTAGE - BATTERY_EMPTY_VOLTAGE);
  return static_cast<uint8_t>(percentFloat + 0.5f);
}

void sendBatteryTelemetryTo(const IPAddress &ip, uint16_t port) {
  if (port == 0) {
    return;
  }

  const float batteryVoltage = readBatteryVoltage();
  const uint8_t batteryPercent = batteryVoltageToPercent(batteryVoltage);

  char payload[48];
  snprintf(payload, sizeof(payload), "BAT:%u,V:%.2f", batteryPercent, batteryVoltage);

  udp.beginPacket(ip, port);
  udp.write(reinterpret_cast<const uint8_t *>(payload), strlen(payload));
  udp.endPacket();

  Serial.printf("Telemetry -> %s:%u | %s\n", ip.toString().c_str(), port, payload);
}

uint8_t computeInnerWheelSpeed(uint8_t speed, uint8_t turnRatePct) {
  const uint8_t clampedTurn = constrain(turnRatePct, 0, 100);
  const uint16_t inner = (static_cast<uint16_t>(speed) * (100 - clampedTurn)) / 100;
  return static_cast<uint8_t>(inner);
}

void setDuty(const MotorPins &motor, uint8_t duty1, uint8_t duty2) {
  ledcWrite(motor.ch1, duty1);
  ledcWrite(motor.ch2, duty2);
}

void coastMotor(const MotorPins &motor) {
  setDuty(motor, 0, 0);
}

void forwardMotor(const MotorPins &motor, uint8_t speed) {
  setDuty(motor, speed, 0);
}

void reverseMotor(const MotorPins &motor, uint8_t speed) {
  setDuty(motor, 0, speed);
}

void brakeMotor(const MotorPins &motor, uint8_t strength) {
  setDuty(motor, strength, strength);
}

void setMotorDirection(const MotorPins &motor, Direction dir, uint8_t speed) {
  switch (dir) {
  case Direction::Coast:
    coastMotor(motor);
    break;
  case Direction::Forward:
    forwardMotor(motor, speed);
    break;
  case Direction::Reverse:
    reverseMotor(motor, speed);
    break;
  case Direction::Brake:
    brakeMotor(motor, speed);
    break;
  }
}

void runDirectionStep(const MotorPins &motor, Direction dir, const char *label,
                      uint8_t speed, uint16_t runTimeMs) {
  Serial.printf("=== %s : %s (vitesse=%u) ===\n", motor.name, label, speed);
  setMotorDirection(motor, dir, speed);
  delay(runTimeMs);
}

void testOneMotorDirections(const MotorPins &motor) {
  runDirectionStep(motor, Direction::Forward, "forward", TEST_SPEED, RUN_TIME_MS);
  runDirectionStep(motor, Direction::Coast, "coast", 0, PAUSE_TIME_MS);

  runDirectionStep(motor, Direction::Reverse, "reverse", TEST_SPEED, RUN_TIME_MS);
  runDirectionStep(motor, Direction::Coast, "coast", 0, PAUSE_TIME_MS);

  runDirectionStep(motor, Direction::Brake, "brake", TEST_SPEED, 600);
  runDirectionStep(motor, Direction::Coast, "coast", 0, PAUSE_TIME_MS);
}

void setupMotorPwm(const MotorPins &motor) {
  ledcSetup(motor.ch1, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcSetup(motor.ch2, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcAttachPin(motor.in1, motor.ch1);
  ledcAttachPin(motor.in2, motor.ch2);
  coastMotor(motor);
}

void testAllMotorsStopped() {
  for (const auto &motor : motors) {
    coastMotor(motor);
  }
}

void brakeAllMotors(uint8_t strength) {
  for (const auto &motor : motors) {
    brakeMotor(motor, strength);
  }
}

void setMotionLeds(bool accelerationOn, bool brakingOn) {
  if (connectionBlinkActive) {
    return;
  }
  digitalWrite(LED_2_PIN, accelerationOn ? HIGH : LOW); // LED acceleration
  digitalWrite(LED_1_PIN, brakingOn ? HIGH : LOW);      // LED freinage
}

void startConnectionBlink() {
  controllerConnected = false;
  connectionBlinkActive = true;
  blinkStateOn = false;
  lastBlinkToggleMs = millis();
  digitalWrite(LED_1_PIN, LOW);
  digitalWrite(LED_2_PIN, LOW);
}

void stopConnectionBlink() {
  controllerConnected = true;
  connectionBlinkActive = false;
  blinkStateOn = false;
  digitalWrite(LED_1_PIN, LOW);
  digitalWrite(LED_2_PIN, LOW);
}

void updateConnectionBlink() {
  if (!connectionBlinkActive) {
    return;
  }

  const unsigned long now = millis();
  if (now - lastBlinkToggleMs < CONNECTION_BLINK_MS) {
    return;
  }

  lastBlinkToggleMs = now;
  blinkStateOn = !blinkStateOn;
  digitalWrite(LED_1_PIN, blinkStateOn ? HIGH : LOW);
  digitalWrite(LED_2_PIN, blinkStateOn ? HIGH : LOW);
}

void setRobotMotion(RobotMotion motion, uint8_t speed) {
  switch (motion) {
  case RobotMotion::MoveForward:
    setMotionLeds(true, false);
    // Deplacement vertical avant.
    forwardMotor(motors[FRONT_LEFT], speed);
    forwardMotor(motors[FRONT_RIGHT], speed);
    forwardMotor(motors[REAR_LEFT], speed);
    forwardMotor(motors[REAR_RIGHT], speed);
    break;

  case RobotMotion::MoveBackward:
    setMotionLeds(true, false);
    // Deplacement vertical arriere.
    reverseMotor(motors[FRONT_LEFT], speed);
    reverseMotor(motors[FRONT_RIGHT], speed);
    reverseMotor(motors[REAR_LEFT], speed);
    reverseMotor(motors[REAR_RIGHT], speed);
    break;

  case RobotMotion::StrafeLeft:
    setMotionLeds(true, false);
    // Deplacement horizontal gauche (configuration mecanum/omni).
    reverseMotor(motors[FRONT_LEFT], speed);
    forwardMotor(motors[FRONT_RIGHT], speed);
    forwardMotor(motors[REAR_LEFT], speed);
    reverseMotor(motors[REAR_RIGHT], speed);
    break;

  case RobotMotion::StrafeRight:
    setMotionLeds(true, false);
    // Deplacement horizontal droite (configuration mecanum/omni).
    forwardMotor(motors[FRONT_LEFT], speed);
    reverseMotor(motors[FRONT_RIGHT], speed);
    reverseMotor(motors[REAR_LEFT], speed);
    forwardMotor(motors[REAR_RIGHT], speed);
    break;

  case RobotMotion::RotateLeft:
    setMotionLeds(true, false);
    // Rotation sur place vers la gauche.
    reverseMotor(motors[FRONT_LEFT], speed);
    reverseMotor(motors[REAR_LEFT], speed);
    forwardMotor(motors[FRONT_RIGHT], speed);
    forwardMotor(motors[REAR_RIGHT], speed);
    break;

  case RobotMotion::RotateRight:
    setMotionLeds(true, false);
    // Rotation sur place vers la droite.
    forwardMotor(motors[FRONT_LEFT], speed);
    forwardMotor(motors[REAR_LEFT], speed);
    reverseMotor(motors[FRONT_RIGHT], speed);
    reverseMotor(motors[REAR_RIGHT], speed);
    break;

  case RobotMotion::ForwardLeft:
    setMotionLeds(true, false);
    // Virage avant gauche: cote droit plus rapide que cote gauche.
    forwardMotor(motors[FRONT_LEFT], computeInnerWheelSpeed(speed, turnRatePercent));
    forwardMotor(motors[REAR_LEFT], computeInnerWheelSpeed(speed, turnRatePercent));
    forwardMotor(motors[FRONT_RIGHT], speed);
    forwardMotor(motors[REAR_RIGHT], speed);
    break;

  case RobotMotion::ForwardRight:
    setMotionLeds(true, false);
    // Virage avant droite: cote gauche plus rapide que cote droit.
    forwardMotor(motors[FRONT_LEFT], speed);
    forwardMotor(motors[REAR_LEFT], speed);
    forwardMotor(motors[FRONT_RIGHT], computeInnerWheelSpeed(speed, turnRatePercent));
    forwardMotor(motors[REAR_RIGHT], computeInnerWheelSpeed(speed, turnRatePercent));
    break;

  case RobotMotion::BackwardLeft:
    setMotionLeds(true, false);
    // Virage arriere gauche.
    reverseMotor(motors[FRONT_LEFT], computeInnerWheelSpeed(speed, turnRatePercent));
    reverseMotor(motors[REAR_LEFT], computeInnerWheelSpeed(speed, turnRatePercent));
    reverseMotor(motors[FRONT_RIGHT], speed);
    reverseMotor(motors[REAR_RIGHT], speed);
    break;

  case RobotMotion::BackwardRight:
    setMotionLeds(true, false);
    // Virage arriere droite.
    reverseMotor(motors[FRONT_LEFT], speed);
    reverseMotor(motors[REAR_LEFT], speed);
    reverseMotor(motors[FRONT_RIGHT], computeInnerWheelSpeed(speed, turnRatePercent));
    reverseMotor(motors[REAR_RIGHT], computeInnerWheelSpeed(speed, turnRatePercent));
    break;

  case RobotMotion::Brake:
    setMotionLeds(false, true);
    brakeAllMotors(speed);
    break;

  case RobotMotion::Stop:
    setMotionLeds(false, false);
    testAllMotorsStopped();
    break;
  }
}

void printUdpCommandHelp() {
  Serial.println("Commandes UDP (courtes):");
  Serial.println("  F  -> avance");
  Serial.println("  B  -> recule");
  Serial.println("  L  -> gauche");
  Serial.println("  R  -> droite");
  Serial.println("  G  -> rotation gauche");
  Serial.println("  H  -> rotation droite");
  Serial.println("  Q  -> avant-gauche");
  Serial.println("  E  -> avant-droite");
  Serial.println("  Z  -> arriere-gauche");
  Serial.println("  C  -> arriere-droite");
  Serial.println("  Txxx -> taux de virage 0..100 (ex: T70)");
  Serial.println("  Q70/E70/Z70/C70 -> virage direct pour cette commande");
  Serial.println("  K  -> freinage");
  Serial.println("  S  -> stop");
  Serial.println("  I / CONF -> attente connexion (LED clignotent)");
  Serial.println("  O / CONN -> connexion etablie (stop clignotement)");
  Serial.println("  Tant que O/CONN n'est pas recu, les autres commandes sont ignorees");
  Serial.println("  Vxxx -> vitesse 0..255 (ex: V180)");
  Serial.println("  P  -> envoi immediat batterie (BAT:x,V:y.yy)");
  Serial.println("  ?  -> aide");
}

void handleUdpCommand(const char *cmdRaw) {
  if (cmdRaw == nullptr || cmdRaw[0] == '\0') {
    return;
  }

  if (strcasecmp(cmdRaw, "CONF") == 0) {
    startConnectionBlink();
    Serial.println("Mode attente connexion actif.");
    return;
  }

  if (strcasecmp(cmdRaw, "CONN") == 0) {
    stopConnectionBlink();
    Serial.println("Connexion confirmee.");
    return;
  }

  // commandes ultra-courtes: 1ere lettre = action immediate
  const char cmd = toupper(static_cast<unsigned char>(cmdRaw[0]));
  const int value = atoi(cmdRaw + 1); // optionnel: ex Q70 ou T60

  // Verrou de securite: ignorer tout avant validation O/CONN.
  if (!controllerConnected && cmd != 'O' && cmd != 'I' && cmd != '?') {
    Serial.printf("Ignore (non connecte): %s\n", cmdRaw);
    return;
  }

  switch (cmd) {
  case 'F':
    setRobotMotion(RobotMotion::MoveForward, currentSpeed);
    break;
  case 'B':
    setRobotMotion(RobotMotion::MoveBackward, currentSpeed);
    break;
  case 'L':
    setRobotMotion(RobotMotion::StrafeLeft, currentSpeed);
    break;
  case 'R':
    setRobotMotion(RobotMotion::StrafeRight, currentSpeed);
    break;
  case 'G':
    setRobotMotion(RobotMotion::RotateLeft, currentSpeed);
    break;
  case 'H':
    setRobotMotion(RobotMotion::RotateRight, currentSpeed);
    break;
  case 'Q':
    if (cmdRaw[1] != '\0') {
      turnRatePercent = static_cast<uint8_t>(constrain(value, 0, 100));
    }
    setRobotMotion(RobotMotion::ForwardLeft, currentSpeed);
    break;
  case 'E':
    if (cmdRaw[1] != '\0') {
      turnRatePercent = static_cast<uint8_t>(constrain(value, 0, 100));
    }
    setRobotMotion(RobotMotion::ForwardRight, currentSpeed);
    break;
  case 'Z':
    if (cmdRaw[1] != '\0') {
      turnRatePercent = static_cast<uint8_t>(constrain(value, 0, 100));
    }
    setRobotMotion(RobotMotion::BackwardLeft, currentSpeed);
    break;
  case 'C':
    if (cmdRaw[1] != '\0') {
      turnRatePercent = static_cast<uint8_t>(constrain(value, 0, 100));
    }
    setRobotMotion(RobotMotion::BackwardRight, currentSpeed);
    break;
  case 'T':
    turnRatePercent = static_cast<uint8_t>(constrain(value, 0, 100));
    Serial.printf("Taux virage defini: %u%%\n", turnRatePercent);
    break;
  case 'K':
    setRobotMotion(RobotMotion::Brake, currentSpeed);
    break;
  case 'S':
    setRobotMotion(RobotMotion::Stop, 0);
    break;
  case 'I':
    startConnectionBlink();
    Serial.println("Mode attente connexion actif.");
    break;
  case 'O':
    stopConnectionBlink();
    Serial.println("Connexion confirmee.");
    break;
  case 'V': {
    int speed = atoi(cmdRaw + 1);
    speed = constrain(speed, 0, 255);
    currentSpeed = static_cast<uint8_t>(speed);
    Serial.printf("Vitesse definie: %u\n", currentSpeed);
    break;
  }
  case 'P':
    sendBatteryTelemetryTo(lastControllerIp, lastControllerPort);
    break;
  case '?':
    printUdpCommandHelp();
    break;
  default:
    Serial.printf("Commande inconnue: %s\n", cmdRaw);
    break;
  }
}

void setupWifiUdp() {
  WiFi.mode(WIFI_AP);
  const bool apOk = WiFi.softAP(AP_SSID, AP_PASSWORD);
  if (!apOk) {
    Serial.println("Echec demarrage AP WiFi.");
    return;
  }

  const IPAddress apIp = WiFi.softAPIP();
  udp.begin(UDP_PORT);

  Serial.println("\nWiFi AP actif (ESP32 partage la connexion locale):");
  Serial.printf("SSID: %s\n", AP_SSID);
  Serial.printf("PASS: %s\n", AP_PASSWORD);
  Serial.printf("IP ESP32: %s\n", apIp.toString().c_str());
  Serial.printf("UDP Port: %u\n", UDP_PORT);
  printUdpCommandHelp();
}

void runRobotMotionStep(RobotMotion motion, const char *label, uint8_t speed,
                        uint16_t runTimeMs) {
  Serial.printf("=== Robot : %s (vitesse=%u) ===\n", label, speed);
  setRobotMotion(motion, speed);
  delay(runTimeMs);
  setRobotMotion(RobotMotion::Stop, 0);
  delay(PAUSE_TIME_MS);
}

void testRobotMotions() {
  runRobotMotionStep(RobotMotion::MoveForward, "deplacement vertical avant",
                     TEST_SPEED, RUN_TIME_MS);
  runRobotMotionStep(RobotMotion::MoveBackward, "deplacement vertical arriere",
                     TEST_SPEED, RUN_TIME_MS);
  runRobotMotionStep(RobotMotion::StrafeLeft, "deplacement horizontal gauche",
                     TEST_SPEED, RUN_TIME_MS);
  runRobotMotionStep(RobotMotion::StrafeRight, "deplacement horizontal droite",
                     TEST_SPEED, RUN_TIME_MS);
}

void calibrateOneMotor(const MotorPins &motor) {
  Serial.printf("\n=== Calibration %s ===\n", motor.name);
  Serial.printf("%s -> AVANT (vitesse=%u)\n", motor.name, TEST_SPEED);
  forwardMotor(motor, TEST_SPEED);
  delay(RUN_TIME_MS);

  Serial.printf("%s -> STOP\n", motor.name);
  coastMotor(motor);
  delay(PAUSE_TIME_MS);

  Serial.printf("%s -> ARRIERE (vitesse=%u)\n", motor.name, TEST_SPEED);
  reverseMotor(motor, TEST_SPEED);
  delay(RUN_TIME_MS);

  Serial.printf("%s -> STOP\n", motor.name);
  coastMotor(motor);
  delay(PAUSE_TIME_MS);
}

void runCalibrationSequence() {
  for (const auto &motor : motors) {
    calibrateOneMotor(motor);
  }
}

void setupSpeaker() {
  pinMode(SPEAKER_PIN, OUTPUT);
  digitalWrite(SPEAKER_PIN, LOW);
}

void testSpeakerHighLow() {
  Serial.println("\n--- Test speaker: HIGH ---");
  digitalWrite(SPEAKER_PIN, HIGH);
  delay(SPEAKER_HIGH_MS);

  Serial.println("--- Test speaker: LOW ---");
  digitalWrite(SPEAKER_PIN, LOW);
  delay(SPEAKER_LOW_MS);
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\nRobot control via WiFi UDP + LED mouvement.");
  Serial.printf("LED 1: GPIO%u | LED 2: GPIO%u\n", LED_1_PIN, LED_2_PIN);

  for (const auto &motor : motors) {
    setupMotorPwm(motor);
  }
  testAllMotorsStopped();
  setupSpeaker();

  pinMode(LED_1_PIN, OUTPUT);
  pinMode(LED_2_PIN, OUTPUT);
  pinMode(BATTERY_ADC_PIN, INPUT);
  analogSetPinAttenuation(BATTERY_ADC_PIN, ADC_11db);
  digitalWrite(LED_1_PIN, LOW);
  digitalWrite(LED_2_PIN, LOW);

  // Demarrage en attente de confirmation controleur:
  // commandes de mouvement ignorees tant que O/CONN n'est pas recu.
  startConnectionBlink();

  setupWifiUdp();
}

void loop() {
  updateConnectionBlink();

  const int packetSize = udp.parsePacket();
  if (packetSize > 0) {
    lastControllerIp = udp.remoteIP();
    lastControllerPort = udp.remotePort();

    const int n = udp.read(udpBuffer, UDP_PACKET_MAX - 1);
    if (n > 0) {
      udpBuffer[n] = '\0';
      handleUdpCommand(udpBuffer);
    }
  }

  // Telemetrie reguliere vers l'application connectee.
  const unsigned long now = millis();
  if (controllerConnected && lastControllerPort != 0 &&
      (now - lastBatteryTelemetryMs >= BATTERY_TELEMETRY_INTERVAL_MS)) {
    sendBatteryTelemetryTo(lastControllerIp, lastControllerPort);
    lastBatteryTelemetryMs = now;
  }
}