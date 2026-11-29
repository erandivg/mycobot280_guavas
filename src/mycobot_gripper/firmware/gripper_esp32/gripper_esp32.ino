/*
  Gripper MG996R con ESP32 (servo en D18), sin librerías.
  Protocolo serial 115200 (línea terminada en \n):
    A<grados>  -> mueve a ese ángulo (0-180) en rampa.  A110 = abrir, A11 = cerrar
    ?          -> posición actual
  Respuestas: READY, OK <ang>, DONE <ang>, POS <ang>, ERR
*/
const int SERVO_PIN   = 18;
const int PWM_FREQ    = 50;     // Hz
const int PWM_RES     = 16;     // bits (0-65535)
const int MIN_US      = 500;    // pulso a 0°
const int MAX_US      = 2500;   // pulso a 180°
const int START_ANGLE = 110;    // arranca abierto
const int STEP_DEG    = 2;
const int STEP_MS     = 15;

int current = START_ANGLE;
int target  = START_ANGLE;
String buf;
unsigned long lastStep = 0;

void writeAngle(int ang) {
  int us = map(ang, 0, 180, MIN_US, MAX_US);
  uint32_t duty = (uint32_t)us * 65535UL / 20000UL;   // periodo de 20 ms
  ledcWrite(SERVO_PIN, duty);
}

void handle(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;
  if (cmd[0] == 'A') {
    target = constrain(cmd.substring(1).toInt(), 0, 180);
    Serial.print("OK "); Serial.println(target);
  } else if (cmd == "?") {
    Serial.print("POS "); Serial.println(current);
  } else {
    Serial.println("ERR");
  }
}

void setup() {
  Serial.begin(115200);
  ledcAttach(SERVO_PIN, PWM_FREQ, PWM_RES);
  writeAngle(current);
  delay(300);
  Serial.println("READY");
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { handle(buf); buf = ""; }
    else buf += c;
  }
  if (current != target && millis() - lastStep >= STEP_MS) {
    lastStep = millis();
    current += constrain(target - current, -STEP_DEG, STEP_DEG);
    writeAngle(current);
    if (current == target) { Serial.print("DONE "); Serial.println(current); }
  }
}
