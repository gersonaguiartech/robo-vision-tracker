/*
 * Firmware Receptor Serial - Robô 4WD (LIMIAR / ECOSHUB)
 * Compatível com Arduino Uno + Ponte H L298N / L293D
 * Protocolo recebido via USB Serial (9600 bps):
 *   'F' -> Frente (Centro)
 *   'L' -> Virar à Esquerda
 *   'R' -> Virar à Direita
 *   'S' -> Parar motores
 */

const int ENA = 5;
const int IN1 = 6;
const int IN2 = 7;
const int IN3 = 8;
const int IN4 = 9;
const int ENB = 10;

int velocidadeBase = 165;

void setup() {
  Serial.begin(9600);
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENB, OUTPUT);
  parar();
}

void loop() {
  if (Serial.available() > 0) {
    char cmd = Serial.read();
    if (cmd == 'F') frente();
    else if (cmd == 'L') esquerda();
    else if (cmd == 'R') direita();
    else if (cmd == 'S') parar();
  }
}

void frente() {
  analogWrite(ENA, velocidadeBase);
  analogWrite(ENB, velocidadeBase);
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
}

void esquerda() {
  analogWrite(ENA, velocidadeBase * 0.45);
  analogWrite(ENB, velocidadeBase);
  digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
}

void direita() {
  analogWrite(ENA, velocidadeBase);
  analogWrite(ENB, velocidadeBase * 0.45);
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH);
}

void parar() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
}
