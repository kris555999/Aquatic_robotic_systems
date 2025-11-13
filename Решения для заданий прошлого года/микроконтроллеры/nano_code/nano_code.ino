#include <Servo.h>

#define SERVO_PIN 9
#define TRIG_PIN 3
#define ECHO_PIN 4

Servo my_servo;

uint8_t incomingBytes = 0;

// Получение расстояния с УЗ-датчика
int get_distance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  float duration = pulseIn(ECHO_PIN, HIGH);
  float distance = (duration * .0343) / 2;
  return round(distance) / 2;
}

void setup() {
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  my_servo.attach(SERVO_PIN);
  Serial.begin(9600);
}

void loop() {
// Чтение входящих данных
  if (Serial.available()) {
    incomingBytes = Serial.read();
  }

// Запись значений на сервопривод
  my_servo.write(incomingBytes);

// Отправка расстояния
  Serial.write(get_distance());

  delay(5);
}