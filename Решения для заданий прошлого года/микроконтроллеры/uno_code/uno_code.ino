#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define RED_LED 9
#define GREEN_LED 10

#define BUTTON 4
#define VRY A3

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define SCREEN_ADDRESS 0x3C

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

uint8_t button_click = 3;
uint8_t prev_value, curr_value = 1;

uint8_t joystick = 0;
uint8_t incomingBytes = 0;
unsigned long prevMillis, currMillis = 0;

int distances[3] = { 0 };

static int msg_length = 2000;
static uint8_t dist_range[2] = { 30, 70 };

// Инициализация дисплея
void init_disp() {
  if (!display.begin(SSD1306_SWITCHCAPVCC, SCREEN_ADDRESS)) {
    Serial.println(F("SSD1306 allocation failed"));
    while (true)
      ;
  }
  display.clearDisplay();
  display.display();
}

// Вывод сообщения на дсиплей
void write_message(bool show_msg, int dist[3]) {
  display.clearDisplay();
  display.setTextSize(2);
  display.setTextColor(SSD1306_WHITE);

  if (show_msg) {
    display.setCursor(0, 8);
    display.print(F("S1: "));
    display.println(dist[0]);
    display.print(F("S2: "));
    display.println(dist[1]);

    if (dist[1] > 0) {
      display.print(F("Depth:"));
      display.println(dist[2]);
    }

  } else {
    display.setCursor(35, 22);
    display.print(F("Start"));
  }
  display.display();
}

// Установка цвета на светодиод
void set_led(int r, int g) {
  digitalWrite(RED_LED, r);
  digitalWrite(GREEN_LED, g);
}

// Управление цветом светодиода в зависимости от расстояния
void led_control() {
  if (distances[1] == 0) {
    set_led(0, 0);
  } else if (distances[2] < dist_range[0]) {
    set_led(1, 0);
  } else if (distances[2] > dist_range[1]) {
    set_led(1, 1);
  } else {
    set_led(0, 1);
  }
}


void setup() {
  Serial.begin(9600);
  Wire.begin();
  init_disp();

  pinMode(RED_LED, OUTPUT);
  pinMode(GREEN_LED, OUTPUT);

  pinMode(BUTTON, INPUT_PULLUP);
}

void loop() {
// Чтение входящих данных
  if (Serial.available()) {
    incomingBytes = Serial.read();
  }

// Поулчение значений джойстика и их отправка 
  joystick = map(analogRead(VRY), 0, 1023, 0, 185);
  Serial.write(joystick);

  currMillis = millis();

// Вывод расстояний по нажатию кнопки
  curr_value = digitalRead(BUTTON);

  if (curr_value == 0 && prev_value == 1) {
    button_click++;
    if (button_click < 3) {
      distances[button_click - 1] = incomingBytes * 2;
      distances[2] = distances[1] - distances[0];
      write_message(true, distances);
    } else {
      for (int i = 0; i < 3; i++) {
        distances[i] = 0;
      }
      button_click = 0;
    }
    prevMillis = currMillis;
    led_control();
  }

// Вывод сообщения в начале цикла измерений
  if (button_click == 0) {
    if ((currMillis - prevMillis) <= msg_length) {
      write_message(false, distances);
    } else {
      write_message(true, distances);
    }
  }

  prev_value = curr_value;

  delay(15);
}
