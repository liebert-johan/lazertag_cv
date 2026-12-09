#include <Servo.h>
#include <Adafruit_NeoPixel.h>   // ленты мишеней (библиотека Adafruit NeoPixel)

Servo servoX, servoY;

const byte LASER_PIN = 8;
const byte PIN_X = 9;
const byte PIN_Y = 10;

// ===== ленты WS2812B =====
const byte LED_PIN = 6;                 // D6 -> (резистор 330 Ом) -> DIN первого куска
const byte LEDS_PER_TARGET = 5;         // ИЗМ v2: над каждой мишенью кусок из 5 LED (если реально по 1 диоду — поставь 1)
const byte N_TARGETS = 5;
// ИЗМ v2: какой кусок к какой мишени — теперь задаётся в Python (LED_OF_TARGET), скетч не перешивать.
// Здесь S<n> = n-й кусок по цепочке от D6 (0 = первый от Arduino).
byte ledBrightness = 40;                // 0..255, яркость (команда B<число>)
// ===== ИЗМ: горит только ТЕКУЩАЯ мишень =====
// 0 = цвет попадания держится, пока не выберешь другую мишень; >0 = через столько мс обратно
const unsigned long HIT_LIGHT_MS = 0;
int activeTarget = 0;                      // НОВОЕ: какой кусок горит (-1 = все погашены), команда S<n>
const byte COL_IDLE[3] = {0, 255, 200};    // ИЗМ v2: сначала БИРЮЗОВЫЙ (целься сюда)
const byte COL_HIT[3]  = {0, 255, 0};      // ИЗМ v2: при попадании ЗЕЛЁНЫЙ
unsigned long hitLightUntil[1] = {0};     // ИЗМ: таймер цвета попадания
Adafruit_NeoPixel strip(LEDS_PER_TARGET * N_TARGETS, LED_PIN, NEO_GRB + NEO_KHZ800);

const int START_X = 85;
const int START_Y = 105;

const int MIN_X = 50, MAX_X = 130;
const int MIN_Y = 60, MAX_Y = 120;

// плавный разгон и торможение
const unsigned long STEP_MS = 10;
const float MAX_STEP_DEG = 0.5;   // макс. 0.5° за 10 мс = 50 °/с
const float MIN_STEP_DEG = 0.05;  // самый маленький шаг у финиша
const float ACCEL_DEG    = 0.05;  // разгон
const float EASE         = 0.15;  // торможение

const byte SENSOR_PINS[5] = {A0, A1, A2, A3, A4};
const int HIT_THRESHOLD = 100;

float curX = START_X, curY = START_Y;
float goalX = START_X, goalY = START_Y;
float stepNow = 0;
bool attached = false;
bool needDone = false;
unsigned long lastStep = 0, lastSensor = 0;
unsigned long lastHit[5] = {0, 0, 0, 0, 0};
int baseVal[5];

char rxBuf[24];
byte rxLen = 0;
bool rxOverflow = false;

int toUs(float deg) {
  return 544 + (int)(deg * (2400.0 - 544.0) / 180.0 + 0.5);
}

void rebaseline() {                      // запомнить «фон» датчиков
  for (byte i = 0; i < 5; i++) {
    long sum = 0;
    for (byte k = 0; k < 10; k++) { sum += analogRead(SENSOR_PINS[i]); delay(3); }
    baseVal[i] = sum / 10;
  }
}

bool hitLit = false;                     // НОВОЕ: текущий кусок сейчас в цвете попадания

// ИЗМ: горит только кусок activeTarget (бирюзовый или зелёный), остальные погашены
void paintAll() {
  strip.clear();
  if (activeTarget >= 0 && activeTarget < N_TARGETS) {
    int first = activeTarget * LEDS_PER_TARGET;   // ИЗМ v2
    const byte* c = hitLit ? COL_HIT : COL_IDLE;
    for (byte j = 0; j < LEDS_PER_TARGET; j++) strip.setPixelColor(first + j, strip.Color(c[0], c[1], c[2]));
  }
  strip.setBrightness(ledBrightness);
  strip.show();
  // ИЗМ: фон датчиков запоминаем с ВЫКЛЮЧЕННЫМ лазером (~0.3 с), иначе будет ложный HIT
  bool laserWasOn = digitalRead(LASER_PIN);
  digitalWrite(LASER_PIN, LOW);
  delay(120);                            // дать свету устояться
  rebaseline();                          // смена цвета меняет засветку датчиков
  if (laserWasOn) digitalWrite(LASER_PIN, HIGH);
  unsigned long now = millis();          // НОВОЕ: сразу после перекраски не ловим HIT
  for (byte i = 0; i < 5; i++) lastHit[i] = now;
}

void parseLine(char* s) {
  if (s[0] == 'T') return;
  if (s[0] == 'S') {                     // НОВОЕ: S<n> — зажечь кусок n (бирюзовым), S-1 — погасить все
    int k = atoi(s + 1);
    activeTarget = (k >= 0 && k < N_TARGETS) ? k : -1;
    hitLit = false;
    hitLightUntil[0] = 0;
    paintAll();
    Serial.print(F("LIT "));
    Serial.println(activeTarget);
    return;
  }
  if (s[0] == 'H') {                     // НОВОЕ v2: H — попали, горящий кусок перекрасить (решает Python)
    if (activeTarget >= 0 && !hitLit) {
      hitLit = true;
      hitLightUntil[0] = HIT_LIGHT_MS ? (millis() + HIT_LIGHT_MS) | 1 : 0;
      paintAll();
    }
    return;
  }
  if (s[0] == 'B') { ledBrightness = constrain(atoi(s + 1), 0, 255); strip.setBrightness(ledBrightness); strip.show(); return; }
  char* comma = strchr(s, ',');
  if (!comma) return;
  *comma = 0;
  char *e1, *e2;
  double x = strtod(s, &e1);
  double y = strtod(comma + 1, &e2);
  if (e1 == s || e2 == comma + 1) return;
  while (*e2 == ' ') e2++;
  if (*e2 != 0) return;
  if (x < 0 || x > 180 || y < 0 || y > 180) return;

  goalX = constrain(round(x * 10) / 10.0, MIN_X, MAX_X);
  goalY = constrain(round(y * 10) / 10.0, MIN_Y, MAX_Y);
  needDone = true;

  if (!attached) {
    servoX.writeMicroseconds(toUs(curX));
    servoY.writeMicroseconds(toUs(curY));
    servoX.attach(PIN_X);
    servoY.attach(PIN_Y);
    attached = true;
  }
}

void setup() {
  Serial.begin(115200);

  pinMode(LASER_PIN, OUTPUT);            // ИЗМ: сначала пин лазера, потом лента
  digitalWrite(LASER_PIN, LOW);
  strip.begin();                         // ИЗМ: при старте горит первый кусок (Python потом пришлёт свой)
  paintAll();
  delay(200);
  rebaseline();                          // фон с включённой лентой, лазер выключен
  digitalWrite(LASER_PIN, HIGH);
  Serial.println(F("Ready"));
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      rxBuf[rxLen] = 0;
      if (!rxOverflow) parseLine(rxBuf);
      rxLen = 0;
      rxOverflow = false;
    } else if (c != '\r') {
      if (rxLen < sizeof(rxBuf) - 1) rxBuf[rxLen++] = c;
      else rxOverflow = true;
    }
  }

  unsigned long now = millis();

  if (attached && now - lastStep >= STEP_MS) {
    lastStep = now;
    float dx = goalX - curX;
    float dy = goalY - curY;
    float m = max(fabs(dx), fabs(dy));
    if (m > 0.001) {
      float brake = max(m * EASE, MIN_STEP_DEG);
      stepNow = min(stepNow + ACCEL_DEG, min(MAX_STEP_DEG, brake));
      if (stepNow >= m) {
        curX = goalX;
        curY = goalY;
      } else {
        curX += dx * stepNow / m;
        curY += dy * stepNow / m;
      }
      servoX.writeMicroseconds(toUs(curX));
      servoY.writeMicroseconds(toUs(curY));
    } else {
      stepNow = 0;
      if (needDone) {
        needDone = false;
        Serial.print(F("DONE "));
        Serial.print(lround(goalX * 10));
        Serial.print(',');
        Serial.println(lround(goalY * 10));
      }
    }
  }

  if (now - lastSensor >= 50) {
    lastSensor = now;
    for (byte i = 0; i < 5; i++) {
      if (abs(analogRead(SENSOR_PINS[i]) - baseVal[i]) > HIT_THRESHOLD &&
          now - lastHit[i] > 1000) {
        lastHit[i] = now;
        Serial.print(F("HIT:"));
        Serial.println(i);
        // ИЗМ v2: цвет здесь больше не меняем — Python пришлёт H (он знает, какой датчик у какой мишени)
        break;
      }
    }
  }

  // ИЗМ: если HIT_LIGHT_MS > 0 — по времени обратно бирюзовый
  if (hitLit && hitLightUntil[0] != 0 && (long)(millis() - hitLightUntil[0]) >= 0) {
    hitLightUntil[0] = 0;
    hitLit = false;
    paintAll();
  }
}
