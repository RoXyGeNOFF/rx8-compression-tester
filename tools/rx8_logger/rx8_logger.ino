/*
 * RX-8 ROTARY COMPRESSION — ДИАГНОСТИЧЕСКИЙ ЛОГГЕР v1
 *
 * Задача: снять СЫРЫЕ данные с датчика давления, без каких-либо
 * "калибровочных" коэффициентов. Это нужно, чтобы понять:
 *   - какая реально шкала у датчика (бар/вольт)
 *   - какая настоящая форма пика компрессии
 *   - сколько шума ловит стартер
 *   - не проседает ли питание 5 В при прокрутке
 *
 * Датчик: A0 (как в заводской прошивке). LCD не трогаем.
 *
 * Serial @ 250000 бод. Команды (один символ):
 *   c — CAL:   текстом V/бар + реальное AVCC. Для калибровки по манометру.
 *   s — SCOPE: бинарный стрим 5 кГц (осциллограмма прокрутки стартером)
 *   p — PINS:  поиск кнопки START (сканирует D2..D13)
 *   x — стоп
 */

const uint8_t PIN_SENSOR = A0;
const uint16_t SCOPE_HZ = 5000;          // 200 мкс на отсчёт
const uint32_t SCOPE_PERIOD_US = 1000000UL / SCOPE_HZ;

// Быстрое чтение АЦП. Предделитель 64 => такт АЦП 250 кГц => ~19 kSPS.
// (в заводской прошивке предделитель 128 => вдвое медленнее)
static inline uint16_t adcRead(uint8_t mux) {
  ADMUX = _BV(REFS0) | (mux & 0x0F);     // опора AVCC
  ADCSRA |= _BV(ADSC);
  while (ADCSRA & _BV(ADSC)) { }
  return ADC;
}

// Реальное напряжение питания: меряем внутренний источник 1.1 В относительно AVCC.
// Если AVCC "гуляет" при работе стартера — все ratiometric-замеры плывут.
float readAVcc() {
  ADMUX = _BV(REFS0) | 0x0E;             // 1.1V bandgap
  delay(3);                              // дать settling'у устаканиться
  adcRead(0x0E);                         // первый отсчёт выбрасываем
  uint32_t acc = 0;
  for (uint8_t i = 0; i < 16; i++) acc += adcRead(0x0E);
  float raw = acc / 16.0;
  return 1.1 * 1023.0 / raw;
}

char mode = 0;

void setup() {
  Serial.begin(250000);
  ADCSRA = _BV(ADEN) | _BV(ADPS2) | _BV(ADPS1);   // ADC on, предделитель 64
  pinMode(PIN_SENSOR, INPUT);
  Serial.println(F("# RX8 logger v1. Commands: c=cal s=scope p=pins x=stop"));
}

void doCal() {
  float avcc = readAVcc();
  uint32_t acc = 0;
  for (uint8_t i = 0; i < 64; i++) acc += adcRead(0);
  float adc = acc / 64.0;
  float v = adc * avcc / 1023.0;

  // ЧЕСТНОЕ давление: датчик 0.5-4.5 В = 0-200 psi, без подгонки
  float psi = (v - 0.5) * 50.0;
  float bar = psi * 0.0689476;
  // То же, но по ЗАВОДСКОЙ формуле (с множителем 2.34 и смещением +0.3)
  float bar_stock = bar * 2.34 + 0.3;

  Serial.print(F("ADC=")); Serial.print(adc, 1);
  Serial.print(F("  AVcc=")); Serial.print(avcc, 3);
  Serial.print(F("V  Vsens=")); Serial.print(v, 4);
  Serial.print(F("V | REAL=")); Serial.print(bar, 2);
  Serial.print(F("bar (")); Serial.print(psi, 1);
  Serial.print(F("psi)  stock_shows=")); Serial.print(bar_stock, 2);
  Serial.println(F("bar"));
}

// Бинарный стрим: 2 байта на отсчёт.
// Старший байт помечен битом 7 (=1), младший всегда < 0x80 — легко синхронизироваться.
void doScope() {
  static uint32_t next = 0;
  uint32_t now = micros();
  if ((int32_t)(now - next) < 0) return;
  next = now + SCOPE_PERIOD_US;

  uint16_t v = adcRead(0);
  Serial.write(0x80 | (v >> 7));
  Serial.write(v & 0x7F);
}

void doPins() {
  static uint16_t prev = 0;
  static bool first = true;
  uint16_t cur = 0;
  // D2..D13. A4/A5 не трогаем — там I2C-дисплей.
  for (uint8_t p = 2; p <= 13; p++) {
    if (first) pinMode(p, INPUT_PULLUP);
    if (digitalRead(p)) cur |= (1 << p);
  }
  if (first) { first = false; prev = cur; Serial.println(F("# PINS: нажми кнопку START")); return; }
  if (cur != prev) {
    for (uint8_t p = 2; p <= 13; p++) {
      if ((cur ^ prev) & (1 << p)) {
        Serial.print(F("PIN D")); Serial.print(p);
        Serial.println((cur & (1 << p)) ? F(" -> HIGH (отпущена)") : F(" -> LOW (НАЖАТА)"));
      }
    }
    prev = cur;
  }
  delay(5);
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'c' || c == 's' || c == 'p' || c == 'x') mode = c;
  }
  if (mode == 'c') { doCal(); delay(200); }
  else if (mode == 's') doScope();
  else if (mode == 'p') doPins();
}
