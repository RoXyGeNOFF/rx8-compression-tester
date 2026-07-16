/*
 * =====================================================================
 *  ROTARY COMPRESSION TESTER  —  Mazda RX-8 (Renesis 13B-MSP)
 *  Честная версия. Никаких "подгоночных" множителей.
 * =====================================================================
 *
 *  ЖЕЛЕЗО (как в приборе):
 *    Arduino Nano (ATmega328P, старый загрузчик)
 *    Датчик давления 0.5-4.5 В = 0-200 psi, ratiometric  -> A0
 *    LCD 20x4 на I2C (PCF8574), адрес 0x27               -> A4/A5
 *    Кнопка сброса -> RESET платы (тара делается при старте)
 *
 *  ВАЖНО ПРО ПИТАНИЕ:
 *    Датчик и плата ОБЯЗАНЫ питаться от одного источника.
 *    Датчик ratiometric: его выход = Vs*(0.1 + 0.8*P/200).
 *    АЦП меряет долю от AVcc. Если Vs == AVcc, питание сокращается
 *    и его величина (4.7 В, 5.0 В, 5.4 В) на результат НЕ влияет.
 *    Если запитать датчик отдельно от платы — появится ошибка.
 *
 *  ЧТО ИЗМЕРЯЕТСЯ:
 *    Ротор делает оборот за 3 оборота эксцентрикового вала, и мимо
 *    свечного отверстия по очереди проходят 3 грани. Значит на каждый
 *    оборота вала приходится один импульс сжатия, а каждый 3-й импульс —
 *    это снова та же грань. Отсюда: RPM = 60000/интервал_между_пиками,
 *    а номер грани = номер_импульса % 3.
 *
 *  НОРМЫ MAZDA (при 250 об/мин, манометрические):
 *    норма 8.5 бар (120 psi) | минимум 6.9 бар (98.6 psi)
 *    разброс между гранями не более 1.5 бар
 *
 *  КОМАНДЫ ПО USB (Serial @ 250000):
 *    z — принудительная тара (ноль по атмосфере)
 *    s — SCOPE: бинарный стрим АЦП 5 кГц (осциллограмма прокрутки)
 *    r — повторно выдать последний результат
 */

#include <Wire.h>
#include <EEPROM.h>
#include <LiquidCrystal_I2C.h>

LiquidCrystal_I2C lcd(0x27, 20, 4);

// Кнопка сброса на корпусе: найдена на D2, замыкает на землю (активный LOW).
const uint8_t PIN_BUTTON = 2;

// ---------- КАЛИБРОВКА ----------
// Датчик ratiometric 0.5-4.5 В = 0..FS psi, т.е. FS на 0.8 полной шкалы АЦП.
// Ту же схему использует оригинал TR-01 (John Doss, 2017): у него датчик
// 150 psi и коэффициент 0.1840 psi/LSB = 150/(0.8*1023). У нас датчик 200 psi.
// Поменял датчик — правишь только эту строку.
const float SENSOR_FS_PSI = 200.0;
const float PSI_PER_LSB = SENSOR_FS_PSI / (0.8 * 1023.0);   // 0.2444 для 200 psi
const float BAR_PER_LSB = PSI_PER_LSB * 0.0689476;          // 0.016847

// Нормы Mazda
const float SPEC_STD    = 8.5;
const float SPEC_MIN    = 6.9;
const float SPEC_SPREAD = 1.5;

// Модель "давление здорового 13B Renesis в зависимости от оборотов прокрутки".
// Наклон ~0.02 бар/об, то есть примерно 1 бар на каждые 50 об/мин — эффект крупный,
// пренебрегать им нельзя. При 250 об/мин даёт 8.48 бар, что и есть норма Mazda.
const float RENESIS_A     = 0.019955;
const float RENESIS_B     = 3.493182;
const float RENESIS_AT250 = RENESIS_A * 250.0 + RENESIS_B;   // 8.4819

// Полоса, в которой приведение к 250 об/мин имеет смысл. Модель — линейная
// аппроксимация маздовского чарта, снятого вокруг 250; за краями она гадает.
// Внутри 190-300 множитель лежит в +16%/-10% — терпимо. Прежние 150-400 давали
// уже +31%/-26%, то есть модель перекраивала результат на треть. Вне полосы
// приведение не делаем вовсе: FACT показываем как есть, N250 гасим.
const float N250_RPM_MIN = 190.0;
const float N250_RPM_MAX = 300.0;

// Детектор импульса. Пороги низкие: убитую грань тоже надо увидеть
// (заводские 3.5 бар её просто теряли). Шум после медианы ~0.1 бар, так что 0.5 безопасно.
// Плюс, как в TR-01, импульс закрывается и по относительному спаду от вершины —
// это разделяет пики, даже если давление между ними не падает до нуля.
const float THRESH_HI   = 0.5;    // бар — импульс начался
const float THRESH_LO   = 0.25;   // бар — импульс кончился
const float PEAK_DROP   = 0.35;   // бар — спад от вершины = конец импульса (5 psi у TR-01)
const uint16_t END_TIMEOUT_MS = 3000;   // мс тишины (нет сильных пиков) = прокрутка закончилась
const uint8_t  MAX_PEAKS = 15;          // 5 оборотов (мин. 9 импульсов) — и слотов в памяти больше
const uint8_t  PER_FACE  = 8;
const uint8_t  MIN_PEAKS = 9;           // Racing Beat требует >=8 импульсов за прокрутку

// Две границы вместо одной — чёткое разделение "ожидание / замер", но без потери
// слабой грани. В памяти прибора нашлись слоты, где прокрутки не было вовсе, а шум
// чуть переваливал THRESH_HI=0.5 и писался как пики ~0.5 бар — забивали EEPROM,
// и режим "идёт измерение" не выключался, т.к. шумовые пики обновляли таймер конца.
//   PEAK_RECORD_MIN  — пик ниже НЕ пишем в замер (это шум), но купол ~1-2 бар
//                      (убитая грань) сохраняем, чтобы не прятать плохую компрессию.
//   PEAK_SUSTAIN_MIN — замер СТАРТУЕТ и ДЕРЖИТСЯ живым только сильными пиками.
//                      Остановил прокрутку — сильных пиков нет — замер закрывается.
//                      Это и есть граница между ожиданием и замером.
const float   PEAK_RECORD_MIN  = 1.0;   // бар — ниже это шум, в замер не идёт
// 1.2 бар — чтобы стартовал замер и на прокрутке РУКАМИ: на стенде она даёт ~1.5 бар
// по всем трём граням, и порог 2.5 её просто не пускал. Запас до сигнала 0.3 бар,
// до шума (0.25 бар размаха) — впятеро. Абсолютная цифра на руках с нормой Mazda
// не сравнима (она задана для 250 об/мин), но РАЗБРОС граней честен на любых
// оборотах: грани крутятся с одной скоростью через одни уплотнения.
const float   PEAK_SUSTAIN_MIN = 1.2;   // бар — только пик выше держит режим замера
const uint8_t MIN_PULSE_MS     = 3;     // мс — купол живёт дольше шумового всплеска
const uint16_t MEAS_MAX_MS     = 15000; // мс — жёсткий предел длительности замера

// Полоса допустимого нуля тары. Ноль ratiometric-датчика при атмосфере = 0.5 В =
// ~0.1*AVcc = ~95..109 отсчётов (Vcc 5.4..4.7 В). Виданные в памяти 75 и 312 —
// это тара по не устоявшемуся/оборванному датчику или под давлением; из-за неё
// весь замер уезжает и лезут ложные срабатывания. Такую тару НЕ принимаем.
const uint16_t ZERO_MIN        = 80;
const uint16_t ZERO_MAX        = 140;
const uint16_t ZERO_MAX_SPREAD = 20;    // ~0.34 бар — больше = шум/давление на датчике

// ---------- СОСТОЯНИЕ ----------
uint16_t zeroAdc = 102;          // ноль по атмосфере (тара)
float    peaks[MAX_PEAKS];
uint32_t peakTime[MAX_PEAKS];
uint8_t  nPeaks = 0;
bool     inPulse = false;
bool     armed = true;           // детектор готов ловить НОВЫЙ пик (после провала к нулю)
float    curPeak = 0;
uint32_t lastPeakMs = 0;
uint32_t measureStartMs = 0;     // когда начался текущий замер — для жёсткого капа
bool     measuring = false;
bool     haveResult = false;

float faceBar[3] = {0, 0, 0};
float resRpm = 0, resSpread = 0, resMin = 0, resMax = 0;

// --- Приведение к 250 об/мин ---
// Никакого "универсального" коэффициента: он у каждого мотора свой, потому что
// зависимость давления от оборотов задаётся утечками через уплотнения.
// Поэтому наклон dP/dRPM МЕРЯЕМ: копим замеры на разных оборотах и считаем регрессию.
// Крутизна наклона сама по себе — мера износа уплотнений.
struct Run { float rpm; float mean; };
const uint8_t MAX_RUNS = 6;
Run runs[MAX_RUNS];
uint8_t nRuns = 0;
float slope = 0;          // бар на об/мин
bool  haveSlope = false;
float n250[3] = {0, 0, 0};
bool  haveN250 = false;

// ---------- ПАМЯТЬ ЗАМЕРОВ (EEPROM, переживает выключение) ----------
// Пишем СЫРЬЁ, а не готовые цифры: отсчёты АЦП пиков, интервалы, ноль тары и форму
// самого высокого пика. По сырым данным замер можно пересчитать любой формулой
// и проверить, успевает ли датчик за пиком — по готовым числам это уже не восстановить.
//
// Раскладка слота (160 байт):
//   0    nPeaks
//   1-2  zeroAdc
//   3-4  rpm*10
//   5..64  пики: 15 x (uint16 отсчёт АЦП, uint16 интервал мс)
//   65..112 форма лучшего пика: 48 x uint8 (АЦП>>2), шаг 1 мс
const uint16_t EE_MAGIC_ADDR = 0;
const uint8_t  EE_HDR = 4;
const uint8_t  SLOT_SIZE = 116;
const uint8_t  MAX_SLOTS = 8;          // 4 + 8*116 = 932 из 1024 байт
const uint8_t  SHAPE_OFF = 5 + MAX_PEAKS * 4;   // форма лежит сразу за пиками
const uint8_t  SHAPE_LEN = 48;

uint8_t  shapeBuf[SHAPE_LEN];          // форма текущего импульса
uint8_t  shapeIdx = 0;
uint32_t shapeMs = 0;
uint8_t  bestShape[SHAPE_LEN];         // форма самого сильного пика замера
float    bestShapePeak = 0;

uint8_t eeCount() {
  if (EEPROM.read(0) != 'R' || EEPROM.read(1) != '8') return 0;
  uint8_t c = EEPROM.read(3);
  return (c > MAX_SLOTS) ? 0 : c;
}

void eeErase() {
  EEPROM.update(0, 'R'); EEPROM.update(1, '8');
  EEPROM.update(2, 1); EEPROM.update(3, 0);
  Serial.println(F("# память замеров очищена"));
}

void eeSave() {
  uint8_t c = eeCount();
  if (c >= MAX_SLOTS) { Serial.println(F("# ПАМЯТЬ ПОЛНА — замер не сохранён")); return; }
  uint16_t a = EE_HDR + (uint16_t)c * SLOT_SIZE;

  EEPROM.update(a, nPeaks);
  EEPROM.put(a + 1, zeroAdc);
  uint16_t r10 = (uint16_t)(resRpm * 10);
  EEPROM.put(a + 3, r10);
  for (uint8_t i = 0; i < MAX_PEAKS; i++) {
    uint16_t adc = 0, iv = 0;
    if (i < nPeaks) {
      adc = (uint16_t)(peaks[i] / BAR_PER_LSB + zeroAdc + 0.5);   // назад в отсчёты АЦП
      iv  = i ? (uint16_t)(peakTime[i] - peakTime[i - 1]) : 0;
    }
    EEPROM.put(a + 5 + i * 4, adc);
    EEPROM.put(a + 7 + i * 4, iv);
  }
  for (uint8_t i = 0; i < SHAPE_LEN; i++) EEPROM.update(a + SHAPE_OFF + i, bestShape[i]);

  EEPROM.update(0, 'R'); EEPROM.update(1, '8'); EEPROM.update(2, 1);
  EEPROM.update(3, c + 1);
  Serial.print(F("# замер сохранён в память, слот ")); Serial.println(c + 1);
}

void eeDump() {
  uint8_t c = eeCount();
  Serial.print(F("==== ПАМЯТЬ: замеров ")); Serial.print(c);
  Serial.print('/'); Serial.println(MAX_SLOTS);
  for (uint8_t s = 0; s < c; s++) {
    uint16_t a = EE_HDR + (uint16_t)s * SLOT_SIZE;
    uint8_t np = EEPROM.read(a);
    uint16_t z, r10;
    EEPROM.get(a + 1, z);
    EEPROM.get(a + 3, r10);
    Serial.print(F("\n--- замер ")); Serial.print(s + 1);
    Serial.print(F("  zeroAdc=")); Serial.print(z);
    Serial.print(F("  rpm=")); Serial.print(r10 / 10.0, 1);
    Serial.print(F("  пиков=")); Serial.println(np);
    Serial.println(F("i\tadc\tbar\tinterval_ms"));
    for (uint8_t i = 0; i < np && i < MAX_PEAKS; i++) {
      uint16_t adc, iv;
      EEPROM.get(a + 5 + i * 4, adc);
      EEPROM.get(a + 7 + i * 4, iv);
      Serial.print(i); Serial.print('\t');
      Serial.print(adc); Serial.print('\t');
      Serial.print(((int16_t)adc - (int16_t)z) * BAR_PER_LSB, 2); Serial.print('\t');
      Serial.println(iv);
    }
    Serial.println(F("форма лучшего пика (шаг 1 мс, бар):"));
    for (uint8_t i = 0; i < SHAPE_LEN; i++) {
      uint16_t v = (uint16_t)EEPROM.read(a + SHAPE_OFF + i) << 2;
      Serial.print(((int16_t)v - (int16_t)z) * BAR_PER_LSB, 2);
      Serial.print(i == SHAPE_LEN - 1 ? '\n' : ' ');
    }
  }
  Serial.println(F("==== конец ===="));
}

// ---------- АЦП ----------
static inline uint16_t adcRead() {
  ADCSRA |= _BV(ADSC);
  while (ADCSRA & _BV(ADSC)) { }
  return ADC;
}

// Медиана из 5 — убивает импульсные выбросы от стартера,
// но, в отличие от усреднения, не заваливает вершину пика.
// Окно 5 отсчётов ~0.3 мс, а пик живёт 20-30 мс — форма не страдает.
uint16_t med5(uint16_t *v) {
  uint16_t a[5];
  memcpy(a, v, sizeof(a));
  for (uint8_t i = 1; i < 5; i++) {
    uint16_t k = a[i];
    int8_t j = i - 1;
    while (j >= 0 && a[j] > k) { a[j + 1] = a[j]; j--; }
    a[j + 1] = k;
  }
  return a[2];
}

uint16_t ring[5];
uint8_t  ringIdx = 0;
bool     ringFull = false;

static inline float readBar() {
  ring[ringIdx] = adcRead();
  ringIdx = (ringIdx + 1) % 5;
  if (ringIdx == 0) ringFull = true;
  if (!ringFull) return 0;
  int16_t d = (int16_t)med5(ring) - (int16_t)zeroAdc;
  return d * BAR_PER_LSB;
}

// ---------- ТАРА ----------
// Ноль по атмосфере валидируем: и по уровню (0.5В-полка датчика = ~95..109
// отсчётов), и по разбросу (при давлении/шуме на датчике 256 отсчётов гуляют).
// Плохую тару НЕ принимаем — оставляем прежний ноль. Именно из-за принятого
// «на веру» кривого нуля (в памяти были 75 и 312) весь замер уезжал и лезли
// ложные срабатывания. Возвращает true, если ноль обновлён.
bool tare() {
  delay(50);                              // дать датчику устояться
  for (uint8_t i = 0; i < 16; i++) adcRead();   // выкинуть первые отсчёты

  uint32_t acc = 0;
  uint16_t lo = 1023, hi = 0;
  for (uint16_t i = 0; i < 256; i++) {
    uint16_t v = adcRead();
    acc += v;
    if (v < lo) lo = v;
    if (v > hi) hi = v;
    delayMicroseconds(200);
  }
  uint16_t mean = acc / 256;
  uint16_t spread = hi - lo;

  // Вердикт тары держим на экране принудительной паузой: вызывающий код сразу
  // за tare() рисует screenIdle(), и без задержки итог стирался в тот же миг —
  // в гараже без ноутбука было не узнать, принят ноль или нет.
  char buf[21];

  if (mean < ZERO_MIN || mean > ZERO_MAX || spread > ZERO_MAX_SPREAD) {
    Serial.print(F("# TARE ОТКЛОНЕНА: mean=")); Serial.print(mean);
    Serial.print(F(" spread=")); Serial.print(spread);
    Serial.print(F(" (жду ")); Serial.print(ZERO_MIN); Serial.print('-'); Serial.print(ZERO_MAX);
    Serial.print(F(", разброс<=")); Serial.print(ZERO_MAX_SPREAD);
    Serial.println(F("). Ноль прежний — проверь датчик/питание/давление на входе"));
    lcdLine(0, "  TARA OTKLONENA    ");
    snprintf(buf, sizeof(buf), "NOL:%u  RAZBROS:%u", mean, spread);
    lcdLine(1, buf);
    snprintf(buf, sizeof(buf), "ZHDU %u-%u RAZB<=%u", ZERO_MIN, ZERO_MAX, ZERO_MAX_SPREAD);
    lcdLine(2, buf);
    lcdLine(3, "  NOL PREZHNIY      ");
    delay(2500);
    return false;
  }
  zeroAdc = mean;
  Serial.print(F("# TARE zeroAdc=")); Serial.print(zeroAdc);
  Serial.print(F("  spread=")); Serial.println(spread);
  lcdLine(0, "      TARA OK       ");
  snprintf(buf, sizeof(buf), "NOL:%u  RAZBROS:%u", zeroAdc, spread);
  lcdLine(1, buf);
  lcdLine(2, "--------------------");
  lcdLine(3, "                    ");
  delay(1200);
  return true;
}

// ---------- LCD ----------
// Дисплей может быть обесточен (он питается от внешнего БП, а плата — от USB).
// Тогда I2C-шина "залипает" и Wire вешает всю программу намертво.
// Поэтому: таймаут на шину + работа без дисплея, если его не нашли.
bool hasLcd = false;

void lcdLine(uint8_t row, const char *s) {
  if (!hasLcd) { Serial.print(F("[LCD] ")); Serial.println(s); return; }
  lcd.setCursor(0, row);
  uint8_t n = 0;
  // Строго 20 символов: длиннее — обрезаем, иначе HD44780 перекинет хвост
  // на соседнюю строку и покажет кашу.
  while (s[n] && n < 20) { lcd.print(s[n]); n++; }
  for (; n < 20; n++) lcd.print(' ');
}

bool i2cPresent(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

// Восстановление залипшей I2C-шины.
// Дисплей запитан отдельно от платы, поэтому при перезагрузке Arduino посреди
// передачи он остаётся ждать тактов и держит SDA прижатой к земле. Шина мертва:
// дисплей "не находится", а заводская прошивка в этом месте вообще вешалась.
// Лечение: вручную подать импульсы на SCL, пока ведомый не досчитает байт
// и не отпустит SDA, затем выдать условие STOP.
bool i2cRecover() {
  pinMode(A4, INPUT_PULLUP);   // SDA
  pinMode(A5, INPUT_PULLUP);   // SCL
  delayMicroseconds(10);
  if (digitalRead(A4) == HIGH) return true;   // шина свободна

  Serial.println(F("# SDA прижата — восстанавливаю I2C"));
  for (uint8_t i = 0; i < 16 && digitalRead(A4) == LOW; i++) {
    pinMode(A5, OUTPUT); digitalWrite(A5, LOW);
    delayMicroseconds(10);
    pinMode(A5, INPUT_PULLUP);
    delayMicroseconds(10);
  }
  pinMode(A4, OUTPUT); digitalWrite(A4, LOW);   // STOP
  delayMicroseconds(10);
  pinMode(A5, INPUT_PULLUP);
  delayMicroseconds(10);
  pinMode(A4, INPUT_PULLUP);
  delayMicroseconds(10);
  return digitalRead(A4) == HIGH;
}

void screenIdle() {
  lcdLine(0, " ROTARY COMPRESSION ");
  lcdLine(1, "  MAZDA RX-8 / 13B  ");
  lcdLine(2, "--------------------");
  lcdLine(3, " KRUTITE STARTEROM  ");
}

// Живое давление в режиме ожидания. Нужно для ручной прокрутки и теста на утечки:
// довернул до максимума, остановился — и смотришь, падает давление или держится.
// MAX запоминается до сброса кнопкой.
float liveMax = 0;

void screenLive(float bar) {
  char buf[21], b1[8], b2[8];
  dtostrf(bar, 4, 2, b1);
  dtostrf(liveMax, 4, 2, b2);
  snprintf(buf, sizeof(buf), "P:%s MAX:%s BAR", b1, b2);
  lcdLine(3, buf);
}

void screenMeasuring() {
  lcdLine(0, " IDET IZMERENIE...  ");
  lcdLine(1, "                    ");
  lcdLine(2, "--------------------");
  lcdLine(3, " NE OTPUSKAY STARTER");
}

void screenResult() {
  char buf[21];
  char b1[8], b2[8], b3[8];

  dtostrf(faceBar[0], 3, 1, b1);
  dtostrf(faceBar[1], 3, 1, b2);
  dtostrf(faceBar[2], 3, 1, b3);
  snprintf(buf, sizeof(buf), "FACT:%s %s %s BAR", b1, b2, b3);
  lcdLine(0, buf);

  // Строка приведения. Гасим её с УКАЗАНИЕМ ПРИЧИНЫ: раньше здесь при любом
  // !haveN250 писалось "NUZHEN 2 ZAMER", хотя условие тут про обороты, а не про
  // число замеров (число замеров — это haveSlope, независимая вещь). Из-за этого
  // на стенде прибор при rpm=2857 требовал второй замер вместо того, чтобы сказать
  // правду про обороты.
  if (haveN250) {
    dtostrf(n250[0], 3, 1, b1);
    dtostrf(n250[1], 3, 1, b2);
    dtostrf(n250[2], 3, 1, b3);
    snprintf(buf, sizeof(buf), "N250:%s %s %s BAR", b1, b2, b3);
  } else if (resRpm < N250_RPM_MIN) {
    snprintf(buf, sizeof(buf), "N250: MALO OBOROTOV");
  } else {
    snprintf(buf, sizeof(buf), "N250: RPM VNE POLOSY");
  }
  lcdLine(1, buf);

  char br[8];
  dtostrf(resSpread, 3, 1, br);
  snprintf(buf, sizeof(buf), "RPM:%3d  RAZBROS:%s", (int)(resRpm + 0.5), br);
  lcdLine(2, buf);

  // Экран — только данные. Вердикты ("в норме", "низкая компрессия") сняты
  // намеренно: прибор меряет, диагноз ставит человек. Заключения остались в
  // Serial-логе, где рядом видно, из чего они сделаны.
  snprintf(buf, sizeof(buf), "PIKOV:%2d  PAMYAT:%d/%d", nPeaks, eeCount(), MAX_SLOTS);
  lcdLine(3, buf);
}

// ---------- РАЗБОР ЗАМЕРА ----------
float medianOf(float *v, uint8_t n) {
  for (uint8_t i = 1; i < n; i++) {
    float k = v[i]; int8_t j = i - 1;
    while (j >= 0 && v[j] > k) { v[j + 1] = v[j]; j--; }
    v[j + 1] = k;
  }
  return (n & 1) ? v[n / 2] : 0.5f * (v[n / 2 - 1] + v[n / 2]);
}

void finishMeasurement() {
  measuring = false;
  inPulse = false;                 // на случай капа по времени прямо посреди импульса
  armed = true;                    // к следующей прокрутке детектор снова готов
  if (nPeaks < MIN_PEAKS) {
    lcdLine(0, " MALO DANNYH        ");
    lcdLine(1, " NET IMPULSOV       ");
    lcdLine(2, "--------------------");
    lcdLine(3, " POVTORITE ZAMER    ");
    Serial.print(F("# too few peaks: ")); Serial.println(nPeaks);
    nPeaks = 0;
    return;
  }

  // Интервалы между импульсами. Один импульс = один оборот эксцентрикового вала.
  float iv[MAX_PEAKS];
  uint8_t nIv = 0;
  for (uint8_t i = 1; i < nPeaks; i++) iv[nIv++] = peakTime[i] - peakTime[i - 1];
  float ivCopy[MAX_PEAKS];
  memcpy(ivCopy, iv, sizeof(float) * nIv);
  float medIv = medianOf(ivCopy, nIv);
  resRpm = (medIv > 1) ? 60000.0 / medIv : 0;

  // Раскладываем пики по граням. Если импульс был пропущен (слабая грань не
  // добила до порога), интервал окажется кратно длиннее — сдвигаем индекс,
  // иначе все грани перепутаются.
  float fbuf[3][PER_FACE];
  uint8_t fcnt[3] = {0, 0, 0};
  uint8_t face = 0;
  fbuf[0][fcnt[0]++] = peaks[0];
  for (uint8_t i = 1; i < nPeaks; i++) {
    uint8_t skip = 1;
    if (medIv > 1) {
      float ratio = (float)(peakTime[i] - peakTime[i - 1]) / medIv;
      skip = (uint8_t)(ratio + 0.5f);
      if (skip < 1) skip = 1;
      if (skip > 3) skip = 3;
    }
    face = (face + skip) % 3;
    if (fcnt[face] < PER_FACE) fbuf[face][fcnt[face]++] = peaks[i];
  }

  // По каждой грани — медиана её пиков за все обороты (устойчиво к выбросам)
  for (uint8_t f = 0; f < 3; f++)
    faceBar[f] = fcnt[f] ? medianOf(fbuf[f], fcnt[f]) : 0;

  resMin = min(faceBar[0], min(faceBar[1], faceBar[2]));
  resMax = max(faceBar[0], max(faceBar[1], faceBar[2]));
  resSpread = resMax - resMin;
  haveResult = true;

  computeN250();
  eeSave();          // до обнуления nPeaks — пишем сырьё в EEPROM

  printResult();
  screenResult();
  nPeaks = 0;
}

// Наклон dP/dRPM по накопленным замерам. Нужны минимум 2 прокрутки,
// разнесённые по оборотам хотя бы на 20 об/мин — иначе регрессия ловит шум.
void computeN250() {
  // В пул регрессии берём ТОЛЬКО замеры из рабочей полосы. Иначе прокрутка руками
  // (~50 об/мин, ~1.5 бар) попадёт в ту же выборку, что и стартер (~250 об/мин,
  // ~8.5 бар), и наклон посчитается по прямой между двумя режимами, между которыми
  // зависимость заведомо не линейна. Получился бы уверенный, но выдуманный slope.
  if (nRuns < MAX_RUNS && resRpm >= N250_RPM_MIN && resRpm <= N250_RPM_MAX) {
    runs[nRuns].rpm  = resRpm;
    runs[nRuns].mean = (faceBar[0] + faceBar[1] + faceBar[2]) / 3.0;
    nRuns++;
  }

  haveSlope = false;
  if (nRuns >= 2) {
    float mnX = 0, mnY = 0;
    for (uint8_t i = 0; i < nRuns; i++) { mnX += runs[i].rpm; mnY += runs[i].mean; }
    mnX /= nRuns; mnY /= nRuns;
    float sxy = 0, sxx = 0, spanLo = 9999, spanHi = 0;
    for (uint8_t i = 0; i < nRuns; i++) {
      float dx = runs[i].rpm - mnX;
      sxy += dx * (runs[i].mean - mnY);
      sxx += dx * dx;
      spanLo = min(spanLo, runs[i].rpm);
      spanHi = max(spanHi, runs[i].rpm);
    }
    if (sxx > 1 && (spanHi - spanLo) >= 20) {
      slope = sxy / sxx;
      // Давление не может падать с ростом оборотов — отрицательный наклон это шум.
      // Сверху зажимаем на 0.05: раньше стояло 0.02, ровно на эталоне, и это убивало
      // саму диагностику износа — она ищет наклон КРУЧЕ эталонного (>0.028), а после
      // зажима на 0.02 такое значение было недостижимо, проверка не срабатывала
      // никогда. 0.05 бар/об — это 2.5 эталона, заведомо за пределами физики,
      // так что мусор по-прежнему отсекается, но износ теперь видно.
      if (slope < 0)     slope = 0;
      if (slope > 0.05)  slope = 0.05;
      haveSlope = true;
    }
  }

  // Приведение к 250 об/мин — по модели для 13B Renesis:
  //   P_ожид(rpm) = 0.019955*rpm + 3.493182   (давление здорового мотора на этих оборотах)
  //   N250 = FACT * P_ожид(250) / P_ожид(rpm)
  // Нормализация МУЛЬТИПЛИКАТИВНАЯ, а не аддитивная, и при 250 об/мин множитель
  // равен 1.00 — то есть на "правильных" оборотах она ничего не трогает.
  // Источник: калькулятор Foxed.ca, аппроксимирующий маздовский чарт 67U01X-023.
  // Модель линейная и справедлива только ВБЛИЗИ 250 об/мин. Вниз она не
  // экстраполируется: при rpm=0 она даёт 3.49 бар, хотя на неподвижном моторе
  // давление обязано падать до атмосферного. Ручная прокрутка (~50 об/мин) получила
  // бы множитель 1.9 и нарисованную из воздуха цифру — поэтому вне полосы честно
  // гасим N250, а FACT показываем как есть.
  if (resRpm >= N250_RPM_MIN && resRpm <= N250_RPM_MAX) {
    float expNow = RENESIS_A * resRpm + RENESIS_B;
    float k = RENESIS_AT250 / expNow;
    for (uint8_t f = 0; f < 3; f++) n250[f] = faceBar[f] * k;
    haveN250 = true;
  } else {
    haveN250 = false;   // обороты бредовые — приводить нечего
  }
}

void printResult() {
  Serial.println(F("---- RESULT ----"));
  // Сырые пики и интервалы. Проверка модели: один пик = один оборот вала,
  // значит при 250 об/мин интервал должен быть ~240 мс (а не ~80).
  Serial.println(F("peak# bar  interval_ms"));
  for (uint8_t i = 0; i < nPeaks; i++) {
    Serial.print(i); Serial.print('\t');
    Serial.print(peaks[i], 2); Serial.print('\t');
    if (i) Serial.println(peakTime[i] - peakTime[i - 1]); else Serial.println('-');
  }
  for (uint8_t f = 0; f < 3; f++) {
    Serial.print(F("face ")); Serial.print(f + 1);
    Serial.print(F(": ")); Serial.print(faceBar[f], 2);
    Serial.print(F(" bar / ")); Serial.print(faceBar[f] / 0.0689476, 1);
    Serial.println(F(" psi"));
  }
  if (haveN250) {
    for (uint8_t f = 0; f < 3; f++) {
      Serial.print(F("N250 face ")); Serial.print(f + 1);
      Serial.print(F(": ")); Serial.print(n250[f], 2); Serial.println(F(" bar"));
    }
  } else {
    Serial.println(F("N250: недоступно — обороты недостоверны"));
  }
  // Диагностика износа: наклон, измеренный по нескольким прокруткам, сравниваем
  // с эталонным 0.0200 бар/об. Круче эталона — уплотнения травят сильнее нормы.
  if (haveSlope) {
    Serial.print(F("slope измеренный: ")); Serial.print(slope, 4);
    Serial.print(F(" бар/об (эталон 0.0200) по ")); Serial.print(nRuns);
    Serial.println(F(" замерам"));
    if (slope > 0.028) Serial.println(F("  -> круче эталона: похоже на износ уплотнений"));
  } else {
    Serial.print(F("slope: не измерен (замеров: ")); Serial.print(nRuns);
    Serial.println(F(", нужна разница оборотов >=20)"));
  }
  Serial.print(F("rpm: "));    Serial.println(resRpm, 1);
  Serial.print(F("spread: ")); Serial.print(resSpread, 2); Serial.println(F(" bar"));
  Serial.print(F("min: "));    Serial.print(resMin, 2);    Serial.println(F(" bar"));
  Serial.println(F("spec: std 8.5 / min 6.9 / spread<=1.5 bar @250rpm"));
  if (resRpm < 200 || resRpm > 300)
    Serial.println(F("WARNING: rpm вне 200-300, по методике Mazda замер недействителен"));
  // Насыщение датчика: пик упёрся в ПОТОЛОК ДАТЧИКА => реальное давление выше шкалы.
  // Раньше здесь стояло 1000 отсчётов (15.1 бар) — столько датчик выдать не может
  // в принципе, и проверка не срабатывала ни разу. Потолок задаёт не АЦП, а сам
  // датчик: при полной шкале он отдаёт 4.5 В = 0.9*AVcc = 921 отсчёт = ровно 200 psi.
  const uint16_t SENSOR_CEIL_ADC = 921;
  float satBar = ((int16_t)SENSOR_CEIL_ADC - (int16_t)zeroAdc) * BAR_PER_LSB;
  if (resMax >= satBar) {
    Serial.print(F("WARNING: датчик в насыщении (пик >= "));
    Serial.print(satBar, 1);
    Serial.println(F(" бар = потолок 200 psi) — реальное давление выше шкалы"));
  }

  // ---- ЗАКЛЮЧЕНИЯ ----
  // Живут только здесь, на экран не выводятся: прибор показывает данные, диагноз
  // ставит человек. Зато тут рядом видно, из чего заключение сделано.
  Serial.println(F("---- ЗАКЛЮЧЕНИЕ ----"));
  if (!haveN250) {
    Serial.println(F("нормы Mazda заданы для 250 об/мин, привести не смогли —"));
    Serial.println(F("с нормой сравнивать нечего. Честны только FACT и разброс."));
  } else {
    float judge = min(n250[0], min(n250[1], n250[2]));
    if (judge < SPEC_MIN)             Serial.println(F("низкая компрессия: слабейшая грань ниже минимума 6.9 бар"));
    else if (judge < SPEC_STD)        Serial.println(F("допустимо: выше минимума 6.9, но не дотягивает до нормы 8.5 бар"));
    else                              Serial.println(F("в норме: слабейшая грань не ниже 8.5 бар"));
  }
  if (resSpread > SPEC_SPREAD) {
    Serial.print(F("разброс граней "));
    Serial.print(resSpread, 2);
    Serial.println(F(" бар > 1.5 — грани неравны, смотри слабейшую"));
  }
  Serial.println(F("----------------"));
}

// ---------- ОСЦИЛЛОГРАФ ----------
void scopeMode() {
  Serial.println(F("# SCOPE 5kHz, любой символ — стоп"));
  const uint32_t period = 200;   // мкс
  uint32_t next = micros();
  while (!Serial.available()) {
    while ((int32_t)(micros() - next) < 0) { }
    next += period;
    uint16_t v = adcRead();
    Serial.write(0x80 | (v >> 7));
    Serial.write(v & 0x7F);
  }
  while (Serial.available()) Serial.read();
  Serial.println();
  Serial.println(F("# SCOPE off"));
}

// ---------- ТЕСТ КНОПКИ ----------
// Диагностика по USB: ловим нажатия на D2 5 секунд. Если 0 нажатий, а плата при
// нажатии перезагружается (виден баннер) — кнопка на аппаратном RESET, а не на D2.
void buttonTest() {
  Serial.println(F("# ТЕСТ КНОПКИ D2 (5 сек): жми кнопку. Любой символ — стоп."));
  int prev = digitalRead(PIN_BUTTON);
  Serial.print(F("# сейчас D2 = "));
  Serial.println(prev == LOW ? F("LOW (нажата)") : F("HIGH (отпущена)"));
  uint8_t presses = 0;
  uint32_t end = millis() + 5000;
  while ((int32_t)(millis() - end) < 0 && !Serial.available()) {
    int now = digitalRead(PIN_BUTTON);
    if (now != prev) {
      if (now == LOW) { presses++; Serial.print(F("# нажатие ")); Serial.println(presses); }
      else            Serial.println(F("#   отпущена"));
      prev = now;
      delay(20);   // дебаунс
    }
  }
  while (Serial.available()) Serial.read();
  Serial.print(F("# поймано нажатий: ")); Serial.println(presses);
  if (presses == 0)
    Serial.println(F("# 0 => кнопка НЕ на D2: либо на RESET платы, либо не подключена/битая"));
}

// ---------- ОСНОВНОЕ ----------
void setup() {
  Serial.begin(250000);
  ADMUX  = _BV(REFS0);                              // AVcc, канал A0
  ADCSRA = _BV(ADEN) | _BV(ADPS2) | _BV(ADPS1);     // предделитель 64 => ~19 kSPS

  Serial.println(F("# RX-8 compression tester, honest build"));
  pinMode(PIN_BUTTON, INPUT_PULLUP);

  if (EEPROM.read(0) != 'R' || EEPROM.read(1) != '8') eeErase();
  Serial.print(F("# в памяти замеров: ")); Serial.print(eeCount());
  Serial.print('/'); Serial.print(MAX_SLOTS);
  Serial.println(F("   (d — выгрузить, e — стереть)"));

  i2cRecover();                       // сначала расклинить шину, потом искать дисплей
  Wire.begin();
  Wire.setWireTimeout(25000, true);   // 25 мс, сброс шины — иначе висим вечно
  uint8_t found = 0;
  for (uint8_t a = 0x20; a < 0x40; a++) if (i2cPresent(a)) { found = a; break; }
  if (found) {
    Serial.print(F("# LCD найден на 0x")); Serial.println(found, HEX);
    lcd = LiquidCrystal_I2C(found, 20, 4);
    lcd.init();
    lcd.backlight();
    lcd.clear();                      // смыть мусор, оставшийся на экране
    hasLcd = true;
  } else {
    Serial.println(F("# LCD НЕ найден — работаю через USB"));
  }

  lcdLine(0, " ROTARY COMPRESSION ");
  lcdLine(1, "   HONEST v1.0      ");
  lcdLine(2, "  TARIROVKA NULYA   ");
  lcdLine(3, "                    ");
  delay(300);
  tare();
  screenIdle();
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'z') { tare(); liveMax = 0; screenIdle(); }
    else if (c == 's') scopeMode();
    else if (c == 'r' && haveResult) printResult();
    else if (c == 'd') eeDump();
    else if (c == 'e') { eeErase(); screenIdle(); }
    else if (c == 'b') buttonTest();
  }

  // Кнопка: короткое нажатие — тара нуля и сброс замера.
  // Удержание больше 2 секунд — стереть память замеров (чтобы можно было
  // очистить прямо в гараже, без ноутбука).
  // Во время прокрутки игнорируем — случайное касание не должно убить замер.
  static uint32_t btnDown = 0;
  static bool btnHandled = false;
  bool pressed = (digitalRead(PIN_BUTTON) == LOW);
  if (pressed && !btnDown) { btnDown = millis(); btnHandled = false; }
  if (pressed && btnDown && !btnHandled && millis() - btnDown > 2000) {
    btnHandled = true;
    eeErase();
    lcdLine(0, "  PAMYAT OCHISHENA  ");
    lcdLine(1, "                    ");
    delay(700);
    screenIdle();
  }
  if (!pressed && btnDown) {
    uint32_t held = millis() - btnDown;
    btnDown = 0;
    if (!btnHandled && held > 40) {
      // Короткое нажатие теперь ВСЕГДА отзывчиво и ОТМЕНЯЕТ идущий замер.
      // Раньше стояло `&& !measuring` — и при «залипшем» замере (старый баг)
      // кнопка казалась мёртвой. Теперь она же — аварийный сброс.
      measuring = false; nPeaks = 0; inPulse = false; armed = true;
      haveResult = false; liveMax = 0;
      tare();
      screenIdle();
    }
  }

  float bar = readBar();

  // Датчик оборван/закорочен
  uint16_t raw = ring[(ringIdx + 4) % 5];
  if (raw > 1010 || raw < 10) {
    lcdLine(0, "  OSHIBKA DATCHIKA  ");
    lcdLine(1, "   PROVERTE SVYAZ   ");
    lcdLine(3, "                    ");
    delay(300);
    return;
  }

  // Детектор импульса с гистерезисом.
  // THRESH_HI/LO ловят и пишут ФОРМУ даже слабого купола, но старт/запись/удержание
  // замера решают уже по вершине импульса (PEAK_RECORD_MIN / PEAK_SUSTAIN_MIN).
  if (armed && !inPulse && bar > THRESH_HI) {
    inPulse = true;
    armed = false;                 // до следующего провала к нулю новый пик не берём
    curPeak = bar;
    shapeIdx = 0;                  // начинаем писать форму этого импульса
    shapeMs = millis();
  } else if (inPulse) {
    if (bar > curPeak) curPeak = bar;

    // Форма импульса: один отсчёт в миллисекунду. По ней потом видно, успевает ли
    // датчик за компрессией (резкий купол) или размазывает её (пологая экспонента).
    if (shapeIdx < SHAPE_LEN && millis() != shapeMs) {
      shapeMs = millis();
      shapeBuf[shapeIdx++] = (uint8_t)(ring[(ringIdx + 4) % 5] >> 2);
    }

    if (bar < THRESH_LO || bar < curPeak - PEAK_DROP) {
      inPulse = false;
      // Классифицируем закрытый импульс по вершине и длительности.
      bool longEnough = (shapeIdx >= MIN_PULSE_MS);
      bool isRecord   = longEnough && (curPeak >= PEAK_RECORD_MIN);
      bool isStrong   = longEnough && (curPeak >= PEAK_SUSTAIN_MIN);

      // Замер СТАРТУЕТ только на первом сильном куполе — одиночный шумовой всплеск
      // (0.5-0.6 бар) больше не запускает ложный замер и не забивает EEPROM.
      if (isStrong && !measuring) {
        measuring = true;
        nPeaks = 0;
        bestShapePeak = 0;
        measureStartMs = millis();
        lastPeakMs = millis();
        screenMeasuring();          // LCD трогаем только здесь — внутри замера молчит
      }

      if (measuring && isRecord && nPeaks < MAX_PEAKS) {
        peaks[nPeaks] = curPeak;
        peakTime[nPeaks] = millis();
        nPeaks++;
        if (curPeak > bestShapePeak) {   // храним форму самого сильного пика
          bestShapePeak = curPeak;
          memcpy(bestShape, shapeBuf, SHAPE_LEN);
        }
      }

      // Таймер конца прокрутки обновляет ТОЛЬКО сильный пик. Остановил прокрутку —
      // сильных пиков нет — через END_TIMEOUT_MS замер закрывается. Это и убирает
      // «залипание» в режиме измерения на шуме.
      if (measuring && isStrong) lastPeakMs = millis();

      memset(shapeBuf, 0, SHAPE_LEN);
    }
  }

  // Перевзвод детектора: новый пик разрешаем ТОЛЬКО после провала давления к нулю
  // (bar < THRESH_LO). Иначе спадающий фронт одного купола дробится порогом
  // PEAK_DROP на десяток фантомных «пиков» — в старом замере 3 так вышло 15 «пиков»
  // за 21 мс из одного импульса. Между гранями ротора давление реально падает к
  // атмосфере, так что для настоящей прокрутки это условие выполняется штатно.
  if (!inPulse && bar < THRESH_LO) armed = true;

  // Живое давление, пока замер не идёт. Обновляем только вне импульса и нечасто:
  // I2C-дисплей блокирует на десятки миллисекунд, а это как раз ширина пика.
  if (!measuring && !inPulse) {
    if (bar > liveMax) liveMax = bar;
    static uint32_t liveMs = 0;
    if (millis() - liveMs > 500) { liveMs = millis(); screenLive(bar); }
  }

  // Прокрутка закончилась: либо давно (END_TIMEOUT_MS) не было сильного пика,
  // либо замер тянется дольше жёсткого предела MEAS_MAX_MS — страховка от
  // зависшего «идёт измерение».
  if (measuring &&
      ((!inPulse && (millis() - lastPeakMs) > END_TIMEOUT_MS) ||
       (millis() - measureStartMs) > MEAS_MAX_MS))
    finishMeasurement();
}
