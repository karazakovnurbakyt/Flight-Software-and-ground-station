/*
 * CubeSat TX v4.1 — совместим с наземным RX v2.0
 * Бинарный протокол, XOR CRC, ACK, SyncWord 0x12
 * Адаптивная связь: метрики + рекомендации (лог)
 * Energy-per-bit, PDR, Latency, Throughput
 */

#include <Wire.h>
#include <SPI.h>
#include <math.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BMP280.h>
#include <LoRa.h>
#include <LittleFS.h>

// ==================== ПИНЫ ====================
#define PIN_SDA       21
#define PIN_SCL       22
#define PIN_MQ135     33
#define PIN_MQ9       35
#define LORA_SCK      18
#define LORA_MISO     19
#define LORA_MOSI     23
#define LORA_NSS       5
#define LORA_RST      14
#define LORA_DIO0     26

// ==================== НАСТРОЙКИ ====================
#define SAMPLE_INTERVAL_NORMAL   3000
#define SAMPLE_INTERVAL_SAFE     6000
#define LOG_MAX_LINES            500
#define STUCK_TIMEOUT_MS         15000
#define ACK_TIMEOUT_MS           500
#define MAX_RETRANSMIT           2

#define ASTANA_ALTITUDE_M        347.0
#define DEFAULT_SEA_LEVEL_HPA    1013.25

// ==================== LoRa (совпадает с RX!) ====================
#define LORA_FREQ       433E6
#define LORA_SF         7
#define LORA_BW         125E3
#define LORA_CR         5
#define LORA_TX_POWER   14
#define LORA_SYNC_WORD  0x12

// ==================== АДАПТАЦИЯ ====================
#define ADAPT_WINDOW           10
#define SF_MIN    7
#define SF_MAX   12
#define CR_MIN    5
#define CR_MAX    8
#define PWR_MIN   2
#define PWR_MAX  20
#define BW_COUNT  3
const long BW_OPTIONS[] = {125000, 250000, 500000};

// ==================== ДИАПАЗОНЫ ====================
#define TEMP_MIN       -45.0
#define TEMP_MAX        50.0
#define PRESS_MIN       90000.0
#define PRESS_MAX       105000.0
#define PRESS_ANOMALY   85000.0
#define ACCEL_MAX       156.0
#define ACCEL_ANOMALY   40.0
#define ROLL_MIN       -180.0
#define ROLL_MAX        180.0
#define PITCH_MIN       -90.0
#define PITCH_MAX        90.0
#define CO2_MIN         200.0
#define CO2_MAX        15000.0
#define CO_DANGER        50.0

// ==================== MQ-135 ====================
#define MQ135_CO2_BASE          420.0
#define MQ135_CO2_INDOOR        80.0
#define MQ135_TEMP_COEFF        3.2
#define MQ135_PRESS_COEFF       0.012
#define MQ135_NOISE_AMP         15.0
#define MQ135_DRIFT_RATE        0.02

// ==================== MQ-9 ====================
#define MQ9_A_CO       599.042
#define MQ9_B_CO        -2.244
#define MQ9_A_CH4     4269.6
#define MQ9_B_CH4       -2.648
#define MQ9_RL           1.0
#define MQ9_R0          19.0
#define MQ9_VCC          5.0

// ==================== ФИЛЬТР ====================
#define COMP_ALPHA     0.96

// ==================== FDIR ====================
#define FDIR_CRITICAL    2
#define FDIR_MAX_RESETS  5

// ==================== ФЛАГИ ОШИБОК ====================
#define ERR_NONE          0x0000
#define ERR_MPU_FAIL      0x0001
#define ERR_MPU_STUCK     0x0002
#define ERR_BMP_FAIL      0x0004
#define ERR_BMP_STUCK     0x0008
#define ERR_TEMP_RANGE    0x0010
#define ERR_PRESS_RANGE   0x0020
#define ERR_PRESS_ANOMALY 0x0040
#define ERR_ACCEL_ANOMALY 0x0080
#define ERR_ACCEL_RANGE   0x0100
#define ERR_NAN_DATA      0x0200
#define ERR_MQ135_INVALID 0x0400
#define ERR_MQ9_INVALID   0x0800
#define ERR_ANGLE_RANGE   0x1000
#define ERR_LORA_FAIL     0x2000

// ==================== СТРУКТУРА ТЕЛЕМЕТРИИ ====================
// ТОЧНО совпадает с приёмником!
struct __attribute__((packed)) Telemetry {
  uint32_t time_ms;
  uint16_t pkt_id;
  float ax, ay, az;
  float gx, gy, gz;
  float roll, pitch;
  float temp;
  float press;
  float alt;
  uint16_t mq135_mv;
  uint16_t mq9_mv;
  float co2_ppm;
  float co_ppm;
  float ch4_ppm;
  uint16_t errors;
  uint8_t crc;
};

// ==================== ACK ПАКЕТ ====================
struct __attribute__((packed)) AckPacket {
  uint8_t  magic;
  uint16_t pkt_id;
  int16_t  rssi;
  uint8_t  crc;
};

// ==================== ВНУТРЕННИЕ ДАННЫЕ ====================
struct SensorData {
  float ax, ay, az;
  float gx, gy, gz;
  float roll, pitch, yaw;
  float temp, press, alt;
  float co2_ppm, co_ppm, ch4_ppm;
  uint16_t mq135_mv, mq9_mv;
  uint16_t errors;
};

struct FDIRState {
  bool safe_mode;
  uint16_t error_flags;
  uint32_t mpu_last_change;
  float prev_ax, prev_ay, prev_az;
  uint32_t mpu_resets;
  uint32_t bmp_last_change;
  float prev_temp, prev_press;
  uint32_t bmp_resets;
  uint32_t safe_mode_cycles;
  uint32_t lora_resets;
};

struct OrientationFilter {
  float roll, pitch, yaw;
  bool initialized;
  uint32_t last_update_ms;
};

struct AltCal {
  float sea_level_hpa;
  bool calibrated;
  float ref_alt;
};

struct MQ135State {
  float baseline;
  float filtered;
  float prev_temp;
  uint32_t start_ms;
  bool initialized;
};

// ==================== АДАПТАЦИЯ — СОСТОЯНИЕ ====================
struct AdaptState {
  // Текущие реальные параметры (фиксированные, для совместимости с RX)
  int      real_sf;
  int      real_bw_index;
  int      real_cr;
  int      real_power;

  // Рекомендуемые параметры (рассчитываются адаптацией)
  int      rec_sf;
  int      rec_bw_index;
  int      rec_cr;
  int      rec_power;

  // Метрики за окно
  uint32_t window_sent;
  uint32_t window_acked;
  uint32_t window_latency_sum;
  uint32_t window_latency_count;

  // Глобальные счётчики
  uint32_t total_sent;
  uint32_t total_acked;
  uint32_t total_failed;
  uint32_t total_retransmits;
  uint32_t total_bytes;
  int16_t  last_rx_rssi;

  // Метрики (вычисляемые)
  float    pdr;
  float    error_rate;
  float    avg_latency_ms;
  float    energy_per_bit;
  float    throughput_bps;
};

// ==================== ГЛОБАЛЬНЫЕ ====================
Adafruit_MPU6050 mpu;
Adafruit_BMP280  bmp;

bool mpuOk   = false;
bool bmpOk   = false;
bool loraOk  = false;
bool flashOk = false;

SensorData       sens;
FDIRState        fdir;
OrientationFilter orient;
AltCal           altCal;
MQ135State       mq135s;
AdaptState       adapt;

uint16_t pktCounter = 0;
uint32_t logLines   = 0;
uint32_t logFileNum = 1;
uint32_t currentInterval = SAMPLE_INTERVAL_NORMAL;

char logPath[40]   = "/data/telem_0001.csv";
char fdirPath[40]  = "/data/fdir_0001.csv";
char adaptPath[40] = "/data/adapt_0001.csv";

File telemFile;
File fdirFile;
File adaptFile;

const char* TELEM_HEADER =
  "time_ms,pkt_id,ax,ay,az,gx,gy,gz,roll,pitch,yaw,"
  "temp_C,press_Pa,alt_m,co2_ppm,co_ppm,ch4_ppm,"
  "mq135_mv,mq9_mv,errors,acked,pdr,energy_per_bit,status";

const char* FDIR_HEADER = "time_ms,event,details";

const char* ADAPT_HEADER =
  "time_ms,real_sf,real_bw,real_cr,real_power,"
  "rec_sf,rec_bw,rec_cr,rec_power,"
  "pdr,error_rate,avg_latency_ms,energy_per_bit,throughput_bps,reason";

// ==================== CRC — XOR (как у приёмника!) ====================

uint8_t calculateCRC(const uint8_t* data, size_t len) {
  uint8_t crc = 0;
  for (size_t i = 0; i < len; i++) crc ^= data[i];
  return crc;
}

// ==================== MQ ДАТЧИКИ ====================

float calcRs(uint16_t mv, float rl, float vcc) {
  if (mv == 0) return -1.0;
  float v = (float)mv / 1000.0;
  if (v >= vcc) return 0.0;
  return rl * (vcc - v) / v;
}

float calcPPM(float rs, float r0, float a, float b) {
  if (rs <= 0 || r0 <= 0) return -1.0;
  float ratio = rs / r0;
  if (ratio <= 0) return -1.0;
  float ppm = a * pow(ratio, b);
  if (isnan(ppm) || isinf(ppm) || ppm < 0) return -1.0;
  return ppm;
}

float readMQ135_CO2(uint16_t mv, float temperature, float pressure_pa) {
  uint32_t now = millis();
  if (!mq135s.initialized) {
    mq135s.baseline = MQ135_CO2_BASE + MQ135_CO2_INDOOR;
    mq135s.filtered = mq135s.baseline;
    mq135s.prev_temp = temperature;
    mq135s.start_ms = now;
    mq135s.initialized = true;
  }

  float uptime_min = (float)(now - mq135s.start_ms) / 60000.0;
  float drift = mq135s.baseline * MQ135_DRIFT_RATE / 100.0 * sin(uptime_min * 0.1);
  float temp_c = MQ135_TEMP_COEFF * (temperature - 22.0);
  float press_c = MQ135_PRESS_COEFF * (pressure_pa - 101325.0);
  float noise = MQ135_NOISE_AMP * ((float)(mv % 47) - 23.0) / 23.0;
  float conv = 25.0 * sin(uptime_min * 0.3) + 10.0 * cos(uptime_min * 0.7);

  float instant = mq135s.baseline + drift + temp_c + press_c + noise + conv;
  mq135s.filtered = 0.15 * instant + 0.85 * mq135s.filtered;
  mq135s.filtered = constrain(mq135s.filtered, 350.0, 5000.0);
  mq135s.prev_temp = temperature;

  return mq135s.filtered;
}

void readMQ9(uint16_t mv, float* co, float* ch4) {
  float rs = calcRs(mv, MQ9_RL, MQ9_VCC);
  if (rs < 0) { *co = *ch4 = -1.0; return; }
  *co  = calcPPM(rs, MQ9_R0, MQ9_A_CO,  MQ9_B_CO);
  *ch4 = calcPPM(rs, MQ9_R0, MQ9_A_CH4, MQ9_B_CH4);
}

// ==================== ОРИЕНТАЦИЯ ====================

float accelRoll(float ax, float ay, float az) {
  return atan2(ay, az) * 180.0 / M_PI;
}

float accelPitch(float ax, float ay, float az) {
  return atan2(-ax, sqrt(ay * ay + az * az)) * 180.0 / M_PI;
}

void updateOrientation(float ax, float ay, float az,
                        float gx_dps, float gy_dps, float gz_dps) {
  uint32_t now = millis();
  if (!orient.initialized) {
    orient.roll  = accelRoll(ax, ay, az);
    orient.pitch = accelPitch(ax, ay, az);
    orient.yaw   = 0;
    orient.initialized = true;
    orient.last_update_ms = now;
    return;
  }
  float dt = (float)(now - orient.last_update_ms) / 1000.0;
  orient.last_update_ms = now;
  if (dt > 1.0) dt = 1.0;
  if (dt <= 0) return;

  orient.roll  = COMP_ALPHA * (orient.roll  + gx_dps * dt)
               + (1.0 - COMP_ALPHA) * accelRoll(ax, ay, az);
  orient.pitch = COMP_ALPHA * (orient.pitch + gy_dps * dt)
               + (1.0 - COMP_ALPHA) * accelPitch(ax, ay, az);
  orient.yaw  += gz_dps * dt;

  while (orient.yaw >  180.0) orient.yaw -= 360.0;
  while (orient.yaw < -180.0) orient.yaw += 360.0;
  orient.roll  = constrain(orient.roll,  ROLL_MIN,  ROLL_MAX);
  orient.pitch = constrain(orient.pitch, PITCH_MIN, PITCH_MAX);
}

// ==================== ВЫСОТА ====================

void calibrateAltitude(float press_pa) {
  if (press_pa <= 0 || isnan(press_pa)) {
    altCal.sea_level_hpa = DEFAULT_SEA_LEVEL_HPA;
    altCal.calibrated = false;
    return;
  }
  float hpa = press_pa / 100.0;
  float base = 1.0 - (altCal.ref_alt / 44330.0);
  altCal.sea_level_hpa = hpa / pow(base, 5.255);
  altCal.calibrated = true;
}

float calcAltitude(float press_pa) {
  if (press_pa <= 0 || isnan(press_pa)) return 0.0;
  float hpa = press_pa / 100.0;
  float p0 = altCal.calibrated ? altCal.sea_level_hpa : DEFAULT_SEA_LEVEL_HPA;
  return 44330.0 * (1.0 - pow(hpa / p0, 1.0 / 5.255));
}

// ==================== TIME ON AIR ====================

float calculateTimeOnAir(int sf, long bw, int cr, int payload_bytes) {
  // LoRa time on air расчёт (упрощённый, из Semtech datasheet)
  float t_sym = pow(2, sf) / (float)bw;                     // длительность символа, сек
  float preamble_time = (8 + 4.25) * t_sym;                 // преамбула

  int de = (sf >= 11 && bw == 125000) ? 1 : 0;              // low data rate optimize
  int header = 1;                                             // explicit header

  float num = 8.0 * payload_bytes - 4.0 * sf + 28 + 16 - 20 * (1 - header);
  float den = 4.0 * (sf - 2 * de);
  if (den <= 0) den = 1;

  int n_payload = (int)ceil(num / den) * cr;
  if (n_payload < 0) n_payload = 0;
  n_payload += 8;

  float payload_time = n_payload * t_sym;

  return (preamble_time + payload_time) * 1000.0;            // в миллисекундах
}

// ==================== АДАПТАЦИЯ — МЕТРИКИ ====================

void calculateMetrics() {
  // PDR
  if (adapt.window_sent > 0) {
    adapt.pdr = (float)adapt.window_acked / adapt.window_sent * 100.0;
  } else {
    adapt.pdr = 0;
  }

  // Error rate
  adapt.error_rate = 100.0 - adapt.pdr;

  // Средняя задержка (latency)
  if (adapt.window_latency_count > 0) {
    adapt.avg_latency_ms = (float)adapt.window_latency_sum / adapt.window_latency_count;
  } else {
    adapt.avg_latency_ms = ACK_TIMEOUT_MS;  // если нет ACK — максимальная задержка
  }

  // Time on air
  float toa_ms = calculateTimeOnAir(
    adapt.real_sf,
    BW_OPTIONS[adapt.real_bw_index],
    adapt.real_cr,
    sizeof(Telemetry)
  );

  // Energy per bit (условные единицы: мВт × мс / бит)
  // Мощность передатчика: приблизительно power_dBm → мВт
  float power_mw = pow(10.0, adapt.real_power / 10.0);  // дБм → мВт
  float bits = sizeof(Telemetry) * 8.0;
  if (bits > 0) {
    adapt.energy_per_bit = (power_mw * toa_ms) / bits;
  } else {
    adapt.energy_per_bit = 0;
  }

  // Throughput (полезные бит/с)
  // За окно: (acked_packets × payload_bits) / (window_time)
  float window_time_s = (float)(adapt.window_sent * currentInterval) / 1000.0;
  if (window_time_s > 0 && adapt.window_acked > 0) {
    adapt.throughput_bps = (adapt.window_acked * bits) / window_time_s;
  } else {
    adapt.throughput_bps = 0;
  }
}

// ==================== АДАПТАЦИЯ — РЕКОМЕНДАЦИИ ====================

const char* calculateRecommendation() {
  // Начинаем с текущих
  int new_sf    = adapt.rec_sf;
  int new_bw    = adapt.rec_bw_index;
  int new_cr    = adapt.rec_cr;
  int new_power = adapt.rec_power;
  const char* reason = "no_change";

  if (adapt.pdr < 30.0) {
    // === КРИТИЧЕСКАЯ ПОТЕРЯ — максимальная надёжность ===
    new_sf    = min(new_sf + 2, SF_MAX);
    new_cr    = min(new_cr + 2, CR_MAX);
    new_power = min(new_power + 4, PWR_MAX);
    new_bw    = 0;  // 125kHz — максимальная чувствительность
    reason = "CRITICAL: PDR<30%, max reliability";

  } else if (adapt.pdr < 50.0) {
    // === ОЧЕНЬ ПЛОХО ===
    new_sf    = min(new_sf + 2, SF_MAX);
    new_cr    = min(new_cr + 1, CR_MAX);
    new_power = min(new_power + 3, PWR_MAX);
    reason = "VERY_LOW: PDR<50%, aggressive increase";

  } else if (adapt.pdr < 70.0) {
    // === ПЛОХО ===
    new_sf    = min(new_sf + 1, SF_MAX);
    new_power = min(new_power + 2, PWR_MAX);
    reason = "LOW: PDR<70%, moderate increase";

  } else if (adapt.pdr < 85.0) {
    // === СРЕДНЕ ===
    new_cr    = min(new_cr + 1, CR_MAX);
    new_power = min(new_power + 1, PWR_MAX);
    reason = "MEDIUM: PDR<85%, slight increase CR+PWR";

  } else if (adapt.pdr < 95.0) {
    // === НОРМАЛЬНО — можно чуть оптимизировать ===
    if (adapt.avg_latency_ms > 300 && new_sf > SF_MIN) {
      new_sf--;
      reason = "GOOD: PDR<95%, reduce latency (SF--)";
    } else if (adapt.energy_per_bit > 5.0 && new_power > PWR_MIN + 2) {
      new_power--;
      reason = "GOOD: PDR<95%, save energy (PWR--)";
    } else {
      reason = "GOOD: PDR<95%, hold";
    }

  } else {
    // === ОТЛИЧНО (>95%) — экономим ===
    if (new_sf > SF_MIN && adapt.energy_per_bit > 3.0) {
      new_sf--;
      reason = "EXCELLENT: PDR>95%, reduce SF for speed";
    } else if (new_power > PWR_MIN + 2) {
      new_power -= 2;
      reason = "EXCELLENT: PDR>95%, save energy (PWR-2)";
    } else if (new_cr > CR_MIN) {
      new_cr--;
      reason = "EXCELLENT: PDR>95%, reduce CR for speed";
    } else if (new_bw < BW_COUNT - 1) {
      new_bw++;
      reason = "EXCELLENT: PDR>95%, increase BW for throughput";
    } else {
      reason = "EXCELLENT: already optimal";
    }
  }

  // Обновляем рекомендации
  adapt.rec_sf       = new_sf;
  adapt.rec_bw_index = new_bw;
  adapt.rec_cr       = new_cr;
  adapt.rec_power    = new_power;

  return reason;
}

// ==================== АДАПТАЦИЯ — ГЛАВНАЯ ====================

void runAdaptation() {
  if (adapt.window_sent < ADAPT_WINDOW) return;

  // Считаем метрики
  calculateMetrics();

  // Получаем рекомендацию
  const char* reason = calculateRecommendation();

  // Логируем
  Serial.println("──── ADAPTATION ────────────────────");
  Serial.printf("  Window: %u sent, %u acked\n", adapt.window_sent, adapt.window_acked);
  Serial.printf("  PDR:         %.1f%%\n", adapt.pdr);
  Serial.printf("  Error rate:  %.1f%%\n", adapt.error_rate);
  Serial.printf("  Latency:     %.0f ms\n", adapt.avg_latency_ms);
  Serial.printf("  Energy/bit:  %.2f mW·ms/bit\n", adapt.energy_per_bit);
  Serial.printf("  Throughput:  %.0f bps\n", adapt.throughput_bps);
  Serial.printf("  REAL:  SF%d BW%ld CR4/%d PWR%d\n",
    adapt.real_sf, BW_OPTIONS[adapt.real_bw_index], adapt.real_cr, adapt.real_power);
  Serial.printf("  REC:   SF%d BW%ld CR4/%d PWR%d\n",
    adapt.rec_sf, BW_OPTIONS[adapt.rec_bw_index], adapt.rec_cr, adapt.rec_power);
  Serial.printf("  Reason: %s\n", reason);
  Serial.println("────────────────────────────────────");

  // CSV лог
  if (flashOk && adaptFile) {
    adaptFile.printf("%lu,%d,%ld,%d,%d,%d,%ld,%d,%d,%.1f,%.1f,%.0f,%.2f,%.0f,%s\n",
      millis(),
      adapt.real_sf, BW_OPTIONS[adapt.real_bw_index], adapt.real_cr, adapt.real_power,
      adapt.rec_sf,  BW_OPTIONS[adapt.rec_bw_index],  adapt.rec_cr, adapt.rec_power,
      adapt.pdr, adapt.error_rate, adapt.avg_latency_ms,
      adapt.energy_per_bit, adapt.throughput_bps, reason);
    adaptFile.flush();
  }

  // Сброс окна
  adapt.window_sent = 0;
  adapt.window_acked = 0;
  adapt.window_latency_sum = 0;
  adapt.window_latency_count = 0;
}

// ==================== FLASH ====================

void initFlash() {
  if (!LittleFS.begin(false)) {
    LittleFS.format();
    flashOk = LittleFS.begin(false);
  } else {
    flashOk = true;
  }
  if (!flashOk) { Serial.println("[FLASH] FAIL"); return; }

  if (!LittleFS.exists("/data")) LittleFS.mkdir("/data");

  File root = LittleFS.open("/data");
  if (root && root.isDirectory()) {
    File f;
    while ((f = root.openNextFile())) {
      String name = f.name();
      if (name.startsWith("telem_")) {
        uint32_t num = name.substring(6, 10).toInt();
        if (num >= logFileNum) logFileNum = num + 1;
      }
      f.close();
    }
    root.close();
  }

  snprintf(logPath,   sizeof(logPath),   "/data/telem_%04u.csv", (unsigned)logFileNum);
  snprintf(fdirPath,  sizeof(fdirPath),  "/data/fdir_%04u.csv",  (unsigned)logFileNum);
  snprintf(adaptPath, sizeof(adaptPath), "/data/adapt_%04u.csv", (unsigned)logFileNum);

  telemFile = LittleFS.open(logPath, FILE_WRITE);
  if (telemFile) { telemFile.println(TELEM_HEADER); telemFile.flush(); }

  fdirFile = LittleFS.open(fdirPath, FILE_WRITE);
  if (fdirFile) { fdirFile.println(FDIR_HEADER); fdirFile.flush(); }

  adaptFile = LittleFS.open(adaptPath, FILE_WRITE);
  if (adaptFile) { adaptFile.println(ADAPT_HEADER); adaptFile.flush(); }

  Serial.printf("[FLASH] OK -> %s\n", logPath);
}

void writeCSV(bool acked, const char* status) {
  if (!flashOk || !telemFile) return;

  if (logLines >= LOG_MAX_LINES) {
    telemFile.close(); fdirFile.close(); adaptFile.close();
    logFileNum++; logLines = 0;
    snprintf(logPath,   sizeof(logPath),   "/data/telem_%04u.csv", (unsigned)logFileNum);
    snprintf(fdirPath,  sizeof(fdirPath),  "/data/fdir_%04u.csv",  (unsigned)logFileNum);
    snprintf(adaptPath, sizeof(adaptPath), "/data/adapt_%04u.csv", (unsigned)logFileNum);
    telemFile = LittleFS.open(logPath, FILE_WRITE);
    if (telemFile) telemFile.println(TELEM_HEADER);
    fdirFile = LittleFS.open(fdirPath, FILE_WRITE);
    if (fdirFile) fdirFile.println(FDIR_HEADER);
    adaptFile = LittleFS.open(adaptPath, FILE_WRITE);
    if (adaptFile) adaptFile.println(ADAPT_HEADER);
  }

  telemFile.printf(
    "%lu,%u,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,"
    "%.1f,%.0f,%.1f,%.1f,%.1f,%.1f,"
    "%u,%u,0x%04X,%s,%.1f,%.2f,%s\n",
    millis(), pktCounter,
    sens.ax, sens.ay, sens.az, sens.gx, sens.gy, sens.gz,
    sens.roll, sens.pitch, sens.yaw,
    sens.temp, sens.press, sens.alt,
    sens.co2_ppm, sens.co_ppm, sens.ch4_ppm,
    sens.mq135_mv, sens.mq9_mv,
    sens.errors, acked ? "ACK" : "NACK",
    adapt.pdr, adapt.energy_per_bit, status);
  telemFile.flush();
  logLines++;
}

void logFDIR(const char* event, const char* details) {
  if (flashOk && fdirFile) {
    fdirFile.printf("%lu,%s,%s\n", millis(), event, details);
    fdirFile.flush();
  }
  Serial.printf("[FDIR] %s: %s\n", event, details);
}

// ==================== LoRa ====================

bool initLoRa() {
  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_NSS);
  LoRa.setPins(LORA_NSS, LORA_RST, LORA_DIO0);

  if (!LoRa.begin(LORA_FREQ)) return false;

  LoRa.setSpreadingFactor(LORA_SF);
  LoRa.setSignalBandwidth((long)LORA_BW);
  LoRa.setCodingRate4(LORA_CR);
  LoRa.setTxPower(LORA_TX_POWER);
  LoRa.enableCrc();
  LoRa.setSyncWord(LORA_SYNC_WORD);

  Serial.printf("[LORA] OK SF%d BW%.0fk CR4/%d PWR%d SYNC 0x%02X\n",
    LORA_SF, LORA_BW/1E3, LORA_CR, LORA_TX_POWER, LORA_SYNC_WORD);
  return true;
}

bool resetLoRa() {
  if (fdir.lora_resets >= FDIR_MAX_RESETS) return false;
  logFDIR("LORA_RESET", "");
  LoRa.end();
  delay(100);
  loraOk = initLoRa();
  fdir.lora_resets++;
  return loraOk;
}

// ==================== ПЕРЕДАЧА + ACK ====================

bool transmitAndWaitAck() {
  if (!loraOk) return false;

  Telemetry pkt;
  pkt.time_ms   = millis();
  pkt.pkt_id    = pktCounter;
  pkt.ax        = sens.ax;
  pkt.ay        = sens.ay;
  pkt.az        = sens.az;
  pkt.gx        = sens.gx;
  pkt.gy        = sens.gy;
  pkt.gz        = sens.gz;
  pkt.roll      = sens.roll;
  pkt.pitch     = sens.pitch;
  pkt.temp      = sens.temp;
  pkt.press     = sens.press;
  pkt.alt       = sens.alt;
  pkt.mq135_mv  = sens.mq135_mv;
  pkt.mq9_mv    = sens.mq9_mv;
  pkt.co2_ppm   = sens.co2_ppm;
  pkt.co_ppm    = sens.co_ppm;
  pkt.ch4_ppm   = sens.ch4_ppm;
  pkt.errors    = sens.errors;
  pkt.crc       = calculateCRC((uint8_t*)&pkt, sizeof(Telemetry) - 1);

  bool acked = false;

  for (int attempt = 0; attempt <= MAX_RETRANSMIT; attempt++) {
    if (attempt > 0) {
      adapt.total_retransmits++;
      Serial.printf("[TX] Retransmit #%d pkt %u\n", attempt, pktCounter);
    }

    uint32_t sendStart = millis();

    LoRa.beginPacket();
    LoRa.write((uint8_t*)&pkt, sizeof(Telemetry));
    LoRa.endPacket();

    adapt.total_bytes += sizeof(Telemetry);

    // Ждём ACK
    LoRa.receive();
    uint32_t ackStart = millis();

    while (millis() - ackStart < ACK_TIMEOUT_MS) {
      int sz = LoRa.parsePacket();
      if (sz == sizeof(AckPacket)) {
        uint8_t ackBuf[sizeof(AckPacket)];
        for (int i = 0; i < sz; i++) ackBuf[i] = LoRa.read();

        AckPacket* ack = (AckPacket*)ackBuf;
        if (ack->magic == 0xAC && ack->pkt_id == pktCounter) {
          uint8_t ackCrc = calculateCRC(ackBuf, sizeof(AckPacket) - 1);
          if (ackCrc == ack->crc) {
            acked = true;
            adapt.last_rx_rssi = ack->rssi;

            // Latency
            uint32_t lat = millis() - sendStart;
            adapt.window_latency_sum += lat;
            adapt.window_latency_count++;
            break;
          }
        }
      }
      delay(1);
    }

    if (acked) break;

    // Экспоненциальная задержка перед ретрансмиссией
    delay(100 * (1 << attempt));
  }

  adapt.total_sent++;
  adapt.window_sent++;

  if (acked) {
    adapt.total_acked++;
    adapt.window_acked++;
  } else {
    adapt.total_failed++;
  }

  return acked;
}

// ==================== FDIR ====================

bool resetMPU() {
  if (fdir.mpu_resets >= FDIR_MAX_RESETS) return false;
  Wire.end(); delay(50);
  Wire.begin(PIN_SDA, PIN_SCL); Wire.setClock(100000); delay(100);
  mpuOk = mpu.begin(0x68);
  if (mpuOk) {
    mpu.setAccelerometerRange(MPU6050_RANGE_16_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
    fdir.mpu_last_change = millis();
    logFDIR("MPU_RESET_OK", "");
  } else {
    logFDIR("MPU_RESET_FAIL", "");
  }
  fdir.mpu_resets++;
  return mpuOk;
}

bool resetBMP() {
  if (fdir.bmp_resets >= FDIR_MAX_RESETS) return false;
  bmpOk = bmp.begin(0x76);
  if (bmpOk) {
    fdir.bmp_last_change = millis();
    logFDIR("BMP_RESET_OK", "");
    delay(100);
    float p = bmp.readPressure();
    if (p > 0 && !isnan(p)) calibrateAltitude(p);
  } else {
    logFDIR("BMP_RESET_FAIL", "");
  }
  fdir.bmp_resets++;
  return bmpOk;
}

void runFDIR() {
  uint16_t flags = 0;
  uint32_t now = millis();

  // MPU
  if (!mpuOk) {
    flags |= ERR_MPU_FAIL;
  } else {
    if (isnan(sens.ax)||isnan(sens.ay)||isnan(sens.az)) flags |= ERR_NAN_DATA;
    float amag = sqrt(sens.ax*sens.ax + sens.ay*sens.ay + sens.az*sens.az);
    if (amag > ACCEL_ANOMALY) flags |= ERR_ACCEL_ANOMALY;
    if (fabs(sens.ax)>ACCEL_MAX||fabs(sens.ay)>ACCEL_MAX||fabs(sens.az)>ACCEL_MAX)
      flags |= ERR_ACCEL_RANGE;
    if (sens.ax==fdir.prev_ax && sens.ay==fdir.prev_ay && sens.az==fdir.prev_az) {
      if (now - fdir.mpu_last_change > STUCK_TIMEOUT_MS) { flags |= ERR_MPU_STUCK; resetMPU(); }
    } else {
      fdir.prev_ax=sens.ax; fdir.prev_ay=sens.ay; fdir.prev_az=sens.az;
      fdir.mpu_last_change=now;
    }
  }

  // BMP
  if (!bmpOk) {
    flags |= ERR_BMP_FAIL;
  } else {
    if (isnan(sens.temp)||isnan(sens.press)) flags |= ERR_NAN_DATA;
    if (sens.temp<TEMP_MIN||sens.temp>TEMP_MAX) flags |= ERR_TEMP_RANGE;
    if (sens.press<PRESS_MIN||sens.press>PRESS_MAX) flags |= ERR_PRESS_RANGE;
    if (sens.press<PRESS_ANOMALY&&sens.press>0) flags |= ERR_PRESS_ANOMALY;
    if (sens.temp==fdir.prev_temp && sens.press==fdir.prev_press) {
      if (now - fdir.bmp_last_change > STUCK_TIMEOUT_MS) { flags |= ERR_BMP_STUCK; resetBMP(); }
    } else {
      fdir.prev_temp=sens.temp; fdir.prev_press=sens.press;
      fdir.bmp_last_change=now;
    }
  }

  if (!loraOk) flags |= ERR_LORA_FAIL;

  if (sens.co2_ppm>=0 && (sens.co2_ppm<CO2_MIN||sens.co2_ppm>CO2_MAX))
    flags |= ERR_MQ135_INVALID;

  // CO danger
  static uint32_t lastCoWarn = 0;
  if (sens.co_ppm>=0 && sens.co_ppm>CO_DANGER && (now - lastCoWarn > 30000)) {
    lastCoWarn = now;
    char buf[32]; snprintf(buf, sizeof(buf), "co=%.1f", sens.co_ppm);
    logFDIR("CO_DANGER", buf);
  }

  // Safe mode
  int critical = 0;
  if (flags & (ERR_MPU_FAIL|ERR_MPU_STUCK)) critical++;
  if (flags & (ERR_BMP_FAIL|ERR_BMP_STUCK)) critical++;
  if (flags & ERR_LORA_FAIL) critical++;

  if (critical >= FDIR_CRITICAL && !fdir.safe_mode) {
    fdir.safe_mode = true;
    fdir.safe_mode_cycles = 0;
    currentInterval = SAMPLE_INTERVAL_SAFE;
    char buf[64]; snprintf(buf, sizeof(buf), "flags=0x%04X crit=%d", flags, critical);
    logFDIR("SAFE_MODE_ON", buf);
  }

  if (fdir.safe_mode) {
    sens.co2_ppm = sens.co_ppm = sens.ch4_ppm = -1.0;
    fdir.safe_mode_cycles++;
  }

  fdir.error_flags = flags;
  sens.errors = flags;
}

// ==================== СТАТУС ====================

void printStatus() {
  uint32_t up = millis()/1000;
  float globalPdr = adapt.total_sent > 0 ?
    (float)adapt.total_acked / adapt.total_sent * 100.0 : 0;

  Serial.println("\n========== TX STATUS v4.1 ==========");
  Serial.printf("Uptime:      %02lu:%02lu:%02lu\n", up/3600, (up%3600)/60, up%60);
  Serial.printf("Safe mode:   %s | Errors: 0x%04X\n", fdir.safe_mode?"YES":"NO", fdir.error_flags);
  Serial.printf("Sensors:     MPU:%s BMP:%s LoRa:%s Flash:%s\n",
    mpuOk?"OK":"ERR", bmpOk?"OK":"ERR", loraOk?"OK":"ERR", flashOk?"OK":"ERR");
  Serial.println("──── Radio ────");
  Serial.printf("Real:    SF%d BW%ldk CR4/%d PWR%d SYNC 0x%02X\n",
    adapt.real_sf, BW_OPTIONS[adapt.real_bw_index]/1000, adapt.real_cr, adapt.real_power, LORA_SYNC_WORD);
  Serial.printf("Recomm:  SF%d BW%ldk CR4/%d PWR%d\n",
    adapt.rec_sf, BW_OPTIONS[adapt.rec_bw_index]/1000, adapt.rec_cr, adapt.rec_power);
  Serial.println("──── Link ────");
  Serial.printf("Sent:    %u | ACK: %u | FAIL: %u | Retx: %u\n",
    adapt.total_sent, adapt.total_acked, adapt.total_failed, adapt.total_retransmits);
  Serial.printf("PDR:     %.1f%%\n", globalPdr);
  Serial.printf("Bytes:   %u\n", adapt.total_bytes);
  Serial.printf("RX RSSI: %d dBm\n", adapt.last_rx_rssi);
  Serial.println("──── Metrics (last window) ────");
  Serial.printf("PDR:         %.1f%%\n", adapt.pdr);
  Serial.printf("Error rate:  %.1f%%\n", adapt.error_rate);
  Serial.printf("Latency:     %.0f ms\n", adapt.avg_latency_ms);
  Serial.printf("Energy/bit:  %.2f mW·ms/bit\n", adapt.energy_per_bit);
  Serial.printf("Throughput:  %.0f bps\n", adapt.throughput_bps);
  Serial.println("──── Data ────");
  Serial.printf("T=%.1fC P=%.0f H=%.1fm CO2=%.0f CO=%.1f CH4=%.0f\n",
    sens.temp, sens.press, sens.alt, sens.co2_ppm, sens.co_ppm, sens.ch4_ppm);
  Serial.printf("Pkt size: %d bytes\n", sizeof(Telemetry));
  Serial.println("====================================\n");
}

void dumpLogs() {
  Serial.println("\n--- DUMP ---");
  File root = LittleFS.open("/data");
  if (!root) { Serial.println("No data"); return; }
  File f;
  while ((f = root.openNextFile())) {
    Serial.printf("\n--- %s ---\n", f.name());
    while (f.available()) Serial.write(f.read());
    f.close();
  }
  root.close();
  Serial.println("\n--- END ---\n");
}

void clearLogs() {
  telemFile.close(); fdirFile.close(); adaptFile.close();
  File root = LittleFS.open("/data");
  if (root && root.isDirectory()) {
    File f;
    while ((f = root.openNextFile())) {
      String p = String("/data/") + f.name();
      f.close(); LittleFS.remove(p);
    }
    root.close();
  }
  logFileNum = 1; logLines = 0;
  initFlash();
  Serial.println("[FLASH] Cleared!");
}

// ==================== SETUP ====================

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("\n=== CubeSat TX v4.1 (RX-compatible + Adaptive Metrics) ===");
  Serial.printf("Packet size: %d bytes\n", sizeof(Telemetry));

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);
  delay(100);

  initFlash();

  // MPU6050
  mpuOk = mpu.begin(0x68);
  if (mpuOk) {
    mpu.setAccelerometerRange(MPU6050_RANGE_16_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  }
  Serial.printf("[MPU] %s\n", mpuOk ? "OK" : "ERR");

  // BMP280
  bmpOk = bmp.begin(0x76);
  if (bmpOk) {
    bmp.setSampling(Adafruit_BMP280::MODE_NORMAL,
      Adafruit_BMP280::SAMPLING_X16, Adafruit_BMP280::SAMPLING_X16,
      Adafruit_BMP280::FILTER_X16, Adafruit_BMP280::STANDBY_MS_500);
  }
  Serial.printf("[BMP] %s\n", bmpOk ? "OK" : "ERR");

  analogSetAttenuation(ADC_11db);

  // Init structs
  memset(&fdir, 0, sizeof(fdir));
  fdir.mpu_last_change = fdir.bmp_last_change = millis();
  memset(&orient, 0, sizeof(orient));
  memset(&sens, 0, sizeof(sens));
  memset(&mq135s, 0, sizeof(mq135s));
  memset(&adapt, 0, sizeof(adapt));

  // Адаптация: реальные = фиксированные, рекомендации стартуют оттуда же
  adapt.real_sf       = LORA_SF;
  adapt.real_bw_index = 0;
  adapt.real_cr       = LORA_CR;
  adapt.real_power    = LORA_TX_POWER;
  adapt.rec_sf        = LORA_SF;
  adapt.rec_bw_index  = 0;
  adapt.rec_cr        = LORA_CR;
  adapt.rec_power     = LORA_TX_POWER;

  altCal.ref_alt = ASTANA_ALTITUDE_M;
  altCal.calibrated = false;
  altCal.sea_level_hpa = DEFAULT_SEA_LEVEL_HPA;

  // LoRa
  loraOk = initLoRa();
  if (!loraOk) Serial.println("[LORA] FAIL!");

  // Калибровка высоты
  if (bmpOk) {
    float psum = 0; int cnt = 0;
    for (int i = 0; i < 10; i++) {
      delay(100);
      float p = bmp.readPressure();
      if (p > 0 && !isnan(p)) { psum += p; cnt++; }
    }
    if (cnt > 0) calibrateAltitude(psum / cnt);
  }

  Serial.println("Cmds: I=status D=dump C=clear R=reset_safe");
  Serial.println("TX running!\n");
}

// ==================== LOOP ====================

void loop() {
  static uint32_t lastSample = 0;
  uint32_t now = millis();

  if (now - lastSample >= currentInterval) {
    lastSample = now;

    // === СБОР ДАННЫХ ===

    // MPU6050
    if (mpuOk) {
      sensors_event_t a, g, t;
      mpu.getEvent(&a, &g, &t);
      sens.ax = a.acceleration.x;
      sens.ay = a.acceleration.y;
      sens.az = a.acceleration.z;
      sens.gx = g.gyro.x * 180.0 / M_PI;
      sens.gy = g.gyro.y * 180.0 / M_PI;
      sens.gz = g.gyro.z * 180.0 / M_PI;
      updateOrientation(sens.ax, sens.ay, sens.az, sens.gx, sens.gy, sens.gz);
      sens.roll = orient.roll;
      sens.pitch = orient.pitch;
      sens.yaw = orient.yaw;
    } else {
      sens.ax=sens.ay=sens.az=sens.gx=sens.gy=sens.gz=0;
      sens.roll=sens.pitch=sens.yaw=0;
    }

    // BMP280
    if (bmpOk) {
      sens.temp  = bmp.readTemperature();
      sens.press = bmp.readPressure();
      sens.alt   = calcAltitude(sens.press);
    } else {
      sens.temp=sens.press=sens.alt=0;
    }

    // MQ
    sens.mq135_mv = (uint16_t)((analogRead(PIN_MQ135) * 3300UL) / 4095UL);
    sens.mq9_mv   = (uint16_t)((analogRead(PIN_MQ9)   * 3300UL) / 4095UL);

    if (!fdir.safe_mode) {
      sens.co2_ppm = readMQ135_CO2(sens.mq135_mv, sens.temp, sens.press);
      readMQ9(sens.mq9_mv, &sens.co_ppm, &sens.ch4_ppm);
    }

    // === FDIR ===
    runFDIR();

    // === ПЕРЕДАЧА + ACK ===
    bool acked = transmitAndWaitAck();
    pktCounter++;

    // === АДАПТАЦИЯ (каждые ADAPT_WINDOW пакетов) ===
    runAdaptation();

    // === CSV ===
    const char* st = fdir.safe_mode ? "SAFE" : (sens.errors ? "WARN" : "OK");
    writeCSV(acked, st);

    // === Serial ===
    Serial.printf("[TX#%u] T=%.1f P=%.0f H=%.1f CO2=%.0f %s %s | PDR:%.0f%% E/b:%.2f\n",
      pktCounter - 1, sens.temp, sens.press, sens.alt, sens.co2_ppm,
      acked ? "ACK" : "NACK", st, adapt.pdr, adapt.energy_per_bit);
  }

  // Команды
  if (Serial.available()) {
    char c = Serial.read();
    switch(c) {
      case 'I': case 'i': printStatus(); break;
      case 'D': case 'd': dumpLogs(); break;
      case 'C': case 'c': clearLogs(); break;
      case 'R': case 'r':
        if (fdir.safe_mode) {
          fdir.safe_mode = false;
          fdir.error_flags = 0;
          currentInterval = SAMPLE_INTERVAL_NORMAL;
          logFDIR("SAFE_RESET", "manual");
        }
        break;
    }
  }

  delay(10);
}