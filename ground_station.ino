/*
 * ================================================================
 *  CubeSat — НАЗЕМНЫЙ РЕСИВЕР (ESP32 + LoRa SX1278)
 * ================================================================
 *  
 *  Функции:
 *    - Приём телеметрии по LoRa
 *    - Проверка CRC
 *    - Парсинг и отображение данных
 *    - Запись в CSV на Flash
 *    - Статистика канала (RSSI, SNR, PDR)
 *    - Отправка ACK (подтверждение приёма)
 * ================================================================
 *  
 *  Подключение SX1278 к ESP32:
 *    NSS   -> GPIO 5
 *    RESET -> GPIO 14
 *    DIO0  -> GPIO 26
 *    MOSI  -> GPIO 23
 *    MISO  -> GPIO 19
 *    SCK   -> GPIO 18
 *    VCC   -> 3.3V
 *    GND   -> GND
 * ================================================================
 */

#include <SPI.h>
#include <LoRa.h>
#include <LittleFS.h>
#include "esp_task_wdt.h"

// ==================== ПИНЫ LoRa ====================
#define LORA_NSS    5
#define LORA_RST    14
#define LORA_DIO0   26

// ==================== НАСТРОЙКИ LoRa ====================
#define LORA_FREQ       433E6     // 433 МГц (должно совпадать с передатчиком)
#define LORA_SF         7         // Spreading Factor (начальный)
#define LORA_BW         125E3     // Bandwidth
#define LORA_CR         5         // Coding Rate (4/5)
#define LORA_TX_POWER   14        // дБм
#define LORA_SYNC_WORD  0x12      // Синхрослово (должно совпадать)

// ==================== НАСТРОЙКИ ПРИЁМНИКА ====================
#define ACK_ENABLED       true    // Отправлять ACK
#define ACK_TIMEOUT_MS    500     // Таймаут ожидания (для передатчика)
#define LOG_TO_FLASH      true    // Писать в CSV
#define LOG_MAX_LINES     1000
#define STATS_INTERVAL_MS 30000   // Вывод статистики каждые 30 сек
#define PACKET_TIMEOUT_MS 60000   // Таймаут "нет связи"

// ==================== СТРУКТУРА ТЕЛЕМЕТРИИ ====================
// Должна совпадать с передатчиком!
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
  uint8_t  magic;       // 0xAC
  uint16_t pkt_id;      // ID подтверждённого пакета
  int16_t  rssi;        // RSSI для обратной связи передатчику
  uint8_t  crc;
};

// ==================== СТАТИСТИКА ====================
struct RxStats {
  uint32_t total_received;
  uint32_t crc_ok;
  uint32_t crc_fail;
  uint32_t ack_sent;
  uint16_t last_pkt_id;
  uint16_t expected_pkt_id;
  uint32_t lost_packets;
  uint32_t duplicate_packets;
  int16_t  rssi_min;
  int16_t  rssi_max;
  float    rssi_sum;
  float    snr_min;
  float    snr_max;
  float    snr_sum;
  uint32_t last_rx_time;
  bool     link_active;
};

// ==================== ГЛОБАЛЬНЫЕ ====================
Telemetry tele;
RxStats stats;

bool flashOk = false;
File logFile;
uint32_t logLines = 0;
uint32_t logFileNum = 1;
char logPath[40];

const char* CSV_HEADER = "rx_time,pkt_id,ax,ay,az,gx,gy,gz,roll,pitch,temp_C,press_Pa,alt_m,mq135_mv,mq9_mv,co2_ppm,co_ppm,ch4_ppm,errors,crc_ok,rssi,snr";

// ==================== CRC ====================
uint8_t calculateCRC(const uint8_t* data, size_t len) {
  uint8_t crc = 0;
  for (size_t i = 0; i < len; i++) crc ^= data[i];
  return crc;
}

// ==================== FLASH ====================
void initFlash() {
  if (!LOG_TO_FLASH) return;
  
  Serial.print("[FLASH] LittleFS... ");
  
  if (!LittleFS.begin(false)) {
    Serial.print("форматирование... ");
    LittleFS.format();
    flashOk = LittleFS.begin(false);
  } else {
    flashOk = true;
  }
  
  if (flashOk) {
    Serial.printf("OK! %u/%u KB\n",
      LittleFS.usedBytes() / 1024,
      LittleFS.totalBytes() / 1024);
    
    if (!LittleFS.exists("/rx")) LittleFS.mkdir("/rx");
    
    // Находим последний номер файла
    File root = LittleFS.open("/rx");
    if (root && root.isDirectory()) {
      File f;
      while ((f = root.openNextFile())) {
        String name = f.name();
        if (name.startsWith("rx_")) {
          uint32_t num = name.substring(3, 7).toInt();
          if (num >= logFileNum) logFileNum = num + 1;
        }
        f.close();
      }
      root.close();
    }
    
    snprintf(logPath, sizeof(logPath), "/rx/rx_%04u.csv", logFileNum);
    logFile = LittleFS.open(logPath, FILE_WRITE);
    if (logFile) {
      logFile.println(CSV_HEADER);
      logFile.flush();
      Serial.printf("[FLASH] Лог: %s\n", logPath);
    }
  } else {
    Serial.println("ОШИБКА!");
  }
}

void writeLog(int rssi, float snr, bool crcOk) {
  if (!flashOk || !logFile) return;
  
  if (logLines >= LOG_MAX_LINES) {
    logFile.close();
    logFileNum++;
    logLines = 0;
    snprintf(logPath, sizeof(logPath), "/rx/rx_%04u.csv", logFileNum);
    logFile = LittleFS.open(logPath, FILE_WRITE);
    if (logFile) logFile.println(CSV_HEADER);
    Serial.printf("[FLASH] Новый файл: %s\n", logPath);
  }
  
  logFile.printf("%lu,%u,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.0f,%.1f,%u,%u,%.1f,%.1f,%.1f,0x%04X,%s,%d,%.1f\n",
    millis(), tele.pkt_id,
    tele.ax, tele.ay, tele.az,
    tele.gx, tele.gy, tele.gz,
    tele.roll, tele.pitch,
    tele.temp, tele.press, tele.alt,
    tele.mq135_mv, tele.mq9_mv,
    tele.co2_ppm, tele.co_ppm, tele.ch4_ppm,
    tele.errors,
    crcOk ? "OK" : "FAIL",
    rssi, snr);
  
  logFile.flush();
  logLines++;
}

// ==================== SEND ACK ====================
void sendAck(uint16_t pktId, int rssi) {
  if (!ACK_ENABLED) return;
  
  AckPacket ack;
  ack.magic  = 0xAC;
  ack.pkt_id = pktId;
  ack.rssi   = (int16_t)rssi;
  ack.crc    = calculateCRC((uint8_t*)&ack, sizeof(ack) - 1);
  
  // Переключение в режим передачи
  LoRa.beginPacket();
  LoRa.write((uint8_t*)&ack, sizeof(ack));
  LoRa.endPacket();
  
  // Обратно в режим приёма
  LoRa.receive();
  
  stats.ack_sent++;
}

// ==================== ОБРАБОТКА ПАКЕТА ====================
void processPacket(int packetSize) {
  if (packetSize != sizeof(Telemetry)) {
    Serial.printf("[RX] Неверный размер пакета: %d (ожид. %d)\n", 
                  packetSize, sizeof(Telemetry));
    return;
  }
  
  // Чтение пакета
  uint8_t buf[sizeof(Telemetry)];
  for (int i = 0; i < packetSize; i++) {
    buf[i] = LoRa.read();
  }
  
  // RSSI и SNR
  int rssi = LoRa.packetRssi();
  float snr = LoRa.packetSnr();
  
  // Копирование в структуру
  memcpy(&tele, buf, sizeof(Telemetry));
  
  // Проверка CRC
  uint8_t calcCrc = calculateCRC(buf, sizeof(Telemetry) - 1);
  bool crcOk = (calcCrc == tele.crc);
  
  stats.total_received++;
  stats.last_rx_time = millis();
  stats.link_active = true;
  
  if (crcOk) {
    stats.crc_ok++;
    
    // Проверка на пропущенные/дублированные пакеты
    if (tele.pkt_id == stats.last_pkt_id) {
      stats.duplicate_packets++;
    } else if (stats.total_received > 1 && tele.pkt_id > stats.expected_pkt_id) {
      stats.lost_packets += (tele.pkt_id - stats.expected_pkt_id);
    }
    
    stats.last_pkt_id = tele.pkt_id;
    stats.expected_pkt_id = tele.pkt_id + 1;
    
    // Отправка ACK
    sendAck(tele.pkt_id, rssi);
    
  } else {
    stats.crc_fail++;
  }
  
  // Обновление статистики RSSI/SNR
  if (stats.total_received == 1) {
    stats.rssi_min = stats.rssi_max = rssi;
    stats.snr_min = stats.snr_max = snr;
  } else {
    if (rssi < stats.rssi_min) stats.rssi_min = rssi;
    if (rssi > stats.rssi_max) stats.rssi_max = rssi;
    if (snr < stats.snr_min) stats.snr_min = snr;
    if (snr > stats.snr_max) stats.snr_max = snr;
  }
  stats.rssi_sum += rssi;
  stats.snr_sum += snr;
  
  // Запись в CSV
  writeLog(rssi, snr, crcOk);
  
  // Вывод в Serial
  printTelemetry(rssi, snr, crcOk);
}

// ==================== ВЫВОД ТЕЛЕМЕТРИИ ====================
void printTelemetry(int rssi, float snr, bool crcOk) {
  Serial.println("--------------------------------------------");
  Serial.printf("[RX #%u] %s | RSSI: %d dBm | SNR: %.1f dB\n",
    tele.pkt_id, crcOk ? "CRC OK" : "CRC FAIL!", rssi, snr);
  
  if (!crcOk) {
    Serial.println("  >>> ПАКЕТ ПОВРЕЖДЁН! <<<");
    Serial.println("--------------------------------------------");
    return;
  }
  
  Serial.printf("  Борт время:  %lu мс\n", tele.time_ms);
  Serial.printf("  Ошибки:      0x%04X %s\n", tele.errors,
    tele.errors == 0 ? "(нет)" : "(!!)");
  
  // IMU
  Serial.printf("  Акселер:     X=%.2f Y=%.2f Z=%.2f м/с²\n", tele.ax, tele.ay, tele.az);
  Serial.printf("  Гироскоп:   X=%.2f Y=%.2f Z=%.2f °/с\n", tele.gx, tele.gy, tele.gz);
  Serial.printf("  Ориентация:  Roll=%.1f° Pitch=%.1f°\n", tele.roll, tele.pitch);
  
  // Атмосфера
  Serial.printf("  Температура: %.1f °C\n", tele.temp);
  Serial.printf("  Давление:    %.0f Па (%.1f гПа)\n", tele.press, tele.press / 100.0);
  Serial.printf("  Высота:      %.1f м\n", tele.alt);
  
  // Газы
  Serial.printf("  MQ-135:      %u мВ -> CO2: %.0f ppm\n", tele.mq135_mv, tele.co2_ppm);
  Serial.printf("  MQ-9:        %u мВ -> CO: %.1f ppm | CH4: %.0f ppm\n",
    tele.mq9_mv, tele.co_ppm, tele.ch4_ppm);
  
  // Предупреждения
  if (tele.errors & 0x0040) Serial.println("  [!] АНОМАЛЬНОЕ УСКОРЕНИЕ");
  if (tele.errors & 0x0010) Serial.println("  [!] ТЕМПЕРАТУРА ВНЕ ДИАПАЗОНА");
  if (tele.errors & 0x0020) Serial.println("  [!] ДАВЛЕНИЕ ВНЕ ДИАПАЗОНА");
  if (tele.errors & 0x0001) Serial.println("  [!] MPU6050 ОТКАЗ");
  if (tele.errors & 0x0004) Serial.println("  [!] BMP280 ОТКАЗ");
  if (tele.errors & 0x0002) Serial.println("  [!] MPU6050 ЗАВИС");
  if (tele.errors & 0x0008) Serial.println("  [!] BMP280 ЗАВИС");
  
  Serial.println("--------------------------------------------");
}

// ==================== СТАТИСТИКА КАНАЛА ====================
void printStats() {
  float pdr = (stats.total_received > 0) 
    ? (float)stats.crc_ok / (stats.crc_ok + stats.lost_packets) * 100.0 
    : 0;
  float avgRssi = (stats.total_received > 0) 
    ? stats.rssi_sum / stats.total_received 
    : 0;
  float avgSnr = (stats.total_received > 0) 
    ? stats.snr_sum / stats.total_received 
    : 0;
  
  Serial.println("\n============ СТАТИСТИКА КАНАЛА ============");
  Serial.printf("Uptime:         %lu сек\n", millis() / 1000);
  Serial.printf("Принято:        %u пакетов\n", stats.total_received);
  Serial.printf("CRC OK:         %u\n", stats.crc_ok);
  Serial.printf("CRC FAIL:       %u\n", stats.crc_fail);
  Serial.printf("Потеряно:       %u\n", stats.lost_packets);
  Serial.printf("Дубликаты:      %u\n", stats.duplicate_packets);
  Serial.printf("ACK отправлено: %u\n", stats.ack_sent);
  Serial.printf("PDR:            %.1f%%\n", pdr);
  Serial.printf("RSSI:           min=%d avg=%.0f max=%d dBm\n",
    stats.rssi_min, avgRssi, stats.rssi_max);
  Serial.printf("SNR:            min=%.1f avg=%.1f max=%.1f dB\n",
    stats.snr_min, avgSnr, stats.snr_max);
  Serial.printf("Связь:          %s\n", stats.link_active ? "АКТИВНА" : "ПОТЕРЯНА");
  if (stats.last_rx_time > 0) {
    Serial.printf("Последний пакет: %lu сек назад\n", (millis() - stats.last_rx_time) / 1000);
  }
  
  // Оценка качества канала
  Serial.print("Качество:       ");
  if (avgRssi > -80 && avgSnr > 7 && pdr > 95) {
    Serial.println("ОТЛИЧНО");
  } else if (avgRssi > -100 && avgSnr > 3 && pdr > 80) {
    Serial.println("ХОРОШО");
  } else if (avgRssi > -115 && pdr > 50) {
    Serial.println("УДОВЛЕТВОРИТЕЛЬНО");
  } else {
    Serial.println("ПЛОХО");
  }
  
  Serial.printf("Лог:            %s (строк: %u)\n", logPath, logLines);
  Serial.println("============================================\n");
}

// ==================== ДАМП ЛОГОВ ====================
void dumpLogs() {
  Serial.println("\n========== ДАМП ЛОГОВ РЕСИВЕРА ==========");
  
  File root = LittleFS.open("/rx");
  if (!root || !root.isDirectory()) {
    Serial.println("Нет данных!");
    Serial.println("========== КОНЕЦ ==========\n");
    return;
  }
  
  File f;
  while ((f = root.openNextFile())) {
    Serial.printf("\n--- %s ---\n", f.name());
    while (f.available()) {
      Serial.write(f.read());
    }
    Serial.println();
    f.close();
  }
  root.close();
  Serial.println("========== КОНЕЦ ДАМПА ==========\n");
}

void listFiles() {
  Serial.println("\n===== ФАЙЛЫ РЕСИВЕРА =====");
  Serial.printf("Flash: %u/%u KB (%.1f%%)\n\n",
    LittleFS.usedBytes() / 1024,
    LittleFS.totalBytes() / 1024,
    (float)LittleFS.usedBytes() / LittleFS.totalBytes() * 100.0);
  
  File root = LittleFS.open("/rx");
  if (root && root.isDirectory()) {
    File f;
    int count = 0;
    while ((f = root.openNextFile())) {
      Serial.printf("  %s (%u байт)\n", f.name(), f.size());
      count++;
      f.close();
    }
    root.close();
    if (count == 0) Serial.println("  (пусто)");
  }
  Serial.println("==========================\n");
}

void clearLogs() {
  Serial.println("[FLASH] Удаление логов ресивера...");
  logFile.close();
  
  File root = LittleFS.open("/rx");
  if (root && root.isDirectory()) {
    File f;
    while ((f = root.openNextFile())) {
      LittleFS.remove(String("/rx/") + f.name());
      f.close();
    }
    root.close();
  }
  
  logFileNum = 1;
  logLines = 0;
  initFlash();
  Serial.println("Готово!\n");
}

// ==================== SETUP ====================
void setup() {
  Serial.begin(115200);
  delay(1000);
  esp_task_wdt_deinit();
  
  Serial.println("\n================================================");
  Serial.println("  CubeSat — НАЗЕМНЫЙ РЕСИВЕР v2.0");
  Serial.println("================================================");
  Serial.printf("  Частота:    %.0f МГц\n", LORA_FREQ / 1E6);
  Serial.printf("  SF:         %d\n", LORA_SF);
  Serial.printf("  BW:         %.0f кГц\n", LORA_BW / 1E3);
  Serial.printf("  CR:         4/%d\n", LORA_CR);
  Serial.printf("  Sync:       0x%02X\n", LORA_SYNC_WORD);
  Serial.printf("  ACK:        %s\n", ACK_ENABLED ? "ВКЛ" : "ВЫКЛ");
  Serial.printf("  Размер пакета: %d байт\n", sizeof(Telemetry));
  Serial.println("================================================\n");
  
  // Flash
  initFlash();
  
  // LoRa
  Serial.print("[INIT] LoRa SX1278... ");
  LoRa.setPins(LORA_NSS, LORA_RST, LORA_DIO0);
  
  if (!LoRa.begin(LORA_FREQ)) {
    Serial.println("ОШИБКА! Проверьте подключение SX1278.");
    Serial.println("  NSS  -> GPIO 5");
    Serial.println("  RST  -> GPIO 14");
    Serial.println("  DIO0 -> GPIO 26");
    while (1) delay(1000);  // Остановка — без LoRa работать нет смысла
  }
  
  LoRa.setSpreadingFactor(LORA_SF);
  LoRa.setSignalBandwidth(LORA_BW);
  LoRa.setCodingRate4(LORA_CR);
  LoRa.setSyncWord(LORA_SYNC_WORD);
  LoRa.setTxPower(LORA_TX_POWER);
  LoRa.enableCrc();            // Аппаратный CRC LoRa (дополнительно к нашему)
  LoRa.receive();              // Включить режим приёма
  
  Serial.println("OK!");
  
  // Инициализация статистики
  memset(&stats, 0, sizeof(stats));
  stats.rssi_min = 0;
  stats.rssi_max = -200;
  stats.link_active = false;
  
  Serial.println("\nКоманды:");
  Serial.println("  S — статистика канала");
  Serial.println("  D — дамп логов");
  Serial.println("  L — список файлов");
  Serial.println("  C — очистить логи");
  Serial.println("  X — сброс статистики");
  Serial.println("\nОжидание пакетов...\n");
}

// ==================== LOOP ====================
void loop() {
  static uint32_t lastStats = 0;
  
  // === Проверка входящих пакетов ===
  int packetSize = LoRa.parsePacket();
  if (packetSize > 0) {
    processPacket(packetSize);
  }
  
  // === Детекция потери связи ===
  if (stats.link_active && stats.last_rx_time > 0) {
    if (millis() - stats.last_rx_time > PACKET_TIMEOUT_MS) {
      stats.link_active = false;
      Serial.println("\n[!] СВЯЗЬ ПОТЕРЯНА! Нет пакетов > 60 сек\n");
    }
  }
  
  // === Периодическая статистика ===
  if (millis() - lastStats >= STATS_INTERVAL_MS) {
    lastStats = millis();
    if (stats.total_received > 0) {
      printStats();
    } else {
      Serial.printf("[RX] Ожидание... (uptime: %lu сек)\n", millis() / 1000);
    }
  }
  
  // === Команды Serial ===
  if (Serial.available()) {
    char c = Serial.read();
    
    switch (c) {
      case 'S': case 's':
        printStats();
        break;
      
      case 'D': case 'd':
        dumpLogs();
        break;
      
      case 'L': case 'l':
        listFiles();
        break;
      
      case 'C': case 'c':
        clearLogs();
        break;
      
      case 'X': case 'x':
        memset(&stats, 0, sizeof(stats));
        stats.rssi_min = 0;
        stats.rssi_max = -200;
        Serial.println("[CMD] Статистика сброшена\n");
        break;
    }
  }
  
  delay(1);  // Минимальная задержка для стабильности
}
