/*------------------------------------------------------------------------------
 ArduinoIde 2.3.8
 ПРОШИВКА ДЛЯ ARDUINO NANO v5
------------------------------------------------------------------------------*/

#include <SPI.h>
#include <Ethernet.h>
#include <EthernetUdp.h>
#include <Wire.h>
#include <HX711.h>
#include <SoftwareSerial.h>
#include <avr/pgmspace.h>

/*------------------------------------------------------------------------------
 ПИНЫ И НАСТРОЙКИ
------------------------------------------------------------------------------*/
const int BT_TX = 4;
const int BT_RX = 5;
SoftwareSerial bluetooth(BT_TX, BT_RX);
const unsigned long SERIAL_BAUD = 57600;

const int LOADCELL1_DT = 2;
const int LOADCELL1_SCK = 3;
const int LOADCELL2_DT = 6;
const int LOADCELL2_SCK = 7;
const int MIC_PIN = A0;
const int ETH_CS_PIN = 10;

/*------------------------------------------------------------------------------
 ГЛОБАЛЬНЫЕ ОБЪЕКТЫ
------------------------------------------------------------------------------*/
HX711 loadCell1;
HX711 loadCell2;
EthernetUDP Udp;

/*------------------------------------------------------------------------------
 PROGMEM КОНСТАНТЫ
------------------------------------------------------------------------------*/
const PROGMEM byte mac[] = {0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0x02};
IPAddress ip(192, 168, 0, 178);
IPAddress broadcastIp(192, 168, 0, 255);
const unsigned int localPort = 8888;

/*------------------------------------------------------------------------------
 РАЗМЕРЫ И МАРКЕРЫ
------------------------------------------------------------------------------*/
#define PACKET_SIZE         29
#define MARKER_BYTE1        0x01
#define MARKER_BYTE2        0x00
#define RING_BUFFER_SIZE    (PACKET_SIZE * 4) // Увеличим до 116 байт для надежности

/*------------------------------------------------------------------------------
 СТРУКТУРЫ ДАННЫХ
------------------------------------------------------------------------------*/
struct __attribute__((packed)) FirstContourData {
    uint16_t deviceId;
    uint32_t timestamp;
    int16_t motorTemp[4];
    uint16_t rpm[4];
    int16_t accel[3];
    uint8_t checksum;
};

struct __attribute__((packed)) FullSensorData {
    uint16_t deviceId;
    uint32_t timestamp;
    int16_t motorTemp[4];
    uint16_t rpm[4];
    int16_t accel[3];
    int16_t loadCell1;
    int16_t loadCell2;
    uint8_t soundLevel;
} fullData;

/*------------------------------------------------------------------------------
 ПЕРЕМЕННЫЕ ДЛЯ ПРИЁМА
------------------------------------------------------------------------------*/
uint8_t ringBuffer[RING_BUFFER_SIZE];
int ringHead = 0;
int ringTail = 0;

#define DATA_BUFFER_SIZE 5
FirstContourData dataBuffer[DATA_BUFFER_SIZE];
int bufferWriteIndex = 0;
int bufferReadIndex = 0;
int bufferCount = 0;

FirstContourData currentFirstData;
bool firstContourConnected = false;
unsigned long lastFirstContourTime = 0;
const unsigned long FIRST_CONTOUR_TIMEOUT = 2000;

// Счетчики для отладки
unsigned long packetsReceived = 0;
unsigned long packetsValid = 0;
unsigned long packetsDropped = 0;

/*------------------------------------------------------------------------------
 ФЛАГИ СОСТОЯНИЯ
------------------------------------------------------------------------------*/
bool ethernet_available = false;
bool ethernet_link = false;
bool hx711_1_available = false;
bool hx711_2_available = false;
bool bt_available = true;

/*------------------------------------------------------------------------------
 ТАЙМИНГИ
------------------------------------------------------------------------------*/
unsigned long lastUartTime = 0;
unsigned long lastUdpTime = 0;
const unsigned long UART_INTERVAL = 200;
const unsigned long UDP_INTERVAL = 200;

/*------------------------------------------------------------------------------
 КАЛИБРОВКА ТЕНЗОДАТЧИКОВ
------------------------------------------------------------------------------*/
float scale1 = 113.3125;
float scale2 = 109.7975;
//long offset1 = 0;
//long offset2 = 0;

char jsonBuffer[300];

/*------------------------------------------------------------------------------
 ВЫЧИСЛЕНИЕ КОНТРОЛЬНОЙ СУММЫ
------------------------------------------------------------------------------*/
uint8_t calculateChecksum(uint8_t* data, size_t len) {
    uint8_t sum = 0;
    for (size_t i = 0; i < len - 1; i++) {
        sum ^= data[i];
    }
    return sum;
}

/*------------------------------------------------------------------------------
 ПРОВЕРКА ДАННЫХ
------------------------------------------------------------------------------*/
bool validateFirstContourData(FirstContourData* data) {
    if (data->deviceId != 1) return false;
    uint8_t* dataPtr = (uint8_t*)data;
    uint8_t calcChecksum = calculateChecksum(dataPtr, sizeof(FirstContourData));
    return (calcChecksum == data->checksum);
}

/*------------------------------------------------------------------------------
 ИЗВЛЕЧЕНИЕ ПАКЕТА ИЗ КОЛЬЦЕВОГО БУФЕРА
------------------------------------------------------------------------------*/
bool extractPacketFromRing(int startPos, FirstContourData* packet) {
    uint8_t temp[PACKET_SIZE];
    
    if (startPos + PACKET_SIZE <= RING_BUFFER_SIZE) {
        memcpy(temp, &ringBuffer[startPos], PACKET_SIZE);
    } else {
        int firstChunk = RING_BUFFER_SIZE - startPos;
        memcpy(temp, &ringBuffer[startPos], firstChunk);
        memcpy(temp + firstChunk, ringBuffer, PACKET_SIZE - firstChunk);
    }
    
    memcpy(packet, temp, PACKET_SIZE);
    return true;
}

/*------------------------------------------------------------------------------
 ПОИСК И ОБРАБОТКА ПАКЕТОВ - ИСПРАВЛЕННАЯ ВЕРСИЯ
------------------------------------------------------------------------------*/
void processRingBuffer() {
    int maxIterations = RING_BUFFER_SIZE; // Защита от бесконечного цикла
    int iterations = 0;
    
    while (ringTail != ringHead && iterations < maxIterations) {
        iterations++;
        
        // Ищем маркер начиная с ringTail
        int pos = ringTail;
        bool found = false;
        
        while (pos != ringHead) {
            int nextPos = (pos + 1) % RING_BUFFER_SIZE;
            
            // Проверяем маркер
            if (ringBuffer[pos] == MARKER_BYTE1 && ringBuffer[nextPos] == MARKER_BYTE2) {
                
                // Проверяем, хватает ли места для целого пакета
                bool enoughSpace = false;
                int endPos = (pos + PACKET_SIZE) % RING_BUFFER_SIZE;
                
                if (pos + PACKET_SIZE <= RING_BUFFER_SIZE) {
                    // Не пересекает границу
                    enoughSpace = (pos + PACKET_SIZE <= ringHead || ringHead < pos);
                } else {
                    // Пересекает границу
                    enoughSpace = (endPos <= ringHead);
                }
                
                if (enoughSpace) {
                    FirstContourData tempData;
                    if (extractPacketFromRing(pos, &tempData)) {
                        packetsReceived++;
                        
                        if (validateFirstContourData(&tempData)) {
                            packetsValid++;
                            
                            // Сохраняем в буфер
                            memcpy(&dataBuffer[bufferWriteIndex], &tempData, sizeof(FirstContourData));
                            bufferWriteIndex = (bufferWriteIndex + 1) % DATA_BUFFER_SIZE;
                            
                            if (bufferCount < DATA_BUFFER_SIZE) {
                                bufferCount++;
                            } else {
                                bufferReadIndex = (bufferReadIndex + 1) % DATA_BUFFER_SIZE;
                            }
                            
                            // Обновляем статус
                            if (!firstContourConnected) {
                                firstContourConnected = true;
                                Serial.print(F("{\"event\":\"FIRST_CONTOUR_CONNECTED\","));
                                Serial.print(F("\"stats\":{\"rcvd\":"));
                                Serial.print(packetsReceived);
                                Serial.print(F(",\"valid\":"));
                                Serial.print(packetsValid);
                                Serial.print(F(",\"dropped\":"));
                                Serial.print(packetsDropped);
                                Serial.println(F("}}"));
                            }
                            lastFirstContourTime = millis();
                            
                            // Сдвигаем tail за обработанный пакет
                            ringTail = endPos;
                            found = true;
                            break;
                        } else {
                            packetsDropped++;
                        }
                    }
                }
            }
            
            if (found) break;
            pos = nextPos;
            if (pos == ringHead) break;
        }
        
        if (!found) {
            // Если не нашли валидный пакет, сдвигаем tail на 1 байт
            ringTail = (ringTail + 1) % RING_BUFFER_SIZE;
        }
    }
    
    // Отладочный вывод каждые 100 пакетов
    static unsigned long lastDebug = 0;
    if (millis() - lastDebug > 5000) {
        lastDebug = millis();
        Serial.print(F("{\"debug\":{\"head\":"));
        Serial.print(ringHead);
        Serial.print(F(",\"tail\":"));
        Serial.print(ringTail);
        Serial.print(F(",\"rcvd\":"));
        Serial.print(packetsReceived);
        Serial.print(F(",\"valid\":"));
        Serial.print(packetsValid);
        Serial.print(F(",\"dropped\":"));
        Serial.print(packetsDropped);
        Serial.println(F("}}"));
    }
}

/*------------------------------------------------------------------------------
 ПРИЁМ ДАННЫХ
------------------------------------------------------------------------------*/
void receiveFromFirstContour() {
    if (!bt_available) return;
    
    // Читаем все доступные байты
    int bytesAvailable = bluetooth.available();
    if (bytesAvailable > 0) {
        for (int i = 0; i < bytesAvailable; i++) {
            int nextHead = (ringHead + 1) % RING_BUFFER_SIZE;
            
            // Защита от переполнения
            if (nextHead == ringTail) {
                ringTail = (ringTail + 1) % RING_BUFFER_SIZE;
                packetsDropped++;
            }
            
            ringBuffer[ringHead] = bluetooth.read();
            ringHead = nextHead;
        }
        
        // Обрабатываем буфер после чтения
        processRingBuffer();
    }
    
    // Проверка таймаута
    unsigned long now = millis();
    if (firstContourConnected && (now - lastFirstContourTime > FIRST_CONTOUR_TIMEOUT)) {
        firstContourConnected = false;
        bufferCount = 0;
        bufferWriteIndex = 0;
        bufferReadIndex = 0;
        
        // Очищаем буферы
        while (bluetooth.available() > 0) {
            bluetooth.read();
        }
        
        // Не очищаем ringBuffer полностью, но сбрасываем указатели
        ringHead = 0;
        ringTail = 0;
        
        Serial.print(F("{\"event\":\"FIRST_CONTOUR_LOST\","));
        Serial.print(F("\"stats\":{\"rcvd\":"));
        Serial.print(packetsReceived);
        Serial.print(F(",\"valid\":"));
        Serial.print(packetsValid);
        Serial.print(F(",\"dropped\":"));
        Serial.print(packetsDropped);
        Serial.println(F("}}"));
    }
}

/*------------------------------------------------------------------------------
 ПОЛУЧЕНИЕ ПОСЛЕДНИХ ДАННЫХ
------------------------------------------------------------------------------*/
void getLatestFirstContourData() {
    if (bufferCount > 0) {
        int lastIndex = (bufferWriteIndex - 1 + DATA_BUFFER_SIZE) % DATA_BUFFER_SIZE;
        memcpy(&currentFirstData, &dataBuffer[lastIndex], sizeof(FirstContourData));
    } else {
        memset(&currentFirstData, 0, sizeof(FirstContourData));
    }
}

/*------------------------------------------------------------------------------
 ИНИЦИАЛИЗАЦИЯ ETHERNET
------------------------------------------------------------------------------*/
void initEthernet() {
    byte macBuffer[6];
    memcpy_P(macBuffer, mac, 6);
    Ethernet.init(ETH_CS_PIN);
    Ethernet.begin(macBuffer, ip);
    delay(1000);
    
    if (Ethernet.hardwareStatus() == EthernetNoHardware) {
        Serial.println(F("{\"eth\":\"NO_HARDWARE\"}"));
        ethernet_available = false;
        return;
    }
    
    ethernet_link = (Ethernet.linkStatus() == LinkON);
    ethernet_available = true;
    Udp.begin(localPort);
    
    if (ethernet_link) Serial.println(F("{\"eth\":\"OK_LINK_UP\"}"));
    else Serial.println(F("{\"eth\":\"OK_LINK_DOWN\"}"));
}

/*------------------------------------------------------------------------------
 ИНИЦИАЛИЗАЦИЯ HX711
------------------------------------------------------------------------------*/
void initHX711() {
    loadCell1.begin(LOADCELL1_DT, LOADCELL1_SCK);
    delay(10);
    for (int i = 0; i < 10; i++) {
        if (loadCell1.is_ready()) { hx711_1_available = true; break; }
        delay(50);
    }
    if (hx711_1_available) {
      //  long reading = 0;
      //  for (int i = 0; i < 10; i++) {
      //      if (loadCell1.is_ready()) reading += loadCell1.read();
      //      delay(10);
      //  }
      //  offset1 = reading / 10;
      //  loadCell1.set_offset(offset1);
        loadCell1.set_scale(scale1);
        loadCell1.tare();
        Serial.println(F("{\"hx711_1\":\"OK\"}"));
    } else {
        Serial.println(F("{\"hx711_1\":\"NOT_FOUND\"}"));
    }
    
    loadCell2.begin(LOADCELL2_DT, LOADCELL2_SCK);
    delay(10);
    for (int i = 0; i < 10; i++) {
        if (loadCell2.is_ready()) { hx711_2_available = true; break; }
        delay(50);
    }
    if (hx711_2_available) {
        //long reading = 0;
        //for (int i = 0; i < 10; i++) {
        //    if (loadCell2.is_ready()) reading += loadCell2.read();
        //    delay(10);
        //}
        //offset2 = reading / 10;
        //loadCell2.set_offset(offset2);
        loadCell2.set_scale(scale2);
        loadCell2.tare();
        Serial.println(F("{\"hx711_2\":\"OK\"}"));
    } else {
        Serial.println(F("{\"hx711_2\":\"NOT_FOUND\"}"));
    }
}

/*------------------------------------------------------------------------------
 ЧТЕНИЕ ТЕНЗОДАТЧИКОВ
------------------------------------------------------------------------------*/
void readHX711() {
    if (hx711_1_available && loadCell1.is_ready()) {
        //long raw = loadCell1.read();
        //float weight = (raw - offset1) / scale1;
        //long scaled = weight * 100;
        long scaled = loadCell1.get_units(5) / 10;
    //    if (scaled > 32767) scaled = 132767;
    //    if (scaled < -32768) scaled = -132768;
        fullData.loadCell1 = (int16_t)scaled;
    //} else {
    //    fullData.loadCell1 = 0;
    }
    
    if (hx711_2_available && loadCell2.is_ready()) {
        //long raw = loadCell2.read();
        //float weight = (raw - offset2) / scale2;
        //long scaled = weight * 100;
        long scaled = loadCell2.get_units(5) / 10;
        //if (scaled > 32767) scaled = 132767;
        //if (scaled < -32768) scaled = -132768;
        fullData.loadCell2 = (int16_t)scaled;
    //} else {
        //fullData.loadCell2 = 0;
    }
}

/*------------------------------------------------------------------------------
 ЧТЕНИЕ МИКРОФОНА HW-484 (LM386)
 Измеряем пик-пик амплитуду за окно 50мс, переводим в дБ (0-100 условных единиц)
------------------------------------------------------------------------------*/
void readMicrophone() {
    const unsigned long sampleWindow = 50; // мс
    unsigned long startMs = millis();

    int signalMax = 0;
    int signalMin = 1023;

    // Собираем пик-пик за 50мс
    while (millis() - startMs < sampleWindow) {
        int sample = analogRead(MIC_PIN);
        if (sample > signalMax) signalMax = sample;
        if (sample < signalMin) signalMin = sample;
    }

    int peakToPeak = signalMax - signalMin; // 0..1023

    // Переводим в дБ: 20 * log10(amplitude / ref)
    // ref = 1 (минимальный шум), clamp в диапазон 0-100
    float db = 0;
    if (peakToPeak > 1) {
        db = 20.0 * log10((float)peakToPeak);
        // log10(1023) ≈ 60 дБ относительных единиц
        // Нормируем в 0-100
        db = (db / 60.0) * 100.0;
        if (db > 100.0) db = 100.0;
        if (db < 0.0)   db = 0.0;
    }

    fullData.soundLevel = (uint8_t)db;
}

/*------------------------------------------------------------------------------
 ФОРМИРОВАНИЕ JSON
------------------------------------------------------------------------------*/
void buildJSON() {
    char* p = jsonBuffer;
    uint32_t timestamp = (currentFirstData.timestamp != 0) ? currentFirstData.timestamp : millis();
    
    p += sprintf_P(p, PSTR("{\"t\":%lu,\"d\":%u,\"m\":["), timestamp, fullData.deviceId);
    for (int i = 0; i < 4; i++) {
        if (i > 0) *p++ = ',';
        if (fullData.motorTemp[i] < -9000) p += sprintf_P(p, PSTR("null"));
        else p += sprintf(p, "%d", fullData.motorTemp[i]);
    }
    p += sprintf_P(p, PSTR("],\"r\":["));
    for (int i = 0; i < 4; i++) {
        if (i > 0) *p++ = ',';
        p += sprintf(p, "%d", fullData.rpm[i]);
    }
    p += sprintf_P(p, PSTR("],\"l\":[%d,%d],\"a\":[%d,%d,%d],\"s\":%d,\"f\":%d}"),
           fullData.loadCell1, fullData.loadCell2,
           fullData.accel[0], fullData.accel[1], fullData.accel[2],
           fullData.soundLevel, firstContourConnected ? 1 : 0);
}

/*------------------------------------------------------------------------------
 ОТПРАВКА НА АРМ
------------------------------------------------------------------------------*/
void sendUARTData() {
    buildJSON();
    Serial.println(jsonBuffer);
}

/*------------------------------------------------------------------------------
 ОТПРАВКА ПО UDP
------------------------------------------------------------------------------*/
void sendUDPBroadcast() {
    if (!ethernet_available) return;
    buildJSON();
    Udp.beginPacket(broadcastIp, localPort);
    Udp.print(jsonBuffer);
    Udp.endPacket();
}

/*------------------------------------------------------------------------------
 SETUP
------------------------------------------------------------------------------*/
void setup() {
    Serial.begin(115200);
    delay(100);
    Serial.println(F("{\"status\":\"STARTUP\",\"device\":\"NANO_MARKER_V3\"}"));
    Serial.println(F("{\"config\":\"Bluetooth speed 19200\"}"));
    
    bluetooth.begin(SERIAL_BAUD);
    delay(100);
    Serial.println(F("{\"bt\":\"INITIALIZED\"}"));
    
    initHX711();
    initEthernet();
    
    fullData.deviceId = 2;
    Serial.println(F("{\"status\":\"READY\"}"));
}

/*------------------------------------------------------------------------------
 LOOP
------------------------------------------------------------------------------*/
void loop() {
    unsigned long now = millis();
    
    // Прием данных
    receiveFromFirstContour();
    
    // Обновление текущих данных
    getLatestFirstContourData();
    
    // Копирование данных в полную структуру
    memcpy(fullData.motorTemp, currentFirstData.motorTemp, sizeof(currentFirstData.motorTemp));
    memcpy(fullData.rpm, currentFirstData.rpm, sizeof(currentFirstData.rpm));
    memcpy(fullData.accel, currentFirstData.accel, sizeof(currentFirstData.accel));
    
    // Чтение локальных датчиков
    //static unsigned long lastRead = 0;
    //if (now - lastRead > 50) {
    //    lastRead = now;
    //    readHX711();
    //    readMicrophone();
    //}

    readHX711();
    readMicrophone();
    
    // Отправка данных
    if (now - lastUartTime >= UART_INTERVAL) {
        sendUARTData();
        lastUartTime = now;
    }
    
    if (now - lastUdpTime >= UDP_INTERVAL) {
        sendUDPBroadcast();
        lastUdpTime = now;
    }
    
    delay(10);
}
