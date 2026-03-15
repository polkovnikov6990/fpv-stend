/*------------------------------------------------------------------------------
  ArduinoIde 2.3.8
  ПРОШИВКА ДЛЯ ARDUINO MINI PRO v5
  - Скорость Bluetooth 57600 бод
------------------------------------------------------------------------------*/

#include <Wire.h>
#include <util/atomic.h>  // ВАЖНО: добавляем этот заголовок!
#include <avr/sleep.h>

/*------------------------------------------------------------------------------
  ПИНЫ И НАСТРОЙКИ
------------------------------------------------------------------------------*/
const int TCRT_PINS[] = {2, 3, 4, 5};
const int NTC_PINS[] = {A0, A1, A2, A3};
const int ADXL345_ADDRESS = 0x53;

const unsigned long SEND_INTERVAL = 200;
const unsigned long RPM_INTERVAL = 1000;
const unsigned long SERIAL_BAUD = 57600;

/*------------------------------------------------------------------------------
  СТРУКТУРА ДАННЫХ
------------------------------------------------------------------------------*/
struct __attribute__((packed)) SensorData {
  uint16_t deviceId;
  uint32_t timestamp;
  int16_t motorTemp[4];
  uint16_t rpm[4];
  int16_t accel[3];
  uint8_t checksum;
} sensorData;

/*------------------------------------------------------------------------------
  ПЕРЕМЕННЫЕ ДЛЯ ПРЕРЫВАНИЙ
------------------------------------------------------------------------------*/
volatile uint16_t pulseCount[4] = {0, 0, 0, 0};
volatile unsigned long lastPulseTime[4] = {0, 0, 0, 0};
const unsigned long DEBOUNCE_TIME = 1000;

volatile uint8_t pcintState[2] = {HIGH, HIGH};
bool adxl345_available = false;

unsigned long lastSendTime = 0;
unsigned long lastRpmTime = 0;
unsigned long currentTime = 0;

bool debugMode = true;

/*------------------------------------------------------------------------------
  ПРЕРЫВАНИЯ ДЛЯ D2, D3
------------------------------------------------------------------------------*/
void countPulse0() {
  unsigned long now = micros();
  if (now - lastPulseTime[0] > DEBOUNCE_TIME) {
    pulseCount[0]++;
    lastPulseTime[0] = now;
  }
}

void countPulse1() {
  unsigned long now = micros();
  if (now - lastPulseTime[1] > DEBOUNCE_TIME) {
    pulseCount[1]++;
    lastPulseTime[1] = now;
  }
}

/*------------------------------------------------------------------------------
  НАСТРОЙКА PCINT
------------------------------------------------------------------------------*/
void setupPCINT() {
  PCICR |= (1 << PCIE2);
  PCMSK2 = (1 << PCINT4) | (1 << PCINT5);
  pcintState[0] = digitalRead(4);
  pcintState[1] = digitalRead(5);
}

ISR(PCINT2_vect) {
  unsigned long now = micros();
  
  uint8_t currentState = digitalRead(4);
  if (currentState != pcintState[0]) {
    if (currentState == LOW) {
      if (now - lastPulseTime[2] > DEBOUNCE_TIME) {
        pulseCount[2]++;
        lastPulseTime[2] = now;
      }
    }
    pcintState[0] = currentState;
  }
  
  currentState = digitalRead(5);
  if (currentState != pcintState[1]) {
    if (currentState == LOW) {
      if (now - lastPulseTime[3] > DEBOUNCE_TIME) {
        pulseCount[3]++;
        lastPulseTime[3] = now;
      }
    }
    pcintState[1] = currentState;
  }
}

/*------------------------------------------------------------------------------
  РАСЧЕТ ОБОРОТОВ - ИСПРАВЛЕНО!
------------------------------------------------------------------------------*/
void calculateRPM() {
  currentTime = millis();
  
  if (currentTime - lastRpmTime >= RPM_INTERVAL) {
    uint16_t tempPulses[4];
    
    // ИСПРАВЛЕНО: правильное написание и добавлен заголовок
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
      memcpy(tempPulses, (const void*)pulseCount, sizeof(tempPulses));
      memset((void*)pulseCount, 0, sizeof(pulseCount));
    }
    
    for (int i = 0; i < 4; i++) {
      sensorData.rpm[i] = tempPulses[i] * 60;
    }
    
    lastRpmTime = currentTime;
    
    if (debugMode && (sensorData.rpm[0] > 0 || sensorData.rpm[1] > 0 || 
                      sensorData.rpm[2] > 0 || sensorData.rpm[3] > 0)) {
      //Serial.print("RPM: ");
      for (int i = 0; i < 4; i++) {
        //Serial.print(sensorData.rpm[i]);
        //Serial.print(" ");
      }
      //Serial.println();
    }
  }
}

/*------------------------------------------------------------------------------
  ЧТЕНИЕ NTC
------------------------------------------------------------------------------*/
void readNTC() {
  for (int i = 0; i < 4; i++) {
    int raw = analogRead(NTC_PINS[i]);
    
    if (raw > 10 && raw < 1013) {
      float resistance = 10000.0 / ((1023.0 / raw) - 1.0);
      
      if (resistance > 100 && resistance < 1000000) {
        float logR = log(resistance);
        float temp = (-1.0 / (0.001129148 + (0.000234125 * logR) + 
                    (0.0000000876741 * logR * logR * logR))) - 273.15;
        sensorData.motorTemp[i] = (int16_t)(temp * 100);
      } else {
        sensorData.motorTemp[i] = -9999;
      }
    } else {
      sensorData.motorTemp[i] = -9999;
    }
  }
}

/*------------------------------------------------------------------------------
  ADXL345
------------------------------------------------------------------------------*/
void initADXL345() {
  Wire.begin();
  Wire.beginTransmission(ADXL345_ADDRESS);
  if (Wire.endTransmission() == 0) {
    Wire.beginTransmission(ADXL345_ADDRESS);
    Wire.write(0x2D);
    Wire.write(0x08);
    Wire.endTransmission();
    
    adxl345_available = true;
    Serial.println("ADXL345: OK");
  } else {
    adxl345_available = false;
    Serial.println("ADXL345: NOT FOUND");
  }
}

void readADXL345() {
  if (!adxl345_available) {
    sensorData.accel[0] = 0;
    sensorData.accel[1] = 0;
    sensorData.accel[2] = 0;
    return;
  }
  
  Wire.beginTransmission(ADXL345_ADDRESS);
  Wire.write(0x32);
  Wire.endTransmission(false);
  
  Wire.requestFrom(ADXL345_ADDRESS, 6);
  
  if (Wire.available() >= 6) {
    sensorData.accel[0] = Wire.read() | (Wire.read() << 8);
    sensorData.accel[1] = Wire.read() | (Wire.read() << 8);
    sensorData.accel[2] = Wire.read() | (Wire.read() << 8);
  }
}

/*------------------------------------------------------------------------------
  КОНТРОЛЬНАЯ СУММА
------------------------------------------------------------------------------*/
uint8_t calculateChecksum(uint8_t* data, size_t len) {
  uint8_t sum = 0;
  for (size_t i = 0; i < len - 1; i++) {
    sum ^= data[i];
  }
  return sum;
}

/*------------------------------------------------------------------------------
  ОТПРАВКА ДАННЫХ
------------------------------------------------------------------------------*/
void sendData() {
  sensorData.deviceId = 1;
  sensorData.timestamp = millis();
  sensorData.checksum = 0;
  
  uint8_t* dataPtr = (uint8_t*)&sensorData;
  sensorData.checksum = calculateChecksum(dataPtr, sizeof(SensorData));
  
  Serial.write(dataPtr, sizeof(SensorData));
}

/*------------------------------------------------------------------------------
  ДИАГНОСТИКА
------------------------------------------------------------------------------*/
void diagnose() {
  Serial.println("\n=== DIAGNOSTICS ===");
  
  for (int i = 0; i < 4; i++) {
    int state = digitalRead(TCRT_PINS[i]);
    Serial.print("TCRT"); Serial.print(i);
    Serial.print(" (Pin "); Serial.print(TCRT_PINS[i]);
    Serial.print("): ");
    Serial.println(state ? "HIGH" : "LOW");
  }
  
  // Показываем текущие значения
  noInterrupts();
  Serial.println("\nCurrent pulse counts:");
  for (int i = 0; i < 4; i++) {
    Serial.print("  Motor "); Serial.print(i);
    Serial.print(": "); Serial.println(pulseCount[i]);
  }
  interrupts();
  
  Serial.println("=== END ===\n");
}

/*------------------------------------------------------------------------------
  SETUP
------------------------------------------------------------------------------*/
void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(1000);
  
  Serial.println("\n=================================");
  Serial.println("FIRST CONTOUR v3.1 - FIXED");
  Serial.println("HC-06 on hardware UART (TX/RX)");
  Serial.print("Baud rate: "); Serial.println(SERIAL_BAUD);
  Serial.println("=================================");
  
  for (int i = 0; i < 4; i++) {
    pinMode(TCRT_PINS[i], INPUT_PULLUP);
  }
  
  attachInterrupt(digitalPinToInterrupt(2), countPulse0, FALLING);
  attachInterrupt(digitalPinToInterrupt(3), countPulse1, FALLING);
  Serial.println("INT: D2,D3 configured");
  
  setupPCINT();
  Serial.println("PCINT: D4,D5 configured");
  
  initADXL345();
  
  Serial.println("\n=== SYSTEM READY ===\n");
  diagnose();
}

/*------------------------------------------------------------------------------
  LOOP
------------------------------------------------------------------------------*/
void loop() {
  currentTime = millis();
  
  static unsigned long lastRead = 0;
  if (currentTime - lastRead > 50) {
    lastRead = currentTime;
    readNTC();
    readADXL345();
  }
  
  calculateRPM();
  
  if (currentTime - lastSendTime >= SEND_INTERVAL) {
    sendData();
    lastSendTime = currentTime;
  }
  
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'd') diagnose();
    if (c == 'r') {
      noInterrupts();
      for (int i = 0; i < 4; i++) pulseCount[i] = 0;
      interrupts();
      Serial.println("Counters reset");
    }
  }
  
  delay(5);
}
