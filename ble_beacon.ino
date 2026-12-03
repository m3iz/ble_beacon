#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEServer.h>
#include <BLEScan.h>
#include <BLE2902.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <map>
#include "blink.h"

// ===== ДОБАВЛЕНО ДЛЯ UART =====
#include <HardwareSerial.h>
HardwareSerial SerialSTM(2);          // UART2 для связи с STM32
#define RX_BUF_SIZE 256
volatile int radio_state = 0;         // shared with the LED task
// ==============================

uint64_t chipId = 0;
uint8_t last3Bytes[3];
//bugs: когда выключается соовсем устройство rssi остается в списке маленьким. счетчик обнуления всей мапы как вариант. 
std::map<String, std::vector<int>> rssiData;
std::map<String, int[3]> lastData;//[1] - inRow, [2] - inZone

#define MODE 2
#define RLEVEL 3
#define SNUM 10
#define REPCOR 15

BLEServer* pServer;
BLECharacteristic* pCharacteristic;

int mval=0;
int rcounter = 0;
volatile bool inZone = false;
bool deviceFound = false;
bool inrow = false;

int counter = 0;
int decounter = 0;
int dcounter = 0;
int ledcounter = 0;
int leddecounter = 0;

//UUID для сервиса и характеристики
#define SERVICE_UUID        "0000180f-0000-1000-8000-00805f9b34fb"
#define CHARACTERISTIC_UUID "00002a19-0000-1000-8000-00805f9b34fb"

const int numBeacons = 10;

const int minRSSI = 75; //-85
const int minrRSSI = 60;

BLEScan* pBLEScan;

class MyAdvertisedDeviceCallbacks: public BLEAdvertisedDeviceCallbacks { 
    void onResult(BLEAdvertisedDevice advertisedDevice) {
   // if(!inZone){  
    BLEAddress deviceAddress = advertisedDevice.getAddress();

    // Извлекаем строку MAC-адреса
    String macAddress = deviceAddress.toString().c_str();

    // Извлекаем только первые 8 символов (первые 3 октета)
    String firstThreeOctets = macAddress.substring(0, 8);

    // Проверяем, сравниваем с "10:00:00"
    if (firstThreeOctets.equals("10:00:00")) {
      pBLEScan-> stop();
    }
    }
};

int midval(int *arr, int len){
  int result = 0;
  for(int i=0;i<len;i++){
    result+=arr[i];
  }
  return result/len;
}

void blinkTask(void *pvParameters) {
  while(1){
    BLINK_red();
  }
}

void scanTask(void *pvParameters) {
  for (;;) {
    inrow = false;
    deviceFound = false;
    BLEDevice::init("BLE_Scanner");
    pBLEScan = BLEDevice::getScan();
    pBLEScan->setAdvertisedDeviceCallbacks(new MyAdvertisedDeviceCallbacks());
    pBLEScan->setActiveScan(true);
    BLEScanResults foundDevices = pBLEScan->start(1);  
    int count = foundDevices.getCount();  
    int tval=100;  
    for (int j = 0; j < count; j++) 
    { 
      BLEAdvertisedDevice d = foundDevices.getDevice(j);
      String dMAC = d.getAddress().toString().c_str();      
      String firstThreeOctets = dMAC.substring(0, 8);
      // Проверяем, сравниваем с "10:00:00"
      if (firstThreeOctets.equals("10:00:00")) {          
          //Serial.print("Найден MAC: ");
          deviceFound = true;
          //Serial.println(dMAC);
          //Serial.print("RSSI: "); 
          Serial.println(d.getRSSI());

          if (rssiData.find(dMAC) == rssiData.end()) {
          // Если записи не существует, создаем новую
          rssiData[dMAC] = std::vector<int>();
          }
          // Добавляем текущее значение RSSI в массив для данного MAC-адреса
          if(dMAC.equals("10:00:00:00:00:00")){
              rssiData[dMAC].push_back(abs(d.getRSSI())-REPCOR);
          }else
          rssiData[dMAC].push_back(abs(d.getRSSI()));

          // Ограничиваем размер массива до 15
          if (rssiData[dMAC].size() > SNUM) {
            rssiData[dMAC].erase(rssiData[dMAC].begin());
          }

          // Вычисление среднего значения RSSI
          int sum = 0;
          counter = 0;
          decounter = 0;
          for (int value : rssiData[dMAC]) {
            sum += value;
            if(value<=minRSSI)counter++;
            else decounter++;
          }
          if((rssiData[dMAC][9]<=minrRSSI)&&(rssiData[dMAC][8]<=minrRSSI)&&(rssiData[dMAC][7]<=minrRSSI)){
            
            lastData[dMAC][1]=1;
            }
            else lastData[dMAC][1] = 0;
          //Serial.print("Counter "); Serial.println(counter);
          //Serial.print("Decounter "); Serial.println(decounter);
          int averageRssi = sum / rssiData[dMAC].size();
          lastData[dMAC][0] = averageRssi;

          //Serial.print("Среднее значение rssi:");
          //Serial.println(averageRssi);
                    
          if (counter>=SNUM){ 
            lastData[dMAC][2] = 1;   
          }   
          else if(decounter>=SNUM){
            lastData[dMAC][2] = 0;   
          }
          break;
        }
    }
    inZone = false;
    for (const auto& pair : lastData) {
      if(pair.second[1]==1) inrow = true;
      if(pair.second[2]==1) inZone = true;
      if (pair.second[0] < tval) {
            tval = pair.second[0];
      }
    }
    
    if(tval == mval){
      rcounter++;
    }else rcounter = 0;
    if(rcounter>35)lastData.clear();
    mval=tval;
    if(mval<=minrRSSI){
      ledcounter++;
      leddecounter = 0;
    }
    else {
      leddecounter++;
      ledcounter = 0;
    }
    if((ledcounter>=RLEVEL)&&(inrow))led=true;
    else if (leddecounter>=RLEVEL+3) led = false; //проверить отключение красного

  if(!deviceFound) {
    if(inZone)dcounter++;
    if(dcounter>=SNUM-10){
      inZone = false;
      dcounter = 0;
      mval = 100;
      rssiData.clear();
      lastData.clear();
    }
  }
  pBLEScan -> clearResults();
  
  //vTaskDelay(0); // Задержка перед сканированием
  }
}

// ===== ДОБАВЛЕНА ЗАДАЧА ЧТЕНИЯ UART =====
void uartReadTask(void *pvParameters)
{
    static char rxbuf[RX_BUF_SIZE];
    static uint16_t len = 0;
    uint32_t lastStatusTx = 0;
    uint8_t lastStatus = 0xff;

    while (true)
    {
        while (SerialSTM.available())
        {
            char c = SerialSTM.read();

            if (len < RX_BUF_SIZE - 1)
                rxbuf[len++] = c;

            rxbuf[len] = 0;

            if (strstr(rxbuf, "RADIO NEAR"))
            {
                radio_state = 1;
                Serial.println("radio_state = 2;");
                len = 0;
                memset(rxbuf, 0, sizeof(rxbuf));
            }
            if (strstr(rxbuf, "RADIO CLOSE"))
            {
              Serial.println("radio_state = 1;");
              radio_state = 2;
              len = 0;
              memset(rxbuf, 0, sizeof(rxbuf));
            }
            else if (strstr(rxbuf, "RADIO LOST") ||
                     strstr(rxbuf, "RADIO FAR"))
            {
                radio_state = 0;
               //Serial.println("RADIO = LOST/FAR");
                len = 0;
                memset(rxbuf, 0, sizeof(rxbuf));
            }

            // защита от переполнения
            if (len >= RX_BUF_SIZE - 2)
            {
                len = 0;
                memset(rxbuf, 0, sizeof(rxbuf));
            }
        }

        // Status for STM32/LSR: bit 0 = BLE warning, bit 1 = red zone.
        // Three-byte frame lets STM32 reject a partial/corrupt UART message.
        const uint8_t status = (inZone ? 1u : 0u) |
                               ((inZone && led) ? 2u : 0u);
        const uint32_t now = millis();
        if (status != lastStatus || (uint32_t)(now - lastStatusTx) >= 500u) {
            const uint8_t frame[3] = {0xA5u, status, (uint8_t)(status ^ 0xFFu)};
            SerialSTM.write(frame, sizeof frame);
            lastStatus = status;
            lastStatusTx = now;
        }

        vTaskDelay(pdMS_TO_TICKS(5));
    }
}
// =======================================

void setup() {
  Serial.begin(115200);
  
  // ===== ДОБАВЛЕНА ИНИЦИАЛИЗАЦИЯ UART2 =====
  SerialSTM.begin(115200, SERIAL_8N1, 18, 17);
  Serial.println("UART2 (SerialSTM) запущен: RX=GPIO18, TX=GPIO17");
  // ========================================

  BLINK_init();
  helloBlink();
  // Инициализация BLE сервера
  
  chipId = ESP.getEfuseMac();

  // Преобразовать первые 3 байта серийного номера в массив uint8_t

  last3Bytes[0] = (chipId >> 24) & 0xFF;
  last3Bytes[1] = (chipId >> 32) & 0xFF;
  last3Bytes[2] = (chipId >> 40) & 0xFF;

  // Создать MAC-адрес с первыми тремя октетами "10:00:00" и последними тремя октетами из last3Bytes
  uint8_t macAddress[] = {0x10, 0x00, 0x00, last3Bytes[0], last3Bytes[1], last3Bytes[2]};
  //uint8_t newMACAddress[] = {0x10, 0x00, 0x00, 0x00, 0x01, 0x0a};
  esp_base_mac_addr_set(macAddress);
 
  BLEDevice::init("Ble_device2");
 // BLEDevice::setPower(ESP_PWR_LVL_P7); //ESP_PWR_LVL_P7
  pServer = BLEDevice::createServer();
  BLEService *pService = pServer->createService(SERVICE_UUID);
  pCharacteristic = pService->createCharacteristic(
      CHARACTERISTIC_UUID,
      BLECharacteristic::PROPERTY_READ |
      BLECharacteristic::PROPERTY_WRITE
  );
  pCharacteristic->setValue("Hello, Client!");
  pService->start();

  // Размещение сервера на определенной GATT службе и характеристике
  pServer->getAdvertising()->addServiceUUID(pService->getUUID());
  pServer->getAdvertising()->start();

  // Запуск задачи для сканирования и индикации
  xTaskCreate(scanTask, "ScanTask", 4096, NULL, 1, NULL);
  xTaskCreate(blinkTask, "BLINK_red", 4096, NULL, 2, NULL);
  
  // ===== ДОБАВЛЕН ЗАПУСК ЗАДАЧИ UART =====
  xTaskCreate(uartReadTask, "UartRead", 3072, NULL, 1, NULL);
  // =======================================
}

void loop() {
  // Дополнительная логика BLE сервера может быть добавлена здесь
  // Оставлено пустым, как в исходной прошивке
}
