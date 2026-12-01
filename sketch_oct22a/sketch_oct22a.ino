
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

#include <BLEDevice.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>

#include <string.h>

// =====================================
// BLE CONFIGURATION
// =====================================

BLEScan* pBLEScan;

const uint8_t TARGET_UUID[16] = {
  0x12, 0x34, 0x56, 0x78,
  0x12, 0x34,
  0x12, 0x34,
  0x12, 0x34,
  0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC
};

uint32_t packetCounter = 0;


// =====================================
// ESP-NOW CONFIGURATION
// =====================================

#define WIFI_CHANNEL 1

#define BATCH_SIZE 5
#define TX_QUEUE_SIZE 64
#define RX_QUEUE_SIZE 8

uint8_t broadcastAddress[] = {
  0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF
};


// =====================================
// DATA STRUCTURES
// =====================================

typedef struct __attribute__((packed)) {

  char uuid[37];

  int32_t rssi;

  uint32_t packetID;

} BeaconRecord;


typedef struct __attribute__((packed)) {

  uint8_t count;

  BeaconRecord records[BATCH_SIZE];

} BeaconBatch;


// =====================================
// FIFO QUEUES
// =====================================

BeaconRecord txQueue[TX_QUEUE_SIZE];

BeaconBatch rxQueue[RX_QUEUE_SIZE];

volatile uint16_t txHead = 0;
volatile uint16_t txTail = 0;
volatile uint16_t txCount = 0;

volatile uint8_t rxHead = 0;
volatile uint8_t rxTail = 0;
volatile uint8_t rxCount = 0;

portMUX_TYPE queueMux = portMUX_INITIALIZER_UNLOCKED;


// =====================================
// TRANSMISSION STATE
// =====================================

BeaconBatch pendingBatch;

uint8_t pendingCount = 0;

bool pendingValid = false;

volatile bool txInFlight = false;
volatile bool txCallbackDone = false;
volatile bool txCallbackSuccess = false;

unsigned long retryTime = 0;

uint32_t droppedTxRecords = 0;
uint32_t droppedRxBatches = 0;


// =====================================
// IBEACON UUID DETECTION
// =====================================

bool isTargetIBeacon(String data) {

  int len = data.length();

  int uuidOffset = -1;

  if (len >= 25 &&
      (uint8_t)data[0] == 0x4C &&
      (uint8_t)data[1] == 0x00 &&
      (uint8_t)data[2] == 0x02 &&
      (uint8_t)data[3] == 0x15) {

    uuidOffset = 4;
  }

  else if (len >= 23 &&
           (uint8_t)data[0] == 0x02 &&
           (uint8_t)data[1] == 0x15) {

    uuidOffset = 2;
  }

  if (uuidOffset < 0 || len < uuidOffset + 16) {
    return false;
  }

  for (int i = 0; i < 16; i++) {

    if ((uint8_t)data[uuidOffset + i] != TARGET_UUID[i]) {
      return false;
    }

  }

  return true;
}


// =====================================
// ADD DATA TO TX FIFO
// =====================================

void sendBeaconData(int rssi, String uuid) {

  BeaconRecord record = {};

  strncpy(
    record.uuid,
    uuid.c_str(),
    sizeof(record.uuid) - 1
  );

  record.rssi = rssi;

  record.packetID = ++packetCounter;


  portENTER_CRITICAL(&queueMux);

  if (txCount < TX_QUEUE_SIZE) {

    txQueue[txTail] = record;

    txTail = (txTail + 1) % TX_QUEUE_SIZE;

    txCount++;

  }

  else {

    droppedTxRecords++;

  }

  portEXIT_CRITICAL(&queueMux);

}


// =====================================
// PREPARE BATCH
// =====================================

bool prepareBatch() {

  if (pendingValid) {
    return true;
  }

  portENTER_CRITICAL(&queueMux);

  if (txCount == 0) {

    portEXIT_CRITICAL(&queueMux);

    return false;
  }

  uint16_t availableCount = txCount;

  pendingCount = (availableCount < BATCH_SIZE)
                ? availableCount
                : BATCH_SIZE;

  pendingBatch.count = pendingCount;

  for (int i = 0; i < pendingCount; i++) {

    uint16_t index =
      (txHead + i) % TX_QUEUE_SIZE;

    pendingBatch.records[i] = txQueue[index];

  }

  pendingValid = true;

  portEXIT_CRITICAL(&queueMux);

  return true;
}


// =====================================
// ESP-NOW SEND CALLBACK
// =====================================

void onDataSent(
  const wifi_tx_info_t *info,
  esp_now_send_status_t status
) {

  portENTER_CRITICAL(&queueMux);

  txCallbackSuccess =
    (status == ESP_NOW_SEND_SUCCESS);

  txCallbackDone = true;

  portEXIT_CRITICAL(&queueMux);

}


// =====================================
// PROCESS TRANSMISSION RESULT
// =====================================

void processTxResult() {

  bool done;
  bool success;

  portENTER_CRITICAL(&queueMux);

  done = txCallbackDone;
  success = txCallbackSuccess;

  if (done) {

    txCallbackDone = false;

    txInFlight = false;

  }

  portEXIT_CRITICAL(&queueMux);


  if (!done) {
    return;
  }


  if (success) {

    // Remove successfully transmitted records

    portENTER_CRITICAL(&queueMux);

    for (int i = 0; i < pendingCount; i++) {

      txHead = (txHead + 1) % TX_QUEUE_SIZE;

      txCount--;

    }

    portEXIT_CRITICAL(&queueMux);


    pendingValid = false;

    pendingCount = 0;

    retryTime = 0;

  }

  else {

    // Keep batch and retry later

    retryTime = millis() + 50;

  }

}


// =====================================
// PROCESS TX QUEUE
// =====================================

void processTx() {

  processTxResult();

  if (txInFlight) {
    return;
  }

  if (!prepareBatch()) {
    return;
  }

  if (millis() < retryTime) {
    return;
  }


  // Lock the pending batch until callback

  portENTER_CRITICAL(&queueMux);

  txInFlight = true;

  portEXIT_CRITICAL(&queueMux);


  esp_err_t result = esp_now_send(
    broadcastAddress,
    (uint8_t*)&pendingBatch,
    sizeof(BeaconBatch)
  );


  if (result != ESP_OK) {

    portENTER_CRITICAL(&queueMux);

    txInFlight = false;

    portEXIT_CRITICAL(&queueMux);

    retryTime = millis() + 50;

  }

}


// =====================================
// RECEIVE DATA FROM OTHER ESP32
// =====================================

void onDataReceived(
  const esp_now_recv_info_t *info,
  const uint8_t *data,
  int len
) {

  if (len != sizeof(BeaconBatch)) {
    return;
  }

  BeaconBatch batch;

  memcpy(&batch, data, sizeof(batch));

  if (batch.count == 0 || batch.count > BATCH_SIZE) {
    return;
  }


  // Store received batch in RX FIFO

  portENTER_CRITICAL(&queueMux);

  if (rxCount < RX_QUEUE_SIZE) {

    rxQueue[rxTail] = batch;

    rxTail = (rxTail + 1) % RX_QUEUE_SIZE;

    rxCount++;

  }

  else {

    droppedRxBatches++;

  }

  portEXIT_CRITICAL(&queueMux);

}


// =====================================
// PRINT RECEIVED REMOTE DATA
// =====================================

void processRxQueue() {

  BeaconBatch batch;

  bool available = false;

  portENTER_CRITICAL(&queueMux);

  if (rxCount > 0) {

    batch = rxQueue[rxHead];

    rxHead = (rxHead + 1) % RX_QUEUE_SIZE;

    rxCount--;

    available = true;

  }

  portEXIT_CRITICAL(&queueMux);


  if (!available) {
    return;
  }


  for (int i = 0; i < batch.count; i++) {

    BeaconRecord &packet = batch.records[i];

    packet.uuid[sizeof(packet.uuid) - 1] = '\0';

    Serial.print("{");

    Serial.print("\"source\":\"remote\"");

    Serial.print(",\"tag_id\":\"");
    Serial.print(packet.uuid);
    Serial.print("\"");

    Serial.print(",\"db\":\"");
    Serial.print(packet.rssi);
    Serial.print("\"");

    // Serial.print(",\"packetID\":");
    // Serial.print(packet.packetID);

    Serial.println("}");

  }

}


// =====================================
// ESP-NOW INITIALIZATION
// =====================================

void initESPNow() {

  WiFi.mode(WIFI_STA);

  WiFi.disconnect();

  delay(100);

  esp_wifi_set_channel(
    WIFI_CHANNEL,
    WIFI_SECOND_CHAN_NONE
  );


  if (esp_now_init() != ESP_OK) {

    Serial.println("ESP-NOW INIT FAILED");

    while (true) {
      delay(1000);
    }

  }


  esp_now_peer_info_t peerInfo = {};

  memcpy(
    peerInfo.peer_addr,
    broadcastAddress,
    6
  );

  peerInfo.channel = WIFI_CHANNEL;

  peerInfo.encrypt = false;

  peerInfo.ifidx = WIFI_IF_STA;


  if (esp_now_add_peer(&peerInfo) != ESP_OK) {

    Serial.println("PEER ADD FAILED");

    while (true) {
      delay(1000);
    }

  }


  esp_now_register_send_cb(onDataSent);

  esp_now_register_recv_cb(onDataReceived);

}


// =====================================
// BLE CALLBACK
// =====================================

class BeaconCallbacks : public BLEAdvertisedDeviceCallbacks {

  void onResult(BLEAdvertisedDevice device) override {

    if (!device.haveManufacturerData()) {
      return;
    }


    String manufacturerData =
      device.getManufacturerData();


    if (!isTargetIBeacon(manufacturerData)) {
      return;
    }


    int rssi = device.getRSSI();

    String db = String(rssi);


    // =================================
    // EXTRACT UUID
    // =================================

    String result = "";

    for (
      int i = 4;
      i < manufacturerData.length() - 5;
      i++
    ) {

      char buffer[3];

      sprintf(
        buffer,
        "%02X",
        (uint8_t)manufacturerData[i]
      );

      result += buffer;

    }


    // =================================
    // PRINT LOCAL DATA
    // =================================

    Serial.print("{");

    Serial.print("\"source\":\"local\"");

    Serial.print(",\"tag_id\":\"");
    Serial.print(result);
    Serial.print("\"");

    Serial.print(",\"db\":\"");
    Serial.print(db);
    Serial.print("\"");

    Serial.println("}");


    // =================================
    // ADD TO TX FIFO
    // =================================

    sendBeaconData(
      rssi,
      result
    );

  }

};


// =====================================
// SETUP
// =====================================

void setup() {

  Serial.begin(115200);

  delay(2000);


  // ESP-NOW

  initESPNow();


  // BLE

  BLEDevice::init("");

  pBLEScan = BLEDevice::getScan();

  pBLEScan->setAdvertisedDeviceCallbacks(
    new BeaconCallbacks()
  );

  pBLEScan->setActiveScan(true);

  pBLEScan->setInterval(100);

  pBLEScan->setWindow(99);


  Serial.println("SYSTEM READY");

}


// =====================================
// MAIN LOOP
// =====================================

void loop() {

  // BLE SCANNING

  pBLEScan->start(1, false);

  pBLEScan->clearResults();


  // =================================
  // PROCESS TX AND RX
  // =================================

  unsigned long startTime = millis();

  while (millis() - startTime < 250) {

    processTx();

    processRxQueue();

    delay(1);

  }

}
