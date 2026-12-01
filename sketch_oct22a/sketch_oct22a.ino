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

uint8_t broadcastAddress[] = {
  0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF
};


// =====================================
// DATA STRUCTURE
// =====================================

typedef struct __attribute__((packed)) {

  char uuid[37];

  int32_t rssi;

  uint32_t packetID;

} BeaconPacket;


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
// SEND DATA USING ESP-NOW
// =====================================

void sendBeaconData(int rssi, String uuid) {

  BeaconPacket packet = {};

  strcpy(
    packet.uuid,
    uuid.c_str()
  );

  packet.rssi = rssi;

  packet.packetID = ++packetCounter;

  esp_err_t result = esp_now_send(
    broadcastAddress,
    (uint8_t*)&packet,
    sizeof(packet)
  );

  if (result == ESP_OK) {

    // Packet queued successfully

  } else {

    // ESP-NOW send error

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

  if (len != sizeof(BeaconPacket)) {
    return;
  }

  BeaconPacket packet;

  memcpy(&packet, data, sizeof(packet));

  // Ensure valid string termination

  packet.uuid[sizeof(packet.uuid) - 1] = '\0';

  char macStr[18];

  snprintf(
    macStr,
    sizeof(macStr),
    "%02X:%02X:%02X:%02X:%02X:%02X",
    info->src_addr[0],
    info->src_addr[1],
    info->src_addr[2],
    info->src_addr[3],
    info->src_addr[4],
    info->src_addr[5]
  );

  Serial.print("{");

  Serial.print("\"source\":\"");
  Serial.print("remote");
  Serial.print("\"");

  Serial.print(",\"tag_id\":\"");
  Serial.print(packet.uuid);
  Serial.print("\"");

  Serial.print(",\"db\":\"");
  Serial.print(packet.rssi);
  Serial.print("\"");

  Serial.println("}");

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

    while (true) {
      delay(1000);
    }

  }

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

    if (manufacturerData.length() > 0) {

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

    }


    // =================================
    // PRINT LOCAL DATA
    // =================================

    Serial.print("{");

    Serial.print("\"source\":\"");
    Serial.print("local");
    Serial.print("\"");

    Serial.print(",\"tag_id\":\"");
    Serial.print(result);
    Serial.print("\"");

    Serial.print(",\"db\":\"");
    Serial.print(db);
    Serial.print("\"");

    Serial.println("}");


    // =================================
    // SEND DATA USING ESP-NOW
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


  // ESP-NOW INITIALIZATION

  initESPNow();


  // BLE INITIALIZATION

  BLEDevice::init("");

  pBLEScan = BLEDevice::getScan();

  pBLEScan->setAdvertisedDeviceCallbacks(
    new BeaconCallbacks()
  );

  pBLEScan->setActiveScan(true);

  pBLEScan->setInterval(100);

  pBLEScan->setWindow(99);

}


// =====================================
// MAIN LOOP
// =====================================

void loop() {

  pBLEScan->start(1, false);

  pBLEScan->clearResults();

  delay(100);

}