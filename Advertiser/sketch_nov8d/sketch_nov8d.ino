#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEBeacon.h>
#include <BLEAdvertising.h>
#include <esp_gap_ble_api.h>

// ===== Apple iBeacon Configuration =====

#define BEACON_UUID  "BC9A7856-3412-3412-3412-341278563412"

#define BEACON_MAJOR 1
#define BEACON_MINOR 1

#define BEACON_TX_POWER -59

// 250 ms / 0.625 ms = 400
#define ADV_INTERVAL 400

BLEAdvertising *pAdvertising;

void setup() {

  delay(1000);

  // Initialize BLE
  BLEDevice::init("");

  // Create iBeacon payload
  BLEBeacon beacon;

  beacon.setManufacturerId(0x4C00);
  beacon.setProximityUUID(BLEUUID(BEACON_UUID));
  beacon.setMajor(BEACON_MAJOR);
  beacon.setMinor(BEACON_MINOR);
  beacon.setSignalPower(BEACON_TX_POWER);

  // Advertising data
  BLEAdvertisementData advData;

  advData.setFlags(0x06);
  advData.setManufacturerData(beacon.getData());

  pAdvertising = BLEDevice::getAdvertising();

  pAdvertising->setAdvertisementData(advData);

  // No scan response
  pAdvertising->setScanResponse(false);

  // Non-connectable advertising
  pAdvertising->setAdvertisementType(ADV_TYPE_NONCONN_IND);

  // Advertising interval: 250 ms
  pAdvertising->setMinInterval(ADV_INTERVAL);
  pAdvertising->setMaxInterval(ADV_INTERVAL);

  // Start advertising
  pAdvertising->start();
}

void loop() {
  delay(1000);
}