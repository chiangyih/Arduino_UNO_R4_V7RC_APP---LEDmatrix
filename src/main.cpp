#include <Arduino.h>
#include <ArduinoBLE.h>
#include <Arduino_LED_Matrix.h>
#include <cstring>

namespace {
constexpr char kDeviceName[] = "UNO-R4-BLE"; // 手機掃描顯示名稱
constexpr int kMaxPayload = 128; // BLE 寫入最大長度
constexpr int kRightOffset = 3;  // 右搖桿起始索引 (第 4 字元)
constexpr int kLeftOffset = 7;   // 左搖桿起始索引 (第 8 字元)
constexpr int kStickLen = 4;     // 搖桿數值長度
constexpr int kStickMin = 1000;
constexpr int kStickMax = 2000;
constexpr int kMatrixWidth = 12;
constexpr int kMatrixHeight = 8;
constexpr int kLeftWidth = 3;
constexpr int kRightWidth = 3;
constexpr int kRightStart = kMatrixWidth - kRightWidth;
constexpr float kGamma = 1.0f;
constexpr uint8_t kMaxBars = kMatrixHeight;

ArduinoLEDMatrix matrix;
uint8_t gLeftLevel = 0;
uint8_t gRightLevel = 0;

// NUS (Nordic UART Service) 服務與接收特徵
BLEService uartService("6E400001-B5A3-F393-E0A9-E50E24DCCA9E");
BLECharacteristic uartRx(
  "6E400002-B5A3-F393-E0A9-E50E24DCCA9E",
  BLEWrite | BLEWriteWithoutResponse,
  kMaxPayload);

// 單行刷新顯示左右搖桿值（左先右後）
void printLine(const char *leftStick, const char *rightStick) {
  static int lastLineLen = 0;
  char line[32] = {0};
  int lineLen = snprintf(line, sizeof(line), "L:%s R:%s", leftStick, rightStick);
  if (lineLen <= 0) {
    return;
  }

  Serial.write('\r');
  Serial.print(line);
  if (lastLineLen > lineLen) {
    for (int i = lineLen; i < lastLineLen; ++i) {
      Serial.write(' ');
    }
  }
  Serial.write('\r');
  lastLineLen = lineLen;
}

// 讀取 BLE 資料並解析搖桿值
void handleRx() {
  if (!uartRx.written()) { // 沒有新的資料
    return;
  }

  uint8_t buffer[kMaxPayload];
  int len = uartRx.valueLength();
  if (len > kMaxPayload) {
    len = kMaxPayload;
  }
  uartRx.readValue(buffer, len);

  if (len < kLeftOffset + kStickLen) {
    return;
  }

  char rightStick[kStickLen + 1] = {0};
  char leftStick[kStickLen + 1] = {0};
  memcpy(rightStick, buffer + kRightOffset, kStickLen);
  memcpy(leftStick, buffer + kLeftOffset, kStickLen);
  printLine(leftStick, rightStick);

  const int leftValue = strtol(leftStick, nullptr, 10);
  const int rightValue = strtol(rightStick, nullptr, 10);
  const int leftClamped = constrain(leftValue, kStickMin, kStickMax); // 夾在有效範圍內
  const int rightClamped = constrain(rightValue, kStickMin, kStickMax); // 夾在有效範圍內
  const float leftNorm = static_cast<float>(leftClamped - kStickMin) / (kStickMax - kStickMin);
  const float rightNorm = static_cast<float>(rightClamped - kStickMin) / (kStickMax - kStickMin);
  const float leftGamma = pow(leftNorm, kGamma); // 亮度曲線
  const float rightGamma = pow(rightNorm, kGamma); // 亮度曲線
  gLeftLevel = static_cast<uint8_t>(leftGamma * kMaxBars + 0.5f); // 0~8 格柱狀高度
  gRightLevel = static_cast<uint8_t>(rightGamma * kMaxBars + 0.5f); // 0~8 格柱狀高度
}

void renderMatrix() {
  uint8_t frame[kMatrixHeight][kMatrixWidth] = {0};
  for (int y = 0; y < kMatrixHeight; ++y) {
    const bool leftOn = y >= (kMatrixHeight - gLeftLevel); // 由下往上填滿
    const bool rightOn = y >= (kMatrixHeight - gRightLevel); // 由下往上填滿
    for (int x = 0; x < kLeftWidth; ++x) {
      frame[y][x] = leftOn ? 1 : 0;
    }
    for (int x = kLeftWidth; x < kRightStart; ++x) {
      frame[y][x] = 0; // 中間 3~8 欄保持不亮
    }
    for (int x = kRightStart; x < kMatrixWidth; ++x) {
      frame[y][x] = rightOn ? 1 : 0;
    }
  }
  matrix.renderBitmap(frame, kMatrixHeight, kMatrixWidth);
}
} // namespace

void setup() {
  Serial.begin(115200); // 序列埠監控

  matrix.begin();
  matrix.clear();

  if (!BLE.begin()) { // 初始化 BLE
    Serial.println("BLE init failed");
    while (true) {
      delay(1000);
    }
  }

  BLE.setLocalName(kDeviceName); // 設定廣播名稱
  BLE.setDeviceName(kDeviceName); // 設定裝置名稱
  BLE.setAdvertisedService(uartService); // 廣播 NUS 服務

  uartService.addCharacteristic(uartRx);
  BLE.addService(uartService);
  BLE.advertise(); // 開始廣播
}

void loop() {
  BLE.poll(); // 處理 BLE 事件
  BLEDevice central = BLE.central();

  if (central) { // 有裝置連線
    Serial.println("已連線成功");

    while (central.connected()) {
      BLE.poll(); // 處理 BLE 事件
      handleRx(); // 處理接收資料
      renderMatrix(); // 維持亮度 PWM
    }

    BLE.advertise(); // 斷線後重新廣播
  }
}