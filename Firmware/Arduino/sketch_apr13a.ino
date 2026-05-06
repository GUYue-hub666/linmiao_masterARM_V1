#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <ESP32Servo.h>

// OLED 初始化
Adafruit_SSD1306 display(128, 64, &Wire, -1);

// 引脚定义
const int potPins[5] = {0, 1, 2, 3, 4};        
const int servoPins[5] = {10, 7, 8, 9, 18}; 

Servo myServos[5];
float filteredAngles[5] = {90, 90, 90, 90, 90};
int lastOutput[5] = {90, 90, 90, 90, 90};

// --- 映射数据 (J1, J5 已修正为 0-180 范围) ---
float mReady[5]  = {0,   170, 110, 50,  0};   
float mDeploy[5] = {180, 60,  180, 180, 180}; 
float sReady[5]  = {0,   45,  32,  180, 105};
float sDeploy[5] = {180, 170, 180, 45,  105};

float alpha = 0.25; 
int deadzone = 2;

// 线性映射函数
float fmap(float x, float in_min, float in_max, float out_min, float out_max) {
  if (abs(in_min - in_max) < 0.1) return out_min;
  float res = (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
  return constrain(res, min(out_min, out_max), max(out_min, out_max));
}

void setup() {
  Serial.begin(115200);
  
  // 1. 初始化 I2C 和 OLED (严格按照你之前的正常逻辑)
  Wire.begin(5, 6);
  if(!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("OLED Init Failed");
  } else {
    // --- 这里是你之前“显示正常”的全部指令 ---
    display.setRotation(2);
    display.ssd1306_command(SSD1306_SEGREMAP | 0x1);
    display.ssd1306_command(SSD1306_COMSCANINC);
    
    display.clearDisplay();
    display.setTextColor(WHITE);
    display.setTextSize(1);
    display.setCursor(10, 20);
    display.println("7.4V ARM READY");
    display.display();
  }

  // 2. 舵机定时器分配
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  for(int i = 0; i < 5; i++) {
    myServos[i].setPeriodHertz(50);
    myServos[i].attach(servoPins[i], 500, 2500); 
    myServos[i].write(lastOutput[i]);
  }
  
  delay(1000);
}

void loop() {
  for(int i = 0; i < 5; i++) {
    int rawVal = analogRead(potPins[i]);
    int rawAngle = map(rawVal, 0, 4095, 0, 180);
    
    // 平滑滤波 (J4 抖动严重时可将 alpha 调小，如 0.1)
    filteredAngles[i] = (alpha * rawAngle) + ((1.0 - alpha) * filteredAngles[i]);
    
    // 映射到从臂
    int target = (int)(fmap(filteredAngles[i], mReady[i], mDeploy[i], sReady[i], sDeploy[i]) + 0.5);
    
    // 死区判定
    if (abs(target - lastOutput[i]) >= deadzone) {
      lastOutput[i] = target;
      myServos[i].write(lastOutput[i]);
    }
  }

  // OLED 刷新
  static unsigned long lastUpdate = 0;
  if (millis() - lastUpdate > 100) {
    display.clearDisplay();
    display.setCursor(0, 0);
    display.println("--- Axis Monitor ---");
    for(int i = 0; i < 5; i++) {
      display.print("J"); display.print(i+1);
      display.print(":"); display.print(lastOutput[i]);
      display.print("  ");
      if(i == 2) display.println(""); // 每行显示3个
    }
    display.display();
    
    lastUpdate = millis();
  }
}