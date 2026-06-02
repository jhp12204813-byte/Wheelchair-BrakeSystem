// 휠체어 능동감속 프로젝트: 물리적 브레이크 차단 & 속도 측정(데이터 로깅) 전용 모드
#include <Wire.h>
#include <MPU6050_tockn.h>
#include <SPI.h>
#include <SD.h>

// 1. 핀 정의
const int PWM_R = 5, DIR_R = 7, HALL_R = 2;
const int PWM_L = 6, DIR_L = 8, HALL_L = 3;
const int SD_CS = 53;

// 2. 변수 설정
unsigned long logMillis = 0;

volatile unsigned long lastTimeR = 0;
volatile unsigned long intervalR = 0;
volatile unsigned long lastTimeL = 0;
volatile unsigned long intervalL = 0;

float realSpeed = 0.0;     
int brakePWM = 0; 
float baseAngleY = 0.0;

// [제한 속도 설정] 3.0 km/h
float targetSpeedLimit = 3.0; 

MPU6050 mpu6050(Wire);
File dataFile;

// 인터럽트 서비스 루틴
void countPulseR() { 
  unsigned long now = millis();
  intervalR = now - lastTimeR;
  lastTimeR = now;
}

void countPulseL() { 
  unsigned long now = millis();
  intervalL = now - lastTimeL;
  lastTimeL = now;
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  
  pinMode(PWM_R, OUTPUT); pinMode(DIR_R, OUTPUT);
  pinMode(PWM_L, OUTPUT); pinMode(DIR_L, OUTPUT);
  
  // 시작부터 모터 출력을 확실하게 0으로 잠금
  analogWrite(PWM_R, 0); analogWrite(PWM_L, 0);
  
  pinMode(HALL_R, INPUT_PULLUP); pinMode(HALL_L, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(HALL_R), countPulseR, RISING);
  attachInterrupt(digitalPinToInterrupt(HALL_L), countPulseL, RISING);

  mpu6050.begin();
  Serial.println("Calibrating IMU...");
  mpu6050.calcGyroOffsets(true); 
  
  delay(500);
  float sumAngleY = 0;
  for(int i = 0; i < 20; i++) {
    mpu6050.update();
    sumAngleY += mpu6050.getAngleY();
    delay(10);
  }
  baseAngleY = sumAngleY / 20.0; 
  
  if (SD.begin(SD_CS)) {
    dataFile = SD.open("data.csv", FILE_WRITE);
    if (dataFile) {
      dataFile.println("Time(s),AngleY,RealSpeed(km/h),TargetLimit(km/h),VirtualBrakePWM");
      dataFile.close();
    }
  }
  logMillis = millis();
}

void loop() {
  unsigned long currentMillis = millis();
  mpu6050.update();

  if (currentMillis - logMillis >= 100) {
    logMillis += 100;
    
    noInterrupts();
    unsigned long copyIntervalR = intervalR;
    unsigned long copyLastTimeR = lastTimeR;
    unsigned long copyIntervalL = intervalL;
    unsigned long copyLastTimeL = lastTimeL;
    interrupts();

    float spdR = 0.0, spdL = 0.0;

    // 우측 바퀴 속도
    if (currentMillis - copyLastTimeR > 2000) {
      spdR = 0.0;
    } else if (copyIntervalR > 0) {
      spdR = 2601.2 / (float)copyIntervalR; 
    }

    // 좌측 바퀴 속도
    if (currentMillis - copyLastTimeL > 2000) {
      spdL = 0.0;
    } else if (copyIntervalL > 0) {
      spdL = 2601.2 / (float)copyIntervalL;
    }

    realSpeed = max(spdR, spdL);
    float currentAngleY = -(mpu6050.getAngleY() - baseAngleY); 

    int targetBrake = 0; 

    // [제어 알고리즘 연산 - 실제 출력은 안 함]
    if (currentAngleY < -2.0) {
      if (realSpeed > targetSpeedLimit) {
        float speedError = realSpeed - targetSpeedLimit;
        
        targetBrake = (int)(speedError * 120.0); 

        if (targetBrake > 0 && targetBrake < 80) targetBrake = 80;
        if (targetBrake > 255) targetBrake = 255;
      } else {
        targetBrake = 0; 
      }
    } else {
      targetBrake = 0; 
    }

    if (targetBrake > brakePWM) {
      brakePWM += 15; 
      if (brakePWM > targetBrake) {
        brakePWM = targetBrake; 
      }
    } else {
      brakePWM -= 20; 
      if (brakePWM < 0) brakePWM = 0;
    }

    if (currentAngleY >= -1.0) {
      brakePWM = 0;
    }

    // ★ [핵심 변경 사항] 물리적 모터 출력 완전 차단 (속도 측정용)
    // brakePWM 값이 아무리 커져도 실제 모터에는 무조건 0을 넣어 브레이크를 작용시키지 않습니다.
    analogWrite(PWM_R, 0);
    analogWrite(PWM_L, 0);
    
    // 시리얼 모니터 출력
    Serial.print("AngY:"); Serial.print(currentAngleY, 1);
    Serial.print("\tSpd(km/h):"); Serial.print(realSpeed, 2);
    Serial.print("\tLimit:"); Serial.print(targetSpeedLimit, 1); 
    // VirtualBrake로 이름을 바꿔 가짜로 출력되고 있음을 알림
    Serial.print("\tVirtualBrake:"); Serial.println(brakePWM); 

    // SD 카드 기록
    dataFile = SD.open("data.csv", FILE_WRITE);
    if (dataFile) {
      dataFile.print(currentMillis / 1000.0, 2); dataFile.print(",");
      dataFile.print(currentAngleY); dataFile.print(","); 
      dataFile.print(realSpeed, 2); dataFile.print(",");
      dataFile.print(targetSpeedLimit, 1); dataFile.print(","); 
      dataFile.println(brakePWM); // 엑셀에서 가상 제동력 확인 가능
      dataFile.close();
    }
  }
}