// 휠체어 능동감속 프로젝트: 진동 노이즈 억제(MA Filter) 및 Soft-Attack 실차 구동 버전
#include <Wire.h>
#include <MPU6050_tockn.h>
#include <SPI.h>
#include <SD.h>

// 1. 핀 정의
const int PWM_R = 5, DIR_R = 7, HALL_R = 2;
const int PWM_L = 6, DIR_L = 8, HALL_L = 3;
const int SD_CS = 53;

// 2. 기본 변수 설정
unsigned long logMillis = 0;

volatile unsigned long lastTimeR = 0;
volatile unsigned long intervalR = 0;
volatile unsigned long lastTimeL = 0;
volatile unsigned long intervalL = 0;

float realSpeed = 0.0;     
int brakePWM = 0; 
float baseAngleY = 0.0;

// [이동 평균 필터 변수 설정]
const int numReadings = 10; 
float readings[numReadings]; 
int readIndex = 0;           
float total = 0.0;           
float filteredAngleY = 0.0;  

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
  analogWrite(PWM_R, 0); analogWrite(PWM_L, 0);
  
  pinMode(HALL_R, INPUT_PULLUP); pinMode(HALL_L, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(HALL_R), countPulseR, RISING);
  attachInterrupt(digitalPinToInterrupt(HALL_L), countPulseL, RISING);

  mpu6050.begin();
  Serial.println("Calibrating IMU...");
  mpu6050.calcGyroOffsets(true); 
  
  delay(500);
  
  // 초기 평지 영점 조절
  float sumAngleY = 0;
  for(int i = 0; i < 20; i++) {
    mpu6050.update();
    sumAngleY += mpu6050.getAngleY();
    delay(10);
  }
  baseAngleY = sumAngleY / 20.0; 
  
  // 필터 배열 초기화 
  for (int i = 0; i < numReadings; i++) {
    readings[i] = 0.0;
  }
  
  if (SD.begin(SD_CS)) {
    dataFile = SD.open("data.csv", FILE_WRITE);
    if (dataFile) {
      dataFile.println("Time(s),RawAngleY,FilteredAngleY,RealSpeed(km/h),RealBrakePWM");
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

    // 우측 바퀴 속도 (23cm 바퀴, km/h)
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
    
    // 1. 원본 각도
    float rawAngleY = -(mpu6050.getAngleY() - baseAngleY); 

    // 2. 이동 평균 필터 연산 (진동 억제)
    total = total - readings[readIndex];       
    readings[readIndex] = rawAngleY;           
    total = total + readings[readIndex];       
    readIndex = readIndex + 1;                 
    if (readIndex >= numReadings) {            
      readIndex = 0;
    }
    filteredAngleY = total / numReadings;      

    int targetBrake = 0; 

    // [제어 알고리즘] 필터링된 각도로 안전하게 판정
    if (filteredAngleY < -2.0) {
      if (realSpeed > targetSpeedLimit) {
        float speedError = realSpeed - targetSpeedLimit;
        
        targetBrake = (int)(speedError * 120.0); // P-Gain 120.0

        if (targetBrake > 0 && targetBrake < 80) targetBrake = 80;
        if (targetBrake > 255) targetBrake = 255;
      } else {
        targetBrake = 0; 
      }
    } else {
      targetBrake = 0; 
    }

    // ★ [버그 수정 완료] 완벽한 승차감 스무딩 로직
    if (targetBrake > brakePWM) {
      brakePWM += 15; // 목표치 도달까지 부드럽게 증가
      if (brakePWM > targetBrake) {
        brakePWM = targetBrake; 
      }
    } else if (targetBrake < brakePWM) { // ★ 목표치보다 클 때만 감소 (요동 방지)
      brakePWM -= 20; // 목표치로 부드럽게 감소
      if (brakePWM < 0) brakePWM = 0;
    }
    // targetBrake == brakePWM 인 경우 현재 제동력을 그대로 유지 (Hold)

    // 안전장치
    if (filteredAngleY >= -1.0) {
      brakePWM = 0;
    }

    // ★ [핵심 변경] 물리적 모터 출력 활성화 (실제 제동 시작)
    if (brakePWM > 0) {
      digitalWrite(DIR_R, LOW);
      digitalWrite(DIR_L, LOW);
      analogWrite(PWM_R, brakePWM);
      analogWrite(PWM_L, brakePWM);
    } else {
      analogWrite(PWM_R, 0);
      analogWrite(PWM_L, 0);
    }
    
    // 시리얼 모니터 출력
    Serial.print("RawAng:"); Serial.print(rawAngleY, 1);
    Serial.print("\tFiltAng:"); Serial.print(filteredAngleY, 1);
    Serial.print("\tSpd:"); Serial.print(realSpeed, 2);
    Serial.print("\tRealBrake:"); Serial.println(brakePWM); 

    // SD 카드 기록
    dataFile = SD.open("data.csv", FILE_WRITE);
    if (dataFile) {
      dataFile.print(currentMillis / 1000.0, 2); dataFile.print(",");
      dataFile.print(rawAngleY); dataFile.print(",");            
      dataFile.print(filteredAngleY); dataFile.print(",");       
      dataFile.print(realSpeed, 2); dataFile.print(",");
      dataFile.println(brakePWM); 
      dataFile.close();
    }
  }
}