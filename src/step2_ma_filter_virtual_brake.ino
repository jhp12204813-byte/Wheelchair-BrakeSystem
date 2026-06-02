// 휠체어 능동감속 프로젝트: 진동 노이즈 억제(이동 평균 필터) 및 가상 로깅 모드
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

// ★ [이동 평균 필터 변수 설정]
const int numReadings = 10; // 최근 10개의 데이터를 모아서 평균 (숫자를 키우면 더 묵직해짐)
float readings[numReadings]; // 데이터를 저장할 배열
int readIndex = 0;           // 현재 배열 인덱스
float total = 0.0;           // 데이터들의 합
float filteredAngleY = 0.0;  // 최종적으로 부드럽게 깎인 각도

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
  
  // 시작부터 모터 출력을 확실하게 0으로 잠금 (테스트 안전장치)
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
  
  // 필터 배열 초기화 (0으로 채우기)
  for (int i = 0; i < numReadings; i++) {
    readings[i] = 0.0;
  }
  
  if (SD.begin(SD_CS)) {
    dataFile = SD.open("data.csv", FILE_WRITE);
    if (dataFile) {
      // 엑셀에서 원본 각도(Raw)와 필터링된 각도(Filtered)를 비교할 수 있게 헤더 수정
      dataFile.println("Time(s),RawAngleY,FilteredAngleY,RealSpeed(km/h),VirtualBrakePWM");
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
    
    // ★ 1. 센서에서 들어오는 원본(날것) 각도
    float rawAngleY = -(mpu6050.getAngleY() - baseAngleY); 

    // ★ 2. 이동 평균 필터 (Moving Average Filter) 연산
    total = total - readings[readIndex];       // 배열에서 가장 오래된 데이터를 빼기
    readings[readIndex] = rawAngleY;           // 새로운 원본 데이터를 배열에 넣기
    total = total + readings[readIndex];       // 새로운 데이터를 총합에 더하기
    readIndex = readIndex + 1;                 // 다음 방으로 이동
    if (readIndex >= numReadings) {            // 배열 끝에 도달하면 처음으로 리셋
      readIndex = 0;
    }
    filteredAngleY = total / numReadings;      // 10개 데이터의 평균 계산 (노이즈 제거된 묵직한 각도)

    int targetBrake = 0; 

    // [제어 알고리즘] ★ 이제 원본이 아닌 '필터링된 각도(filteredAngleY)'로 안전하게 판정합니다.
    if (filteredAngleY < -2.0) {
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

    // 램프 업/다운 스무딩
    if (targetBrake > brakePWM) {
      brakePWM += 15; 
      if (brakePWM > targetBrake) {
        brakePWM = targetBrake; 
      }
    } else {
      brakePWM -= 20; 
      if (brakePWM < 0) brakePWM = 0;
    }

    // ★ 안전장치도 '필터링된 각도' 기준으로 작동 (노이즈 때문에 브레이크가 풀리는 현상 방지)
    if (filteredAngleY >= -1.0) {
      brakePWM = 0;
    }

    // 물리적 모터 출력 완전 차단 (속도 측정용 가상 모드)
    analogWrite(PWM_R, 0);
    analogWrite(PWM_L, 0);
    
    // 시리얼 모니터 출력
    Serial.print("RawAng:"); Serial.print(rawAngleY, 1);
    Serial.print("\tFiltAng:"); Serial.print(filteredAngleY, 1);
    Serial.print("\tSpd:"); Serial.print(realSpeed, 2);
    Serial.print("\tVBrake:"); Serial.println(brakePWM); 

    // SD 카드 기록
    dataFile = SD.open("data.csv", FILE_WRITE);
    if (dataFile) {
      dataFile.print(currentMillis / 1000.0, 2); dataFile.print(",");
      dataFile.print(rawAngleY); dataFile.print(",");            // 출렁거리는 원본 데이터
      dataFile.print(filteredAngleY); dataFile.print(",");       // 필터가 적용된 부드러운 데이터
      dataFile.print(realSpeed, 2); dataFile.print(",");
      dataFile.println(brakePWM); // 가상 제동력 
      dataFile.close();
    }
  }
}