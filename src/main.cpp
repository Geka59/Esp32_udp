#include <Arduino.h>
#include <HardwareSerial.h>
#include <ESP32Servo.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include "MPU6050_6Axis_MotionApps20.h"
#include "I2Cdev.h"

MPU6050 mpu;

uint8_t fifoBuffer[45];         // буфер


//HardwareSerial SerialPort2(2); // use UART2
#define RXD2 16
#define TXD2 17

// Определение пинов моторов
#define M_L_PWM 26  // ШИМ для мотора 1
#define M_L_INA 33  // Вход A мотора 1
#define M_L_INB 25  // Вход B мотора 1

#define M_R_PWM 19  // ШИМ для мотора 2
#define M_R_INA 27  // Вход A мотора 2
#define M_R_INB 23  // Вход B мотора 2

const byte START_BYTE = 255;
const int PACKET_LENGTH = 9; // 1 стартовый байт + 7 байт данных + 1 байт CRC
uint32_t tmr_balance;
uint32_t lastPacketTime = 0; // Время последнего получения пакета
const uint32_t FAILSAFE_TIMEOUT = 400; // Таймаут failsafe в миллисекундах

// Переменные для хранения принятых данных
byte rStickX, rStickY, lStickX, lStickY;
byte buttonByte1, buttonByte2;
byte packedShoulder;
int lift_servo_angle = 90;
int gripper_angle = 90;
int rotate_grip_angle = 90;
// Буфер для приема пакета
byte packetBuffer[PACKET_LENGTH];
int packetIndex = 0; // Индекс текущего байта в буфере
int angle_balance = 90;
bool old_b=false;
uint32_t lastButtonPress = 0;  // Время последнего нажатия кнопки
const uint32_t DEBOUNCE_DELAY = 200;  // Задержка от дребезга в миллисекундах
bool manipulatorState = false;  // Состояние манипулятора (false - первое положение, true - второе)

    bool a_button;
    bool b_button;
    bool x_button;
    bool y_button;
    bool right_button;
    bool left_button;
    bool dpad_up;
    bool dpad_right;
    bool dpad_left;
    bool dpad_down;
    bool qr_mode;
    bool line_mode;

int l_trigger=0;       // младшие 4 бита — левый триггер
int r_trigger=0;

const int servoPin = 32;
Servo r_balance_servo;
Servo l_balance_servo;
Servo gripper_servo;
Servo rotate_grip_servo;
Servo lift_servo;
const char* ssid = "K-Lab_Robot"; // Имя вашей сети
const char* password = "allhailklab"; // Пароль вашей сети
uint32_t tmr_mp;

// // Настройки WiFi
// const char* ssid = "ESP32_AP_KLAB"; // Имя вашей сети
// const char* password = "1122334455"; // Пароль вашей сети
WiFiUDP udp;
const int localPort = 12345; // Порт для приема UDP пакетов

// Переменные для автономного режима
bool autonomousMode = false;
uint32_t autonomousStartTime = 0;
bool climbingDetected = false;
uint32_t climbingStartTime = 0;
const float CLIMB_THRESHOLD = 20.0;  // Пороговый угол в градусах
const uint32_t INITIAL_MOVE_TIME = 5000;  // 5 секунд начального движения
const uint32_t CLIMB_CHECK_TIME = 900;  // 500 мс проверки окончания подъема
const uint32_t MAX_CLIMB_TIME = 10000;  // 10 секунд максимального подъема
float currentAngle = 0.0;  // Глобальная переменная для хранения текущего угла

byte calculate_crc(byte* data, int len) {
    byte crc = 0;
    for (int i = 0; i < len; i++) {
        crc ^= data[i];
    }
    if (crc == 255) { // Коррекция, если CRC совпадает со стартовым байтом
        crc = 0;
    }
    return crc;
}

void setup() {
    Serial.begin(115200);
    //SerialPort2.begin(57600, SERIAL_8N1, RXD2, TXD2); 
    Wire.begin();
     mpu.initialize();
    mpu.dmpInitialize();
    mpu.setDMPEnabled(true);
    // Настройка пинов моторов
    pinMode(M_L_PWM, OUTPUT);
    pinMode(M_L_INA, OUTPUT);
    pinMode(M_L_INB, OUTPUT);
    pinMode(M_R_PWM, OUTPUT);
    pinMode(M_R_INA, OUTPUT);
    pinMode(M_R_INB, OUTPUT);

    // Инициализация ШИМ
    ledcSetup(0, 1000, 8);  // Канал 0, частота 1кГц, 8 бит
    ledcSetup(1, 1000, 8);  // Канал 1, частота 1кГц, 8 бит
    r_balance_servo.attach(servoPin);
    l_balance_servo.attach(13); 
    gripper_servo.attach(14);// close 155 open 80
    rotate_grip_servo.attach(4);// 0 - 180 home 90
    lift_servo.attach(18);// down 20  up 175




    r_balance_servo.write(angle_balance);
    l_balance_servo.write(angle_balance);
    gripper_servo.write(90);
    rotate_grip_servo.write(90);
WiFi.mode(WIFI_AP);

    WiFi.setSleep(false); // Отключите энергосбережение
WiFi.setAutoReconnect(true); // Автоподключение
WiFi.setTxPower(WIFI_POWER_19_5dBm);

WiFi.softAP(ssid,password);
    // Запуск WiFi в режиме точки доступа
    //WiFi.begin(ssid, password);
    //Serial.print("Подключение к WiFi");
    //while (WiFi.status() != WL_CONNECTED) {
     //   delay(500);
       // Serial.print(".");
    //}
    Serial.println("Подключено к WiFi. IP адрес: ");
    Serial.println(WiFi.localIP());
    udp.begin(localPort);
}

void unpackButtons() {
     a_button = ( buttonByte1 & (1 << 0)) != 0; // кнопка A
     b_button = ( buttonByte1 & (1 << 1)) != 0; // кнопка B
     x_button = ( buttonByte1 & (1 << 2)) != 0; // кнопка X
     y_button = ( buttonByte1 & (1 << 3)) != 0; // кнопка Y
     right_button = ( buttonByte1 & (1 << 4)) != 0; // кнопка Right
     left_button = ( buttonByte1 & (1 << 5)) != 0; // кнопка Left
     dpad_up = (buttonByte1 & (1 << 6)) != 0; // D-Pad Up
     dpad_right = (buttonByte2 & (1 << 0)) != 0; // D-Pad Right
     dpad_left = (buttonByte2 & (1 << 1)) != 0; // D-Pad Left
     dpad_down = (buttonByte2 & (1 << 2)) != 0; // D-Pad Down
     qr_mode = (buttonByte2 & (1 << 3)) != 0; // QR Mode
     line_mode = (buttonByte2 & (1 << 4)) != 0; // Line Mode

    
    l_trigger = packedShoulder & 0x0F;          // младшие 4 бита — левый триггер
    r_trigger = (packedShoulder >> 4) & 0x0F;
}

void processMPUData() {
    if (autonomousMode && mpu.dmpGetCurrentFIFOPacket(fifoBuffer)) {
        Quaternion q;
        VectorFloat gravity;
        float ypr[3];

        mpu.dmpGetQuaternion(&q, fifoBuffer);
        mpu.dmpGetGravity(&gravity, &q);
        mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);

        float currentAngle = degrees(ypr[1]);
        
        // Проверка угла в автономном режиме
        if (!climbingDetected && currentAngle > CLIMB_THRESHOLD) {
            climbingDetected = true;
            climbingStartTime = millis();
        } else if (climbingDetected) {
            if (currentAngle < CLIMB_THRESHOLD) {
                uint32_t timeBelowThreshold = millis();
                if (timeBelowThreshold - climbingStartTime > CLIMB_CHECK_TIME) {
                    autonomousMode = false;  // Завершаем подъем
                }
            }
        }

        Serial.print(currentAngle);
        Serial.print(',');
    }
}

void loop() {
    // Чтение данных из UDP
    char incomingPacket[PACKET_LENGTH]; // Буфер для входящего пакета
    int packetSize = udp.parsePacket();
    
    if (packetSize >= PACKET_LENGTH) {
        udp.read(incomingPacket, PACKET_LENGTH); // Чтение пакета
         // Обновляем время последнего получения пакета

        // 1. Поиск стартового байта
        if (incomingPacket[0] == START_BYTE) {
            // 2. Сбор остальных байтов пакета
            for (int i = 0; i < PACKET_LENGTH; i++) {
                packetBuffer[i] = incomingPacket[i];
            }

            // Извлекаем CRC из пакета
            byte received_crc = packetBuffer[PACKET_LENGTH - 1];

            // Вычисляем CRC для полученных данных (исключая стартовый байт и саму CRC)
            byte data_for_crc[7];
            for (int i = 0; i < 7; i++) {
                data_for_crc[i] = packetBuffer[i + 1];
            }
            byte calculated_crc = calculate_crc(data_for_crc, 7);

            // 4. Проверка CRC
            if (received_crc == calculated_crc) {
                lastPacketTime = millis();
                // CRC совпала, парсим данные
                rStickX = packetBuffer[1];
                rStickY = packetBuffer[2];
                lStickX = packetBuffer[3];
                lStickY = packetBuffer[4];
                buttonByte1 = packetBuffer[5];
                buttonByte2 = packetBuffer[6];
                packedShoulder = packetBuffer[7];

                unpackButtons();
                
                // Управление моторами
                if (lStickY >= 127) { 
                    digitalWrite(M_L_INA, HIGH);
                    digitalWrite(M_L_INB, LOW);
                    analogWrite(M_L_PWM, 2 * (lStickY - 127));
                } else { 
                    digitalWrite(M_L_INA, LOW);
                    digitalWrite(M_L_INB, HIGH);
                    analogWrite(M_L_PWM, 2 * (127 - lStickY));
                }

                if (rStickY >= 127) { 
                    digitalWrite(M_R_INA, HIGH);
                    digitalWrite(M_R_INB, LOW);
                    analogWrite(M_R_PWM, 2 * (rStickY - 127));
                } else { 
                    digitalWrite(M_R_INA, LOW);
                    digitalWrite(M_R_INB, HIGH);
                    analogWrite(M_R_PWM, 2 * (127 - rStickY));
                }

            
                if (dpad_up == true && angle_balance < 130) {
                    angle_balance++;
                    
                }
                if (dpad_down == true && angle_balance > 33) {
                    angle_balance--;
                    
                }
                if (dpad_left == true && lift_servo_angle < 175) {
                    lift_servo_angle+=2;
                    
                }
                if (dpad_right == true && lift_servo_angle > 20) {
                    lift_servo_angle-=2;
                }
                
                if ( right_button == true &&   gripper_angle < 152) {
                    gripper_angle+=3;
                    
                }
                if ( left_button== true &&  gripper_angle > 83) {
                    gripper_angle-=3;
                }


                /////// на текщий коммит вот так работает по сюда
                if ( l_trigger > 2 &&  rotate_grip_angle < 180) {
                    rotate_grip_angle+=2;
                    
                }
                if ( r_trigger > 2 &&  rotate_grip_angle > 2) {
                    rotate_grip_angle-=2;
                }

                // Обработка переключения состояний манипулятора с защитой от дребезга
                if (b_button && (millis() - lastButtonPress > DEBOUNCE_DELAY)) {
                    lastButtonPress = millis();
                    manipulatorState = !manipulatorState;  // Переключаем состояние
                    
                    if (manipulatorState) {
                        // Первое положение
                        angle_balance = 90;
                        gripper_angle = 80;
                        lift_servo_angle = 70;
                        rotate_grip_angle = 90;
                    } else {
                        // Второе положение
                        angle_balance = 90;
                        gripper_angle = 80;
                        lift_servo_angle = 175;
                        rotate_grip_angle = 90;
                    }
                }
                
            }
        }
    }
    
    // Проверка failsafe
    if (millis() - lastPacketTime > FAILSAFE_TIMEOUT) {
        rStickY = 127;
        lStickY = 127;
    }
    
    // Обновление положения сервомоторов
   
    r_balance_servo.write(angle_balance);
    l_balance_servo.write(180 - angle_balance);
    gripper_servo.write(gripper_angle);
    lift_servo.write(lift_servo_angle);  
    //Serial.println(packedShoulder);
    rotate_grip_servo.write(rotate_grip_angle);

    
    

    if (y_button && (millis() - lastButtonPress > DEBOUNCE_DELAY)) {
        lastButtonPress = millis();
        autonomousMode = !autonomousMode;
        if (autonomousMode) {
            autonomousStartTime = millis();
            climbingDetected = false;
            climbingStartTime = 0;
        }
    }

    // Автономный режим
    if (autonomousMode) {
        if (millis() - tmr_mp >= 25) {
        processMPUData();
        tmr_mp = millis();
    }
        uint32_t currentTime = millis();
        
        if (!climbingDetected) {
            // Начальное движение
            if (currentTime - autonomousStartTime < INITIAL_MOVE_TIME) {
                digitalWrite(M_L_INA, HIGH);
                digitalWrite(M_L_INB, LOW);
                digitalWrite(M_R_INA, HIGH);
                digitalWrite(M_R_INB, LOW);
                analogWrite(M_L_PWM, 200);
                analogWrite(M_R_PWM, 200);
            } else {
                autonomousMode = false;  // Останавливаемся если не нашли подъем
            }
        } else {
            // Движение в режиме подъема
            if (currentTime - climbingStartTime < MAX_CLIMB_TIME) {
                digitalWrite(M_L_INA, HIGH);
                digitalWrite(M_L_INB, LOW);
                digitalWrite(M_R_INA, HIGH);
                digitalWrite(M_R_INB, LOW);
                analogWrite(M_L_PWM, 200);
                analogWrite(M_R_PWM, 200);
            } else {
                autonomousMode = false;  // Останавливаемся по таймауту
            }
        }
    }
}
