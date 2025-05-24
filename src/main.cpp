#include <Arduino.h>
#include <HardwareSerial.h>
#include <ESP32Servo.h>
#include <WiFi.h>
#include <WiFiUdp.h>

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

// Переменные для хранения принятых данных
byte rStickX, rStickY, lStickX, lStickY;
byte buttonByte1, buttonByte2;
byte packedShoulder;
int lift_servo_angle=90;
// Буфер для приема пакета
byte packetBuffer[PACKET_LENGTH];
int packetIndex = 0; // Индекс текущего байта в буфере
int angle_balance = 90;

bool button_a; 
bool button_b; 
bool button_dpad_up;  
bool button_dpad_right;
bool button_dpad_left;
bool button_dpad_down;

const int servoPin = 32;
Servo r_balance_servo;
Servo l_balance_servo;
Servo gripper_servo;
Servo rotate_grip_servo;
Servo lift_servo;
// Настройки WiFi
const char* ssid = "ESP32_AP_KLAB"; // Имя вашей сети
const char* password = "1122334455"; // Пароль вашей сети
WiFiUDP udp;
const int localPort = 12345; // Порт для приема UDP пакетов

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

    // Настройка пинов моторов
    pinMode(M_L_PWM, OUTPUT);
    pinMode(M_L_INA, OUTPUT);
    pinMode(M_L_INB, OUTPUT);
    pinMode(M_R_PWM, OUTPUT);
    pinMode(M_R_INA, OUTPUT);
    pinMode(M_R_INB, OUTPUT);
    ESP32PWM::allocateTimer(0);
    ESP32PWM::allocateTimer(1);
    ESP32PWM::allocateTimer(2);
    ESP32PWM::allocateTimer(3);
    ESP32PWM::allocateTimer(4);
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
    // Запуск WiFi в режиме точки доступа
    WiFi.softAP(ssid, password);
    udp.begin(localPort);
    Serial.print("Точка доступа запущена. IP адрес: ");
    Serial.println(WiFi.softAPIP());
}

void unpackButtons() {
    button_a = (buttonByte1 >> 0) & 0x01;
    button_b = (buttonByte1 >> 1) & 0x01;
    button_dpad_up = (buttonByte1 >> 6) & 0x01;
    button_dpad_right = (buttonByte2 >> 0) & 0x01;
    button_dpad_left = (buttonByte2 >> 1) & 0x01;
    button_dpad_down = (buttonByte2 >> 2) & 0x01;
}

void loop() {
    // Чтение данных из UDP
    char incomingPacket[PACKET_LENGTH]; // Буфер для входящего пакета
    int packetSize = udp.parsePacket();
    
    if (packetSize >= PACKET_LENGTH) {
        udp.read(incomingPacket, PACKET_LENGTH); // Чтение пакета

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

                // Управление сервом
                if (button_dpad_right == 1 && angle_balance < 130) {
                    angle_balance++;
                    tmr_balance = millis();
                }
                if (button_dpad_left == 1 && angle_balance > 33) {
                    angle_balance--;
                    tmr_balance = millis();
                }
                if (button_dpad_up == 1 && lift_servo_angle < 180) {
                    lift_servo_angle++;
                    
                }
                if (button_dpad_down == 1 && lift_servo_angle > 0) {
                    lift_servo_angle--;
                }
                
                
            }
        }
    }
    
    // Обновление положения сервомоторов
   
    r_balance_servo.write(angle_balance);
    l_balance_servo.write(180 - angle_balance);
    delay(400);
    //lift_servo.write(lift_servo_angle);
    //lift_servo.write(20);
    //delay(1000);
    yield();
    lift_servo.write(175);  
    delay(2000); 
    yield(); 

   
}
