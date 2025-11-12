#define LED_PIN 2
#define BUTTON_PIN 2

#include "App.h"

extern GyverBME280 bmp;
extern Messenge SensorData;

extern MPU6050 accelgyro;
AngleData testData;

uint32_t tmr; 
/* 
  что добавить в коде ? 
  сглаживающие фильтры для данных , какое-то усреднение было 
 */
void setup() {

  Serial.begin(9600);
  
  /********** ИНИЦИАЛИЗАЦИЯ ***************/
  if (bmp280_init()) {
    Serial.println("BMP280 OK");
    delay(1000);  // Ждем стабилизации датчика

  } else {
    Serial.println("BMP280 ERROR");
  }

  angle_sensor_init();
  esp_master_init();  // сконфигрурирован как мастер
  
  /********** КОНЕЦ ИНИЦИАЛИЗАЦИИ ***************/                    
  bmp280_reset_zero_point();
  pinMode(BUTTON_PIN, INPUT_PULLUP);


}

void loop() {

  bmp280_update_data();

  SensorData.height = bmp280_get_relative_height();

  testData = angle_sensor_read();    // читаем тетсовые данные 
  SensorData.pitch = testData.pitch; 
  SensorData.roll = testData.roll;
  
  if (millis() - tmr >= 500) {
        tmr = millis();  // сброс таймера
        esp_master_send(&SensorData);  // отправка на мастер устройство.
    }
  
  if (!digitalRead(BUTTON_PIN)) {
    bmp280_reset_zero_point();
  }

}
