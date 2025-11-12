#include "Height_Sensor.h"

/***************** ФАЙЛ РЕАЛИЗАЦИИ ДАТЧИКА ВЫСОТЫ ******************/ 

GyverBME280 bmp;           // Создание обьекта для работы с датчиком 

HeightData_t heightData = {0, 0, 0};  // Инициализация  

                /*** Ф И Л Ь Т Р ****/
static float alpha = ALPHA_MEDIUM;    // Выбираем фильтр 
static float filtered_height = 0;     // Храним состояние фильтра  

 bool bmp280_init(void) {      // Init and setting sensor
    // Настройка датчика...
    bool status = bmp.begin();
    if (status) {
        bmp280_reset_zero_point();  // Автоматический сброс при инициализации
    }
    return status;
}


float bmp280_get_raw_height(void) {
    float pressure = bmp.readPressure();
    return pressureToAltitude(pressure);
}


float bmp280_get_relative_height(void) {
    
    heightData.current_altitude = bmp280_get_raw_height();
    heightData.relative_height = heightData.current_altitude - heightData.zero_altitude;
    
    filtered_height = ema_filter( heightData.relative_height , filtered_height , alpha ); 
    return filtered_height;   
}

void bmp280_update_data(void) {
    heightData.current_altitude = bmp280_get_raw_height();
    heightData.relative_height = heightData.current_altitude - heightData.zero_altitude;
}

void bmp280_reset_zero_point(void) {
    heightData.zero_altitude = bmp280_get_raw_height();
    heightData.relative_height = 0;
}

HeightData_t* bmp280_get_data(void) {
    return &heightData;  // Возвращаем указатель на структуру
}

// Вспомогательная функция для отладки
void bmp280_print_data(void) {
    Serial.print("Absolute: ");
    Serial.print(heightData.current_altitude);
    Serial.print(" m, Relative: ");
    Serial.print(heightData.relative_height);
    Serial.print(" m, Zero: ");
    Serial.print(heightData.zero_altitude);
    Serial.println(" m");
}


float ema_filter(float new_value, float old_value, float alpha) {
    // new_value - новое сырое измерение
    // old_value - предыдущее отфильтрованное значение  
    // alpha - коэффициент сглаживания
    return alpha * new_value + (1.0f - alpha) * old_value;
}