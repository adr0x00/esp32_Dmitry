#ifndef HEIGHT_SENSOR_H_
#define HEIGHT_SENSOR_H_
//  ФИЛЬТР БАРОМЕТРА 
#define ALPHA_STRONG 0.1f    // Сильная фильтрация (много шума)
#define ALPHA_MEDIUM 0.3f    // Средняя фильтрация 
#define ALPHA_LIGHT  0.5f    // Легкая фильтрация (мало шума)

#include <GyverBME280.h>                    // Подключение библиотеки для BME280

// Структура для данных высоты
typedef struct {
    float zero_altitude;      // Высота в точке сброса
    float current_altitude;   // Текущая абсолютная высота  
    float relative_height;    // Относительная высота от точки сброса
} HeightData_t;

/***************** A P I  Д А Т Ч И К А *********************************************/
bool  bmp280_init(void);                  // Инициализирует датчик
float bmp280_get_raw_height(void);        // Только получает сырую высоту
float bmp280_get_relative_height(void);   // Возвращает относительную высоту
void  bmp280_update_data(void);           // Обновляет все данные
void  bmp280_reset_zero_point(void);      // Сброс нулевой точки
HeightData_t* bmp280_get_data(void);      // Получить указатель на структуру
/***********************************************************************************/
void bmp280_print_data(void); // доп функции 
float ema_filter(float new_value, float old_value, float alpha); // фильтрация 
#endif // HEIGHT_SENSOR_H_