#ifndef ANGLE_SENSOR_H_
#define ANGLE_SENSOR_H_

/***************** ЗАГОЛОВОЧНЫЙ ФАЙЛ ДАТЧИКА УГЛА ******************/ 

#include "I2Cdev.h"     // драйверы 
#include "MPU6050.h"

//  ФИЛЬТР АКСЕЛЕРОМЕТРА 
#define ALPHA_STRONG 0.1f    // Сильная фильтрация (много шума)
#define ALPHA_MEDIUM 0.3f    // Средняя фильтрация 
#define ALPHA_LIGHT  0.5f    // Легкая фильтрация (мало шума)

#if I2CDEV_IMPLEMENTATION == I2CDEV_ARDUINO_WIRE
    #include "Wire.h"
#endif

struct AngleData {
  float pitch;
  float roll;
};      // эта стркутура содержит данные о положении 

/****************** A P I ***************/
void angle_sensor_init( void ); 
AngleData angle_sensor_read(void); 

/**************************************/
void GetSmoothed(void);
void SetOffsets(int TheOffsets[6]);
void ShowProgress(void);
void PullBracketsOut(void);
void PullBracketsIn(void);
void SetAveraging(int NewN);
void ForceHeader(void);
void Initialize(void);
void SetOffsets(int TheOffsets[6]); 

float axelGyro_ema_filter(float new_value, float old_value, float alpha); // фильтрация 
#endif // ANGLE_SENSOR_H_