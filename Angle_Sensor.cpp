#include "Angle_Sensor.h"

                /*** Ф И Л Ь Т Р ****/
static float alpha = ALPHA_LIGHT;    // Выбираем фильтр 

/***************** ФАЙЛ РЕАЛИЗАЦИИ ДАТЧИКА УГЛА  ******************/ 

MPU6050 accelgyro;   // обьект для работы с датчиком угла 

// --- Константы ---------------------------------------------------

const int usDelay = 3150;   // empirical, to hold sampling to 200 Hz
const int NFast =  100;    // the bigger, the better (but slower)
const int NSlow =  200;     // ..
const int LinesBetweenHeaders = 5;
      int LowValue[6];
      int HighValue[6];
      int Smoothed[6];
      int LowOffset[6];
      int HighOffset[6];
      int Target[6];
      int LinesOut;
      int N;

const int iAx = 0;
const int iAy = 1;
const int iAz = 2;
const int iGx = 3;
const int iGy = 4;
const int iGz = 5;



// ================================================================
//                    ФУНКЦИЯ ИНИЦИАЛИЗАЦИИ 
// ================================================================
void angle_sensor_init( void ) { 
    
      // --- Полная инициализация устройства ---
    Initialize();

    // Установка начальных целей (target = 0, кроме оси Z = 16384)
    for (int i = iAx; i <= iGz; i++) {
        Target[i] = 0;
        HighOffset[i] = 0;
        LowOffset[i]  = 0;
    }
    Target[iAz] = 16384;

    // --- Настройка усреднения и поиск оффсетов ---
    SetAveraging(NFast);
    PullBracketsOut();
    PullBracketsIn();

    Serial.println("-------------- Calibration done --------------"); 
} 

// ================================================================
//                    РЕАЛИЗАЦИЯ ФУНКЦИЙ
// ================================================================

void Initialize(void) {
#if I2CDEV_IMPLEMENTATION == I2CDEV_ARDUINO_WIRE
    Wire.begin();
#elif I2CDEV_IMPLEMENTATION == I2CDEV_BUILTIN_FASTWIRE
  //  Fastwire::setup(400, true);
    Fastwire::setup(100, true);
#endif

    Serial.begin(9600);
    Serial.println("Initializing MPU6050...");
    accelgyro.initialize();

    if (accelgyro.testConnection())
        Serial.println("MPU6050 connection OK");
    else
        Serial.println("MPU6050 connection FAILED");

    // Первичная PID-калибровка
    accelgyro.CalibrateAccel(6);
    accelgyro.CalibrateGyro(6);
    Serial.println("PID pre-calibration done");
}

void GetSmoothed(void) {
    int16_t RawValue[6];
    long Sums[6] = {0};
    for (int i = 1; i <= N; i++) {
        accelgyro.getMotion6(&RawValue[iAx], &RawValue[iAy], &RawValue[iAz],
                             &RawValue[iGx], &RawValue[iGy], &RawValue[iGz]);
        delayMicroseconds(usDelay);
        for (int j = iAx; j <= iGz; j++)
            Sums[j] += RawValue[j];
    }
    for (int i = iAx; i <= iGz; i++)
        Smoothed[i] = (Sums[i] + N / 2) / N;
}

void SetOffsets(int TheOffsets[6]) {
    accelgyro.setXAccelOffset(TheOffsets[iAx]);
    accelgyro.setYAccelOffset(TheOffsets[iAy]);
    accelgyro.setZAccelOffset(TheOffsets[iAz]);
    accelgyro.setXGyroOffset (TheOffsets[iGx]);
    accelgyro.setYGyroOffset (TheOffsets[iGy]);
    accelgyro.setZGyroOffset (TheOffsets[iGz]);
}

void ShowProgress(void) {
    if (LinesOut >= LinesBetweenHeaders) {
        Serial.println("\tXAccel\t\tYAccel\t\tZAccel\t\tXGyro\t\tYGyro\t\tZGyro");
        LinesOut = 0;
    }
    Serial.print(" ");
    for (int i = iAx; i <= iGz; i++) {
        Serial.print("[");
        Serial.print(LowOffset[i]);
        Serial.print(",");
        Serial.print(HighOffset[i]);
        Serial.print("] --> [");
        Serial.print(LowValue[i]);
        Serial.print(",");
        Serial.print(HighValue[i]);
        if (i == iGz) Serial.println("]");
        else Serial.print("]\t");
    }
    LinesOut++;
}

void PullBracketsOut(void) {
    bool Done = false;
    int NextLowOffset[6];
    int NextHighOffset[6];

    Serial.println("Expanding offset ranges...");
    ForceHeader();

    while (!Done) {
        Done = true;
        SetOffsets(LowOffset);
        GetSmoothed();
        for (int i = iAx; i <= iGz; i++) {
            LowValue[i] = Smoothed[i];
            if (LowValue[i] >= Target[i]) {
                Done = false;
                NextLowOffset[i] = LowOffset[i] - 1000;
            } else NextLowOffset[i] = LowOffset[i];
        }

        SetOffsets(HighOffset);
        GetSmoothed();
        for (int i = iAx; i <= iGz; i++) {
            HighValue[i] = Smoothed[i];
            if (HighValue[i] <= Target[i]) {
                Done = false;
                NextHighOffset[i] = HighOffset[i] + 1000;
            } else NextHighOffset[i] = HighOffset[i];
        }

        ShowProgress();

        for (int i = iAx; i <= iGz; i++) {
            LowOffset[i]  = NextLowOffset[i];
            HighOffset[i] = NextHighOffset[i];
        }
    }
}


void PullBracketsIn(void) {
    bool AllBracketsNarrow = false;
    bool StillWorking = true;
    int NewOffset[6];

    Serial.println("Refining offsets...");
    ForceHeader();

    while (StillWorking) {
        StillWorking = false;
        if (AllBracketsNarrow && (N == NFast))
            SetAveraging(NSlow);
        else
            AllBracketsNarrow = true;

        for (int i = iAx; i <= iGz; i++) {
            if (HighOffset[i] <= (LowOffset[i] + 1))
                NewOffset[i] = LowOffset[i];
            else {
                StillWorking = true;
                NewOffset[i] = (LowOffset[i] + HighOffset[i]) / 2;
                if (HighOffset[i] > (LowOffset[i] + 10))
                    AllBracketsNarrow = false;
            }
        }

        SetOffsets(NewOffset);
        GetSmoothed();

        for (int i = iAx; i <= iGz; i++) {
            if (Smoothed[i] > Target[i]) {
                HighOffset[i] = NewOffset[i];
                HighValue[i]  = Smoothed[i];
            } else {
                LowOffset[i]  = NewOffset[i];
                LowValue[i]   = Smoothed[i];
            }
        }

        ShowProgress();
    }
}

void SetAveraging(int NewN) {
    N = NewN;
    Serial.print("Averaging ");
    Serial.print(N);
    Serial.println(" readings each time");
}

void ForceHeader(void) {
    LinesOut = 99;
}


// --- функция чтения углов ---
AngleData angle_sensor_read(void) {

  static AngleData filtered = {0};  // Сохраняем состояние фильтра
  int16_t ax, ay, az, gx, gy, gz;
  AngleData result;
 
  // Читаем данные с датчика
  accelgyro.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

  // Преобразуем "сырые" данные в float (ускорения в g)
  float axf = ax / 16384.0;
  float ayf = ay / 16384.0;
  float azf = az / 16384.0;

  // Сырой замер 
  result.pitch = atan2(axf, sqrt(ayf * ayf + azf * azf)) * 180.0 / PI;
  result.roll  = atan2(ayf, sqrt(axf * axf + azf * azf)) * 180.0 / PI;

  // Применяем фильтр к каждому полю структуры
  filtered.pitch = axelGyro_ema_filter(result.pitch, filtered.pitch, alpha);
  filtered.roll = axelGyro_ema_filter(result.roll, filtered.roll, alpha);

  return filtered;
}

float axelGyro_ema_filter(float new_value, float old_value, float alpha) {
    // new_value - новое сырое измерение
    // old_value - предыдущее отфильтрованное значение  
    // alpha - коэффициент сглаживания
    return alpha * new_value + (1.0f - alpha) * old_value;
}
