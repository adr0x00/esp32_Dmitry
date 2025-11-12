#include  "App.h"

typedef struct struct_message {
        float massive_m; 
        float massive_pitch; 
        float massive_roll; 
} struct_massive;

struct_massive data; 

/*********** П Е Р Е М Е Н Н Ы Е *************/
typedef struct struct_module {    // Эта структура отвечает за получаение всех данных с модулей 
        float massive_height_m; 
      //  float massive_pitch_degrese; 
      //  float massive_roll_degrese; 
        AngleData massive_dat; 
}; 

struct_module sensor_answare; 
/*****************************************/

void app_start(void) { 

}