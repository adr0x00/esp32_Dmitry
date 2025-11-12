#include "user_wifi.h"

/**************** СЕТОЙ УРОВЕНЬ ПРИЛОЖЕНИЯ ********************/
/** Все общение будет происходить по протоколу ESP NOW ,  это быстро , надежкно. 
 *  в сети будет один slave(главная esp c wifi) и множетсво master которые работают с датчиками 
*/

/**************** E S P  M A S T E R  ********************/
Messenge SensorData = {0 , 0 , 0, 0 };  
static uint8_t device_id = ESP_ID;    // Номер ESP   
static esp_now_peer_info_t peerInfo;  // 1 - connect , read data , send data.
const uint8_t broadcastAddress[] = {0x68, 0x25, 0xDD, 0x33, 0x6F, 0x1C};  // MAC АДРЕС 

 /************** C A L L B A C K  ****************************************/
static void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
  Serial.print("\r\nLast Packet Send Status:\t");
  Serial.println(status == ESP_NOW_SEND_SUCCESS ? "Delivery Success" : "Delivery Fail");
}
/*************************************************************************/

bool esp_master_init(void) { 
  
     WiFi.mode(WIFI_STA);         // Инициализация WIFI 

if ( esp_now_init() != ESP_OK ) {   // Инициализация протокола ESP NOW 
     Serial.println("Error initializing ESP-NOW");
     return 1; 
  }   
    esp_now_register_send_cb(esp_now_send_cb_t(OnDataSent));  // регистрируем callback функцию
   
    memcpy(peerInfo.peer_addr, broadcastAddress, 6);       // Регистрация пира 
    peerInfo.channel = 0;  
    peerInfo.encrypt = false; 
      
if (esp_now_add_peer(&peerInfo) != ESP_OK){        // Add peer  
    Serial.println("Failed to add peer");
    return 1;
  }
    Serial.println("ESP-NOW Master initialized");
    Serial.print("  Device ID: ");
    Serial.println(device_id);
    return 0; // ok 
}

bool esp_master_send( const Messenge* data ){ 
    
     if (!data) {          // проверяем валидность данных 
        Serial.println("Invalid data pointer");
        return false;
     }
      // Создаем копию данных и устанавливаем ID
       Messenge packet = *data;
       packet.esp_id = device_id;

       // Отправка данных
       esp_err_t result = esp_now_send(broadcastAddress, (uint8_t*)&packet, sizeof(packet));

     if (result == ESP_OK) {
        Serial.print("Delivery Success");
        return true;
    } else {
        Serial.print("Warring , Delivery Fail");
        Serial.println(result);
        return false;
    }
}

