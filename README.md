Wifi to 3x Serial and one BT bridge based on a ESP32 with configuration website  

Transparent WiFi (TCP) to all three UART Bridge, supports both AP and STATION WiFi modes. The .ino file is the code for the ESP32. Use Arduino IDE for ESP32 to compile and upload it to the ESP32. I made this project in order to connect Flight equipment devices devices like (Radio, Vario FLARM), to a Flight Computer (Kobo, Smartphones etc.), but it is not limited to that. You can use it wherever you want, but on your own risk. Read license file for more details. Accesspoint

**This is the advanced version of the ESP32-Serial-Bridge, now with a configuration website. It allows the entire configuration, NMEA Filter and cross serial data exchange. All configurable in the website.**



**Access Point:**  
IP Address:  	192.168.4.1  
 SSID:				LK8000  
 Password: 		Flightcomputer  

**Used Ports:**  
192.168.4.1:8880 <-> COM0  
192.168.4.1:8881 <-> COM1  
192.168.4.1:8882 <-> COM2  


===============================================================

Used Libraries: (must be installed in the arduino IDE):  
https://github.com/espressif/arduino-esp32

===============================================================

In some cases the memory layout is too small for this sketch. If you face this problem you can either disable Bluetooth by removing ***#define BLUETOOTH*** in config.h or change the partition size as described here: https://desire.giesecke.tk/index.php/2018/04/20/change-partition-size-arduino-ide/

**Web page:**  
The configuration website is in `ESP32-Serial-Bridge-pro/data/`. Upload this folder to the SPIFFS partition of the ESP32 (in Arduino IDE 2 this needs a SPIFFS upload plugin), in addition to the sketch.

**Inverted signals:**  
Each of COM0 to COM2 has an option "Invert signal" which inverts RX and TX of that port in software. No external inverter is needed for the logic inversion; voltage levels must still be safe for the ESP32 (3.3 V).


**Arduino hardware configuration:**  
https://github.com/AlphaLima/ESP32-Serial-Bridge-Pro/blob/main/Arduino%20Settings.png

===============================================================

**example usecases:**  
https://www.youtube.com/watch?v=K2Hia06IMtk  
https://www.youtube.com/watch?v=GoSxlQvuAhg  

**Hardware:**  
here is the wiring diagram recommendation: 

https://raw.githubusercontent.com/AlphaLima/ESP32-Serial-Bridge/master/ESP32-SerialBridge.jpg

**Pinning:**  
COM0 Rx <-> GPIO21  
COM0 Tx <-> GPIO01  
COM1 Rx <-> GPIO16  
COM1 Tx <-> GPIO17  
COM2 Rx <-> GPIO15  
COM2 Tx <-> GPIO04  


NOTE:   
The PIN assignment has changed and may not look straight forward (other PINs are marked as Rx/Tx), but this assignment allows to flash via USB also with hooked MAX3232 serial drivers.



I recommend to start your project with a Node32s or compatible evaluation board. For a TTL to RS232 level conversion search google for "TTL RS3232 Converter"

https://tech.scargill.net/wp-content/uploads/2017/05/ESP326.jpg


**AccessPoint Configuration website:** 
<img width="922" height="737" alt="image" src="https://github.com/user-attachments/assets/48c69e23-dd34-4f75-9f56-29a7476ffb5f" />  

 <img width="746" height="981" alt="image" src="https://github.com/user-attachments/assets/fb937437-9b24-4f92-816c-1216934ab973" />  

<img width="497" height="257" alt="image" src="https://github.com/user-attachments/assets/b2bc4d4a-fe3f-4708-ad97-7db062f51ea4" />  


