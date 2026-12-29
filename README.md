Wifi to 3x Serial and one BT bridge based on a ESP32 with configuration website  

Transparent WiFi (TCP) to all three UART Bridge, supports both AP and STATION WiFi modes. The .ino file is the code for the ESP32. Use Arduino IDE for ESP32 to compile and upload it to the ESP32. I made this project in order to connect Flight equipment devices devices like (Radio, Vario FLARM), to a Flight Computer (Kobo, Smartphones etc.), but it is not limited to that. You can use it wherever you want, but on your own risk. Read license file for more details. Accesspoint

**This is the advanced version of the ESP32-Serial-Bridge, now with a configuration website. It allows the entire configuration, NMEA Filter and cross serial data exchange. All configurable in the website.**

**AccessPoint Configuration website:**  
Open http://192.168.4.1 in a browser. The settings are grouped in tabs (screenshots with example values).

### WiFi
Station and access point settings

<img width="760" alt="WiFi tab" src="images/web-wifi.png">

### COM0
Serial parameters, signal inversion, TCP port, forwarding and NMEA filter

<img width="760" alt="COM0 tab" src="images/web-com0.png">

### COM1

<img width="760" alt="COM1 tab" src="images/web-com1.png">

### COM2

<img width="760" alt="COM2 tab" src="images/web-com2.png">

### Bluetooth

<img width="760" alt="Bluetooth tab" src="images/web-bluetooth.png">

### Update
Firmware update and update password

<img width="760" alt="Update tab" src="images/web-update.png">

===============================================================

**Access Point:**  
IP Address:  	192.168.4.1  
 SSID:				LK8000  
 Password: 		Flightcomputer  

**Used Ports:**  
192.168.4.1:8880 <-> COM0  
192.168.4.1:8881 <-> COM1  
192.168.4.1:8882 <-> COM2  
192.168.4.1:8883 <-> Bluetooth  


===============================================================

Used Libraries: (must be installed in the arduino IDE):  
https://github.com/espressif/arduino-esp32

===============================================================

**Partition scheme:**  
The sketch does not fit into the default partition (1.2MB APP). Select "Minimal SPIFFS (1.9MB APP with OTA/190KB SPIFFS)" in the Arduino IDE under Tools > Partition Scheme. Without Bluetooth it fits into the default partition: comment out ***#define BT_HANDLER_NEU*** at the top of the .ino file. The web page then hides the Bluetooth settings.

**Web page:**  
The configuration website is in `ESP32-Serial-Bridge-pro/data/`. Upload this folder to the SPIFFS partition of the ESP32 (in Arduino IDE 2 this needs a SPIFFS upload plugin), in addition to the sketch.

**Firmware update over WiFi:**  
Set an update password once on the web page (tab "Update"). Then upload a `.bin` file from the [releases](https://github.com/AlphaLima/ESP32-Serial-Bridge-Pro/releases) there: `-bt` with Bluetooth, `-nobt` without. The Arduino IDE can also update over the network and asks for the same password. Without a password the web update is disabled. A forgotten password is removed by erasing the flash via USB.


**Inverted signals:**  
Each of COM0 to COM2 has an option "Invert signal" which inverts RX and TX of that port in software. No external inverter is needed for the logic inversion; voltage levels must still be safe for the ESP32 (3.3 V).


**Arduino hardware configuration:**  
The screenshot shows the board settings; for "Partition Scheme" use the value named above instead of the one shown.  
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
