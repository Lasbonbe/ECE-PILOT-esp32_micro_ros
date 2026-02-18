//
// Created by mathis on 1/25/26.
//

#ifndef MICRO_ROS_ROVER_OLED_H
#define MICRO_ROS_ROVER_OLED_H

#define SCREEN_WIDTH   128 // OLED display width, in pixels
#define SCREEN_HEIGHT  32 // OLED display height, in pixels
#define OLED_RESET     -1 // Reset pin # (or -1 if sharing Arduino reset pin)
#define SCREEN_ADDRESS 0x3C ///< See datasheet for Address; 0x3D for 128x64, 0x3C for 128x32
#include "Adafruit_SSD1306.h"
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// init oled ctrl functions.
inline void OLED_init(){
    if(!display.begin(SSD1306_SWITCHCAPVCC, SCREEN_ADDRESS)) {
        Serial.println(F("SSD1306 allocation failed"));
    }
    display.clearDisplay();
    display.setTextSize(2);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0,0);
    display.display();
}

inline void OLED_update(const String line1, const String line2, const String line3, const String line4) {
    display.clearDisplay();
    display.setCursor(0,0);

    display.println(line1);
    display.println(line2);
    display.println(line3);
    display.println(line4);

    display.display();
}

inline void OLED_display(const String message,const short int x, const short int y, const short int size) {
    display.clearDisplay();
    display.setTextSize(size);
    display.setCursor(x,y);
    display.println(message);
    display.display();

}


#endif //MICRO_ROS_ROVER_OLED_H