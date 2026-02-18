#ifndef WEB_SERVER_H
#define WEB_SERVER_H

#include <ESPAsyncWebServer.h>
#include "motor_driver.h"

AsyncWebServer server(80);

const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE HTML><html>
<head>
  <title>Rover Control</title>
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <style>
    body { font-family: Arial; text-align: center; margin:0px auto; padding-top: 30px; background-color: #222; color: white;}
    #joystick { position: relative; width: 200px; height: 200px; margin: 50px auto; background-color: #444; border-radius: 50%; }
    .status { margin-bottom: 20px; }
  </style>
  <script src="https://cdnjs.cloudflare.com/ajax/libs/nipplejs/0.10.1/nipplejs.min.js"></script>
</head>
<body>
  <h1>Rover Joystick</h1>
  <div class="status">IP: <span id="ip"></span></div>
  <div id="joystick"></div>
  <script>
    document.getElementById('ip').innerText = window.location.hostname;
    var joystick = nipplejs.create({
      zone: document.getElementById('joystick'),
      mode: 'static',
      position: { left: '50%', top: '50%' },
      color: 'red',
      size: 200
    });

    var lastSend = 0;
    joystick.on('move', function (evt, data) {
      var now = Date.now();
      if (now - lastSend < 50) return; // Limit frequency
      lastSend = now;

      if (data.distance > 0) {
        var angle = data.angle.radians;
        var distance = data.distance / 100; // 0 to 1
        var v = Math.sin(angle) * distance * 0.6; // MAX_LIN = 0.6
        var w = -Math.cos(angle) * distance * 1.0; // MAX_ANG = 1.0
        
        fetch(`/joy?v=${v.toFixed(2)}&w=${w.toFixed(2)}`);
      }
    });

    joystick.on('end', function () {
      fetch(`/joy?v=0&w=0`);
    });
  </script>
</body>
</html>
)rawliteral";

void web_server_init() {
  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request){
    request->send_P(200, "text/html", index_html);
  });

  server.on("/joy", HTTP_GET, [](AsyncWebServerRequest *request){
    float v = 0, w = 0;
    if (request->hasParam("v")) v = request->getParam("v")->value().toFloat();
    if (request->hasParam("w")) w = request->getParam("w")->value().toFloat();
    drive_from_twist(v, w);
    // On met à jour le temps de la dernière commande pour éviter que le failsafe ROS ne s'active si utilisé
    extern uint32_t last_cmd_vel_ms;
    last_cmd_vel_ms = millis();
    request->send(200, "text/plain", "OK");
  });

  server.begin();
  Serial.print("Web server started at: http://");
  Serial.println(WiFi.localIP());
}

#endif
