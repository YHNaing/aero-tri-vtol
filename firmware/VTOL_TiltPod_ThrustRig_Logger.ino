// Automated VTOL Tilt-Pod Lab Thrust, Current & Transition Rig Logger (Arduino / ESP32)
// Hardware: HX711 5kg Load Cell (Pins 4,5) + Tilt Servo (Pin 9) + ESC PWM (Pin 10) + ACS758/INA226 Current
#include <Servo.h>
#include "HX711.h"

HX711 scale;
Servo tiltServo, motorEsc;
const float CALIBRATION_FACTOR = 420.0; // Calibrate with known 500g mass
const int HOVER_US = 1480;              // Test throttle PWM (us)

void setup() {
  Serial.begin(115200);
  scale.begin(4, 5);
  scale.set_scale(CALIBRATION_FACTOR);
  scale.tare();
  tiltServo.attach(9);
  motorEsc.attach(10);
  motorEsc.writeMicroseconds(1000);
  tiltServo.write(0);
  delay(4000);
  Serial.println("Tilt_deg,Throttle_us,Axial_Thrust_g,Current_A,Voltage_V,Power_W,Eff_g_per_W");
}

void loop() {
  motorEsc.writeMicroseconds(HOVER_US);
  delay(1500);
  for (int deg = 0; deg <= 90; deg += 10) {
    tiltServo.write(deg);
    delay(1200);
    float thrustG = scale.get_units(10);
    float volts   = analogRead(A0) * (5.0 / 1023.0) * 5.7;
    float amps    = (analogRead(A1) * (5.0 / 1023.0) - 2.5) / 0.040;
    float watts   = max(1.0, volts * amps);
    Serial.print(deg); Serial.print(","); Serial.print(HOVER_US); Serial.print(",");
    Serial.print(thrustG, 1); Serial.print(","); Serial.print(amps, 2); Serial.print(",");
    Serial.print(volts, 2); Serial.print(","); Serial.print(watts, 1); Serial.print(",");
    Serial.println(thrustG / watts, 2);
  }
  motorEsc.writeMicroseconds(1000);
  while (true) { delay(1000); }
}
