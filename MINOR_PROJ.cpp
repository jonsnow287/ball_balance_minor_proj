/*PID controller system with Arduino.
 * https://srituhobby.com
 */
 
#include <Servo.h>
Servo servo;

#define SERVO_PIN         09
#define TRIGGER_PIN       10
#define ECHO_PIN          11

#define BAUD_RATE         9600
#define SPEED_OF_SOUND    343   // m/s

#define KP 0  // 6
#define KI 0  // 0.2
#define KD 8

double ss_cm_per_microsec = (SPEED_OF_SOUND * 100) / pow(10, 6);

double previous_err  = 0;
double accumulated_err = 0;

unsigned long last_time;
double dt;

void setup() {
  pinMode(TRIGGER_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  servo.attach(SERVO_PIN);
  
  Serial.begin(BAUD_RATE);

  /* Inital Condition */
  // 90 degree
  servo.write(90);

  last_time = millis();
}
void loop() {
  PID();
  //  int a = calc_distance();
  //  Serial.println(a);
}

double calc_distance() {
  digitalWrite(TRIGGER_PIN, LOW);
  delayMicroseconds(4);

  digitalWrite(TRIGGER_PIN, HIGH);
  delayMicroseconds(10);

  digitalWrite(TRIGGER_PIN, LOW);

  unsigned long duration = pulseIn(ECHO_PIN, HIGH);
  double distance = (duration * ss_cm_per_microsec) / 2;

  return distance;
}

void PID() {
  double distance = calc_distance();

  unsigned long now = millis();
  dt = (double) (now - lastTime) / 1000.0;
  lastTime = now;

  double ref_dist = 18.0;
  double current_err = (ref_dist - distance);
  
  accumulated_err += (current_err * dt);

  double Pvalue = KP * current_err;
  double Ivalue = KI * accumulated_err;

  // Here, time is considered now.
  double Dvalue = KD * ((current_err - previous_err) / dt);
  double PIDvalue = Pvalue + Ivalue + Dvalue;

  previous_err = current_err;

  /* Considered Above. */
  // accumulated_err += current_err;

  int Fvalue = floor(PIDvalue);
  Fvalue = map(Fvalue, -135, 135, 45, 135); // ??

  if (Fvalue < 45)  Fvalue = 45;
  if (Fvalue > 135) Fvalue = 135;

  servo.write(Fvalue);
}