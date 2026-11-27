
#include <Servo.h>
#include <WiFiS3.h>

char ssid[] = "ArduinoCar";
char password[] = "12345678";

WiFiServer server(5000);
WiFiClient client;

const int En = 5;
const int In1 = 7;
const int In2 = 8;

Servo steering;
Servo sensorServo;

const int LEFT = 40;
const int CENTER = 90;
const int RIGHT = 110;

const int SENSOR_LEFT = 150;
const int SENSOR_FRONT = 90;
const int SENSOR_RIGHT = 30;

const int trigPin = 3;
const int echoPin = 2;

const int NORMAL_SPEED = 200;
const int TURN_SPEED = 220;

const int STOP_DISTANCE = 60;
const int SIDE_DISTANCE = 45;

const bool ALLOW_BLIND_REVERSE = true;

const int MAX_REVERSE_ATTEMPTS = 2;

bool autonomous = false;
bool moving = false;

unsigned long lastW = 0;

int turnAttempts = 0;
int reverseAttempts = 0;

void forward(int speedValue = NORMAL_SPEED) {
  digitalWrite(In1, LOW);
  digitalWrite(In2, HIGH);
  analogWrite(En, speedValue);
}

void backward() {
  digitalWrite(In1, HIGH);
  digitalWrite(In2, LOW);
  analogWrite(En, 200);
}

void stopMotor() {
  analogWrite(En, 0);
  digitalWrite(In1, LOW);
  digitalWrite(In2, LOW);
  moving = false;
}

void handleCommand(char command) {

  if (command >= 'a' && command <= 'z') {
    command -= 32;
  }

  if (command == 'X' || command == 'M') {
    autonomous = false;
    stopMotor();
    steering.write(CENTER);
    Serial.println("Manual / Stop");
  }

  else if (command == 'T') {
    autonomous = true;
    turnAttempts = 0;
    reverseAttempts = 0;

    stopMotor();
    steering.write(CENTER);
    sensorServo.write(SENSOR_FRONT);

    Serial.println("Auto Mode");
  }

  else if (!autonomous) {

    if (command == 'W') {
      forward();
      moving = true;
      lastW = millis();
    }

    else if (command == 'S') {
      backward();
      moving = true;
      lastW = millis();
    }

    else if (command == 'A') {
      steering.write(LEFT);
    }

    else if (command == 'D') {
      steering.write(RIGHT);
    }

    else if (command == 'C') {
      steering.write(CENTER);
    }

    else if (command == 'Q') {
      stopMotor();
    }
  }
}

void checkCommands() {

  if (Serial.available()) {
    handleCommand(Serial.read());
  }

  if (!client || !client.connected()) {
    if (client) {
      client.stop();
    }

    client = server.available();
  }

  if (client && client.available()) {
    handleCommand(client.read());
  }
}

bool waitAndCheck(int ms) {

  for (int i = 0; i < ms; i += 10) {
    checkCommands();

    if (!autonomous) {
      stopMotor();
      return false;
    }

    delay(10);
  }

  return true;
}

float readDistance() {

  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);

  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  unsigned long duration =
      pulseIn(echoPin, HIGH, 12000);

  if (duration == 0) {
    return -1;
  }

  return duration * 0.0343 / 2;
}

float lookAt(int angle) {

  sensorServo.write(angle);

  if (!waitAndCheck(250)) {
    return -1;
  }

  return readDistance();
}

void reverseCar() {

  stopMotor();
  steering.write(CENTER);

  Serial.println("Reversing...");

  if (!waitAndCheck(200)) return;

  backward();

  if (!waitAndCheck(300)) {
    stopMotor();
    return;
  }
  stopMotor();

  if (!waitAndCheck(300)) return;

  sensorServo.write(SENSOR_FRONT);

  turnAttempts = 0;

  Serial.println("Checking again...");
}

void autonomousMode() {

  float front = readDistance();

  Serial.print("Front: ");
  Serial.println(front);

  // Sensor error
  if (front <= 0) {
    stopMotor();
    autonomous = false;
    Serial.println("Sensor Error!");
    return;
  }

  if (front > STOP_DISTANCE) {
    turnAttempts = 0;

    steering.write(CENTER);

    forward(NORMAL_SPEED);

    return;
  }

  stopMotor();
  Serial.println("Obstacle detected!");

  if (turnAttempts >= 2) {

    Serial.println("Turning failed, need to reverse");

    reverseCar();
    return;
  }

  float left = lookAt(SENSOR_LEFT);
  if (!autonomous) return;

  float right = lookAt(SENSOR_RIGHT);
  if (!autonomous) return;

  sensorServo.write(SENSOR_FRONT);
  if (!waitAndCheck(250)) return;

  Serial.print("Left: ");
  Serial.println(left);

  Serial.print("Right: ");
  Serial.println(right);

  if (left > SIDE_DISTANCE && left > right) {

    turnAttempts++;

    Serial.println("Turning LEFT");

    steering.write(LEFT);

    if (!waitAndCheck(200)) return;

    forward(TURN_SPEED);

    if (!waitAndCheck(450)) {
      stopMotor();
      return;
    }

    stopMotor();
    steering.write(CENTER);
  }

  else if (right > SIDE_DISTANCE) {

    turnAttempts++;

    Serial.println("Turning RIGHT");

    steering.write(RIGHT);

    if (!waitAndCheck(200)) return;

    forward(TURN_SPEED);

    if (!waitAndCheck(450)) {
      stopMotor();
      return;
    }

    stopMotor();
    steering.write(CENTER);
  }

  else {

    Serial.println("Both sides blocked!");

    reverseCar();
    return;
  }
}

void setup() {

  Serial.begin(9600);

  pinMode(En, OUTPUT);
  pinMode(In1, OUTPUT);
  pinMode(In2, OUTPUT);

  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);

  steering.attach(9);
  sensorServo.attach(10);

  steering.write(CENTER);
  sensorServo.write(SENSOR_FRONT);

  stopMotor();

  if (WiFi.status() == WL_NO_MODULE) {
    Serial.println("WiFi Module Error!");
    while (true) {
      stopMotor();
      delay(1000);
    }
  }

  int status = WiFi.beginAP(ssid, password);

  if (status != WL_AP_LISTENING) {
    Serial.println("WiFi Failed!");
    while (true) {
      stopMotor();
      delay(1000);
    }
  }

  delay(1000);
  server.begin();

  Serial.println("Robot Ready!");

  Serial.print("WiFi: ");
  Serial.println(ssid);

  Serial.print("IP: ");
  Serial.println(WiFi.localIP());

  Serial.println("Port: 5000");
}

void loop() {

  checkCommands();

  if (!autonomous && moving &&
      millis() - lastW > 1000) {
    stopMotor();
  }

  if (autonomous) {
    autonomousMode();
  }
}

