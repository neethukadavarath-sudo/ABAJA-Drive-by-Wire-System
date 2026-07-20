# ABAJA-Drive-by-Wire-System
Drive-by-Wire system for an SAE ABAJA electric ATV using CAN communication, jetson and Arduino.



**BRAKE BY WIRE SLAVE CODE **
#include <SPI.h>
#include <mcp_can.h>
#include <AccelStepper.h>

//======================================================
// CAN Configuration
//======================================================

#define CAN_CS_PIN 10
#define CAN_INT_PIN 2

MCP_CAN CAN0(CAN_CS_PIN);

//======================================================
// DM556 Connections
//======================================================

#define STEP_PIN 3
#define DIR_PIN 4
#define EN_PIN 5

//======================================================
// Brake Configuration
//======================================================

const int MAX_STEPS = -978;

// Motor Parameters

const int MICROSTEPS = 1600;          // 1/8 microstep
const float MOTOR_RPM = 30.0;

// Speed Calculation

const float MAX_SPEED =
(MOTOR_RPM * MICROSTEPS) / 60.0;      // 800 steps/sec

const float ACCELERATION = 1000.0;    // steps/sec²

//======================================================

AccelStepper stepper(
AccelStepper::DRIVER,
STEP_PIN,
DIR_PIN);

//======================================================

void setup()
{
    Serial.begin(115200);

    pinMode(EN_PIN, OUTPUT);

    // Enable Driver
    digitalWrite(EN_PIN, LOW);

    while (CAN0.begin(MCP_ANY,
                      CAN_500KBPS,
                      MCP_8MHZ) != CAN_OK)
    {
        Serial.println("CAN Initialization Failed...");
        delay(500);
    }

    CAN0.setMode(MCP_NORMAL);

    stepper.setMaxSpeed(MAX_SPEED);

    stepper.setAcceleration(ACCELERATION);

    stepper.setCurrentPosition(0);

    Serial.println("--------------------------------");
    Serial.println("Brake Slave Ready");
    Serial.println("--------------------------------");

    Serial.print("Maximum RPM : ");
    Serial.println(MOTOR_RPM);

    Serial.print("Maximum Speed : ");
    Serial.print(MAX_SPEED);
    Serial.println(" Steps/sec");

    Serial.print("Acceleration : ");
    Serial.print(ACCELERATION);
    Serial.println(" Steps/sec²");

    Serial.println("--------------------------------");
}

//======================================================

void loop()
{
    receiveBrakeCommand();

    // Non-blocking Motion
    stepper.run();
}

//======================================================

void receiveBrakeCommand()
{
    if (CAN0.checkReceive() != CAN_MSGAVAIL)
        return;

    unsigned long id;

    byte len;

    byte buf[8];

    CAN0.readMsgBuf(&id, &len, buf);

    if (id != 0x102)
        return;

    int brakePercent = constrain(buf[0],0,100);

    long targetPosition =
    map(brakePercent,
        0,
        100,
        0,
        MAX_STEPS);

    stepper.moveTo(targetPosition);

    Serial.print("Brake = ");

    Serial.print(brakePercent);

    Serial.print("%   Target Steps = ");

    Serial.println(targetPosition);
}
