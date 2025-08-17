#include <stdio.h>
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

// ================== Global Variables ==================
int speed = 0;              // Current vehicle speed
int brake = 0;              // Brake pedal status
int accel = 0;              // Accelerator pedal status
int systemFault = 0;        // System fault status
int roadSlopeHigh = 0;      // Road slope check
int slipperyRoad = 0;       // Slippery road check
int trafficAhead = 0;       // Traffic detected 
int obstacleAhead = 0;      // Obstacle detection (sudden object)
int allClear = 0;           // All safety conditions met
int faultFlag = 0;          // Fault detected flag
int ccOn = 0;               // Cruise control active flag
int targetSpeed = 0;        // Driver selected speed

SemaphoreHandle_t dataLock; 

// ================== Assumed that functions to read sensor data from CAN Bus ==================
// (Replace with actual CAN/sensor read functions in production)
int readCANSpeed(void)     { return 60; }
int readBrake(void)        { return 0; }
int readAccel(void)        { return 0; }
int readSystemFault(void)  { return 0; }
int readRoadSlope(void)    { return 0; }
int readSlippery(void)     { return 0; }
int readTraffic(void)      { return 0; }   
int readObstacle(void)     { return 0; }   

// ================== (ASSUMED HMI Function)Communication ==================
void sendFaultToHMI(const char* faultMsg) {
    printf("[HMI] %s\n", faultMsg);
}

// ================== Task 1: Read Sensors & Safety Checks ==================
void readCheckTask(void *pv) {
    for (;;) {
        if (xSemaphoreTake(dataLock, portMAX_DELAY)) {
            // Update sensor values
            speed         = readCANSpeed();
            brake         = readBrake();
            accel         = readAccel();
            systemFault   = readSystemFault();
            roadSlopeHigh = readRoadSlope();
            slipperyRoad  = readSlippery();
            trafficAhead  = readTraffic();
            obstacleAhead = readObstacle();

            // Reset status flags
            allClear  = 1;
            faultFlag = 0;

            // Safety validation
            if (brake) {
                allClear = 0; faultFlag = 1;
                sendFaultToHMI("Brake pedal pressed");
            }
            else if (accel) {
                allClear = 0; faultFlag = 1;
                sendFaultToHMI("Accelerator pedal pressed");
            }
            else if (systemFault) {
                allClear = 0; faultFlag = 1;
                sendFaultToHMI("System fault detected");
            }
            else if (roadSlopeHigh) {
                allClear = 0; faultFlag = 1;
                sendFaultToHMI("Road slope too high");
            }
            else if (slipperyRoad) {
                allClear = 0; faultFlag = 1;
                sendFaultToHMI("Slippery/Wet road detected");
            }
            else if (trafficAhead) {
                allClear = 0; faultFlag = 1;
                sendFaultToHMI("Traffic ahead – CC disabled");
            }
            else if (obstacleAhead) {
                allClear = 0; faultFlag = 1;
                sendFaultToHMI("Obstacle detected ahead");
            }
            else if (speed < 30) {
                allClear = 0; faultFlag = 1;
                sendFaultToHMI("Speed too low for CC");
            }
            else if (speed > 120) {
                allClear = 0; faultFlag = 1;
                sendFaultToHMI("Speed too high for CC");
            }

            xSemaphoreGive(dataLock);
        }
        vTaskDelay(pdMS_TO_TICKS(100));  // Run every 100ms
    }
}

// ================== Task 2: Cruise Control Speed Request ==================
void sendSpeedRequest(int reqSpeed) {
    unsigned int CAN_ID = 0x180;
    unsigned char data[2];
    data[0] = reqSpeed & 0xFF;
    data[1] = (reqSpeed >> 8) & 0xFF;

    printf("[CAN 0x%03X] Speed Request: %d km/h (Data=%02X %02X)\n",
           CAN_ID, reqSpeed, data[1], data[0]);
}

void speedControlTask(void *pv) {
    for (;;) {
        if (xSemaphoreTake(dataLock, portMAX_DELAY)) {
            if (ccOn) {
                if (allClear) {
                    sendSpeedRequest(targetSpeed);
                } else {
                    ccOn = 0;
                    sendFaultToHMI("CC disengaged due to unsafe condition");
                    printf("Cruise Control disabled automatically\n");
                }
            }
            xSemaphoreGive(dataLock);
        }
        vTaskDelay(pdMS_TO_TICKS(200));  // Run every 200ms
    }
}

// ================== Task 3: Driver Inputs ==================
// (Replace with real GPIO/button reads)
int buttonSET(void)    { return 0; }
int buttonCANCEL(void) { return 0; }

void driverInputTask(void *pv) {
    int lastSet = 0;
    int lastCancel = 0;

    for (;;) {
        int setBtn    = buttonSET();
        int cancelBtn = buttonCANCEL();

        // Handle SET button
        if (setBtn && !lastSet) {
            if (xSemaphoreTake(dataLock, portMAX_DELAY)) {
                if (allClear) {
                    targetSpeed = speed;
                    ccOn = 1;
                    printf("Cruise Control enabled at %d km/h\n", targetSpeed);
                } else {
                    printf("Cannot enable CC: Safety check failed\n");
                    sendFaultToHMI("CC enable request rejected: Safety failed");
                }
                xSemaphoreGive(dataLock);
            }
        }

        // Handle CANCEL button
        if (cancelBtn && !lastCancel) {
            if (xSemaphoreTake(dataLock, portMAX_DELAY)) {
                ccOn = 0;
                xSemaphoreGive(dataLock);
            }
            printf("Cruise Control disabled by driver\n");
            sendFaultToHMI("Cruise Control disabled by driver");
        }

        lastSet = setBtn;
        lastCancel = cancelBtn;

        vTaskDelay(pdMS_TO_TICKS(50));  // Check inputs every 50ms
    }
}

// ================== Main Function ==================
int main(void) {
    dataLock = xSemaphoreCreateMutex();

    xTaskCreate(readCheckTask,   "Sensor+Safety",  512, NULL, 2, NULL);
    xTaskCreate(speedControlTask,"SpeedControl",   512, NULL, 1, NULL);
    xTaskCreate(driverInputTask, "DriverInput",    512, NULL, 1, NULL);

    vTaskStartScheduler();

    // Should never reach here
    for (;;) {}
}
