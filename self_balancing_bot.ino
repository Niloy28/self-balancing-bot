/* For documentation purposes
 *
 * #define MPU6050_INTERRUPT_FF_BIT            7
 * #define MPU6050_INTERRUPT_MOT_BIT           6
 * #define MPU6050_INTERRUPT_ZMOT_BIT          5
 * #define MPU6050_INTERRUPT_FIFO_OFLOW_BIT    4
 * #define MPU6050_INTERRUPT_I2C_MST_INT_BIT   3
 * #define MPU6050_INTERRUPT_PLL_RDY_INT_BIT   2
 * #define MPU6050_INTERRUPT_DMP_INT_BIT       1
 * #define MPU6050_INTERRUPT_DATA_RDY_BIT      0
 *
  */

#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"
#include "PID_v1.h"
#include "MotorController.h"

#if I2CDEV_IMPLEMENTATION == I2CDEV_ARDUINO_WIRE
    #include <Wire.h>
#endif

#define MIN_SPEED 20

#define DEBUG_BUILD

MPU6050 mpu;

// Variables for MPU status and control
bool isDMPReady = false;
uint8_t dmpStatus; // 0 if initialization succeeds
uint16_t dmpPacketSize; // default = 42
uint16_t fifoCount;
uint8_t fifoBuffer[64];
uint8_t mpuIntStatus;

// Variables for calculated data from DMP
Quaternion q; // // holds QUAT_W, QUAT_X, QUAT_Y, QUAT_Z from FIFO
int16_t gyro[3]; // Holds rotation
VectorFloat gravity; // holds gravity vector calculated from DMP
float ypr[3]; // 0 = yaw, 1 = pitch, 2 = roll

// PID data
double setPoint = 178.57;
double input = setPoint, output;
double Kp = 50;
double Kd = 1.4;
double Ki = 60;
PID pid(&input, &output, &setPoint, Kp, Ki, Kd, DIRECT);

// Motor config
const int inA = 6;
const int inB = 7;
const int inC = 8;
const int inD = 9;
const int enA = 5;
const int enB = 10;
const double motorCorrectionA = 0.549;
const double motorCorrectionB = 0.5;
MotorController motorController(inA, inB, inC, inD, enA, enB, motorCorrectionA, motorCorrectionB);

// =================================================
// ===         Interrupt Service Routine         ===
// =================================================
// Interrupt pin INT on the MPU goes HIGH whenever a packet of data is reday to be read from the DMP.
// The bool is set to TRUE for each interrupt to indicate that data is reday to process and calculate orientation of the bot.
volatile bool mpuInterrupt = false;
void dmpDataReady() {
    // Set to TRUE when an interrupt occurs
    mpuInterrupt = true;
}

// =================================================
// ===              Program Setup                ===
// =================================================
void setup() {
    // join the I2C bus
    #if I2CDEV_IMPLEMENTATION == I2CDEV_ARDUINO_WIRE
        Wire.begin();
        TWBR = 24; // 400kHz I2C clock (200kHz if CPU is 8MHz)
    #elif I2CDEV_IMPLEMENTATION == I2CDEV_BUILTIN_FASTWIRE
        Fastwire::setup(400, true);
    #endif

    // Setup serial communication, only 115200 baud or above works
    Serial.begin(115200);

    // Initialize mpu
    Serial.println(F("Initializing I2C Devices: "));
    mpu.initialize(); // Wakes MPU from sleep, sets gyro range to -250 to +250 degrees & accel range from -2g to +2g
    dmpStatus = mpu.dmpInitialize(); // Initializes DMP & return 0 if initialization successful

    // Sets the gyro and accel offsets
    mpu.setXGyroOffset(262);
    mpu.setYGyroOffset(-29);
    mpu.setZGyroOffset(-10);
    mpu.setXAccelOffset(-2109);
    mpu.setYAccelOffset(394);
    mpu.setZAccelOffset(1341);

    // Verify initialization
    #ifdef DEBUG_BUILD
        Serial.println(F("Testing MPU Status: "));
        Serial.println(mpu.testConnection() ? F("MPU6050 initialization success!") : F("MPU6050 initialization failed!"));
        Serial.println(dmpStatus == 0 ? F("DMP initialization successful!") : F("DMP initialization failed!"));
    #endif

    // Further program setup only if DMP init was successful
    if(dmpStatus == 0){
        // Enable DMP
        mpu.setDMPEnabled(true); // Re-enables DMP as it is disabled after DMP initialization

        // Setup which Arduino pin the INT pin of the MPU is connected to &
        // which ISR to execute when INT pin goes from LOW to HIGH
        attachInterrupt(0, dmpDataReady, RISING);

        // Get interrupt byte
        mpuIntStatus = mpu.getIntStatus();

        // Get DMP packet size ; default = 42 Bytes
        dmpPacketSize = mpu.dmpGetFIFOPacketSize();

        // Verify DMP initialization in serial monitor
        #ifdef DEBUG_BUILD
            Serial.println(mpu.getFIFOEnabled() ? F("FIFO Enabled!") : F("FIFO Not Enabled!"));
            Serial.println(mpu.getXGyroFIFOEnabled() ? F("FIFO X Gyro Enabled!") : F("FIFO X Gyro Not Enabled!"));
            Serial.println(mpu.getYGyroFIFOEnabled() ? F("FIFO Y Gyro Enabled!") : F("FIFO Y Gyro Not Enabled!"));
            Serial.println(mpu.getZGyroFIFOEnabled() ? F("FIFO Z Gyro Enabled!") : F("FIFO Z Gyro Not Enabled!"));
            Serial.println(mpu.getAccelFIFOEnabled() ? F("FIFO Accel Enabled!") : F("FIFO Accel Not Enabled!"));
            Serial.print(F("DMP Packet Size: "));
            Serial.println(dmpPacketSize);
        #endif

        isDMPReady = true; // Set to TRUE to indicate successful initialization in main loop

        // Setup PID
        pid.SetMode(AUTOMATIC);
        pid.SetSampleTime(10);
        pid.SetOutputLimits(-160, 160);
    }
    else{
        Serial.println(F("DMP Error!!!"));
    }
}

// =================================================
// ===            Main Program Loop              ===
// =================================================
void loop() {
    // Do nothing if DMP initialization failed
    if(!isDMPReady) return;

    // If no interrupt has occured & no. of bytes in FIFO is less than the DMP packet size,
    // information for the bot's orientation is not ready. So use pre-existing data to correct orientation.
    while(!mpuInterrupt && fifoCount < dmpPacketSize){
        pid.Compute();
        motorController.moveStraight(output, MIN_SPEED);
    }

    mpuInterrupt = false; // Used to reset the bool to FALSE in each loop, so consequent interrupts can be detected
    mpuIntStatus = mpu.getIntStatus(); // Reads entire interrupt byte from DMP

    fifoCount = mpu.getFIFOCount();

    // If MPU6050_INTERRUPT_FIFO_OFLOW_BIT is set or the FIFO is already full, reset the FIFO for new data
    if(mpuIntStatus & 0x10 || fifoCount == 1024){ 
        mpu.resetFIFO();
        Serial.println("FIFO Overflow");
    }
    else if(mpuIntStatus & 0x02){ // If DMP calculations are ready
        // Wait until all DMP data is written to FIFO
        while(fifoCount < dmpPacketSize) fifoCount = mpu.getFIFOCount();

        // Write data from from FIFO into fifoBuffer
        mpu.getFIFOBytes(fifoBuffer, dmpPacketSize);
        fifoCount -= dmpPacketSize;

        // Calculate orientation from data read from FIFO
        mpu.dmpGetQuaternion(&q, fifoBuffer);
        mpu.dmpGetGravity(&gravity, &q);
        mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);
        input = ypr[1] * RAD_TO_DEG + 180; // Supposing at upright position, pitch is 180 degrees

        #ifdef DEBUG_BUILD
            Serial.print("Pitch/Roll: ");
            Serial.print(input);
            Serial.print("\t");
            Serial.println(ypr[2] * RAD_TO_DEG + 180);
        #endif
    }
}
