#include <Wire.h>

#include "SparkFun_BNO08x_Arduino_Library.h" // CTRL+Click here to get the library: http://librarymanager/All#SparkFun_BNO08x
#include <ESP32SPISlave.h>
BNO08x myIMU;

// For the most reliable interaction with the SHTP bus, we need
// to use hardware reset control, and to monitor the H_INT pin.
// The H_INT pin will go low when its okay to talk on the SHTP bus.
// Note, these can be other GPIO if you like.
// Define as -1 to disable these features.
#define BNO08X_INT  3
//#define BNO08X_INT  -1
#define BNO08X_RST  10
//#define BNO08X_RST  -1

#define BNO08X_ADDR 0x4B  // SparkFun BNO08x Breakout (Qwiic) defaults to 0x4B
//#define BNO08X_ADDR 0x4A // Alternate address if ADR jumper is closed


const int HISTORY_SIZE = 10;
int quat_history[HISTORY_SIZE] = {0};
int accel_history[HISTORY_SIZE] = {0};
int gyro_history[HISTORY_SIZE] = {0};
int mag_history[HISTORY_SIZE] = {0};
int history_idx = 0;

int quat_current = 0;
int accel_current = 0;
int gyro_current = 0;
int mag_current = 0;

unsigned long last_report_time = 0;

struct __attribute__((packed)) IMUData {
  float quatI;
  float quatJ;
  float quatK;
  float quatReal;
  float quatRadianAccuracy;
  float accelX;
  float accelY;
  float accelZ;
  float gyroX;
  float gyroY;
  float gyroZ;
  float magX;
  float magY;
  float magZ;
  uint32_t timestamp;
};

IMUData imuData;
ESP32SPISlave slave;

static constexpr size_t BUFFER_SIZE = sizeof(IMUData);
static constexpr size_t QUEUE_SIZE = 1;
uint8_t tx_buf[BUFFER_SIZE];
uint8_t rx_buf[BUFFER_SIZE];

void setReports(void);

static void hal_hardwareReset(uint16_t _reset_pin) {
  if (_reset_pin != -1) {
    // Serial.println("BNO08x Hardware reset");

    pinMode(_reset_pin, OUTPUT);
    digitalWrite(_reset_pin, HIGH);
    delay(10);
    digitalWrite(_reset_pin, LOW);
    delay(10);
    digitalWrite(_reset_pin, HIGH);
    delay(10);
  }
}

void setup() {
  Serial.begin(115200);
  
  Serial.println();
  Serial.println("BNO08x Read Example");

  Wire.begin();

  slave.setDataMode(SPI_MODE0);
  slave.setQueueSize(QUEUE_SIZE);
  slave.begin(); // FSPI: MOSI: 6, MISO: 5, SCK: 4, SS: 7

  // 	     MOSI	 MISO	 SCK  SS
  // FSPI	  6	    5	    4	  7

  //if (myIMU.begin() == false) {  // Setup without INT/RST control (Not Recommended)
  pinMode(BNO08X_RST, INPUT_PULLUP);
  hal_hardwareReset(BNO08X_RST);
  if (myIMU.begin(BNO08X_ADDR, Wire, BNO08X_INT, BNO08X_RST) == false) {
    Serial.println("BNO08x not detected at default I2C address. Check your jumpers and the hookup guide. Freezing...");
    while (1) {
      delay(1000);
      Serial.print(".");
    }
  }
  Serial.println("BNO08x found!");

  Wire.setClock(300000); //Increase I2C data rate to 300kHz

  setReports();

  Serial.println("Reading events");
  delay(100);
  last_report_time = millis();
}

// Here is where you define the sensor outputs you want to receive
void setReports(void) {
  Serial.println("Setting desired reports");
  if (myIMU.enableRotationVector(1000/57) == true) {
    Serial.println(F("Rotation vector enabled"));
    Serial.println(F("Output in form i, j, k, real, accuracy"));
  } else {
    Serial.println("Could not enable rotation vector");
  }
  if (myIMU.enableAccelerometer(1000/100) == true) {
    Serial.println(F("Accelerometer enabled"));
    Serial.println(F("Output in form x, y, z, in m/s^2"));
  } else {
    Serial.println("Could not enable accelerometer");
  }
  if (myIMU.enableGyro(1000/100) == true) {
    Serial.println(F("Gyro enabled"));
    Serial.println(F("Output in form x, y, z, in radians per second"));
  } else {
    Serial.println("Could not enable gyro");
  }
  if (myIMU.enableMagnetometer(1000/20) == true) {
    Serial.println(F("Magnetometer enabled"));
    Serial.println(F("Output in form x, y, z, in uTesla"));
  } else {
    Serial.println("Could not enable magnetometer");
  }
}



void loop() {
  if (myIMU.wasReset()) {
    Serial.print("sensor was reset ");
    setReports();
  }

  // Has a new event come in on the Sensor Hub Bus?
  if (myIMU.getSensorEvent() == true) {

    // is it the correct sensor data we want?
    if (myIMU.getSensorEventID() == SENSOR_REPORTID_ROTATION_VECTOR) {

      uint64_t timeStamp = myIMU.getTimeStamp();
      float quatI = myIMU.getQuatI();
      float quatJ = myIMU.getQuatJ();
      float quatK = myIMU.getQuatK();
      float quatReal = myIMU.getQuatReal();
      float quatRadianAccuracy = myIMU.getQuatRadianAccuracy();

      imuData.quatI = quatI;
      imuData.quatJ = quatJ;
      imuData.quatK = quatK;
      imuData.quatReal = quatReal;
      imuData.quatRadianAccuracy = quatRadianAccuracy;
      imuData.timestamp = millis();

      quat_current++;
    }
    if (myIMU.getSensorEventID() == SENSOR_REPORTID_ACCELEROMETER) {
      float x = myIMU.getAccelX();
      float y = myIMU.getAccelY();
      float z = myIMU.getAccelZ();
      
      imuData.accelX = x;
      imuData.accelY = y;
      imuData.accelZ = z;
      imuData.timestamp = millis();

      accel_current++;
    }
    if (myIMU.getSensorEventID() == SENSOR_REPORTID_GYROSCOPE_CALIBRATED) {
      float x = myIMU.getGyroX();
      float y = myIMU.getGyroY();
      float z = myIMU.getGyroZ();

      imuData.gyroX = x;
      imuData.gyroY = y;
      imuData.gyroZ = z;
      imuData.timestamp = millis();

      gyro_current++;
    }
    if (myIMU.getSensorEventID() == SENSOR_REPORTID_MAGNETIC_FIELD) {
      float x = myIMU.getMagX();
      float y = myIMU.getMagY();
      float z = myIMU.getMagZ();

      imuData.magX = x;
      imuData.magY = y;
      imuData.magZ = z;
      imuData.timestamp = millis();

      mag_current++;
    }

  }

  // SPI Transaction Handling
  if (slave.hasTransactionsCompletedAndAllResultsHandled()) {
    // Copy latest data to tx_buf
    memcpy(tx_buf, &imuData, sizeof(IMUData));
    
    // Queue transaction
    slave.queue(tx_buf, NULL, BUFFER_SIZE);
    
    // Trigger background transfer
    slave.trigger();
  }
  size_t received_bytes = slave.numBytesReceived();

  if (millis() - last_report_time >= 1000) {
    quat_history[history_idx] = quat_current;
    accel_history[history_idx] = accel_current;
    gyro_history[history_idx] = gyro_current;
    mag_history[history_idx] = mag_current;

    quat_current = 0;
    accel_current = 0;
    gyro_current = 0;
    mag_current = 0;

    history_idx = (history_idx + 1) % HISTORY_SIZE;

    int quat_sum = 0;
    int accel_sum = 0;
    int gyro_sum = 0;
    int mag_sum = 0;

    for (int i = 0; i < HISTORY_SIZE; i++) {
      quat_sum += quat_history[i];
      accel_sum += accel_history[i];
      gyro_sum += gyro_history[i];
      mag_sum += mag_history[i];
    }

    Serial.print("Rolling (10s) Freq - Quat: ");
    Serial.print(quat_sum / 10.0);
    Serial.print(" Hz  accel: ");
    Serial.print(accel_sum / 10.0);
    Serial.print(" Hz  gyro: ");
    Serial.print(gyro_sum / 10.0);
    Serial.print(" Hz  mag: ");
    Serial.print(mag_sum / 10.0);
    Serial.println(" Hz");

    last_report_time = millis();
  }
}