#include "imu.h"

#include <math.h>
#include <Wire.h>
#include "SparkFun_ICM-20948_ArduinoLibrary/src/ICM_20948.h"

#define SPEED_FACTOR 150

// Only the sensor task uses these after the setup
static ICM_20948_I2C myICM;
static bool imu_ready = false;
static struct sensor_data imu_data;

// Initialize the ICM-20948. Only one attempt is made; on failure the car runs
// without IMU data (gyro/angle/acceleration fields stay 0).
void init_imu(){
    myICM.begin(Wire, 0);
    printf("ICM-20948 initialization returned: %s\n", myICM.statusString());
    if (myICM.status != ICM_20948_Stat_Ok)
    {
        printf("IMU not available, continuing without IMU\n");
        return;
    }

    // Here we are doing a SW reset to make sure the device starts in a known state
  myICM.swReset();
  if (myICM.status != ICM_20948_Stat_Ok)
  {
    printf("Software Reset returned: %s\n", myICM.statusString());
  }
  vTaskDelay(250 / portTICK_PERIOD_MS);

  // Now wake the sensor up
  myICM.sleep(false);
  myICM.lowPower(false);

  // The next few configuration functions accept a bit-mask of sensors for which the settings should be applied.

  // Set Gyro and Accelerometer to a particular sample mode
  // options: ICM_20948_Sample_Mode_Continuous
  //          ICM_20948_Sample_Mode_Cycled
  myICM.setSampleMode((ICM_20948_Internal_Acc | ICM_20948_Internal_Gyr), ICM_20948_Sample_Mode_Continuous);
  if (myICM.status != ICM_20948_Stat_Ok)
  {
    printf("setSampleMode returned: %s\n", myICM.statusString());
  }
  
  // Set full scale ranges for both acc and gyr
  ICM_20948_fss_t myFSS; // This uses a "Full Scale Settings" structure that can contain values for all configurable sensors

  myFSS.a = gpm2; // (ICM_20948_ACCEL_CONFIG_FS_SEL_e)
                  // gpm2
                  // gpm4
                  // gpm8
                  // gpm16

  myFSS.g = dps250; // (ICM_20948_GYRO_CONFIG_1_FS_SEL_e)
                    // dps250
                    // dps500
                    // dps1000
                    // dps2000

  myICM.setFullScale((ICM_20948_Internal_Acc | ICM_20948_Internal_Gyr), myFSS);
  if (myICM.status != ICM_20948_Stat_Ok)
  {
    printf("setFullScale returned: %s\n", myICM.statusString());
  }

  // Set up Digital Low-Pass Filter configuration
  ICM_20948_dlpcfg_t myDLPcfg;    // Similar to FSS, this uses a configuration structure for the desired sensors
  myDLPcfg.a = acc_d473bw_n499bw; // (ICM_20948_ACCEL_CONFIG_DLPCFG_e)
                                  // acc_d246bw_n265bw      - means 3db bandwidth is 246 hz and nyquist bandwidth is 265 hz
                                  // acc_d111bw4_n136bw
                                  // acc_d50bw4_n68bw8
                                  // acc_d23bw9_n34bw4
                                  // acc_d11bw5_n17bw
                                  // acc_d5bw7_n8bw3        - means 3 db bandwidth is 5.7 hz and nyquist bandwidth is 8.3 hz
                                  // acc_d473bw_n499bw

  myDLPcfg.g = gyr_d361bw4_n376bw5; // (ICM_20948_GYRO_CONFIG_1_DLPCFG_e)
                                    // gyr_d196bw6_n229bw8
                                    // gyr_d151bw8_n187bw6
                                    // gyr_d119bw5_n154bw3
                                    // gyr_d51bw2_n73bw3
                                    // gyr_d23bw9_n35bw9
                                    // gyr_d11bw6_n17bw8
                                    // gyr_d5bw7_n8bw9
                                    // gyr_d361bw4_n376bw5

  myICM.setDLPFcfg((ICM_20948_Internal_Acc | ICM_20948_Internal_Gyr), myDLPcfg);
  if (myICM.status != ICM_20948_Stat_Ok)
  {
    printf("setDLPcfg returned: %s\n", myICM.statusString());
  }

  // Choose whether or not to use DLPF
  // Here we're also showing another way to access the status values, and that it is OK to supply individual sensor masks to these functions
  ICM_20948_Status_e accDLPEnableStat = myICM.enableDLPF(ICM_20948_Internal_Acc, false);
  ICM_20948_Status_e gyrDLPEnableStat = myICM.enableDLPF(ICM_20948_Internal_Gyr, false);
  printf("Enable DLPF for Accelerometer returned: %s\n", myICM.statusString(accDLPEnableStat));
  printf("Enable DLPF for Gyroscope returned: %s\n", myICM.statusString(gyrDLPEnableStat));

  // Choose whether or not to start the magnetometer
  myICM.startupMagnetometer();
  if (myICM.status != ICM_20948_Stat_Ok)
  {
    printf("startupMagnetometer returned: %s\n", myICM.statusString());
  }

  printf("\n");
  printf("Configuration complete!\n");

  imu_ready = true;
}


void imu_update(double dt, double car_speed){
    if (imu_ready){
        myICM.getAGMT();

        imu_data.gyr_X = myICM.gyrX();
        imu_data.gyr_Y = myICM.gyrY();
        imu_data.gyr_Z = myICM.gyrZ();
        imu_data.ang_X += imu_data.gyr_X * dt;
        imu_data.ang_Y += imu_data.gyr_Y * dt;
        imu_data.ang_Z += imu_data.gyr_Z * dt;

        imu_data.int_speed_X += myICM.accX() * dt;
        imu_data.int_speed_Y += myICM.accY() * dt;
        imu_data.int_pos_X += imu_data.int_speed_X * dt;
        imu_data.int_pos_Y += imu_data.int_speed_Y * dt;
    }

    double distance = car_speed * SPEED_FACTOR * dt;
    imu_data.pos_X += distance * cos(imu_data.ang_Z * M_PI / 180.0);
    imu_data.pos_Y += distance * sin(imu_data.ang_Z * M_PI / 180.0);
}

void imu_fill(struct sensor_data *data){
    data->pos_X = imu_data.pos_X;
    data->pos_Y = imu_data.pos_Y;
    data->int_speed_X = imu_data.int_speed_X;
    data->int_speed_Y = imu_data.int_speed_Y;
    data->int_pos_X = imu_data.int_pos_X;
    data->int_pos_Y = imu_data.int_pos_Y;
    data->gyr_X = imu_data.gyr_X;
    data->gyr_Y = imu_data.gyr_Y;
    data->gyr_Z = imu_data.gyr_Z;
    data->ang_X = imu_data.ang_X;
    data->ang_Y = imu_data.ang_Y;
    data->ang_Z = imu_data.ang_Z;
}
