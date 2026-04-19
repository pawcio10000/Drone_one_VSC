//last modify 19-04-26

#include <EEPROM.h>
#include <Wire.h>                          //Include the Wire.h library so we can communicate with the gyro.
TwoWire HWire(2);                          //Initiate I2C port 2 at 400kHz.
#ifdef ARDUINO_ARCH_STM32
  HardwareTimer *MyTimer = new HardwareTimer(TIM2);
#endif
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//PID gain and limit settings
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
float pid_p_gain_roll = 1.3;               //Gain setting for the pitch and roll P-controller (default = 1.3).
float pid_i_gain_roll = 0.04;              //Gain setting for the pitch and roll I-controller (default = 0.04).
float pid_d_gain_roll = 18.0;              //Gain setting for the pitch and roll D-controller (default = 18.0).
int pid_max_roll = 400;                    //Maximum output of the PID-controller (+/-).

float pid_p_gain_pitch = pid_p_gain_roll;  //Gain setting for the pitch P-controller.
float pid_i_gain_pitch = pid_i_gain_roll;  //Gain setting for the pitch I-controller.
float pid_d_gain_pitch = pid_d_gain_roll;  //Gain setting for the pitch D-controller.
int pid_max_pitch = pid_max_roll;          //Maximum output of the PID-controller (+/-).

float pid_p_gain_yaw = 4.0;                //Gain setting for the pitch P-controller (default = 4.0).
float pid_i_gain_yaw = 0.02;               //Gain setting for the pitch I-controller (default = 0.02).
float pid_d_gain_yaw = 0.0;                //Gain setting for the pitch D-controller (default = 0.0).
int pid_max_yaw = 400;                     //Maximum output of the PID-controller (+/-).

//During flight the battery voltage drops and the motors are spinning at a lower RPM. This has a negative effecct on the
//altitude hold function. With the battery_compensation variable it's possible to compensate for the battery voltage drop.
//Increase this value when the quadcopter drops due to a lower battery voltage during a non altitude hold flight.
float battery_compensation = 40.0;

float pid_p_gain_altitude = 1.4;           //Gain setting for the altitude P-controller (default = 1.4).
float pid_i_gain_altitude = 0.3;           //Gain setting for the altitude I-controller (default = 0.2).
float pid_d_gain_altitude = 0.8;           //Gain setting for the altitude D-controller (default = 0.75).
int pid_max_altitude = 400;                //Maximum output of the PID-controller (+/-).

float gps_p_gain = 2.7;                    //Gain setting for the GPS P-controller (default = 2.7).
float gps_d_gain = 6.5;                    //Gain setting for the GPS D-controller (default = 6.5).

float declination = 5.0;                   //Set the declination between the magnetic and geographic north.

int16_t manual_takeoff_throttle = 0;       //Enter the manual hover point when auto take-off detection is not desired (between 1400 and 1600).
int16_t motor_idle_speed = 1100;           //Enter the minimum throttle pulse of the motors when they idle (between 1000 and 1200). 1170 for DJI

uint8_t gyro_address = 0x68;               //The I2C address of the MPU-6050 is 0x68 in hexadecimal form.
uint8_t MS5611_address = 0x77;             //The I2C address of the MS5611 barometer is 0x77 in hexadecimal form.
uint8_t compass_address = 0x1E;            //The I2C address of the HMC5883L is 0x1E in hexadecimal form.

float low_battery_warning = 10.5;          //Set the battery warning at 10.5V (default = 10.5V).

//#define STM32_board_LED PC13             //Change PC13 if the LED on the STM32 is connected to another output
#define green_LED PB3
#define red_LED PB4
#define yellow_LED PA15


//Tuning parameters/settings is explained in this video: https://youtu.be/ys-YpOaA2ME
#define variable_1_to_adjust pid_p_gain_altitude   //Change dummy_float to any setting that you want to tune.
#define variable_2_to_adjust pid_i_gain_altitude   //Change dummy_float to any setting that you want to tune.
#define variable_3_to_adjust pid_d_gain_altitude   //Change dummy_float to any setting that you want to tune.

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//Declaring global variables
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

bool toggle = true;
uint8_t check_byte, start;
uint8_t error, error_counter, error_led;
uint8_t flight_mode, flight_mode_counter, flight_mode_led;
uint8_t takeoff_detected, manual_altitude_change;
uint8_t telemetry_send_byte, telemetry_bit_counter, telemetry_loop_counter;
uint8_t channel_select_counter;
uint8_t level_calibration_on;

uint32_t telemetry_buffer_byte;

int16_t esc_1, esc_2, esc_3, esc_4;
int16_t manual_throttle;
int16_t throttle, takeoff_throttle, cal_int;
int16_t temperature, count_var;
int16_t acc_x, acc_y, acc_z;
int16_t gyro_pitch, gyro_roll, gyro_yaw;

int32_t channel_1, channel_2, channel_3, channel_4, channel_5, channel_6, channel_7, channel_8;
int32_t channel_1_base, channel_2_base, pid_roll_setpoint_base, pid_pitch_setpoint_base;
int32_t measured_time, measured_time_start, receiver_watchdog;
int32_t acc_total_vector, acc_total_vector_at_start;
int32_t gyro_roll_cal, gyro_pitch_cal, gyro_yaw_cal;
int16_t acc_pitch_cal_value;
int16_t acc_roll_cal_value;

int32_t acc_z_average_short_total, acc_z_average_long_total, acc_z_average_total;
int16_t acc_z_average_short[26], acc_z_average_long[51];

uint8_t acc_z_average_short_rotating_mem_location, acc_z_average_long_rotating_mem_location;

int32_t acc_alt_integrated;

uint32_t loop_timer, error_timer, flight_mode_timer, delay_micros_timer;

float roll_level_adjust, pitch_level_adjust;
float pid_error_temp;
float pid_i_mem_roll, pid_roll_setpoint, gyro_roll_input, pid_output_roll, pid_last_roll_d_error;
float pid_i_mem_pitch, pid_pitch_setpoint, gyro_pitch_input, pid_output_pitch, pid_last_pitch_d_error;
float pid_i_mem_yaw, pid_yaw_setpoint, gyro_yaw_input, pid_output_yaw, pid_last_yaw_d_error;
float angle_roll_acc, angle_pitch_acc, angle_pitch, angle_roll, angle_yaw;
float battery_voltage, dummy_float;

//Compass variables
uint8_t compass_calibration_on, heading_lock;
int16_t compass_x, compass_y, compass_z;
int16_t compass_cal_values[6];
float compass_x_horizontal, compass_y_horizontal, actual_compass_heading;
float compass_scale_y, compass_scale_z;
int16_t compass_offset_x, compass_offset_y, compass_offset_z;
float course_a, course_b, course_c, base_course_mirrored, actual_course_mirrored;
float course_lock_heading, heading_lock_course_deviation;


//Pressure variables.
float pid_error_gain_altitude, pid_throttle_gain_altitude;
uint16_t C[7];
uint8_t barometer_counter, temperature_counter, average_temperature_mem_location;
int64_t OFF, OFF_C2, SENS, SENS_C1, P, Tref;
uint32_t raw_pressure, raw_temperature, temp, raw_temperature_rotating_memory[6], raw_average_temperature_total;
float actual_pressure, actual_pressure_slow, actual_pressure_fast, actual_pressure_diff;
float ground_pressure, altutude_hold_pressure;
int32_t dT, dT_C5;
//Altitude PID variables
float pid_i_mem_altitude, pid_altitude_setpoint, pid_altitude_input, pid_last_altitude_d_error;
uint8_t parachute_rotating_mem_location;
int32_t parachute_buffer[35], parachute_throttle, pid_output_altitude;
float pressure_parachute_previous;
int32_t pressure_rotating_mem[50], pressure_total_avarage;
uint8_t pressure_rotating_mem_location;
float pressure_rotating_mem_actual;

//GPS variables
uint8_t read_serial_byte, incomming_message[100], number_used_sats, fix_type;
uint8_t waypoint_set, latitude_north, longiude_east, counter, flyThere, coordinatesSet = 0;
uint16_t message_counter;
int16_t gps_add_counter;
int32_t l_lat_gps, l_lon_gps, lat_gps_previous, lon_gps_previous;
int32_t lat_gps_actual, lon_gps_actual, l_lat_waypoint, l_lon_waypoint, old_lat_waypoint;
float gps_pitch_adjust_north, gps_pitch_adjust, gps_roll_adjust_north, gps_roll_adjust;
float lat_gps_loop_add, lon_gps_loop_add, lat_gps_add, lon_gps_add;
uint8_t new_line_found, new_gps_data_available, new_gps_data_counter;
uint8_t gps_rotating_mem_location;
int32_t gps_lat_total_avarage, gps_lon_total_avarage;
int32_t gps_lat_rotating_mem[40], gps_lon_rotating_mem[40];
int32_t gps_lat_error, gps_lon_error;
int32_t gps_lat_error_previous, gps_lon_error_previous;
uint32_t gps_watchdog_timer;
float l_lon_gps_float_adjust, l_lat_gps_float_adjust, gps_man_adjust_heading;
float return_to_home_lat_factor, return_to_home_lon_factor, return_to_home_move_factor;
uint8_t home_point_recorded, new_waypoint_available;
int32_t lat_gps_home, lon_gps_home;

//Fly waypoints
#define LAT_TOLERANCE 30            // set target tolerance for waypoints ~3m
#define LON_TOLERANCE 30            // set target tolerance for waypoints ~3m
#define RTH_TOLERANCE 30            // set target tolerance for RTH ~4m
#define RTH_NEAR_TOLERANCE 60       //define nearby ~6m
#define RTH_ALT 30                  //set altitude for RTH ~3m
#define RTH_GROUND_PRESSURE_TOLERANCE 25    //set tolerance for landing
uint8_t fly_to_new_waypoint, fly_to_new_waypoint_step, return_to_home_step;
float fly_to_waypoint_move_factor, fly_to_waypoint_lat_factor, fly_to_waypoint_lon_factor, return_to_home_decrease;
int32_t target_lat, target_lon, current_waypoint_index = 0;;
bool starting_new_waypoint_sequence = true, holding_at_waypoint = false;
unsigned long waypoint_hold_start_time = 0;

//Adjust settings online
uint32_t setting_adjust_timer;
uint16_t setting_click_counter;
uint8_t previous_channel_6, previous_channel_8;
float adjustable_setting_1, adjustable_setting_2, adjustable_setting_3;

#define MAX_WAYPOINTS 8

byte waypoint_buffer[13];
byte waypoint_received_bytes = 0;

int32_t waypoint_click_lat[MAX_WAYPOINTS], wp_lat_gps;
int32_t waypoint_click_lon[MAX_WAYPOINTS], wp_lon_gps;
byte waypoint_id;
byte waypoint_list_counter = 0, waypoint_monitor;


//*************
// LED CONTROL
//*************

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//These functions handle the red and green LEDs.
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
void red_led(int8_t level) {
    digitalWrite(red_LED, level);              //When using the BluePill the output should not be inverted.
}
void green_led(int8_t level) {
    digitalWrite(green_LED, level);            //When using the BluePill the output should not be inverted.
}
void yellow_led(int8_t level) {
    digitalWrite(yellow_LED, level);
}
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//In this part the error LED signal is generated.
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
void error_signal(void) {
    if (error >= 100) red_led(HIGH);                                                 //When the error is 100 the LED is always on.
    else if (error_timer < millis()) {                                               //If the error_timer value is smaller that the millis() function.
        error_timer = millis() + 250;                                                //Set the next error_timer interval at 250ms.
        if (error > 0 && error_counter > error + 3) error_counter = 0;               //If there is an error to report and the error_counter > error +3 reset the error.
        if (error_counter < error && error_led == 0 && error > 0) {                  //If the error flash sequence isn't finisched (error_counter < error) and the LED is off.
            red_led(HIGH);                                                           //Turn the LED on.
            error_led = 1;                                                           //Set the LED flag to indicate that the LED is on.
        }
        else {                                                                       //If the error flash sequence isn't finisched (error_counter < error) and the LED is on.
            red_led(LOW);                                                            //Turn the LED off.
            error_counter++;                                                         //Increment the error_counter variable by 1 to keep trach of the flashes.
            error_led = 0;                                                           //Set the LED flag to indicate that the LED is off.
        }
    }
}

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//In this part the flight mode LED signal is generated.
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
void flight_mode_signal(void) {
    if (flight_mode_timer < millis()) {                                                        //If the error_timer value is smaller that the millis() function.
        flight_mode_timer = millis() + 250;                                                    //Set the next error_timer interval at 250ms.
        if (flight_mode > 0 && flight_mode_counter > flight_mode + 3) flight_mode_counter = 0; //If there is an error to report and the error_counter > error +3 reset the error.
        if (flight_mode_counter < flight_mode && flight_mode_led == 0 && flight_mode > 0) {    //If the error flash sequence isn't finisched (error_counter < error) and the LED is off.
            green_led(HIGH);                                                                   //Turn the LED on.
            flight_mode_led = 1;                                                               //Set the LED flag to indicate that the LED is on.
        }
        else {                                                                                 //If the error flash sequence isn't finisched (error_counter < error) and the LED is on.
            green_led(LOW);                                                                    //Turn the LED off.
            flight_mode_counter++;                                                             //Increment the error_counter variable by 1 to keep trach of the flashes.
            flight_mode_led = 0;                                                               //Set the LED flag to indicate that the LED is off.
        }
    }
}

//*******************************
// INPUT CAPTURE MODE HANDLERS
//*******************************

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//In this file the timers for reading the receiver pulses and for creating the output ESC pulses are set.
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//More information can be found in these two videos:
//STM32 for Arduino - Connecting an RC receiver via input capture mode: https://youtu.be/JFSFbSg0l2M
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
void handler_channel_1(void) {
    #ifdef ARDUINO_ARCH_STM32
      measured_time = TIM2->CCR1 - measured_time_start;
    #else
      measured_time = TIMER2_BASE->CCR1 - measured_time_start;
    #endif
    if (measured_time < 0)
        measured_time += 0xFFFF;
        #ifdef ARDUINO_ARCH_STM32
          measured_time_start = TIM2->CCR1;
        #else
          measured_time_start = TIMER2_BASE->CCR1;
        #endif   
    if (measured_time > 3000) {
        channel_select_counter = 0;
        receiver_watchdog = 0;
        if (error == 8 && start == 2) error = 0;
    }
    else channel_select_counter++;

    if (channel_select_counter == 1)channel_1 = measured_time;
    if (channel_select_counter == 2)channel_2 = measured_time;
    if (channel_select_counter == 3)channel_3 = measured_time;
    if (channel_select_counter == 4)channel_4 = measured_time;
    if (channel_select_counter == 5)channel_5 = measured_time;
    if (channel_select_counter == 6)channel_6 = measured_time;
    if (channel_select_counter == 7)channel_7 = measured_time;
    if (channel_select_counter == 8)channel_8 = measured_time;
}

//************************************
// VERTICAL ACCELERATION CALCULATION
//************************************

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//In this part the vertical acceleration is calculated over a longer period via a rotating memory.
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
void vertical_acceleration_calculations(void) {
    acc_z_average_short_rotating_mem_location++;
    if (acc_z_average_short_rotating_mem_location == 25) acc_z_average_short_rotating_mem_location = 0;

    acc_z_average_short_total -= acc_z_average_short[acc_z_average_short_rotating_mem_location];
    acc_z_average_short[acc_z_average_short_rotating_mem_location] = acc_total_vector;
    acc_z_average_short_total += acc_z_average_short[acc_z_average_short_rotating_mem_location];

    if (acc_z_average_short_rotating_mem_location == 0) {
        acc_z_average_long_rotating_mem_location++;

        if (acc_z_average_long_rotating_mem_location == 50) acc_z_average_long_rotating_mem_location = 0;

        acc_z_average_long_total -= acc_z_average_long[acc_z_average_long_rotating_mem_location];
        acc_z_average_long[acc_z_average_long_rotating_mem_location] = acc_z_average_short_total / 25;
        acc_z_average_long_total += acc_z_average_long[acc_z_average_long_rotating_mem_location];
    }
    acc_z_average_total = acc_z_average_long_total / 50;
    acc_alt_integrated += acc_total_vector - acc_z_average_total;

    if (acc_total_vector - acc_z_average_total < 400 || acc_total_vector - acc_z_average_total > 400) {
        if (acc_z_average_short_total / 25 - acc_z_average_total < 500 && acc_z_average_short_total / 25 - acc_z_average_total > -500)
            if (acc_alt_integrated > 200)acc_alt_integrated -= 200;
            else if (acc_alt_integrated < -200)acc_alt_integrated += 200;
    }
}

//************************************
// START - STOP - TAKEOFF
//************************************

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//In this part the starting, stopping and take-off detection is managed.
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
void start_stop_takeoff(void) {
    if (channel_3 < 1050 && channel_4 < 1050) start = 1;                               //For starting the motors: throttle low and yaw left (step 1).
    if (start == 1 && channel_4 > 1450) {                                              //When yaw stick is back in the center position start the motors (step 2).
        throttle = motor_idle_speed;                                                   //Set the base throttle to the motor_idle_speed variable.
        angle_pitch = angle_pitch_acc;                                                 //Set the gyro pitch angle equal to the accelerometer pitch angle when the quadcopter is started.
        angle_roll = angle_roll_acc;                                                   //Set the gyro roll angle equal to the accelerometer roll angle when the quadcopter is started.
        ground_pressure = actual_pressure;                                             //Register the pressure at ground level for altitude calculations.
        course_lock_heading = angle_yaw;                                               //Set the current compass heading as the course lock heading.
        acc_total_vector_at_start = acc_total_vector;                                  //Register the acceleration when the quadcopter is started.
        if (number_used_sats >= 5) {
            lat_gps_home = l_lat_gps;
            lon_gps_home = l_lon_gps;
            home_point_recorded = 1;
        }
        else home_point_recorded = 0;
        start = 2;                                                                     //Set the start variable to 2 to indicate that the quadcopter is started.
        acc_alt_integrated = 0;                                                        //Reset the integrated acceleration value.
        if (manual_takeoff_throttle > 1400 && manual_takeoff_throttle < 1600) {        //If the manual hover throttle is used and valid (between 1400us and 1600us pulse).
            takeoff_throttle = manual_takeoff_throttle - 1500;                         //Use the manual hover throttle.
            takeoff_detected = 1;                                                      //Set the auto take-off detection to 1, indicated that the quadcopter is flying.
            //Reset the PID controllers for a smooth take-off.
            pid_i_mem_roll = 0;
            pid_last_roll_d_error = 0;
            pid_output_roll = 0;
            pid_i_mem_pitch = 0;
            pid_last_pitch_d_error = 0;
            pid_output_pitch = 0;
            pid_i_mem_yaw = 0;
            pid_last_yaw_d_error = 0;
            pid_output_yaw = 0;
        }
        else if (manual_takeoff_throttle) {                                            //If the manual hover throttle value is invalid.
            error = 5;                                                                 //Error = 5.
            takeoff_throttle = 0;                                                      //No hover throttle compensation.
            start = 0;                                                                 //Set the start variable to 0 to stop the motors.
        }
    }
    //Stopping the motors: throttle low and yaw right.
    if (start == 2 && channel_3 < 1050 && channel_4 > 1950) {
        start = 0;                                                                     //Set the start variable to 0 to disable the motors.
        takeoff_detected = 0;
        pid_output_altitude = 0;                                                       //Reset the auto take-off detection.
    }

    if (takeoff_detected == 0 && start == 2) {                                         //When the quadcopter is started and no take-off is detected.
        if (channel_3 > 1490 && throttle < 1750) throttle++;                           //When the throttle is half way or higher, increase the throttle.
        if (throttle == 1750) error = 6;  //comment for testing                        //If take-off is not detected when the throttle has reached 1750: error = 6.
        if (channel_3 <= 1450) {                                                       //When the throttle is below the center stick position.
            if (throttle > motor_idle_speed) throttle--;                               //Lower the throttle to the motor_idle_speed variable.
            //Reset the PID controllers for a smooth take-off.
            else {                                                                     //When the throttle is back at idle speed reset the PID controllers.
                pid_i_mem_roll = 0;
                pid_last_roll_d_error = 0;
                pid_output_roll = 0;
                pid_i_mem_pitch = 0;
                pid_last_pitch_d_error = 0;
                pid_output_pitch = 0;
                pid_i_mem_yaw = 0;
                pid_last_yaw_d_error = 0;
                pid_output_yaw = 0;
            }
        }
        if (acc_z_average_short_total / 25 - acc_total_vector_at_start > 800) {   // comment for tessting     //A take-off is detected when the quadcopter is accelerating.
            //if (throttle == 1550){  //uncomment for testing
            takeoff_detected = 1;                                                        //Set the take-off detected variable to 1 to indicate a take-off.
            pid_altitude_setpoint = ground_pressure - 20;                                //Set the altitude setpoint at groundlevel + approximately 2 meters.
            if (throttle > 1400 && throttle < 1600)
                takeoff_throttle = throttle - 1500;                                      //If the automated throttle is between 1400 and 1600us during take-off, calculate take-off throttle.
            else {                                                                       //If the automated throttle is not between 1400 and 1600us during take-off.
                takeoff_throttle = 0;                                                    //No take-off throttle is calculated.
                error = 7;                                                               //Show error 7 on the red LED.
            }
        }
    }
}

//************************************
// BAROMETER
//************************************

void read_barometer(void) {
    barometer_counter++;

    //Every time this function is called the barometer_counter variable is incremented. This way a specific action
    //is executed at the correct moment. This is needed because requesting data from the MS5611 takes around 9ms to complete.

    if (barometer_counter == 1) {                                                     //When the barometer_counter variable is 1.
        if (temperature_counter == 0) {                                               //And the temperature counter is 0.
            //Get temperature data from MS-5611
            HWire.beginTransmission(MS5611_address);                                  //Open a connection with the MS5611
            HWire.write(0x00);                                                        //Send a 0 to indicate that we want to poll the requested data.
            HWire.endTransmission();                                                  //End the transmission with the MS5611.
            HWire.requestFrom(MS5611_address, (uint8_t)3);                                     //Poll 3 data bytes from the MS5611.
            // Store the temperature in a 5 location rotating memory to prevent temperature spikes.
            raw_average_temperature_total -= raw_temperature_rotating_memory[average_temperature_mem_location];
            raw_temperature_rotating_memory[average_temperature_mem_location] = HWire.read() << 16 | HWire.read() << 8 | HWire.read();
            raw_average_temperature_total += raw_temperature_rotating_memory[average_temperature_mem_location];
            average_temperature_mem_location++;
            if (average_temperature_mem_location == 5)average_temperature_mem_location = 0;
            raw_temperature = raw_average_temperature_total / 5;                      //Calculate the avarage temperature of the last 5 measurements.
        }
        else {
            //Get pressure data from MS-5611
            HWire.beginTransmission(MS5611_address);                                  //Open a connection with the MS5611.
            HWire.write(0x00);                                                        //Send a 0 to indicate that we want to poll the requested data.
            HWire.endTransmission();                                                  //End the transmission with the MS5611.
            HWire.requestFrom(MS5611_address, (uint8_t)3);                                     //Poll 3 data bytes from the MS5611.
            raw_pressure = HWire.read() << 16 | HWire.read() << 8 | HWire.read();     //Shift the individual bytes in the correct position and add them to the raw_pressure variable.
        }

        temperature_counter++;                                                        //Increase the temperature_counter variable.
        if (temperature_counter == 20) {                                              //When the temperature counter equals 20.
            temperature_counter = 0;                                                  //Reset the temperature_counter variable.
            //Request temperature data
            HWire.beginTransmission(MS5611_address);                                  //Open a connection with the MS5611.
            HWire.write(0x58);                                                        //Send a 0x58 to indicate that we want to request the temperature data.
            HWire.endTransmission();                                                  //End the transmission with the MS5611.
        }
        else {                                                                        //If the temperature_counter variable does not equal 20.
            //Request pressure data
            HWire.beginTransmission(MS5611_address);                                  //Open a connection with the MS5611
            HWire.write(0x48);                                                        //Send a 0x48 to indicate that we want to request the pressure data.
            HWire.endTransmission();                                                  //End the transmission with the MS5611.
        }
    }

    if (barometer_counter == 2) {                                                     //If the barometer_counter variable equals 2.
        //Calculate pressure as explained in the datasheet of the MS-5611.
        dT = raw_temperature - Tref;
        OFF = OFF_C2 + ((int64_t)dT * (int64_t)C[4]) / pow(2, 7);
        SENS = SENS_C1 + ((int64_t)dT * (int64_t)C[3]) / pow(2, 8);
        P = ((raw_pressure * SENS) / pow(2, 21) - OFF) / pow(2, 15);
        //To get a smoother pressure value we will use a 20 location rotating memory.
        pressure_total_avarage -= pressure_rotating_mem[pressure_rotating_mem_location];                          //Subtract the current memory position to make room for the new value.
        pressure_rotating_mem[pressure_rotating_mem_location] = P;                                                //Calculate the new change between the actual pressure and the previous measurement.
        pressure_total_avarage += pressure_rotating_mem[pressure_rotating_mem_location];                          //Add the new value to the long term avarage value.
        pressure_rotating_mem_location++;                                                                         //Increase the rotating memory location.
        if (pressure_rotating_mem_location == 20) pressure_rotating_mem_location = 0;                             //Start at 0 when the memory location 20 is reached.
        actual_pressure_fast = pressure_total_avarage / 20.0;                                                     //Calculate the average pressure of the last 20 pressure readings.
        //To get better results we will use a complementary fillter that can be adjusted by the fast average.
        actual_pressure_slow = actual_pressure_slow * 0.95 + actual_pressure_fast * 0.05;         //was 0.985 + 0.015
        actual_pressure_diff = actual_pressure_slow - actual_pressure_fast;                                       //Calculate the difference between the fast and the slow avarage value.
        if (actual_pressure_diff > 8)actual_pressure_diff = 8;                                                    //If the difference is larger then 8 limit the difference to 8.
        if (actual_pressure_diff < -8)actual_pressure_diff = -8;                                                  //If the difference is smaller then -8 limit the difference to -8.
        //If the difference is larger then 1 or smaller then -1 the slow average is adjuste based on the error between the fast and slow average.
        if (actual_pressure_diff > 1 || actual_pressure_diff < -1)actual_pressure_slow -= actual_pressure_diff / 6.0;
        actual_pressure = actual_pressure_slow;
        actual_pressure_fast = pressure_total_avarage / 20;                                                       //Calculate the average pressure of the last 20 pressure readings.
    }

    if (barometer_counter == 3) {                                                                                 //When the barometer counter is 3

        barometer_counter = 0;                                                                                    //Set the barometer counter to 0 for the next measurements.
        //In the following part a rotating buffer is used to calculate the long term change between the various pressure measurements.
        //This total value can be used to detect the direction (up/down) and speed of the quadcopter and functions as the D-controller of the total PID-controller.
        if (manual_altitude_change == 1) pressure_parachute_previous = actual_pressure * 10;                      //During manual altitude change the up/down detection is disabled.
        parachute_throttle -= parachute_buffer[parachute_rotating_mem_location];                                  //Subtract the current memory position to make room for the new value.
        parachute_buffer[parachute_rotating_mem_location] = actual_pressure * 10 - pressure_parachute_previous;   //Calculate the new change between the actual pressure and the previous measurement.
        parachute_throttle += parachute_buffer[parachute_rotating_mem_location];                                  //Add the new value to the long term avarage value.
        pressure_parachute_previous = actual_pressure * 10;                                                       //Store the current measurement for the next loop.
        parachute_rotating_mem_location++;                                                                        //Increase the rotating memory location.
        if (parachute_rotating_mem_location == 20) parachute_rotating_mem_location = 0;                           //Start at 0 when the memory location 20 is reached.

        if (flight_mode >= 2 && takeoff_detected == 1) {                                                          //If the quadcopter is in altitude mode and flying.
            if (pid_altitude_setpoint == 0) pid_altitude_setpoint = actual_pressure;                              //If not yet set, set the PID altitude setpoint.
            //When the throttle stick position is increased or decreased the altitude hold function is partially disabled. The manual_altitude_change variable
            //will indicate if the altitude of the quadcopter is changed by the pilot.
            manual_altitude_change = 0;                                                    //Preset the manual_altitude_change variable to 0.
            manual_throttle = 0;                                                           //Set the manual_throttle variable to 0.
            if (channel_3 > 1600) {                                                        //If the throtttle is increased above 1600us (60%).
                manual_altitude_change = 1;                                                //Set the manual_altitude_change variable to 1 to indicate that the altitude is adjusted.
                pid_altitude_setpoint = actual_pressure;                                   //Adjust the setpoint to the actual pressure value so the output of the P- and I-controller are 0.
                manual_throttle = (channel_3 - 1600) / 3;                                  //To prevent very fast changes in hight limit the function of the throttle.
            }
            if (channel_3 < 1400) {                                                        //If the throtttle is lowered below 1400us (40%).
                manual_altitude_change = 1;                                                //Set the manual_altitude_change variable to 1 to indicate that the altitude is adjusted.
                pid_altitude_setpoint = actual_pressure;                                   //Adjust the setpoint to the actual pressure value so the output of the P- and I-controller are 0.
                manual_throttle = (channel_3 - 1400) / 5;                                  //To prevent very fast changes in hight limit the function of the throttle.
            }

            //Calculate the PID output of the altitude hold.
            pid_altitude_input = actual_pressure;                                          //Set the setpoint (pid_altitude_input) of the PID-controller.
            pid_error_temp = pid_altitude_input - pid_altitude_setpoint;                   //Calculate the error between the setpoint and the actual pressure value.

            //To get better results the P-gain is increased when the error between the setpoint and the actual pressure value increases.
            //The variable pid_error_gain_altitude will be used to adjust the P-gain of the PID-controller.
            pid_error_gain_altitude = 0;                                                   //Set the pid_error_gain_altitude to 0.
            if (pid_error_temp > 10 || pid_error_temp < -10) {                             //If the error between the setpoint and the actual pressure is larger than 10 or smaller then -10.
                pid_error_gain_altitude = (abs(pid_error_temp) - 10) / 20.0;               //The positive pid_error_gain_altitude variable is calculated based on the error.
                if (pid_error_gain_altitude > 3)pid_error_gain_altitude = 3;               //To prevent extreme P-gains it must be limited to 3.
            }

            //In the following section the I-output is calculated. It's an accumulation of errors over time.
            //The time factor is removed as the program loop runs at 250Hz.
            pid_i_mem_altitude += (pid_i_gain_altitude / 100.0) * pid_error_temp;
            if (pid_i_mem_altitude > pid_max_altitude)pid_i_mem_altitude = pid_max_altitude;
            else if (pid_i_mem_altitude < pid_max_altitude * -1)pid_i_mem_altitude = pid_max_altitude * -1;
            //In the following line the PID-output is calculated.
            //P = (pid_p_gain_altitude + pid_error_gain_altitude) * pid_error_temp.     {(1.4+0.5)*20} 
            //I = pid_i_mem_altitude += (pid_i_gain_altitude / 100.0) * pid_error_temp (see above).   {0.04+(0.2/100)*20=0,04}
            //D = pid_d_gain_altitude * parachute_throttle.                                           {0.75*}
            pid_output_altitude = (pid_p_gain_altitude + pid_error_gain_altitude) * pid_error_temp + pid_i_mem_altitude + pid_d_gain_altitude * parachute_throttle;
            //To prevent extreme PID-output the output must be limited.
            if (pid_output_altitude > pid_max_altitude)pid_output_altitude = pid_max_altitude;      //max 400
            else if (pid_output_altitude < pid_max_altitude * -1)pid_output_altitude = pid_max_altitude * -1;
        }

        //If the altitude hold function is disabled some variables need to be reset to ensure a bumpless start when the altitude hold function is activated again.
        else if (flight_mode < 2 && pid_altitude_setpoint != 0) {                        //If the altitude hold mode is not set and the PID altitude setpoint is still set.
            pid_altitude_setpoint = 0;                                                   //Reset the PID altitude setpoint.
            pid_output_altitude = 0;                                                     //Reset the output of the PID controller.
            pid_i_mem_altitude = 0;                                                      //Reset the I-controller.
            manual_throttle = 0;                                                         //Set the manual_throttle variable to 0 .
            manual_altitude_change = 1;                                                  //Set the manual_altitude_change to 1.
        }
    }
}

//************************************
// READ COMPASS
//************************************

void read_compass() {
    HWire.beginTransmission(compass_address);                     //Start communication with the compass.
    HWire.write(0x03);                                            //We want to start reading at the hexadecimal location 0x03.
    HWire.endTransmission();                                      //End the transmission with the gyro.

    HWire.requestFrom(compass_address, (uint8_t)6);                        //Request 6 bytes from the compass.
    compass_x = HWire.read() << 8 | HWire.read();                 //Add the low and high byte to the compass_x variable.
    compass_z = HWire.read() << 8 | HWire.read();                 //Add the low and high byte to the compass_z variable.;
    compass_y = HWire.read() << 8 | HWire.read();                 //Add the low and high byte to the compass_y variable.;

    //Before the compass can give accurate measurements it needs to be calibrated. At startup the compass_offset and compass_scale
    //variables are calculated. The following part will adjust the raw compas values so they can be used for the calculation of the heading.
    if (compass_calibration_on == 0) {                            //When the compass is not beeing calibrated.
        compass_y -= compass_offset_y;                            //Add the y-offset to the raw value.
        compass_z -= compass_offset_z;                            //Add the z-offset to the raw value.
        compass_x -= compass_offset_x;                            //Add the x-offset to the raw value.
    }

    //The compass values change when the roll and pitch angle of the quadcopter changes. That's the reason that the x and y values need to calculated for a virtual horizontal position.
    //The 0.0174533 value is phi/180 as the functions are in radians in stead of degrees.
    compass_x_horizontal = (float)compass_x * cos(angle_pitch_acc * -0.0174533) + (float)compass_z * sin(angle_pitch_acc * -0.0174533);
    compass_y_horizontal = (float)compass_x * sin(angle_roll_acc * 0.0174533) * sin(angle_pitch_acc * -0.0174533) + (float)compass_y * cos(angle_roll_acc * 0.0174533) - (float)compass_z * sin(angle_roll_acc * 0.0174533) * cos(angle_pitch_acc * -0.0174533);

    //Now that the horizontal values are known the heading can be calculated. With the following lines of code the heading is calculated in degrees.
    //Please note that the atan2 uses radians in stead of degrees. That is why the 180/3.14 is used.
    if (compass_y_horizontal < 0)
        actual_compass_heading = (360 + (atan2(compass_y_horizontal, compass_x_horizontal)) * (180 / 3.14));
    else
        actual_compass_heading = (atan2(compass_y_horizontal, compass_x_horizontal)) * (180 / 3.14);

    actual_compass_heading += declination;                                 //Add the declination to the magnetic compass heading to get the geographic north.
    if (actual_compass_heading < 0) actual_compass_heading += 360;         //If the compass heading becomes smaller then 0, 360 is added to keep it in the 0 till 360 degrees range.
    else if (actual_compass_heading >= 360) actual_compass_heading -= 360; //If the compass heading becomes larger then 360, 360 is subtracted to keep it in the 0 till 360 degrees range.
}

//At startup the registers of the compass need to be set. After that the calibration offset and scale values are calculated.
void setup_compass() {
    HWire.beginTransmission(compass_address);                     //Start communication with the compass.
    HWire.write(0x00);                                            //We want to write to the Configuration Register A (00 hex).
    HWire.write(0x78);                                            //Set the Configuration Regiser A bits as 01111000 to set sample rate (average of 8 at 75Hz).
    HWire.write(0x20);                                            //Set the Configuration Regiser B bits as 00100000 to set the gain at +/-1.3Ga.
    HWire.write(0x00);                                            //Set the Mode Regiser bits as 00000000 to set Continues-Measurement Mode.
    HWire.endTransmission();                                      //End the transmission with the compass.

    //Read the calibration values from the EEPROM.
    for (error = 0; error < 6; error++)compass_cal_values[error] = EEPROM.read(0x10 + error);
    error = 0;
    //Calculate the calibration offset values
    compass_offset_x = ((float)compass_cal_values[1] + compass_cal_values[0]) / 2;
    compass_offset_y = ((float)compass_cal_values[3] + compass_cal_values[2]) / 2;
    compass_offset_z = ((float)compass_cal_values[5] + compass_cal_values[4]) / 2;
}

//The following subrouting calculates the smallest difference between two heading values.
float course_deviation(float course_b, float course_c) {
    course_a = course_b - course_c;
    if (course_a < -180 || course_a > 180) {
        if (course_c > 180)base_course_mirrored = course_c - 180;
        else base_course_mirrored = course_c + 180;
        if (course_b > 180)actual_course_mirrored = course_b - 180;
        else actual_course_mirrored = course_b + 180;
        course_a = actual_course_mirrored - base_course_mirrored;
    }
    return course_a;
}

//************************************
// READ GPS
//************************************

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//In this part the GPS module is setup and read.
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
void gps_setup(void) {

    Serial2.begin(9600);
    delay(250);

    //Disable GPGSV messages by using the ublox protocol.
    uint8_t Disable_GPGSV[11] = { 0xB5, 0x62, 0x06, 0x01, 0x03, 0x00, 0xF0, 0x03, 0x00, 0xFD, 0x15 };
    Serial2.write(Disable_GPGSV, 11);
    delay(250);
    // uint8_t Disable_GPGGA[16] = { 0xB5, 0x62, 0x06, 0x01, 0x08, 0x00, 0xF0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x24 };
    // Serial2.write(Disable_GPGGA, 16);
    // delay(250);
    uint8_t Disable_GPVTG[16] = { 0xB5, 0x62, 0x06, 0x01, 0x08, 0x00, 0xF0, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x05, 0x47 };
    Serial2.write(Disable_GPVTG, 16);
    delay(250);
    uint8_t Disable_GPRMC[16] = { 0xB5, 0x62, 0x06, 0x01, 0x08, 0x00, 0xF0, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x04, 0x40 };
    Serial2.write(Disable_GPRMC, 16);
    delay(250);
    uint8_t Disable_GPGSA[16] = { 0xB5, 0x62, 0x06, 0x01, 0x08, 0x00, 0xF0, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x02, 0x32 };
    Serial2.write(Disable_GPGSA, 16);
    delay(250);
    //Set the refresh rate to 5Hz
    uint8_t Set_to_5Hz[14] = { 0xB5, 0x62, 0x06, 0x08, 0x06, 0x00, 0xC8, 0x00, 0x01, 0x00, 0x01, 0x00, 0xDE, 0x6A };
    Serial2.write(Set_to_5Hz, 14);
    delay(250);
    //Set the baud rate to 57.6kbps
    uint8_t Set_to_57kbps[28] = { 0xB5, 0x62, 0x06, 0x00, 0x14, 0x00, 0x01, 0x00, 0x00, 0x00, 0xD0, 0x08, 0x00, 0x00,
                                  0x00, 0xE1, 0x00, 0x00, 0x07, 0x00, 0x07, 0x00, 0x00, 0x00, 0x00, 0x00, 0xE2, 0xE1
    };
    Serial2.write(Set_to_57kbps, 28);
    delay(200);

    Serial2.begin(57600);
    delay(200);
}

void read_gps(void) {
    while (Serial2.available() && new_line_found == 0) {                                                   //Stay in this loop as long as there is serial information from the GPS available.
        char read_serial_byte = Serial2.read();                                                            //Load a new serial byte in the read_serial_byte variable.
        if (read_serial_byte == '$') {                                                                     //If the new byte equals a $ character.
            for (message_counter = 0; message_counter <= 99; message_counter++) {                          //Clear the old data from the incomming buffer array.
                incomming_message[message_counter] = '-';                                                  //Write a - at every position.
            }
            message_counter = 0;                                                                           //Reset the message_counter variable because we want to start writing at the begin of the array.
        }
        else if (message_counter <= 99)message_counter++;                                                  //If the received byte does not equal a $ character, increase the message_counter variable.
        incomming_message[message_counter] = read_serial_byte;                                             //Write the new received byte to the new position in the incomming_message array.
        if (read_serial_byte == '*') new_line_found = 1;                                                   //Every NMEA line end with a *. If this character is detected the new_line_found variable is set to 1.
    }

    //If the software has detected a new NMEA line it will check if it's a valid line that can be used.
    if (new_line_found == 1) {                                                                               //If a new NMEA line is found.
        new_line_found = 0;                                                                                  //Reset the new_line_found variable for the next line.
        if (incomming_message[4] == 'L' && incomming_message[5] == 'L' && incomming_message[7] == ',') {     //When there is no GPS fix or latitude/longitude information available.
            yellow_led(toggle = !toggle);                                                                    //Change the LED to indicate GPS reception
            //Set some variables to 0 if no valid information is found by the GPS module. This is needed for GPS lost when flying.
            l_lat_gps = 0;
            l_lon_gps = 0;
            lat_gps_previous = 0;
            lon_gps_previous = 0;
            number_used_sats = 0;
        }
        //If the line starts with GA and if there is a GPS fix we can scan the line for the latitude, longitude and number of sa lites.
        if (incomming_message[4] == 'G' && incomming_message[5] == 'A' && (incomming_message[44] == '1' || incomming_message[44] == '2')) {
            lat_gps_actual = ((int)incomming_message[19] - 48) * (long)10000000;                            //Filter the minutes for the GGA line multiplied by 10.
            lat_gps_actual += ((int)incomming_message[20] - 48) * (long)1000000;                            //Filter the minutes for the GGA line multiplied by 10.
            lat_gps_actual += ((int)incomming_message[22] - 48) * (long)100000;                             //Filter the minutes for the GGA line multiplied by 10.
            lat_gps_actual += ((int)incomming_message[23] - 48) * (long)10000;                              //Filter the minutes for the GGA line multiplied by 10.
            lat_gps_actual += ((int)incomming_message[24] - 48) * (long)1000;                               //Filter the minutes for the GGA line multiplied by 10.
            lat_gps_actual += ((int)incomming_message[25] - 48) * (long)100;                                //Filter the minutes for the GGA line multiplied by 10.
            lat_gps_actual += ((int)incomming_message[26] - 48) * (long)10;                                 //Filter the minutes for the GGA line multiplied by 10.
            lat_gps_actual /= (long)6;                                                                      //To convert the minutes to degrees we need to divide the minutes by 6.
            lat_gps_actual += ((int)incomming_message[17] - 48) * (long)100000000;                          //Add the degrees multiplied by 10.
            lat_gps_actual += ((int)incomming_message[18] - 48) * (long)10000000;                           //Add the degrees multiplied by 10.
            lat_gps_actual /= 10;                                                                           //Divide everything by 10.

            lon_gps_actual = ((int)incomming_message[33] - 48) * (long)10000000;                            //Filter the minutes for the GGA line multiplied by 10.
            lon_gps_actual += ((int)incomming_message[34] - 48) * (long)1000000;                            //Filter the minutes for the GGA line multiplied by 10.
            lon_gps_actual += ((int)incomming_message[36] - 48) * (long)100000;                             //Filter the minutes for the GGA line multiplied by 10.
            lon_gps_actual += ((int)incomming_message[37] - 48) * (long)10000;                              //Filter the minutes for the GGA line multiplied by 10.
            lon_gps_actual += ((int)incomming_message[38] - 48) * (long)1000;                               //Filter the minutes for the GGA line multiplied by 10.
            lon_gps_actual += ((int)incomming_message[39] - 48) * (long)100;                                //Filter the minutes for the GGA line multiplied by 10.
            lon_gps_actual += ((int)incomming_message[40] - 48) * (long)10;                                 //Filter the minutes for the GGA line multiplied by 10.
            lon_gps_actual /= (long)6;                                                                      //To convert the minutes to degrees we need to divide the minutes by 6.
            lon_gps_actual += ((int)incomming_message[30] - 48) * (long)1000000000;                         //Add the degrees multiplied by 10.
            lon_gps_actual += ((int)incomming_message[31] - 48) * (long)100000000;                          //Add the degrees multiplied by 10.
            lon_gps_actual += ((int)incomming_message[32] - 48) * (long)10000000;                           //Add the degrees multiplied by 10.
            lon_gps_actual /= 10;                                                                           //Divide everything by 10.

            if (incomming_message[28] == 'N')latitude_north = 1;                                            //When flying north of the equator the latitude_north variable will be set to 1.
            else latitude_north = 0;                                                                        //When flying south of the equator the latitude_north variable will be set to 0.

            if (incomming_message[42] == 'E')longiude_east = 1;                                             //When flying east of the prime meridian the longiude_east variable will be set to 1.
            else longiude_east = 0;                                                                         //When flying west of the prime meridian the longiude_east variable will be set to 0.

            number_used_sats = ((int)incomming_message[46] - 48) * (long)10;                                //Filter the number of satillites from the GGA line.
            number_used_sats += (int)incomming_message[47] - 48;                                            //Filter the number of satillites from the GGA line.

            if (lat_gps_previous == 0 && lon_gps_previous == 0) {                                           //If this is the first time the GPS code is used.
                lat_gps_previous = lat_gps_actual;                                                          //Set the lat_gps_previous variable to the lat_gps_actual variable.
                lon_gps_previous = lon_gps_actual;                                                          //Set the lon_gps_previous variable to the lon_gps_actual variable.
            }

            lat_gps_loop_add = (float)(lat_gps_actual - lat_gps_previous) / 10.0;                           //Divide the difference between the new and previous latitude by ten.
            lon_gps_loop_add = (float)(lon_gps_actual - lon_gps_previous) / 10.0;                           //Divide the difference between the new and previous longitude by ten.

            l_lat_gps = lat_gps_previous;                                                                   //Set the l_lat_gps variable to the previous latitude value.
            l_lon_gps = lon_gps_previous;                                                                   //Set the l_lon_gps variable to the previous longitude value.

            lat_gps_previous = lat_gps_actual;                                                              //Remember the new latitude value in the lat_gps_previous variable for the next loop.
            lon_gps_previous = lon_gps_actual;                                                              //Remember the new longitude value in the lat_gps_previous variable for the next loop.

            //The GPS is set to a 5Hz refresh rate. Between every 2 GPS measurments, 9 GPS values are simulated.
            gps_add_counter = 5;                                                                            //Set the gps_add_counter variable to 5 as a count down loop timer
            new_gps_data_counter = 9;                                                                       //Set the new_gps_data_counter to 9. This is the number of simulated values between 2 GPS measurements.
            lat_gps_add = 0;                                                                                //Reset the lat_gps_add variable.
            lon_gps_add = 0;                                                                                //Reset the lon_gps_add variable.
            new_gps_data_available = 1;                                                                     //Set the new_gps_data_available to indicate that there is new data available.
        }

        //If the line starts with SA and if there is a GPS fix we can scan the line for the fix type (none, 2D or 3D).
        if (incomming_message[4] == 'S' && incomming_message[5] == 'A')fix_type = (int)incomming_message[9] - 48;

    }

    //After 5 program loops 5 x 4ms = 20ms the gps_add_counter is 0.
    if (gps_add_counter == 0 && new_gps_data_counter > 0) {                           //If gps_add_counter is 0 and there are new GPS simulations needed.
        new_gps_data_available = 1;                                                   //Set the new_gps_data_available to indicate that there is new data available.
        new_gps_data_counter--;                                                       //Decrement the new_gps_data_counter so there will only be 9 simulations
        gps_add_counter = 5;                                                          //Set the gps_add_counter variable to 5 as a count down loop timer

        lat_gps_add += lat_gps_loop_add;                                              //Add the simulated part to a buffer float variable because the l_lat_gps can only hold integers.
        if (abs(lat_gps_add) >= 1) {                                                  //If the absolute value of lat_gps_add is larger then 1.
            l_lat_gps += (int)lat_gps_add;                                            //Increment the lat_gps_add value with the lat_gps_add value as an integer. So no decimal part.
            lat_gps_add -= (int)lat_gps_add;                                          //Subtract the lat_gps_add value as an integer so the decimal value remains.
        }

        lon_gps_add += lon_gps_loop_add;                                              //Add the simulated part to a buffer float variable because the l_lat_gps can only hold integers.
        if (abs(lon_gps_add) >= 1) {                                                  //If the absolute value of lat_gps_add is larger then 1.
            l_lon_gps += (int)lon_gps_add;                                            //Increment the lat_gps_add value with the lat_gps_add value as an integer. So no decimal part.
            lon_gps_add -= (int)lon_gps_add;                                          //Subtract the lat_gps_add value as an integer so the decimal value remains.
        }
    }

    if (new_gps_data_available) {                                                     //If there is a new set of GPS data available.
        number_used_sats < 8 ? yellow_led(toggle = !toggle) : yellow_led(HIGH);       //If count of sats is less than 8 make LED to fast blinking otherwise turn LED ON

        gps_watchdog_timer = millis();                                                //Reset the GPS watch dog tmer.
        new_gps_data_available = 0;                                                   //Reset the new_gps_data_available variable.

        if (flight_mode == 3 && waypoint_set == 0) {                                  //If the flight mode is 3 (GPS hold) and no waypoints are set.
            waypoint_set = 1;                                                         //Indicate that the waypoints are set.
            l_lat_waypoint = l_lat_gps;                                               //Remember the current latitude as GPS hold waypoint.
            l_lon_waypoint = l_lon_gps;                                               //Remember the current longitude as GPS hold waypoint.
            //coordinatesSet = 0;                                                       
        }

        if (flight_mode >= 3 && waypoint_set == 1) {                                  //If the GPS hold mode and the waypoints are stored.

            if (flight_mode == 3 && takeoff_detected == 1 && fly_to_new_waypoint == 0) {
                if (!latitude_north) {
                    l_lat_gps_float_adjust += 0.0015 * (((channel_2 - 1500) * cos(gps_man_adjust_heading * 0.017453)) + ((channel_1 - 1500) * cos((gps_man_adjust_heading - 90) * 0.017453)));  //South correction
                }
                else {
                    l_lat_gps_float_adjust -= 0.0015 * (((channel_2 - 1500) * cos(gps_man_adjust_heading * 0.017453)) + ((channel_1 - 1500) * cos((gps_man_adjust_heading - 90) * 0.017453)));  //North correction
                }

                if (!longiude_east) {
                    l_lon_gps_float_adjust -= (0.0015 * (((channel_1 - 1500) * cos(gps_man_adjust_heading * 0.017453)) + ((channel_2 - 1500) * cos((gps_man_adjust_heading + 90) * 0.017453)))) / cos(((float)l_lat_gps / 1000000.0) * 0.017453);  //West correction
                }

                else {
                    l_lon_gps_float_adjust += (0.0015 * (((channel_1 - 1500) * cos(gps_man_adjust_heading * 0.017453)) + ((channel_2 - 1500) * cos((gps_man_adjust_heading + 90) * 0.017453)))) / cos(((float)l_lat_gps / 1000000.0) * 0.017453);  //East correction
                }
            }

            if (l_lat_gps_float_adjust > 1) {
                l_lat_waypoint++;
                l_lat_gps_float_adjust--;
            }
            if (l_lat_gps_float_adjust < -1) {
                l_lat_waypoint--;
                l_lat_gps_float_adjust++;
            }

            if (l_lon_gps_float_adjust > 1) {
                l_lon_waypoint++;
                l_lon_gps_float_adjust--;
            }
            if (l_lon_gps_float_adjust < -1) {
                l_lon_waypoint--;
                l_lon_gps_float_adjust++;
            }

            gps_lon_error = l_lon_waypoint - l_lon_gps;                                                       //Calculate the latitude error between waypoint and actual position.
            gps_lat_error = l_lat_gps - l_lat_waypoint;                                                       //Calculate the longitude error between waypoint and actual position.

            gps_lat_total_avarage -= gps_lat_rotating_mem[gps_rotating_mem_location];                         //Subtract the current memory position to make room for the new value.
            gps_lat_rotating_mem[gps_rotating_mem_location] = gps_lat_error - gps_lat_error_previous;         //Calculate the new change between the actual pressure and the previous measurement.
            gps_lat_total_avarage += gps_lat_rotating_mem[gps_rotating_mem_location];                         //Add the new value to the long term avarage value.

            gps_lon_total_avarage -= gps_lon_rotating_mem[gps_rotating_mem_location];                         //Subtract the current memory position to make room for the new value.
            gps_lon_rotating_mem[gps_rotating_mem_location] = gps_lon_error - gps_lon_error_previous;         //Calculate the new change between the actual pressure and the previous measurement.
            gps_lon_total_avarage += gps_lon_rotating_mem[gps_rotating_mem_location];                         //Add the new value to the long term avarage value.
            gps_rotating_mem_location++;                                                                      //Increase the rotating memory location.
            if (gps_rotating_mem_location == 35) gps_rotating_mem_location = 0;                               //Start at 0 when the memory location 35 is reached.

            gps_lat_error_previous = gps_lat_error;                                                           //Remember the error for the next loop.
            gps_lon_error_previous = gps_lon_error;                                                           //Remember the error for the next loop.

            //Calculate the GPS pitch and roll correction as if the nose of the multicopter is facing north.
            //The Proportional part = (float)gps_lat_error * gps_p_gain.
            //The Derivative part = (float)gps_lat_total_avarage * gps_d_gain.
            gps_pitch_adjust_north = (float)gps_lat_error * gps_p_gain + (float)gps_lat_total_avarage * gps_d_gain;
            gps_roll_adjust_north = (float)gps_lon_error * gps_p_gain + (float)gps_lon_total_avarage * gps_d_gain;

            if (!latitude_north)gps_pitch_adjust_north *= -1;                                                 //Invert the pitch adjustmet because the quadcopter is flying south of the equator.
            if (!longiude_east)gps_roll_adjust_north *= -1;                                                   //Invert the roll adjustmet because the quadcopter is flying west of the prime meridian.

            //Because the correction is calculated as if the nose was facing north, we need to convert it for the current heading.
            gps_roll_adjust = ((float)gps_roll_adjust_north * cos(angle_yaw * 0.017453)) + ((float)gps_pitch_adjust_north * cos((angle_yaw - 90) * 0.017453));
            gps_pitch_adjust = ((float)gps_pitch_adjust_north * cos(angle_yaw * 0.017453)) + ((float)gps_roll_adjust_north * cos((angle_yaw + 90) * 0.017453));

            //Limit the maximum correction to 300. This way we still have full controll with the pitch and roll stick on the transmitter.
            if (gps_roll_adjust > 300) gps_roll_adjust = 300;
            if (gps_roll_adjust < -300) gps_roll_adjust = -300;
            if (gps_pitch_adjust > 300) gps_pitch_adjust = 300;
            if (gps_pitch_adjust < -300) gps_pitch_adjust = -300;
        }
    }

    if (gps_watchdog_timer + 1000 < millis()) {                                                             //If the watchdog timer is exceeded the GPS signal is missing.
        if (flight_mode == 3 && start > 0) {                                                                //If flight mode is set to 3 (GPS hold).
            flight_mode = 2;                                                                                //Set the flight mode to 2.
            error = 4;                                                                                      //Output an error.
        }
    }

    if (flight_mode < 3 && waypoint_set > 0) {                                                              //If the GPS hold mode is disabled and the waypoints are set.
        gps_roll_adjust = 0;                                                                                //Reset the gps_roll_adjust variable to disable the correction.
        gps_pitch_adjust = 0;                                                                               //Reset the gps_pitch_adjust variable to disable the correction.
        if (waypoint_set == 1) {                                                                            //If the waypoints are stored
            gps_rotating_mem_location = 0;                                                                  //Set the gps_rotating_mem_location to zero so we can empty the
            waypoint_set = 2;                                                                               //Set the waypoint_set variable to 2 as an indication that the buffer is not cleared.
        }
        gps_lon_rotating_mem[gps_rotating_mem_location] = 0;                                                //Reset the current gps_lon_rotating_mem location.
        gps_lat_rotating_mem[gps_rotating_mem_location] = 0;                                                //Reset the current gps_lon_rotating_mem location.
        gps_rotating_mem_location++;                                                                        //Increment the gps_rotating_mem_location variable for the next loop.
        if (gps_rotating_mem_location == 36) {                                                              //If the gps_rotating_mem_location equals 36, all the buffer locations are cleared.
            waypoint_set = 0;                                                                               //Reset the waypoint_set variable to 0.
            //Reset the variables that are used for the D-controller.
            gps_lat_error_previous = 0;
            gps_lon_error_previous = 0;
            gps_lat_total_avarage = 0;
            gps_lon_total_avarage = 0;
            gps_rotating_mem_location = 0;
            l_lat_waypoint = 0;
            l_lon_waypoint = 0;
        }
    }
}

//************************************
// CALCULATE PID
//************************************

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//Subroutine for calculating pid outputs
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//The PID controllers are explained in part 5 of the YMFC-3D video session:
//https://youtu.be/JBvnB0279-Q
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
void calculate_pid(void) {

    //The PID set point in degrees per second is determined by the roll receiver input.
    //In the case of deviding by 3 the max roll rate is aprox 164 degrees per second ( (500-8)/3 = 164d/s ).
    pid_roll_setpoint = 0;
    //We need a little dead band of 16us for better results.
    if (pid_roll_setpoint_base > 1508)pid_roll_setpoint = pid_roll_setpoint_base - 1508;
    else if (pid_roll_setpoint_base < 1492)pid_roll_setpoint = pid_roll_setpoint_base - 1492;

    pid_roll_setpoint -= roll_level_adjust;                                          //Subtract the angle correction from the standardized receiver roll input value.
    pid_roll_setpoint /= 3.0;                                                        //Divide the setpoint for the PID roll controller by 3 to get angles in degrees.


    //The PID set point in degrees per second is determined by the pitch receiver input.
    //In the case of deviding by 3 the max pitch rate is aprox 164 degrees per second ( (500-8)/3 = 164d/s ).
    pid_pitch_setpoint = 0;
    //We need a little dead band of 16us for better results.
    if (pid_pitch_setpoint_base > 1508)pid_pitch_setpoint = pid_pitch_setpoint_base - 1508;
    else if (pid_pitch_setpoint_base < 1492)pid_pitch_setpoint = pid_pitch_setpoint_base - 1492;

    pid_pitch_setpoint -= pitch_level_adjust;                                        //Subtract the angle correction from the standardized receiver pitch input value.
    pid_pitch_setpoint /= 3.0;                                                       //Divide the setpoint for the PID pitch controller by 3 to get angles in degrees.

    //The PID set point in degrees per second is determined by the yaw receiver input.
    //In the case of deviding by 3 the max yaw rate is aprox 164 degrees per second ( (500-8)/3 = 164d/s ).
    pid_yaw_setpoint = 0;
    //We need a little dead band of 16us for better results.
    if (channel_3 > 1050) { //Do not yaw when turning off the motors.
        if (channel_4 > 1508)pid_yaw_setpoint = (channel_4 - 1508) / 3.0;
        else if (channel_4 < 1492)pid_yaw_setpoint = (channel_4 - 1492) / 3.0;
    }

    //Roll calculations
    pid_error_temp = gyro_roll_input - pid_roll_setpoint;
    pid_i_mem_roll += pid_i_gain_roll * pid_error_temp;
    if (pid_i_mem_roll > pid_max_roll)pid_i_mem_roll = pid_max_roll;
    else if (pid_i_mem_roll < pid_max_roll * -1)pid_i_mem_roll = pid_max_roll * -1;

    pid_output_roll = pid_p_gain_roll * pid_error_temp + pid_i_mem_roll + pid_d_gain_roll * (pid_error_temp - pid_last_roll_d_error);
    if (pid_output_roll > pid_max_roll)pid_output_roll = pid_max_roll;
    else if (pid_output_roll < pid_max_roll * -1)pid_output_roll = pid_max_roll * -1;

    pid_last_roll_d_error = pid_error_temp;

    //Pitch calculations
    pid_error_temp = gyro_pitch_input - pid_pitch_setpoint;
    pid_i_mem_pitch += pid_i_gain_pitch * pid_error_temp;
    if (pid_i_mem_pitch > pid_max_pitch)pid_i_mem_pitch = pid_max_pitch;
    else if (pid_i_mem_pitch < pid_max_pitch * -1)pid_i_mem_pitch = pid_max_pitch * -1;

    pid_output_pitch = pid_p_gain_pitch * pid_error_temp + pid_i_mem_pitch + pid_d_gain_pitch * (pid_error_temp - pid_last_pitch_d_error);
    if (pid_output_pitch > pid_max_pitch)pid_output_pitch = pid_max_pitch;
    else if (pid_output_pitch < pid_max_pitch * -1)pid_output_pitch = pid_max_pitch * -1;

    pid_last_pitch_d_error = pid_error_temp;

    //Yaw calculations
    pid_error_temp = gyro_yaw_input - pid_yaw_setpoint;
    pid_i_mem_yaw += pid_i_gain_yaw * pid_error_temp;
    if (pid_i_mem_yaw > pid_max_yaw)pid_i_mem_yaw = pid_max_yaw;
    else if (pid_i_mem_yaw < pid_max_yaw * -1)pid_i_mem_yaw = pid_max_yaw * -1;

    pid_output_yaw = pid_p_gain_yaw * pid_error_temp + pid_i_mem_yaw + pid_d_gain_yaw * (pid_error_temp - pid_last_yaw_d_error);
    if (pid_output_yaw > pid_max_yaw)pid_output_yaw = pid_max_yaw;
    else if (pid_output_yaw < pid_max_yaw * -1)pid_output_yaw = pid_max_yaw * -1;

    pid_last_yaw_d_error = pid_error_temp;
}

//************************************
// CALIBRATION
//************************************

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//In this part the level and compass calibration procedres are handled.
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
void calibrate_compass(void) {
    compass_calibration_on = 1;                                                //Set the compass_calibration_on variable to disable the adjustment of the raw compass values.
    red_led(HIGH);                                                             //The red led will indicate that the compass calibration is active.
    green_led(LOW);                                                            //Turn off the green led as we don't need it.
    while (channel_2 < 1900) {                                                 //Stay in this loop until the pilot lowers the pitch stick of the transmitter.
        //send_telemetry_data();                                                 //Send telemetry data to the ground station.
        delayMicroseconds(3700);                                               //Simulate a 250Hz program loop.
        read_compass();                                                        //Read the raw compass values.
        //In the following lines the maximum and minimum compass values are detected and stored.
        if (compass_x < compass_cal_values[0])compass_cal_values[0] = compass_x;
        if (compass_x > compass_cal_values[1])compass_cal_values[1] = compass_x;
        if (compass_y < compass_cal_values[2])compass_cal_values[2] = compass_y;
        if (compass_y > compass_cal_values[3])compass_cal_values[3] = compass_y;
        if (compass_z < compass_cal_values[4])compass_cal_values[4] = compass_z;
        if (compass_z > compass_cal_values[5])compass_cal_values[5] = compass_z;
    }
    compass_calibration_on = 0;                                                //Reset the compass_calibration_on variable.

    //The maximum and minimum values are needed for the next startup and are stored
    for (error = 0; error < 6; error++) EEPROM.write(0x10 + error, compass_cal_values[error]);

    setup_compass();                                                           //Initiallize the compass and set the correct registers.
    read_compass();                                                            //Read and calculate the compass data.
    angle_yaw = actual_compass_heading;                                        //Set the initial compass heading.

    red_led(LOW);
    for (error = 0; error < 15; error++) {
        green_led(HIGH);
        delay(50);
        green_led(LOW);
        delay(50);
    }

    error = 0;

    loop_timer = micros();                                                     //Set the timer for the next loop.
}

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//This part reads the raw gyro and accelerometer data from the MPU-6050
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
void gyro_signalen(void) {
    HWire.beginTransmission(gyro_address);                         //Start communication with the gyro.
    HWire.write(0x3B);                                             //Start reading @ register 43h and auto increment with every read.
    HWire.endTransmission();                                       //End the transmission.
    HWire.requestFrom(gyro_address, (uint8_t)14);                           //Request 14 bytes from the MPU 6050.
    acc_y = HWire.read() << 8 | HWire.read();                      //Add the low and high byte to the acc_x variable.
    acc_x = HWire.read() << 8 | HWire.read();                      //Add the low and high byte to the acc_y variable.
    acc_z = HWire.read() << 8 | HWire.read();                      //Add the low and high byte to the acc_z variable.
    temperature = HWire.read() << 8 | HWire.read();                //Add the low and high byte to the temperature variable.
    gyro_roll = HWire.read() << 8 | HWire.read();                  //Read high and low part of the angular data.
    gyro_pitch = HWire.read() << 8 | HWire.read();                 //Read high and low part of the angular data.
    gyro_yaw = HWire.read() << 8 | HWire.read();                   //Read high and low part of the angular data.
    gyro_pitch *= -1;                                              //Invert the direction of the axis.
    gyro_yaw *= -1;                                                //Invert the direction of the axis.

    if (level_calibration_on == 0) {
        acc_y -= acc_pitch_cal_value;                              //Subtact the manual accelerometer pitch calibration value.
        acc_x -= acc_roll_cal_value;                               //Subtact the manual accelerometer roll calibration value.
    }
    if (cal_int >= 2000) {
        gyro_roll -= gyro_roll_cal;                                //Subtact the manual gyro roll calibration value.
        gyro_pitch -= gyro_pitch_cal;                              //Subtact the manual gyro pitch calibration value.
        gyro_yaw -= gyro_yaw_cal;                                  //Subtact the manual gyro yaw calibration value.
    }
}

void calibrate_level(void) {
    level_calibration_on = 1;

    // while (channel_2 < 1100) {
    //   send_telemetry_data();                                                 //Send telemetry data to the ground station.
    //   delay(10);
    // }
    red_led(HIGH);
    green_led(LOW);

    acc_pitch_cal_value = 0;
    acc_roll_cal_value = 0;

    for (error = 0; error < 64; error++) {
        //send_telemetry_data();                                                //Send telemetry data to the ground station.
        gyro_signalen();
        acc_pitch_cal_value += acc_y;
        acc_roll_cal_value += acc_x;
        if (acc_y > 500 || acc_y < -500)error = 80;
        if (acc_x > 500 || acc_x < -500)error = 80;
        delayMicroseconds(3700);
    }

    acc_pitch_cal_value /= 64;
    acc_roll_cal_value /= 64;

    red_led(LOW);
    if (error < 80) {
        EEPROM.write(0x16, acc_pitch_cal_value);
        EEPROM.write(0x17, acc_roll_cal_value);
        EEPROM.write(0x10 + error, compass_cal_values[error]);
        for (error = 0; error < 15; error++) {
            green_led(HIGH);
            delay(50);
            green_led(LOW);
            delay(50);
        }
        error = 0;
    }
    else error = 3;
    level_calibration_on = 0;
    gyro_signalen();
    //Accelerometer angle calculations
    acc_total_vector = sqrt((acc_x * acc_x) + (acc_y * acc_y) + (acc_z * acc_z));    //Calculate the total accelerometer vector.

    if (abs(acc_y) < acc_total_vector) {                                             //Prevent the asin function to produce a NaN.
        angle_pitch_acc = asin((float)acc_y / acc_total_vector) * 57.296;            //Calculate the pitch angle.
    }
    if (abs(acc_x) < acc_total_vector) {                                             //Prevent the asin function to produce a NaN.
        angle_roll_acc = asin((float)acc_x / acc_total_vector) * 57.296;             //Calculate the roll angle.
    }
    angle_pitch = angle_pitch_acc;                                                   //Set the gyro pitch angle equal to the accelerometer pitch angle when the quadcopter is started.
    angle_roll = angle_roll_acc;
    loop_timer = micros();                                                           //Set the timer for the next loop.
}

//************************************
// GYRO
//************************************

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//In this part the various registers of the MPU-6050 are set.
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
void gyro_setup(void) {
    HWire.beginTransmission(gyro_address);                        //Start communication with the MPU-6050.
    HWire.write(0x6B);                                            //We want to write to the PWR_MGMT_1 register (6B hex).
    HWire.write(0x00);                                            //Set the register bits as 00000000 to activate the gyro.
    HWire.endTransmission();                                      //End the transmission with the gyro.

    HWire.beginTransmission(gyro_address);                        //Start communication with the MPU-6050.
    HWire.write(0x1B);                                            //We want to write to the GYRO_CONFIG register (1B hex).
    HWire.write(0x08);                                            //Set the register bits as 00001000 (500dps full scale).
    HWire.endTransmission();                                      //End the transmission with the gyro.

    HWire.beginTransmission(gyro_address);                        //Start communication with the MPU-6050.
    HWire.write(0x1C);                                            //We want to write to the ACCEL_CONFIG register (1A hex).
    HWire.write(0x10);                                            //Set the register bits as 00010000 (+/- 8g full scale range).
    HWire.endTransmission();                                      //End the transmission with the gyro.

    HWire.beginTransmission(gyro_address);                        //Start communication with the MPU-6050.
    HWire.write(0x1A);                                            //We want to write to the CONFIG register (1A hex).
    HWire.write(0x03);                                            //Set the register bits as 00000011 (Set Digital Low Pass Filter to ~43Hz).
    HWire.endTransmission();                                      //End the transmission with the gyro.

    HWire.beginTransmission(gyro_address);                        //Disable master communication mode
    HWire.write(0x6A);                                            //needed to get access compass
    HWire.write(0x00);
    HWire.endTransmission();

    HWire.beginTransmission(gyro_address);                        //Enable bypass mode
    HWire.write(0x37);
    HWire.write(0x02);
    HWire.endTransmission();
    delay(250);

    acc_pitch_cal_value = EEPROM.read(0x16);
    acc_roll_cal_value = EEPROM.read(0x17);
}

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//This subroutine handles the calibration of the gyro. It stores the avarage gyro offset of 2000 readings.
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
void calibrate_gyro(void) {
    cal_int = 0;                                                                        //Set the cal_int variable to zero.
    if (cal_int != 2000) {
        //Let's take multiple gyro data samples so we can determine the average gyro offset (calibration).
        for (cal_int = 0; cal_int < 2000; cal_int++) {                                  //Take 2000 readings for calibration.
            if (cal_int % 25 == 0) digitalWrite(PB4, !digitalRead(PB4));                //Change the led status every 125 readings to indicate calibration.
            gyro_signalen();                                                            //Read the gyro output.
            gyro_roll_cal += gyro_roll;                                                 //Ad roll value to gyro_roll_cal.
            gyro_pitch_cal += gyro_pitch;                                               //Ad pitch value to gyro_pitch_cal.
            gyro_yaw_cal += gyro_yaw;                                                   //Ad yaw value to gyro_yaw_cal.
            delay(4);                                                                   //Small delay to simulate a 250Hz loop during calibration.
        }
        red_led(HIGH);                                                                  //Set output PB3 low.
        //Now that we have 2000 measures, we need to devide by 2000 to get the average gyro offset.
        gyro_roll_cal /= 2000;                                                          //Divide the roll total by 2000.
        gyro_pitch_cal /= 2000;                                                         //Divide the pitch total by 2000.
        gyro_yaw_cal /= 2000;                                                           //Divide the yaw total by 2000.
    }
}

//************************************
// SEND TELEMETRY
//************************************

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//This part sends the telemetry data to the ground station.
//The output for the serial monitor is PB0. Protocol is 1 start bit, 8 data bits, no parity, 1 stop bit.
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
void send_telemetry_data(void) {
    telemetry_loop_counter++;                                                                 //Increment the telemetry_loop_counter variable.
    if (telemetry_loop_counter == 1) telemetry_send_byte = 'X';                               //Send a X as start signature.
    if (telemetry_loop_counter == 2) telemetry_send_byte = 'Y';                               //Send a Y as start signature.
    if (telemetry_loop_counter == 3) {
        check_byte = 0;
        telemetry_send_byte = error;                                                          //Send the error as a byte.
    }
    if (telemetry_loop_counter == 4)
        telemetry_send_byte = flight_mode + return_to_home_step + waypoint_monitor + holding_at_waypoint;         //Send the flight mode as a byte.
    if (telemetry_loop_counter == 5) telemetry_send_byte = battery_voltage * 10;               //Send the battery voltage as a byte.
    if (telemetry_loop_counter == 6) {
        telemetry_buffer_byte = temperature;                                                  //Store the temperature as it can change during the next loop.
        telemetry_send_byte = telemetry_buffer_byte;                                          //Send the first 8 bytes of the temperature variable.
    }
    if (telemetry_loop_counter == 7) telemetry_send_byte = telemetry_buffer_byte >> 8;         //Send the last 8 bytes of the temperature variable.
    if (telemetry_loop_counter == 8) telemetry_send_byte = angle_roll + 100;                   //Send the roll angle as a byte. Adding 100 prevents negative numbers.
    if (telemetry_loop_counter == 9) telemetry_send_byte = angle_pitch + 100;                  //Send the pitch angle as a byte. Adding 100 prevents negative numbers.
    if (telemetry_loop_counter == 10) telemetry_send_byte = start;                             //Send the error as a byte.
    if (telemetry_loop_counter == 11) {
        if (start == 2) {                                                                       //Only send the altitude when the quadcopter is flying.
            telemetry_buffer_byte = 1000 + ((float)(ground_pressure - actual_pressure) * 0.117);  //Calculate the altitude and add 1000 to prevent negative numbers.
        }
        else {
            telemetry_buffer_byte = 1000;                                                     //Send and altitude of 0 meters if the quadcopter isn't flying.
        }
        telemetry_send_byte = telemetry_buffer_byte;                                          //Send the first 8 bytes of the altitude variable.
    }
    if (telemetry_loop_counter == 12) telemetry_send_byte = telemetry_buffer_byte >> 8;        //Send the last 8 bytes of the altitude variable.

    if (telemetry_loop_counter == 13) {
        telemetry_buffer_byte = 1500 + takeoff_throttle;                                      //Store the take-off throttle as it can change during the next loop.
        telemetry_send_byte = telemetry_buffer_byte;                                          //Send the first 8 bytes of the take-off throttle variable.
    }
    if (telemetry_loop_counter == 14) telemetry_send_byte = telemetry_buffer_byte >> 8;        //Send the last 8 bytes of the take-off throttle variable.
    if (telemetry_loop_counter == 15) {
        telemetry_buffer_byte = angle_yaw;                                                     //Store the compass heading as it can change during the next loop.
        telemetry_send_byte = telemetry_buffer_byte;                                           //Send the first 8 bytes of the compass heading variable.
    }
    if (telemetry_loop_counter == 16) telemetry_send_byte = telemetry_buffer_byte >> 8;        //Send the last 8 bytes of the compass heading variable.
    if (telemetry_loop_counter == 17) telemetry_send_byte = heading_lock;                      //Send the heading_lock variable as a byte.
    if (telemetry_loop_counter == 18) telemetry_send_byte = number_used_sats;                  //Send the number_used_sats variable as a byte.
    if (telemetry_loop_counter == 19) telemetry_send_byte = fix_type;                          //Send the fix_type variable as a byte.
    if (telemetry_loop_counter == 20) {
        telemetry_buffer_byte = l_lat_gps;                                 // comment for test //Store the latitude position as it can change during the next loop.
        //if (l_lat_waypoint != 0)telemetry_buffer_byte = l_lat_waypoint;  // uncomment for testing only
        //else telemetry_buffer_byte = l_lat_gps;                          // for testing only
        telemetry_send_byte = telemetry_buffer_byte;                                           //Send the first 8 bytes of the latitude position variable.
    }
    if (telemetry_loop_counter == 21) telemetry_send_byte = telemetry_buffer_byte >> 8;        //Send the next 8 bytes of the latitude position variable.
    if (telemetry_loop_counter == 22) telemetry_send_byte = telemetry_buffer_byte >> 16;       //Send the next 8 bytes of the latitude position variable.
    if (telemetry_loop_counter == 23) telemetry_send_byte = telemetry_buffer_byte >> 24;       //Send the next 8 bytes of the latitude position variable.
    if (telemetry_loop_counter == 24) {
        telemetry_buffer_byte = l_lon_gps;                                 // comment for test //Store the longitude position as it can change during the next loop.
        //if (l_lon_waypoint != 0)telemetry_buffer_byte = l_lon_waypoint;  // for testing only
        //else telemetry_buffer_byte = l_lon_gps;                          // for testing only
        telemetry_send_byte = telemetry_buffer_byte;                                           //Send the first 8 bytes of the longitude position variable.
    }
    if (telemetry_loop_counter == 25) telemetry_send_byte = telemetry_buffer_byte >> 8;        //Send the next 8 bytes of the longitude position variable.
    if (telemetry_loop_counter == 26) telemetry_send_byte = telemetry_buffer_byte >> 16;       //Send the next 8 bytes of the longitude position variable.
    if (telemetry_loop_counter == 27) telemetry_send_byte = telemetry_buffer_byte >> 24;       //Send the next 8 bytes of the longitude position variable.

    if (telemetry_loop_counter == 28) {
        telemetry_buffer_byte = adjustable_setting_1 * 100;                                    //Store the adjustable setting 1 as it can change during the next loop.
        telemetry_send_byte = telemetry_buffer_byte;                                           //Send the first 8 bytes of the adjustable setting 1.
    }
    if (telemetry_loop_counter == 29) telemetry_send_byte = telemetry_buffer_byte >> 8;        //Send the next 8 bytes of the adjustable setting 1.
    if (telemetry_loop_counter == 30) {
        telemetry_buffer_byte = adjustable_setting_2 * 100;                                    //Store the adjustable setting 1 as it can change during the next loop.
        telemetry_send_byte = telemetry_buffer_byte;                                           //Send the first 8 bytes of the adjustable setting 2.
    }
    if (telemetry_loop_counter == 31) telemetry_send_byte = telemetry_buffer_byte >> 8;        //Send the next 8 bytes of the adjustable setting 2.
    if (telemetry_loop_counter == 32) {
        telemetry_buffer_byte = adjustable_setting_3 * 100;                                    //Store the adjustable setting 1 as it can change during the next loop.
        telemetry_send_byte = telemetry_buffer_byte;                                           //Send the first 8 bytes of the adjustable setting 3.
    }
    if (telemetry_loop_counter == 33) telemetry_send_byte = telemetry_buffer_byte >> 8;        //Send the next 8 bytes of the adjustable setting 3.
    if (telemetry_loop_counter == 34) telemetry_send_byte = check_byte;                        //Send the check-byte.

    //Send the telemetry_send_byte via the serial protocol.  
    if (telemetry_loop_counter <= 34) {
        check_byte ^= telemetry_send_byte;
        Serial1.write(telemetry_send_byte);
    }

    if (telemetry_loop_counter == 125)telemetry_loop_counter = 0;                             //After 125 loops the telemetry_loop_counter variable is reset. 
    //This way the telemetry data is send every half second.
}

//************************************
// CANGE SETTINGS
//************************************

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//In this part the settings that can be set via the transmitter are handled.
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//Changing the settings is explained in this video:
//https://youtu.be/ys-YpOaA2ME
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
void change_settings(void) {
    red_led(HIGH);
    green_led(LOW);
    adjustable_setting_1 = variable_1_to_adjust;
    adjustable_setting_2 = variable_2_to_adjust;
    adjustable_setting_3 = variable_3_to_adjust;

    for (error = 0; error < 150; error++) {
        delay(20);
        send_telemetry_data();
    }
    error = 0;

    while (channel_8 >= 1500) {
        delayMicroseconds(3700);
        send_telemetry_data();
        if (channel_1 > 1550)adjustable_setting_1 += (float)(channel_1 - 1550) * 0.000001;
        if (channel_1 < 1450)adjustable_setting_1 -= (float)(1450 - channel_1) * 0.000001;
        if (adjustable_setting_1 < 0)adjustable_setting_1 = 0;
        variable_1_to_adjust = adjustable_setting_1;

        if (channel_2 > 1550)adjustable_setting_2 += (float)(channel_2 - 1550) * 0.000001;
        if (channel_2 < 1450)adjustable_setting_2 -= (float)(1450 - channel_2) * 0.000001;
        if (adjustable_setting_2 < 0)adjustable_setting_2 = 0;
        variable_2_to_adjust = adjustable_setting_2;

        if (channel_4 > 1550)adjustable_setting_3 += (float)(channel_4 - 1550) * 0.000001;
        if (channel_4 < 1450)adjustable_setting_3 -= (float)(1450 - channel_4) * 0.000001;
        if (adjustable_setting_3 < 0)adjustable_setting_3 = 0;
        variable_3_to_adjust = adjustable_setting_3;
    }
    loop_timer = micros();                                         //Set the timer for the next loop.
    red_led(LOW);
}

//************************************
// TIMER SETUP
//************************************
#ifdef ARDUINO_ARCH_STM32
void pinLowLevelConfig(uint32_t pin) {
    GPIO_TypeDef *port = get_GPIO_Port(STM_PORT(digitalPinToPinName(pin)));
    uint32_t ll_pin = STM_LL_GPIO_PIN(digitalPinToPinName(pin));
    LL_GPIO_SetPinMode(port, ll_pin, LL_GPIO_MODE_ALTERNATE);
}
#endif
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//In this file the timers for reading the receiver pulses and for creating the output ESC pulses are set.
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//More information can be found in these two videos:
//STM32 for Arduino - Connecting an RC receiver via input capture mode: https://youtu.be/JFSFbSg0l2M
//STM32 for Arduino - Electronic Speed Controller (ESC) - STM32F103C8T6: https://youtu.be/Nju9rvZOjVQ
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
void timer_setup(void) {
  #ifdef ARDUINO_ARCH_STM32
    MyTimer->setMode(1, TIMER_INPUT_CAPTURE_RISING, PA0); // Wybierz kanał i pin (często PA0 dla TIM2 CH1)
    MyTimer->attachInterrupt(1, handler_channel_1);     // 1 oznacza kanał 1
    TIM2->CR1 = TIM_CR1_CEN;
    TIM2->CR2 = 0;
    TIM2->SMCR = 0;
    TIM2->DIER = TIM_DIER_CC1IE;
    TIM2->EGR = 0;
    TIM2->CCMR1 = TIM_CCMR1_CC1S_0; // Odpowiednik TIMER_CCMR1_CC1S_INPUT_TI1
    TIM2->CCMR2 = 0;
    TIM2->CCER = TIM_CCER_CC1E;
    TIM2->CCER &= ~TIM_CCER_CC1P;   // Rising edge
    TIM2->PSC = 71;
    TIM2->ARR = 0xFFFF;
    TIM2->DCR = 0;
    MyTimer->resume(); 

    // Timer3 - Generowanie PWM (4 kanały)
    TIM3->CR1 = TIM_CR1_CEN | TIM_CR1_ARPE;
    TIM3->CR2 = 0;
    TIM3->SMCR = 0;
    TIM3->DIER = 0;
    TIM3->EGR = 0;
    // Konfiguracja PWM mode 1 dla wszystkich 4 kanałów
    TIM3->CCMR1 = (0b110 << 4) | TIM_CCMR1_OC1PE | (0b110 << 12) | TIM_CCMR1_OC2PE;
    TIM3->CCMR2 = (0b110 << 4) | TIM_CCMR2_OC3PE | (0b110 << 12) | TIM_CCMR2_OC4PE;
    TIM3->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E | TIM_CCER_CC4E;
    TIM3->PSC = 71;
    TIM3->ARR = 4000;
    TIM3->DCR = 0;

    TIM3->CCR1 = 1000;
    TIM3->CCR2 = 1000;
    TIM3->CCR3 = 1000;
    TIM3->CCR4 = 1000;

    // W nowym rdzeniu nie ma trybu 'PWM' w pinMode. Używamy:
    pinMode(PA6, OUTPUT);
    pinMode(PA7, OUTPUT);
    pinMode(PB0, OUTPUT);
    pinMode(PB1, OUTPUT);
    // I przypisujemy im funkcję alternatywną (Timer)
    pinLowLevelConfig(PA6); // pomocnicza funkcja poniżej
    pinLowLevelConfig(PA7);
    pinLowLevelConfig(PB0);
    pinLowLevelConfig(PB1);

    HAL_NVIC_SetPriority(TIM2_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(TIM2_IRQn);
  #else
    Timer2.attachCompare1Interrupt(handler_channel_1);
    TIMER2_BASE->CR1 = TIMER_CR1_CEN;
    TIMER2_BASE->CR2 = 0;
    TIMER2_BASE->SMCR = 0;
    TIMER2_BASE->DIER = TIMER_DIER_CC1IE;
    TIMER2_BASE->EGR = 0;
    TIMER2_BASE->CCMR1 = TIMER_CCMR1_CC1S_INPUT_TI1;
    TIMER2_BASE->CCMR2 = 0;
    TIMER2_BASE->CCER = TIMER_CCER_CC1E;
    TIMER2_BASE->CCER &= ~TIMER_CCER_CC1P; //Detect rising edge.
    TIMER2_BASE->PSC = 71;
    TIMER2_BASE->ARR = 0xFFFF;
    TIMER2_BASE->DCR = 0;

    TIMER3_BASE->CR1 = TIMER_CR1_CEN | TIMER_CR1_ARPE;
    TIMER3_BASE->CR2 = 0;
    TIMER3_BASE->SMCR = 0;
    TIMER3_BASE->DIER = 0;
    TIMER3_BASE->EGR = 0;
    TIMER3_BASE->CCMR1 = (0b110 << 4) | TIMER_CCMR1_OC1PE | (0b110 << 12) | TIMER_CCMR1_OC2PE;
    TIMER3_BASE->CCMR2 = (0b110 << 4) | TIMER_CCMR2_OC3PE | (0b110 << 12) | TIMER_CCMR2_OC4PE;
    TIMER3_BASE->CCER = TIMER_CCER_CC1E | TIMER_CCER_CC2E | TIMER_CCER_CC3E | TIMER_CCER_CC4E;
    TIMER3_BASE->PSC = 71;
    TIMER3_BASE->ARR = 4000;
    TIMER3_BASE->DCR = 0;

    TIMER3_BASE->CCR1 = 1000;
    TIMER3_BASE->CCR2 = 1000;
    TIMER3_BASE->CCR3 = 1000;
    TIMER3_BASE->CCR4 = 1000;

    pinMode(PA6, PWM);
    pinMode(PA7, PWM);
    pinMode(PB0, PWM);
    pinMode(PB1, PWM);
  #endif
}

/// <summary>
/// ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////
/// </summary>


///////////////////////////////////////////////////////////////////////////////////////////////////////////
//This is the return to home step program
///////////////////////////////////////////////////////////////////////////////////////////////////////////
void return_to_home(void) {

    if (flight_mode == 4) {
        /////////////////////////////////////////////////////////////////////////////////////////////////////////
        //Step 0 - make some basic calculations
        /////////////////////////////////////////////////////////////////////////////////////////////////////////
        if (return_to_home_step == 0) {
            //Is the quadcopter nearby? Then land without returning to home.
            if (abs(lat_gps_home - l_lat_waypoint) < RTH_NEAR_TOLERANCE &&
                abs(lon_gps_home - l_lon_waypoint) < RTH_NEAR_TOLERANCE)
                return_to_home_step = 3;
            else {
                return_to_home_move_factor = 0.0;
                return_to_home_lat_factor = 0;
                return_to_home_lon_factor = 0;

                if (abs(lat_gps_home - l_lat_waypoint) >= abs(lon_gps_home - l_lon_waypoint)) {
                    return_to_home_lon_factor = (float)abs(lon_gps_home - l_lon_waypoint) / (float)abs(lat_gps_home - l_lat_waypoint);
                    return_to_home_lat_factor = 1;
                }
                else {
                    return_to_home_lon_factor = 1;
                    return_to_home_lat_factor = (float)abs(lat_gps_home - l_lat_waypoint) / (float)abs(lon_gps_home - l_lon_waypoint);
                }

                if (ground_pressure - actual_pressure < RTH_ALT)                               //set the altitude of returning
                    return_to_home_decrease = RTH_ALT - (ground_pressure - actual_pressure);
                else
                    return_to_home_decrease = 0;
                
                return_to_home_step = 1;
            }
        }
        /////////////////////////////////////////////////////////////////////////////////////////////////////////
        //Step - 1 increase the altitude before RTH flight
        /////////////////////////////////////////////////////////////////////////////////////////////////////////
        if (return_to_home_step == 1) {
            if (return_to_home_decrease <= 0)
                return_to_home_step = 2;
            if (return_to_home_decrease > 0) {
                pid_altitude_setpoint -= 0.035;
                return_to_home_decrease -= 0.035;
            }
        }
        /////////////////////////////////////////////////////////////////////////////////////////////////////////
        //Step 2 - Return to the home position
        /////////////////////////////////////////////////////////////////////////////////////////////////////////
        if (return_to_home_step == 2) {
            if (abs(lat_gps_home - l_lat_waypoint) < RTH_TOLERANCE &&
                abs(lon_gps_home - l_lon_waypoint) < RTH_TOLERANCE) {
                return_to_home_step = 3;
            }

            if (abs(lat_gps_home - l_lat_waypoint) < RTH_NEAR_TOLERANCE &&
                abs(lon_gps_home - l_lon_waypoint) < RTH_NEAR_TOLERANCE) {
                if (return_to_home_move_factor > 0.05)
                    return_to_home_move_factor -= 0.00015;
            }
            else if (return_to_home_move_factor < 0.20)
                return_to_home_move_factor += 0.0001;

            if (lat_gps_home != l_lat_waypoint) {
                if (lat_gps_home > l_lat_waypoint)
                    l_lat_gps_float_adjust += return_to_home_move_factor * return_to_home_lat_factor;
                else
                    l_lat_gps_float_adjust -= return_to_home_move_factor * return_to_home_lat_factor;
            }

            if (lon_gps_home != l_lon_waypoint) {
                if (lon_gps_home > l_lon_waypoint)
                    l_lon_gps_float_adjust += return_to_home_move_factor * return_to_home_lon_factor;
                else
                    l_lon_gps_float_adjust -= return_to_home_move_factor * return_to_home_lon_factor;
            }
        }
        /////////////////////////////////////////////////////////////////////////////////////////////////////////
        //Step - 3 decrease the altitude by increasing the pressure setpoint
        /////////////////////////////////////////////////////////////////////////////////////////////////////////
        if (return_to_home_step == 3) {
            if (pid_altitude_setpoint > actual_pressure + RTH_GROUND_PRESSURE_TOLERANCE)
                return_to_home_step = 4;
            pid_altitude_setpoint += 0.035;
        }
        /////////////////////////////////////////////////////////////////////////////////////////////////////////
        //Step - 4 Stop the motors
        /////////////////////////////////////////////////////////////////////////////////////////////////////////
        if (return_to_home_step == 4) {
            start = 0;
            return_to_home_step = 5;
        }
    }
}

///////////////////////////////////////////////////////////////////////////////////////////////////////////
//This is the fly waypoints step program
///////////////////////////////////////////////////////////////////////////////////////////////////////////
void fly_waypoints(void) {
    waypoint_monitor = 0;

    if (flight_mode != 3 && start == 2) {
        fly_to_new_waypoint = 0;
        waypoint_monitor = 0;
        current_waypoint_index = 0;
        holding_at_waypoint = false;
        fly_to_new_waypoint_step = 0;
    }

    if (fly_to_new_waypoint == 1 && current_waypoint_index < waypoint_list_counter) {
        target_lat = waypoint_click_lat[current_waypoint_index];
        target_lon = waypoint_click_lon[current_waypoint_index];

        /////////////////////////////////////////////////////////////////////////////////////////////////////////
        // Step 0 - make some basic calculations
        /////////////////////////////////////////////////////////////////////////////////////////////////////////
        if (fly_to_new_waypoint_step == 0) {
            fly_to_waypoint_move_factor = 0.0;

            if (fly_to_waypoint_lat_factor == 1 || fly_to_waypoint_lon_factor == 1) {
                fly_to_new_waypoint_step = 1;
            }

            if (abs(target_lat - l_lat_waypoint) >= abs(target_lon - l_lon_waypoint)) {
                fly_to_waypoint_lon_factor = (float)abs(target_lon - l_lon_waypoint) / (float)abs(target_lat - l_lat_waypoint);
                fly_to_waypoint_lat_factor = 1;
            }
            else {
                fly_to_waypoint_lon_factor = 1;
                fly_to_waypoint_lat_factor = (float)abs(target_lat - l_lat_waypoint) / (float)abs(target_lon - l_lon_waypoint);
            }
        }

        /////////////////////////////////////////////////////////////////////////////////////////////////////////
        // Step 1 - Fly to the next waypoint
        /////////////////////////////////////////////////////////////////////////////////////////////////////////
        if (fly_to_new_waypoint_step == 1) {
            waypoint_monitor = 6;

            if (abs(target_lat - l_lat_waypoint) < LAT_TOLERANCE &&
                abs(target_lon - l_lon_waypoint) < LON_TOLERANCE) {
                if (!holding_at_waypoint) {
                    waypoint_hold_start_time = millis();
                    holding_at_waypoint = true;
                    return;
                }

                if (millis() - waypoint_hold_start_time >= 5000) {
                    holding_at_waypoint = false;
                    current_waypoint_index++;

                    if (current_waypoint_index < waypoint_list_counter) {
                        fly_to_new_waypoint_step = 0;
                        fly_to_waypoint_lat_factor = 0;
                        fly_to_waypoint_lon_factor = 0;
                    }
                    else {
                        fly_to_new_waypoint = 0;
                    }
                }
                return; // waypoint achieved 
            }

            if (abs(target_lat - l_lat_waypoint) < RTH_NEAR_TOLERANCE &&
                abs(target_lon - l_lon_waypoint) < RTH_NEAR_TOLERANCE) {
                if (fly_to_waypoint_move_factor > 0.05) {
                    fly_to_waypoint_move_factor -= 0.00015;
                } 
            }
            else if (fly_to_waypoint_move_factor < 0.20) {
                fly_to_waypoint_move_factor += 0.0001;
            }

            if (target_lat != l_lat_waypoint) {
                if (target_lat > l_lat_waypoint) {
                    l_lat_gps_float_adjust += fly_to_waypoint_move_factor * fly_to_waypoint_lat_factor;
                }
                else {
                    l_lat_gps_float_adjust -= fly_to_waypoint_move_factor * fly_to_waypoint_lat_factor;
                }
            }

            if (target_lon != l_lon_waypoint) {
                if (target_lon > l_lon_waypoint) {
                    l_lon_gps_float_adjust += fly_to_waypoint_move_factor * fly_to_waypoint_lon_factor;
                }
                else {
                    l_lon_gps_float_adjust -= fly_to_waypoint_move_factor * fly_to_waypoint_lon_factor;
                }
            }
        }
    }
}

/////////////////////////////////////////////////////////////////////////////////////////////////////
void receive_waypoints() {
    while (Serial1.available()) {
        byte b = Serial1.read();

        if (waypoint_received_bytes == 0 && b != 'W') continue;
        if (waypoint_received_bytes == 1 && b != 'P') {
            waypoint_received_bytes = 0;
            continue;
        }

        waypoint_buffer[waypoint_received_bytes++] = b;

        if (waypoint_received_bytes == 12) {
            check_byte = 0;
            for (byte i = 0; i < 11; i++) check_byte ^= waypoint_buffer[i];

            if (check_byte == waypoint_buffer[11]) {
                waypoint_id = waypoint_buffer[10];

                if (starting_new_waypoint_sequence) {
                    waypoint_list_counter = 0;
                    starting_new_waypoint_sequence = false;
                }

                wp_lat_gps = (int32_t)waypoint_buffer[2] |
                    ((int32_t)waypoint_buffer[3] << 8) |
                    ((int32_t)waypoint_buffer[4] << 16) |
                    ((int32_t)waypoint_buffer[5] << 24);

                wp_lon_gps = (int32_t)waypoint_buffer[6] |
                    ((int32_t)waypoint_buffer[7] << 8) |
                    ((int32_t)waypoint_buffer[8] << 16) |
                    ((int32_t)waypoint_buffer[9] << 24);

                if (waypoint_id == 0xFF) {
                    if (waypoint_list_counter > 0) {
                        new_waypoint_available = 1;
                        fly_to_new_waypoint = 1;
                        fly_to_new_waypoint_step = 0;
                        fly_to_waypoint_lat_factor = 0;
                        fly_to_waypoint_lon_factor = 0;
                        current_waypoint_index = 0;
                    }
                    starting_new_waypoint_sequence = true;
                }
                else if (waypoint_list_counter < MAX_WAYPOINTS) {
                    waypoint_click_lat[waypoint_list_counter] = wp_lat_gps;
                    waypoint_click_lon[waypoint_list_counter] = wp_lon_gps;
                    waypoint_list_counter++;
                }
            }
            else {
                flight_mode = 3;
            }
            waypoint_received_bytes = 0;
        }
    }
}

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//Setup routine
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
void setup() {
    pinMode(4, INPUT_ANALOG);                                     //This is needed for reading the analog value of port A4.
    //afio_cfg_debug_ports(AFIO_DEBUG_SW_ONLY);                   //Reserve PA13 ad PA14 for programming and release PA15, PB3 and PB4 to output function.
    //__HAL_RCC_AFIO_CLK_ENABLE();                                  // Enable clock for AFIO to allow remapping of debug ports
    // __HAL_AFIO_REMAP_SWJ_NOJTAG();

    #ifdef ARDUINO_ARCH_STM32
    // Code for VS Code / PlatformIO
      __HAL_RCC_AFIO_CLK_ENABLE();
      __HAL_AFIO_REMAP_SWJ_NOJTAG();
      EEPROM.begin();
    #else
    // Code for old Arduino IDE (Maple Core)
      afio_cfg_debug_ports(AFIO_DEBUG_SW_ONLY);
      EEPROM.PageBase0 = 0x801F000;
      EEPROM.PageBase1 = 0x801F800;
      EEPROM.PageSize = 0x400;
    #endif

    pinMode(yellow_LED, OUTPUT);                                  //Set PA15 as output.
    pinMode(green_LED, OUTPUT);                                   //Set PB3 as output.
    pinMode(red_LED, OUTPUT);                                     //Set PB4 as output.
    green_led(HIGH);                                              //Set output PB3 low.
    red_led(HIGH);                                                //Set output PB4 high.
    yellow_led(HIGH);

    HWire.begin();                                                //Start the I2C as master
    HWire.setClock(400000);                                       //Set the I2C clock to 400kHz.
    Serial1.begin(9600);                                          //Set the serial.
    delay(250);                                                   //Give the serial port some time to start to prevent data loss.

    timer_setup();                                                //Setup the timers for the receiver inputs and ESC's output.
    delay(50);                                                    //Give the timers some time to start.

    gps_setup();                                                  //Set the baud rate and output refreshrate of the GPS module.

    //Check if the MPU-6050 is responding.
    HWire.beginTransmission(gyro_address);                        //Start communication with the MPU-6050.
    error = HWire.endTransmission();                              //End the transmission and register the exit status.
    while (error != 0) {                                          //Stay in this loop because the MPU-6050 did not responde.
        error = 1;                                                //Set the error status to 1.
        error_signal();                                           //Show the error via the red LED.
        delay(4);                                                 //Simulate a 250Hz refresch rate as like the main loop.
    }

    green_led(LOW);                                               //Turn off the LEDs.
    yellow_led(LOW);

    gyro_setup();                                                 //Initiallize the gyro and set the correct registers.

    //Check if the compass is responding.
    HWire.beginTransmission(compass_address);                     //Start communication with the HMC5883L.
    error = HWire.endTransmission();                              //End the transmission and register the exit status.
    while (error != 0) {                                          //Stay in this loop because the HMC5883L did not responde.
        error = 2;                                                //Set the error status to 2.
        error_signal();                                           //Show the error via the red LED.
        delay(4);                                                 //Simulate a 250Hz refresch rate as like the main loop.
    }

    //Check if the MS5611 barometer is responding.
    HWire.beginTransmission(MS5611_address);                      //Start communication with the Barometer.
    HWire.write(0x1E);                                            //reset
    delay(3);
    error = HWire.endTransmission();                              //End the transmission and register the exit status.
    while (error != 0) {                                          //Stay in this loop because the MS5611 did not responde.
        error = 3;                                                //Set the error status to 3.
        error_signal();                                           //Show the error via the red LED.
        delay(4);                                                 //Simulate a 250Hz refresch rate as like the main loop.
    }

    setup_compass();                                              //Initiallize the compass and set the correct registers.
    read_compass();                                               //Read and calculate the compass data.

    angle_yaw = actual_compass_heading;                           //Set the initial compass heading.

    //Create a 5 second delay before calibration.
    for (count_var = 0; count_var < 1250; count_var++) {          //1250 loops of 4 microseconds = 5 seconds.
        if (count_var % 125 == 0) {                               //Every 125 loops (500ms).
            digitalWrite(PB4, !digitalRead(PB4));                 //Change the led status.
        }
        delay(4);                                                 //Simulate a 250Hz refresch rate as like the main loop.
    }
    count_var = 0;                                                //Set start back to 0.

    calibrate_gyro();                                             //Calibrate the gyro offset.

    // Wait until the receiver is active.
    while (channel_1 < 990 || channel_2 < 990 || channel_3 < 990 || channel_4 < 990) {
        error = 4;                                                //Set the error status to 4.
        error_signal();                                           //Show the error via the red LED.
        delay(4);                                                 //Delay 4ms to simulate a 250Hz loop
    }
    error = 0;                                                    //Reset the error status to 0.


    //When everything is done, turn off the led.
    red_led(LOW);

    //Load the battery voltage to the battery_voltage variable.
    //The STM32 uses a 12 bit analog to digital converter.
    //analogRead 0 to 4095 = 0V to 3.3V
    //The voltage divider R2/(R1+R2) = 3,3k/(10k+3,3k) = 0.24812 => Uwy = Ubat * 0.24812 (Ubat = Uwy * 4.029)
	//Uwy = Ubat * 0.24812 = 12,6V * 0.24812 = 3.126V (max voltage from divider)
	//Ubat = analogRead * 13.3 / 4095 =>  Ubat = analogRead * 0.003249

    battery_voltage = (float)analogRead(4) * 0.003249;

    //For calculating the pressure the 6 calibration values need to be pulled from the MS5611.
    //These 2 byte values are stored in the memory location 0xA2 and up.
    // Doesn't work. Stack while reading.
    //==============================================================================
    //for (start = 1; start <= 6; start++) {
    //   HWire.beginTransmission(MS5611_address);                    //Start communication with the Ms5611.
    //   HWire.write(0xA0+start*2);                                  //Send the address that we want to read.
    //   HWire.endTransmission();                                    //End the transmission.

    //   HWire.requestFrom(MS5611_address, 2);                       //Request 2 bytes from the MS5611.
    //   C[start] = HWire.read() << 8 | HWire.read();                //Add the low and high byte to the C[x] calibration variable.
    //   Serial.println(C[start]);
    //}

  // Calibration Coefficient pulled "manually"
    C[1] = 44480;
    C[2] = 45692;
    C[3] = 27876;
    C[4] = 25240;
    C[5] = 33161;
    C[6] = 28525;
    OFF_C2 = C[2] * pow(2, 16);                                   //This value is pre-calculated to offload the main program loop.
    SENS_C1 = C[1] * pow(2, 15);                                  //This value is pre-calculated to offload the main program loop.
    Tref = C[5] * pow(2, 8);
    //The MS5611 needs a few readings to stabilize.
    for (start = 0; start < 100; start++) {                       //This loop runs 100 times.
        read_barometer();                                         //Read and calculate the barometer data.
        delay(4);                                                 //The main program loop also runs 250Hz (4ms per loop).
    }
    actual_pressure = 0;                                          //Reset the pressure calculations.

    //Before starting the avarage accelerometer value is preloaded into the variables.
    for (start = 0; start <= 24; start++)acc_z_average_short[start] = acc_z;
    for (start = 0; start <= 49; start++)acc_z_average_long[start] = acc_z;
    acc_z_average_short_total = acc_z * 25;
    acc_z_average_long_total = acc_z * 50;
    start = 0;

    if (motor_idle_speed < 1000)motor_idle_speed = 1000;          //Limit the minimum idle motor speed to 1000us.
    if (motor_idle_speed > 1200)motor_idle_speed = 1200;          //Limit the maximum idle motor speed to 1200us.

    loop_timer = micros();                                        //Set the timer for the first loop.
}
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//Main program loop
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
void loop() {
    //RTH when signal lost
    if (receiver_watchdog < 750) receiver_watchdog++;
    if (receiver_watchdog == 750 && start == 2) {
        channel_1 = 1500;
        channel_2 = 1500;
        channel_3 = 1500;
        channel_4 = 1500;
        error = 8;
        if (number_used_sats > 5) {
            if (home_point_recorded == 1) channel_5 = 2000;        //Condition to set flight_mode = 4
            else channel_5 = 1750;
        }
        else channel_5 = 1500;
    }

    //Some functions are only accessible when the quadcopter is off.
    if (start == 0) {
        //For compass calibration move both sticks to the top right.
        if (channel_1 > 1900 && channel_2 < 1100 && channel_3 > 1900 && channel_4 > 1900) calibrate_compass();
        //Level calibration move both sticks to the top left.
        if (channel_1 < 1100 && channel_2 < 1100 && channel_3 > 1900 && channel_4 < 1100) calibrate_level();
        //Change settings
        if (channel_8 >= 1500 && previous_channel_8 == 0) {
            previous_channel_8 = 1;
            if (setting_adjust_timer > millis())
                setting_click_counter++;
            else setting_click_counter = 0;

            setting_adjust_timer = millis() + 1000;
            if (setting_click_counter >= 3) {
                setting_click_counter = 0;
                change_settings();
            }
        }
        if (channel_8 < 1500)previous_channel_8 = 0;
    }

    if (channel_8 > 1500) heading_lock = 1;                                          //If channel 6 is higher than 1500us the headlock is set
    else heading_lock = 0;

    //if (channel_7 > 1500) flyThere = 1;                                              //set coordinates where has to fly    
    //else flyThere = 0;

    if (channel_5 < 1100) flight_mode = 1;                       //flight mode is 1 - 'free flight';
    if (channel_5 >= 1100 && channel_5 < 1500) flight_mode = 2;  //flight mode is 2 - 'altitude hold'
    if (channel_5 >= 1500 && channel_5 < 1900) flight_mode = 3;  //flight mode is 3 - 'altitude hold + GPS positioning'
    if (channel_5 >= 1950 && channel_5 < 2100) {
        if (waypoint_set == 1 && home_point_recorded == 1 && start == 2) flight_mode = 4;
        else flight_mode = 3;
    }
    if (flight_mode != 4) {
        return_to_home_step = 0;
        return_to_home_lat_factor = 0;
        return_to_home_lon_factor = 0;
    }

    fly_waypoints();
    flight_mode_signal();                                                            //Show the flight_mode via the green LED.
    error_signal();                                                                  //Show the error via the red LED.
    gyro_signalen();                                                                 //Read the gyro and accelerometer data.
    read_barometer();                                                                //Read and calculate the barometer data.
    read_compass();                                                                  //Read and calculate the compass data.
    receive_waypoints();

    if (gps_add_counter >= 0) gps_add_counter--;

    read_gps();

    //65.5 = 1 deg/sec (check the datasheet of the MPU-6050 for more information).
    gyro_roll_input = (gyro_roll_input * 0.7) + (((float)gyro_roll / 65.5) * 0.3);   //Gyro pid input is deg/sec.
    gyro_pitch_input = (gyro_pitch_input * 0.7) + (((float)gyro_pitch / 65.5) * 0.3);//Gyro pid input is deg/sec.
    gyro_yaw_input = (gyro_yaw_input * 0.7) + (((float)gyro_yaw / 65.5) * 0.3);      //Gyro pid input is deg/sec.


    ////////////////////////////////////////////////////////////////////////////////////////////////////
    //This is the added IMU code from the videos:
    //https://youtu.be/4BoIE8YQwM8
    //https://youtu.be/j-kE0AMEWy4
    ////////////////////////////////////////////////////////////////////////////////////////////////////

    //Gyro angle calculations
    //0.0000611 = 1 / (250Hz / 65.5)
    angle_pitch += (float)gyro_pitch * 0.0000611;                                    //Calculate the traveled pitch angle and add this to the angle_pitch variable.
    angle_roll += (float)gyro_roll * 0.0000611;                                      //Calculate the traveled roll angle and add this to the angle_roll variable.
    angle_yaw += (float)gyro_yaw * 0.0000611;                                        //Calculate the traveled yaw angle and add this to the angle_yaw variable.
    if (angle_yaw < 0) angle_yaw += 360;                                             //If the compass heading becomes smaller then 0, 360 is added to keep it in the 0 till 360 degrees range.
    else if (angle_yaw >= 360) angle_yaw -= 360;                                     //If the compass heading becomes larger then 360, 360 is subtracted to keep it in the 0 till 360 degrees range.

    //0.000001066 = 0.0000611 * (3.142(PI) / 180degr) The Arduino sin function is in radians and not degrees.
    angle_pitch -= angle_roll * sin((float)gyro_yaw * 0.000001066);                  //If the IMU has yawed transfer the roll angle to the pitch angel.
    angle_roll += angle_pitch * sin((float)gyro_yaw * 0.000001066);                  //If the IMU has yawed transfer the pitch angle to the roll angel.

    angle_yaw -= course_deviation(angle_yaw, actual_compass_heading) / 1200.0;       //Calculate the difference between the gyro and compass heading and make a small correction.
    if (angle_yaw < 0) angle_yaw += 360;                                             //If the compass heading becomes smaller then 0, 360 is added to keep it in the 0 till 360 degrees range.
    else if (angle_yaw >= 360) angle_yaw -= 360;                                     //If the compass heading becomes larger then 360, 360 is subtracted to keep it in the 0 till 360 degrees range.

    //Accelerometer angle calculations
    acc_total_vector = sqrt((acc_x * acc_x) + (acc_y * acc_y) + (acc_z * acc_z));    //Calculate the total accelerometer vector.

    if (abs(acc_y) < acc_total_vector) {                                             //Prevent the asin function to produce a NaN.
        angle_pitch_acc = asin((float)acc_y / acc_total_vector) * 57.296;            //Calculate the pitch angle.
    }
    if (abs(acc_x) < acc_total_vector) {                                             //Prevent the asin function to produce a NaN.
        angle_roll_acc = asin((float)acc_x / acc_total_vector) * 57.296;             //Calculate the roll angle.
    }

    angle_pitch = angle_pitch * 0.9996 + angle_pitch_acc * 0.0004;                   //Correct the drift of the gyro pitch angle with the accelerometer pitch angle.
    angle_roll = angle_roll * 0.9996 + angle_roll_acc * 0.0004;                      //Correct the drift of the gyro roll angle with the accelerometer roll angle.

    pitch_level_adjust = angle_pitch * 15;                                           //Calculate the pitch angle correction.
    roll_level_adjust = angle_roll * 15;                                             //Calculate the roll angle correction.

    vertical_acceleration_calculations();                                            //Calculate the vertical accelration.

    channel_1_base = channel_1;                                                      //Normally channel_1 is the pid_roll_setpoint input.
    channel_2_base = channel_2;                                                      //Normally channel_2 is the pid_pitch_setpoint input.
    gps_man_adjust_heading = angle_yaw;
    //Normally channel_2 is the pid_pitch_setpoint input.
    //When the heading_lock mode is activated the roll and pitch pid setpoints are heading dependent.
    //At startup the heading is registerd in the variable course_lock_heading.
    //First the course deviation is calculated between the current heading and the course_lock_heading is calculated.
    //Based on this deviation the pitch and roll controls are calculated so the responce is the same as on startup.
    if (heading_lock == 1) {
        heading_lock_course_deviation = course_deviation(angle_yaw, course_lock_heading);
        channel_1_base = 1500 + ((float)(channel_1 - 1500) * cos(heading_lock_course_deviation * 0.017453)) + ((float)(channel_2 - 1500) * cos((heading_lock_course_deviation - 90) * 0.017453));
        channel_2_base = 1500 + ((float)(channel_2 - 1500) * cos(heading_lock_course_deviation * 0.017453)) + ((float)(channel_1 - 1500) * cos((heading_lock_course_deviation + 90) * 0.017453));
        gps_man_adjust_heading = course_lock_heading;
    }

    if (flight_mode == 3 && waypoint_set == 1) {
        pid_roll_setpoint_base += gps_roll_adjust;
        pid_pitch_setpoint_base += gps_pitch_adjust;
    }
    else {
        pid_roll_setpoint_base = channel_1_base;
        pid_pitch_setpoint_base = channel_2_base;
    }

    //Because we added the GPS adjust values we need to make sure that the control limits are not exceded.
    if (pid_roll_setpoint_base > 2000)pid_roll_setpoint_base = 2000;
    if (pid_roll_setpoint_base < 1000)pid_roll_setpoint_base = 1000;
    if (pid_pitch_setpoint_base > 2000)pid_pitch_setpoint_base = 2000;
    if (pid_pitch_setpoint_base < 1000)pid_pitch_setpoint_base = 1000;

    calculate_pid();                                                                 //Calculate the pid outputs based on the receiver inputs.

    start_stop_takeoff();                                                            //Starting, stopping and take-off detection

    //The battery voltage is needed for compensation.
    //A complementary filter is used to reduce noise.
    // 1/(0.05/308) = 6160
    battery_voltage = battery_voltage * 0.95 + ((float)analogRead(4) / 6320);

    //Turn on the led if battery voltage is to low. Default setting is 10.5V
    if (battery_voltage > 6.0 && battery_voltage < low_battery_warning && error == 0)
        error = 1;

    //The variable base_throttle is calculated in the following part. It forms the base throttle for every motor.
    if (takeoff_detected == 1 && start == 2) {                                           //If the quadcopter is started and flying.
        throttle = channel_3 + takeoff_throttle;                                         //The base throttle is the receiver throttle channel + the detected take-off throttle.
        if (flight_mode >= 2) {                                                          //If altitude mode is active.
            throttle = 1500 + takeoff_throttle + pid_output_altitude + manual_throttle;  //The base throttle is the receiver throttle channel + the detected take-off throttle + the PID controller output.
        }
    }

    ////////////////////////////////////////////////////////////////////////////////////////////////////
    //Creating the pulses for the ESC's is explained in this video:
    //https://youtu.be/Nju9rvZOjVQ
    ////////////////////////////////////////////////////////////////////////////////////////////////////

    if (start == 2) {                                                                //The motors are started.
        if (throttle > 1800) throttle = 1800;                                        //We need some room to keep full control at full throttle.
        esc_1 = throttle - pid_output_pitch + pid_output_roll - pid_output_yaw;      //Calculate the pulse for esc 1 (front-right - CCW).
        esc_2 = throttle + pid_output_pitch + pid_output_roll + pid_output_yaw;      //Calculate the pulse for esc 2 (rear-right - CW).
        esc_3 = throttle + pid_output_pitch - pid_output_roll - pid_output_yaw;      //Calculate the pulse for esc 3 (rear-left - CCW).
        esc_4 = throttle - pid_output_pitch - pid_output_roll + pid_output_yaw;      //Calculate the pulse for esc 4 (front-left - CW).

        if (battery_voltage < 12.40 && battery_voltage > 9.0) {                      //Is the battery connected?
            esc_1 += (12.40 - battery_voltage) * battery_compensation;               //Compensate the esc-1 pulse for voltage drop.
            esc_2 += (12.40 - battery_voltage) * battery_compensation;               //Compensate the esc-2 pulse for voltage drop.
            esc_3 += (12.40 - battery_voltage) * battery_compensation;               //Compensate the esc-3 pulse for voltage drop.
            esc_4 += (12.40 - battery_voltage) * battery_compensation;               //Compensate the esc-4 pulse for voltage drop.
        }

        if (esc_1 < motor_idle_speed) esc_1 = motor_idle_speed;                      //Keep the motors running.
        if (esc_2 < motor_idle_speed) esc_2 = motor_idle_speed;                      //Keep the motors running.
        if (esc_3 < motor_idle_speed) esc_3 = motor_idle_speed;                      //Keep the motors running.
        if (esc_4 < motor_idle_speed) esc_4 = motor_idle_speed;                      //Keep the motors running.

        if (esc_1 > 2000)esc_1 = 2000;                                               //Limit the esc-1 pulse to 2000us.
        if (esc_2 > 2000)esc_2 = 2000;                                               //Limit the esc-2 pulse to 2000us.
        if (esc_3 > 2000)esc_3 = 2000;                                               //Limit the esc-3 pulse to 2000us.
        if (esc_4 > 2000)esc_4 = 2000;                                               //Limit the esc-4 pulse to 2000us.
    }

    else {
        esc_1 = 1000;                                                                //If start is not 2 keep a 1000us pulse for ess-1.
        esc_2 = 1000;                                                                //If start is not 2 keep a 1000us pulse for ess-2.
        esc_3 = 1000;                                                                //If start is not 2 keep a 1000us pulse for ess-3.
        esc_4 = 1000;                                                                //If start is not 2 keep a 1000us pulse for ess-4.
    }
    #ifdef ARDUINO_ARCH_STM32
        TIM3->CCR1 = esc_1;
        TIM3->CCR2 = esc_2;
        TIM3->CCR3 = esc_3;
        TIM3->CCR4 = esc_4;
        TIM3->CNT = 4000;
    #else
        TIMER3_BASE->CCR1 = esc_1;                                                       //Set the throttle receiver input pulse to the ESC 1 output pulse.
        TIMER3_BASE->CCR2 = esc_2;                                                       //Set the throttle receiver input pulse to the ESC 2 output pulse.
        TIMER3_BASE->CCR3 = esc_3;                                                       //Set the throttle receiver input pulse to the ESC 3 output pulse.
        TIMER3_BASE->CCR4 = esc_4;                                                       //Set the throttle receiver input pulse to the ESC 4 output pulse.
        TIMER3_BASE->CNT = 4000;
    #endif                                                         //This will reset timer 3 and the ESC pulses are directly created.

    send_telemetry_data();                                                           //Send telemetry data to the ground station.

    //! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! !
    //Because of the angle calculation the loop time is getting very important. If the loop time is
    //longer or shorter than 4000us the angle calculation is off. If you modify the code make sure
    //that the loop time is still 4000us and no longer! 
    //! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! ! !

    if (micros() - loop_timer > 4050)error = 2;                                      //Output an error if the loop time exceeds 4050us.
    while (micros() - loop_timer < 4000);                                            //We wait until 4000us are passed.
    loop_timer = micros();                                                           //Set the timer for the next loop.
}