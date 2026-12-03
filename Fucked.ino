#include <math.h>

int PWM_output_value;      // This line creates the integer called 'PWM_outputvale'.
int PWM_OUTPUT_PIN = 5;    // D5
int POT_PIN = A0;
int pot_input_value;       // This line creates the integer called 'pot_input_value'.

int pressurePin = A3;     // subject to change - Analog input
float pVolts;
float pressure = 0.0;
float Vs = 5.0;   			 //supply voltage


float Kp = 50;
float Ki = 0;
float Kd = 0;
float previousError = 0;
float integral = 0;

unsigned long previousTime = 0;

void setup() 
{
  Serial.end();           //This line Stops serial communication with the USB/computer or external devices to aid code uploading.
  delay (2000);           // This line delays the start of the continuous loop to for 5 seconds at startup and when the reset button is pressed to aid code uploading.
  Serial.begin(9600);     // Open the serial port with baud rate of 9600 bps:

  pinMode(PWM_OUTPUT_PIN, OUTPUT);    // Configure Output pin 3 as an output.
  pinMode(pressurePin, INPUT);
}
 

float pressure_sensor_voltage_reading() {
  float V = 0;
  long int total;
  unsigned char c = 0;
  unsigned int R = 0;
  total = 0;
  for (c = 0; c < 16; c++) {
    R = analogRead(pressurePin);
    total = total + R;
  }
  total = total / 16; // Divide by 16 to find mean
  V = total; // Convert to float
  V = (V * 5) / 1023; // 10 bit ADC, and 5 Volt range
  return V;
}

/* This procedure takes the mean voltage and calculates returns the pressure in KPa */

float voltsToPressure(float V) {
  return   V / (Vs * 0.018) - (0.04 / 0.018);
}

float PIDPWMOutput(float setpoint, float measuredValue) {

  unsigned long currentTime = millis();

  float dt = (currentTime - previousTime) / 1000.0;

  if (dt <= 0) return 0;

  float error = setpoint - measuredValue;

  integral += error * dt;

  float derivative = (error - previousError) / dt;

  float output = Kp * error
               + Ki * integral
               + Kd * derivative;

  previousError = error;
  previousTime = currentTime;

  return output;
}

void loop() {
  pot_input_value = analogRead(POT_PIN);
  pot_input_value = map(pot_input_value, 0, 1023, 0, 255);   // Scale the 'pot_input_vale to the PWM output range 0 to 255 (8 Bit).

  float setPressure = float(pot_input_value) * 22 / 255;
  
  pVolts = pressure_sensor_voltage_reading();
  pressure = voltsToPressure(pVolts);                   //converts pressure sensor voltage to pressure

  float output = constrain(PIDPWMOutput(setPressure, pressure), 0, 22) * 255 / 22;

  Serial.print("Set:");
  Serial.print(setPressure, 1);
  Serial.print(", O:");

  Serial.print(output, 1);				 //prints the pressure rounded to one decimal place
  Serial.print("/255");				 //END PRESSURE//////
  Serial.println("");
     
  delay(300);                             // delay 500 millisecondes

  analogWrite(PWM_OUTPUT_PIN, output);       // Write the 'Pot input value' to Pin D5. This command does NOT output an analog voltage. It outputs an equivelent Pulse Width Modulated 5V.
}
