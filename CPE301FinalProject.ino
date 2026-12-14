// By Oliver Toldy

// Provides necessary functions
#include <Arduino.h>
#include <avr/interrupt.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

// Button pin assignments
const uint8_t POWER_PIN = 2;
const uint8_t OFF_PIN = 3;
const uint8_t RESET_PIN = 4;
const uint8_t PLUS_PIN = 5;
const uint8_t MINUS_PIN = 6;
const uint8_t DHT11_PIN = 7;

// Sensor and motor pin assignments
const uint8_t THERMISTOR_ADC_CHANNEL = 0;
const uint8_t MOTOR_PWM_PIN = 9;
const uint8_t MOTOR_IN1_PIN = 34;
const uint8_t MOTOR_IN2_PIN = 35;

// State LED pin assignments
const uint8_t LED_OFF_PIN = 30;
const uint8_t LED_IDLE_PIN = 31;
const uint8_t LED_ACTIVE_PIN = 32;
const uint8_t LED_ERROR_PIN = 33;

// ADC register pointers
volatile unsigned char *my_ADMUX = (volatile unsigned char *)0x7C;
volatile unsigned char *my_ADCSRB = (volatile unsigned char *)0x7B;
volatile unsigned char *my_ADCSRA = (volatile unsigned char *)0x7A;
volatile unsigned int *my_ADC_DATA = (volatile unsigned int *)0x78;

// UART register pointers
volatile unsigned char *myUCSR0A = (volatile unsigned char *)0xC0;
volatile unsigned char *myUCSR0B = (volatile unsigned char *)0xC1;
volatile unsigned char *myUCSR0C = (volatile unsigned char *)0xC2;
volatile unsigned int *myUBRR0 = (volatile unsigned int *)0xC4;
volatile unsigned char *myUDR0 = (volatile unsigned char *)0xC6;

// GPIO register pointers
volatile unsigned char *my_DDRA = (volatile unsigned char *)0x21;
volatile unsigned char *my_PORTA = (volatile unsigned char *)0x22;
volatile unsigned char *my_DDRE = (volatile unsigned char *)0x2D;
volatile unsigned char *my_PORTE = (volatile unsigned char *)0x2E;
volatile unsigned char *my_PINE = (volatile unsigned char *)0x2C;
volatile unsigned char *my_DDRG = (volatile unsigned char *)0x33;
volatile unsigned char *my_PORTG = (volatile unsigned char *)0x34;
volatile unsigned char *my_PING = (volatile unsigned char *)0x32;
volatile unsigned char *my_DDRH = (volatile unsigned char *)0x101;
volatile unsigned char *my_PORTH = (volatile unsigned char *)0x102;
volatile unsigned char *my_PINH = (volatile unsigned char *)0x100;
volatile unsigned char *my_DDRC = (volatile unsigned char *)0x27;
volatile unsigned char *my_PORTC = (volatile unsigned char *)0x28;

// Timer2 register pointers for fan PWM
volatile unsigned char *my_TCCR2A = (volatile unsigned char *)0xB0;
volatile unsigned char *my_TCCR2B = (volatile unsigned char *)0xB1;
volatile unsigned char *my_OCR2B = (volatile unsigned char *)0xB4;

// TWI register pointers for the RTC
volatile unsigned char *my_TWBR = (volatile unsigned char *)0xB8;
volatile unsigned char *my_TWSR = (volatile unsigned char *)0xB9;
volatile unsigned char *my_TWDR = (volatile unsigned char *)0xBB;
volatile unsigned char *my_TWCR = (volatile unsigned char *)0xBC;

#define RDA 0x80
#define TBE 0x20

// Thermostat settings
const float DEFAULT_SETPOINT = 72.0;
const float HYSTERESIS = 2.0;
const float MIN_SETPOINT = 60.0;
const float MAX_SETPOINT = 85.0;
const float MIN_VALID_TEMP = 32.0;
const float MAX_VALID_TEMP = 120.0;

// Thermistor calibration assumptions
const float SERIES_RESISTOR = 10000.0;
const float NOMINAL_RESISTANCE = 10000.0;
const float NOMINAL_TEMP_K = 298.15;
const float BETA = 3950.0;

// Timing intervals
const unsigned long SENSOR_INTERVAL = 1000UL;
const unsigned long DHT_INTERVAL = 2000UL;
const unsigned long DHT_STARTUP_TIME = 1000UL;
const unsigned long DISPLAY_INTERVAL = 1000UL;
const unsigned long LOG_INTERVAL = 60000UL;
const unsigned long BUTTON_DEBOUNCE = 35UL;

// Set this true for one upload to initialize the RTC
const bool SET_RTC_ON_THIS_UPLOAD = false;

// Replace these values with the actual local time before initializing the RTC
const uint8_t RTC_SET_SECOND = 40;
const uint8_t RTC_SET_MINUTE = 6;
const uint8_t RTC_SET_HOUR = 5;
const uint8_t RTC_SET_WEEKDAY = 1;
const uint8_t RTC_SET_DATE = 13;
const uint8_t RTC_SET_MONTH = 12;
const uint8_t RTC_SET_YEAR = 26;

// System states
enum SystemState { OFF, IDLE, ACTIVE, ERROR };

// Operating modes
enum OperatingMode { AUTO, MANUAL };

SystemState currentState = OFF;
OperatingMode currentMode = AUTO;

// Temperature and humidity variables
float currentTempF = 72.0;
float desiredTempF = DEFAULT_SETPOINT;
float dhtTempC = 0.0;
float currentHumidity = 0.0;
unsigned int adcValue = 0;

// Fan settings
int manualFanSpeed = 50;
int appliedFanSpeed = 0;

// Sensor fault indicators
bool thermistorFault = false;
bool dhtFault = false;
bool sensorFault = false;
bool humidityValid = false;
bool temperatureMismatchActive = false;
bool rtcAvailable = false;
uint8_t dhtFailureCount = 0;

// POWER button interrupt flag
volatile bool powerInterruptFlag = false;

// POWER button debounce variables
bool powerDebouncePending = false;
bool powerAcceptedBefore = false;
unsigned long powerDebounceStart = 0;
unsigned long lastPowerAccepted = 0;

// Timing variables
unsigned long lastSensorTime = 0;
unsigned long lastDHTReadTime = 0;
unsigned long lastDisplayTime = 0;
unsigned long lastLogTime = 0;
unsigned long dhtPowerOnTime = 0;

// Button states
struct ButtonState {
  bool rawState;
  bool stableState;
  bool pressed;
  unsigned long lastChange;
};

// Button indexes: OFF=0, RESET=1, PLUS=2, MINUS=3
ButtonState buttons[4];

// Function declarations
void U0init(unsigned long baud);
void U0putchar(unsigned char data);
void U0putString(const char *str);
void U0putNumber(unsigned int num);
void adc_init();
unsigned int adc_read(unsigned char channel);
float convertTemperature(unsigned int reading);
void readTemperature();
void initializeButtons();
void initializeButtonStates();
void initializeLEDs();
bool readButton(unsigned char index);
void updateButtons();
bool buttonPressed(unsigned char index);
void initializeDHT11();
bool waitDHTLevel(bool expectedHigh, unsigned long timeout);
bool readDHT11(float &humidity, float &temperatureC);
void readHumidity();
void powerISR();
void processPowerButton();
void handlePowerAction();
void processButtons();
void resetSystem();
void enterState(SystemState newState);
void updateLEDs();
void updateControl();
void initializeMotor();
void setFanSpeed(int percent);
void initializeLCD();
void lcdWait(unsigned long microseconds);
void lcdPulseEnable();
void lcdWriteNibble(uint8_t nibble);
void lcdSend(uint8_t value, bool dataMode);
void lcdCommand(uint8_t command);
void lcdData(uint8_t data);
void lcdSetCursor(uint8_t column, uint8_t row);
void lcdPrint16(uint8_t row, const char *message);
void updateLCD();
void initializeRTC();
bool twiWait();
bool twiStart();
bool twiWrite(unsigned char data);
unsigned char twiRead(bool acknowledge);
void twiStop();
unsigned char toBCD(unsigned char value);
unsigned char fromBCD(unsigned char value);
bool rtcReadTime(char *timestamp);
bool rtcSetTime(uint8_t seconds, uint8_t minutes, uint8_t hours, uint8_t day, uint8_t date, uint8_t month, uint8_t year);
void logEvent(const char *message);
void logTemperature();

// Initialize USART0 for timestamped Serial Monitor messages
void U0init(unsigned long U0baud) {
  unsigned long FCPU = 16000000UL;
  unsigned int tbaud = (FCPU / 16 / U0baud) - 1;
  *myUCSR0A = 0x20;
  *myUCSR0B = 0x18;
  *myUCSR0C = 0x06;
  *myUBRR0 = tbaud;
}

// Transmit one character through USART0
void U0putchar(unsigned char data) {
  while ((*myUCSR0A & TBE) == 0) {
  }
  *myUDR0 = data;
}

// Transmit a string through USART0
void U0putString(const char *str) {
  while (*str != '\0') {
    U0putchar(*str);
    str++;
  }
}

// Transmit an unsigned integer through USART0
void U0putNumber(unsigned int num) {
  if (num >= 10000) {
    U0putchar((num / 10000) + '0');
  }
  if (num >= 1000) {
    U0putchar(((num / 1000) % 10) + '0');
  }
  if (num >= 100) {
    U0putchar(((num / 100) % 10) + '0');
  }
  if (num >= 10) {
    U0putchar(((num / 10) % 10) + '0');
  }
  U0putchar((num % 10) + '0');
}

// Initialize the ADC for thermistor measurements on A0
void adc_init() {
  *my_ADCSRA |= 0x80;
  *my_ADCSRA &= ~0x20;
  *my_ADCSRA &= ~0x08;
  *my_ADCSRA = (*my_ADCSRA & ~0x07) | 0x07;
  *my_ADCSRB &= ~0x08;
  *my_ADCSRB &= ~0x07;
  *my_ADMUX &= ~0x80;
  *my_ADMUX |= 0x40;
  *my_ADMUX &= ~0x20;
  *my_ADMUX &= ~0x1F;
}

// Read one ADC channel using the hardware registers
unsigned int adc_read(unsigned char adc_channel_num) {
  adc_channel_num &= 0x0F;
  *my_ADMUX &= ~0x1F;
  *my_ADCSRB &= ~0x08;
  *my_ADMUX |= (adc_channel_num & 0x07);
  if (adc_channel_num >= 8) {
    *my_ADCSRB |= 0x08;
  }
  *my_ADCSRA |= 0x40;
  while ((*my_ADCSRA & 0x40) != 0) {
  }
  return *my_ADC_DATA;
}

// Convert the NTC thermistor resistance into Fahrenheit
float convertTemperature(unsigned int reading) {
  if (reading <= 2 || reading >= 1021) {
    return -999.0;
  }
  float resistance = SERIES_RESISTOR * ((float)reading / (1023.0 - reading));
  float steinhart = log(resistance / NOMINAL_RESISTANCE);
  steinhart /= BETA;
  steinhart += 1.0 / NOMINAL_TEMP_K;
  float temperatureC = (1.0 / steinhart) - 273.15;
  return temperatureC * 9.0 / 5.0 + 32.0;
}

// Read the thermistor and detect invalid measurements
void readTemperature() {
  adcValue = adc_read(0);
  currentTempF = convertTemperature(adcValue);
  thermistorFault = (currentTempF < MIN_VALID_TEMP || currentTempF > MAX_VALID_TEMP);
  sensorFault = thermistorFault || dhtFault;
  if (sensorFault && currentState != ERROR) {
    enterState(ERROR);
    logEvent("ERROR: Thermistor fault");
  }
}

// Configure DHT11 data pin D7 as input with an internal pull-up
void initializeDHT11() {
  *my_DDRH &= ~(1 << 4);
  *my_PORTH |= (1 << 4);
}

// Wait until the DHT11 data line reaches the requested level
bool waitDHTLevel(bool expectedHigh, unsigned long timeout) {
  unsigned long start = micros();
  while (((*my_PINH & (1 << 4)) != 0) != expectedHigh) {
    if (micros() - start >= timeout) {
      return false;
    }
  }
  return true;
}

// Read the DHT11 40-bit packet and verify its checksum
bool readDHT11(float &humidity, float &temperatureC) {
  uint8_t data[5] = {0, 0, 0, 0, 0};
  unsigned long start;
  unsigned long pulseStart;
  unsigned long pulseWidth;

  // Hold the data line low to request a DHT11 reading
  *my_DDRH |= (1 << 4);
  *my_PORTH &= ~(1 << 4);
  start = micros();
  while (micros() - start < 20000UL) {
  }

  // Release the data line and enable its pull-up
  *my_DDRH &= ~(1 << 4);
  *my_PORTH |= (1 << 4);

  // Verify the DHT11 response pulse sequence
  if (!waitDHTLevel(false, 120)) {
    return false;
  }
  if (!waitDHTLevel(true, 120)) {
    return false;
  }
  if (!waitDHTLevel(false, 120)) {
    return false;
  }

  // Read forty data bits from the DHT11
  for (int i = 0; i < 40; i++) {
    if (!waitDHTLevel(true, 120)) {
      return false;
    }
    pulseStart = micros();
    if (!waitDHTLevel(false, 120)) {
      return false;
    }
    pulseWidth = micros() - pulseStart;
    data[i / 8] <<= 1;
    if (pulseWidth > 40) {
      data[i / 8] |= 1;
    }
  }

  // Reject data when the checksum is invalid
  uint8_t checksum = (uint8_t)(data[0] + data[1] + data[2] + data[3]);
  if (checksum != data[4]) {
    return false;
  }

  // Decode DHT11 humidity and temperature fields
  humidity = data[0] + data[1] / 10.0;
  bool negativeTemperature = (data[2] & 0x80) != 0;
  uint8_t temperatureWhole = data[2] & 0x7F;
  temperatureC = temperatureWhole + data[3] / 10.0;
  if (negativeTemperature) {
    temperatureC = -temperatureC;
  }
  if (humidity < 0.0 || humidity > 100.0 || temperatureC < 0.0 || temperatureC > 50.0) {
    return false;
  }
  return true;
}

// Read DHT11 humidity and retain its temperature as a secondary reference
void readHumidity() {
  float newHumidity = 0.0;
  float newTemperatureC = 0.0;
  if (millis() - dhtPowerOnTime < DHT_STARTUP_TIME) {
    return;
  }
  if (readDHT11(newHumidity, newTemperatureC)) {
    currentHumidity = newHumidity;
    dhtTempC = newTemperatureC;
    humidityValid = true;
    dhtFailureCount = 0;
    dhtFault = false;
    sensorFault = thermistorFault;
    float dhtTempF = newTemperatureC * 9.0 / 5.0 + 32.0;
    bool readingsDisagree = fabs(dhtTempF - currentTempF) > 8.0;
    if (readingsDisagree && !temperatureMismatchActive) {
      logEvent("WARNING: NTC/DHT temperatures differ");
    }
    if (!readingsDisagree && temperatureMismatchActive) {
      logEvent("NTC/DHT readings agree again");
    }
    temperatureMismatchActive = readingsDisagree;
  } else {
    humidityValid = false;
    if (dhtFailureCount < 2) {
      dhtFailureCount++;
    }
    if (dhtFailureCount >= 2) {
      dhtFault = true;
      sensorFault = true;
      if (currentState != ERROR) {
        enterState(ERROR);
        logEvent("ERROR: DHT11 communication fault");
      }
    }
  }
}

// Configure the five buttons as inputs with internal pull-up resistors
void initializeButtons() {
  *my_DDRE &= ~((1 << 4) | (1 << 5) | (1 << 3));
  *my_PORTE |= (1 << 4) | (1 << 5) | (1 << 3);
  *my_DDRG &= ~(1 << 5);
  *my_PORTG |= (1 << 5);
  *my_DDRH &= ~(1 << 3);
  *my_PORTH |= (1 << 3);
}

// Configure the four state LEDs and motor direction outputs
void initializeLEDs() {
  *my_DDRC |= 0xFC;
  *my_PORTC &= 0x0F;
  *my_PORTC |= (1 << 3);
  *my_PORTC &= ~(1 << 2);
}

// Initialize the button debounce variables
void initializeButtonStates() {
  unsigned long now = millis();
  for (int i = 0; i < 4; i++) {
    buttons[i].rawState = true;
    buttons[i].stableState = true;
    buttons[i].pressed = false;
    buttons[i].lastChange = now;
  }
}

// Read the OFF, RESET, PLUS, and MINUS buttons from input registers
bool readButton(unsigned char index) {
  switch (index) {
    case 0:
      return ((*my_PINE & (1 << 5)) != 0);
    case 1:
      return ((*my_PING & (1 << 5)) != 0);
    case 2:
      return ((*my_PINE & (1 << 3)) != 0);
    case 3:
      return ((*my_PINH & (1 << 3)) != 0);
  }
  return true;
}

// Detect button presses and prevent contact bounce
void updateButtons() {
  unsigned long now = millis();
  for (int i = 0; i < 4; i++) {
    bool raw = readButton(i);
    if (raw != buttons[i].rawState) {
      buttons[i].rawState = raw;
      buttons[i].lastChange = now;
    }
    if (now - buttons[i].lastChange >= BUTTON_DEBOUNCE) {
      if (buttons[i].stableState != buttons[i].rawState) {
        buttons[i].stableState = buttons[i].rawState;
        if (buttons[i].stableState == false) {
          buttons[i].pressed = true;
        }
      }
    }
  }
}

// Return true once for each debounced button press
bool buttonPressed(unsigned char index) {
  if (buttons[index].pressed) {
    buttons[index].pressed = false;
    return true;
  }
  return false;
}

// Record that the interrupt-driven POWER button was pressed
void powerISR() {
  powerInterruptFlag = true;
}

// Debounce the POWER button before processing its action
void processPowerButton() {
  unsigned long now = millis();
  if (powerInterruptFlag) {
    noInterrupts();
    powerInterruptFlag = false;
    interrupts();
    powerDebouncePending = true;
    powerDebounceStart = now;
  }
  if (powerDebouncePending && now - powerDebounceStart >= BUTTON_DEBOUNCE) {
    powerDebouncePending = false;
    bool stillPressed = ((*my_PINE & (1 << 4)) == 0);
    bool cooldownPassed = (!powerAcceptedBefore || now - lastPowerAccepted >= 250UL);
    if (stillPressed && cooldownPassed) {
      lastPowerAccepted = now;
      powerAcceptedBefore = true;
      handlePowerAction();
    }
  }
}

// Start the thermostat or switch its operating mode
void handlePowerAction() {
  if (currentState == OFF) {
    desiredTempF = DEFAULT_SETPOINT;
    currentMode = AUTO;
    manualFanSpeed = 50;
    setFanSpeed(0);
    enterState(IDLE);
    logEvent("System powered ON");
    lastSensorTime = millis() - SENSOR_INTERVAL;
    lastDisplayTime = 0;
    lastLogTime = millis();
  } else if (currentState == ERROR) {
    logEvent("POWER ignored; RESET required");
  } else if (currentMode == AUTO) {
    currentMode = MANUAL;
    manualFanSpeed = 50;
    logEvent("MANUAL mode selected");
    updateControl();
    updateLCD();
  } else {
    currentMode = AUTO;
    setFanSpeed(0);
    enterState(IDLE);
    logEvent("AUTO mode selected");
    updateControl();
    updateLCD();
  }
}

// Configure Timer2 for PWM output on Mega D9
void initializeMotor() {
  *my_DDRH |= (1 << 6);
  *my_TCCR2A = 0x23;
  *my_TCCR2B = 0x04;
  *my_OCR2B = 0;
}

// Set the motor PWM duty cycle as a percentage
void setFanSpeed(int percent) {
  if (percent < 0) {
    percent = 0;
  }
  if (percent > 100) {
    percent = 100;
  }
  if (percent == appliedFanSpeed) {
    return;
  }
  int oldSpeed = appliedFanSpeed;
  appliedFanSpeed = percent;
  unsigned char pwmValue = (unsigned char)((percent * 255UL) / 100UL);
  if (percent > 0) {
    *my_PORTC |= (1 << 3);
    *my_PORTC &= ~(1 << 2);
  }
  *my_OCR2B = pwmValue;
  if (oldSpeed == 0 && percent > 0) {
    logEvent("Fan ON");
  } else if (oldSpeed > 0 && percent == 0) {
    logEvent("Fan OFF");
  }
}

// Illuminate only the LED corresponding to the current state
void updateLEDs() {
  *my_PORTC &= 0x0F;
  if (currentState == OFF) {
    *my_PORTC |= (1 << 7);
  } else if (currentState == IDLE) {
    *my_PORTC |= (1 << 6);
  } else if (currentState == ACTIVE) {
    *my_PORTC |= (1 << 5);
  } else if (currentState == ERROR) {
    *my_PORTC |= (1 << 4);
  }
}

// Change system state, update its LED, and record the transition
void enterState(SystemState newState) {
  if (currentState == newState) {
    updateLEDs();
    updateLCD();
    return;
  }
  if (newState == OFF || newState == ERROR) {
    setFanSpeed(0);
  }
  currentState = newState;
  updateLEDs();
  if (newState == OFF) {
    logEvent("OFF state entered");
  } else if (newState == IDLE) {
    logEvent("IDLE state entered");
  } else if (newState == ACTIVE) {
    logEvent("ACTIVE state entered");
  } else if (newState == ERROR) {
    logEvent("ERROR state entered");
  }
  updateLCD();
}

// Apply automatic temperature control or manual fan speed
void updateControl() {
  if (currentState == OFF || currentState == ERROR) {
    setFanSpeed(0);
    return;
  }
  if (sensorFault) {
    enterState(ERROR);
    return;
  }
  if (currentMode == AUTO) {
    if (currentState == IDLE && currentTempF >= desiredTempF + HYSTERESIS) {
      enterState(ACTIVE);
    } else if (currentState == ACTIVE && currentTempF <= desiredTempF) {
      enterState(IDLE);
    }
    if (currentState == ACTIVE) {
      int speed = 50;
      float difference = currentTempF - (desiredTempF + HYSTERESIS);
      speed += (int)(difference * 10.0);
      if (speed > 100) {
        speed = 100;
      }
      if (speed < 50) {
        speed = 50;
      }
      setFanSpeed(speed);
    } else {
      setFanSpeed(0);
    }
  } else {
    if (manualFanSpeed > 0) {
      enterState(ACTIVE);
      setFanSpeed(manualFanSpeed);
    } else {
      enterState(IDLE);
      setFanSpeed(0);
    }
  }
}

// Wait for a specified number of microseconds without using delay()
void lcdWait(unsigned long microseconds) {
  unsigned long start = micros();
  while (micros() - start < microseconds) {
  }
}

// Pulse the LCD enable line to latch a nibble
void lcdPulseEnable() {
  *my_PORTA |= (1 << 5);
  lcdWait(1);
  *my_PORTA &= ~(1 << 5);
  lcdWait(1);
}

// Send four data bits to the LCD through Port A
void lcdWriteNibble(uint8_t nibble) {
  *my_PORTA = (*my_PORTA & 0xF0) | (nibble & 0x0F);
  lcdPulseEnable();
}

// Send a command or character to the LCD in four-bit mode
void lcdSend(uint8_t value, bool dataMode) {
  if (dataMode) {
    *my_PORTA |= (1 << 4);
  } else {
    *my_PORTA &= ~(1 << 4);
  }
  lcdWriteNibble(value >> 4);
  lcdWriteNibble(value & 0x0F);
  lcdWait(50);
}

// Send an LCD instruction
void lcdCommand(uint8_t command) {
  lcdSend(command, false);
  if (command == 0x01 || command == 0x02) {
    lcdWait(2000);
  }
}

// Send one character to the LCD
void lcdData(uint8_t data) {
  lcdSend(data, true);
}

// Select one of the two LCD rows and a character position
void lcdSetCursor(uint8_t column, uint8_t row) {
  uint8_t address = (row == 0) ? 0x00 : 0x40;
  lcdCommand(0x80 | (address + column));
}

// Initialize the LCD using its four-bit interface
void initializeLCD() {
  *my_DDRA |= 0x3F;
  *my_PORTA &= ~0x30;
  lcdWait(50000);
  lcdWriteNibble(0x03);
  lcdWait(5000);
  lcdWriteNibble(0x03);
  lcdWait(150);
  lcdWriteNibble(0x03);
  lcdWait(150);
  lcdWriteNibble(0x02);
  lcdWait(150);
  lcdCommand(0x28);
  lcdCommand(0x0C);
  lcdCommand(0x06);
  lcdCommand(0x01);
}

// Print a message and clear unused positions on one LCD row
void lcdPrint16(uint8_t row, const char *message) {
  lcdSetCursor(0, row);
  uint8_t i = 0;
  while (i < 16 && message[i] != '\0') {
    lcdData((uint8_t)message[i]);
    i++;
  }
  while (i < 16) {
    lcdData(' ');
    i++;
  }
}

// Display thermistor temperature, humidity, mode, and secondary DHT temperature
void updateLCD() {
  char line1[17];
  char line2[17];
  int displayedTemp = (int)(currentTempF + 0.5);
  if (currentState == OFF) {
    lcdPrint16(0, "SYSTEM OFF");
    lcdPrint16(1, "P=ON O=OFF RST");
    return;
  }
  if (currentState == ERROR) {
    lcdPrint16(0, "ERROR: SENSOR");
    lcdPrint16(1, "CHECK NTC/DHT");
    return;
  }
  if (currentMode == AUTO) {
    if (humidityValid) {
      snprintf(line1, sizeof(line1), "T%3dF A H%02d S%2dF", displayedTemp, (int)(currentHumidity + 0.5), (int)desiredTempF);
    } else {
      snprintf(line1, sizeof(line1), "T%3dF A H-- S%2dF", displayedTemp, (int)desiredTempF);
    }
  } else {
    if (humidityValid) {
      snprintf(line1, sizeof(line1), "T%3dF M H%02d %3d%%", displayedTemp, (int)(currentHumidity + 0.5), manualFanSpeed);
    } else {
      snprintf(line1, sizeof(line1), "T%3dF M H-- %3d%%", displayedTemp, manualFanSpeed);
    }
  }
  lcdPrint16(0, line1);
  unsigned long page = (millis() / 3000UL) % 4;
  if (page == 0) {
    snprintf(line2, sizeof(line2), "STATE: %s", currentState == IDLE ? "IDLE" : "ACTIVE");
  } else if (page == 1) {
    if (humidityValid) {
      int dhtRounded = (int)(dhtTempC + 0.5);
      snprintf(line2, sizeof(line2), "DHT TEMP: %dC", dhtRounded);
    } else {
      snprintf(line2, sizeof(line2), "DHT: WAIT/ERROR");
    }
  } else if (page == 2) {
    snprintf(line2, sizeof(line2), "P=MODE O=OFF");
  } else {
    snprintf(line2, sizeof(line2), "R=RESET +/-=SET");
  }
  lcdPrint16(1, line2);
}

// Initialize the I2C interface for the DS1307 RTC
void initializeRTC() {
  *my_TWSR = 0x00;
  *my_TWBR = 72;
  *my_TWCR = 0x04;
}

// Wait for an I2C operation to complete
bool twiWait() {
  unsigned long start = micros();
  while ((*my_TWCR & 0x80) == 0) {
    if (micros() - start > 3000UL) {
      return false;
    }
  }
  return true;
}

// Send an I2C START or repeated START condition
bool twiStart() {
  *my_TWCR = 0xA4;
  if (!twiWait()) {
    return false;
  }
  uint8_t status = *my_TWSR & 0xF8;
  return (status == 0x08 || status == 0x10);
}

// Transmit one byte through I2C
bool twiWrite(unsigned char data) {
  *my_TWDR = data;
  *my_TWCR = 0x84;
  if (!twiWait()) {
    return false;
  }
  uint8_t status = *my_TWSR & 0xF8;
  return (status == 0x18 || status == 0x28 || status == 0x40);
}

// Receive one byte through I2C
unsigned char twiRead(bool acknowledge) {
  if (acknowledge) {
    *my_TWCR = 0xC4;
  } else {
    *my_TWCR = 0x84;
  }
  if (!twiWait()) {
    return 0xFF;
  }
  return *my_TWDR;
}

// Send an I2C STOP condition
void twiStop() {
  *my_TWCR = 0x94;
}

// Convert a decimal number into binary-coded decimal
unsigned char toBCD(unsigned char value) {
  return ((value / 10) << 4) | (value % 10);
}

// Convert binary-coded decimal into a decimal number
unsigned char fromBCD(unsigned char value) {
  return ((value >> 4) * 10) + (value & 0x0F);
}

// Read the DS1307 clock and format the time as HH:MM:SS
bool rtcReadTime(char *timestamp) {
  if (!twiStart()) {
    twiStop();
    return false;
  }
  if (!twiWrite(0xD0)) {
    twiStop();
    return false;
  }
  if (!twiWrite(0x00)) {
    twiStop();
    return false;
  }
  if (!twiStart()) {
    twiStop();
    return false;
  }
  if (!twiWrite(0xD1)) {
    twiStop();
    return false;
  }
  uint8_t secondsRaw = twiRead(true);
  uint8_t minutesRaw = twiRead(true);
  uint8_t hoursRaw = twiRead(false);
  twiStop();
  if ((secondsRaw & 0x80) != 0 || secondsRaw == 0xFF || minutesRaw == 0xFF || hoursRaw == 0xFF) {
    return false;
  }
  uint8_t seconds = fromBCD(secondsRaw & 0x7F);
  uint8_t minutes = fromBCD(minutesRaw & 0x7F);
  uint8_t hours;
  if (hoursRaw & 0x40) {
    bool pm = (hoursRaw & 0x20) != 0;
    hours = fromBCD(hoursRaw & 0x1F);
    if (hours == 12) {
      hours = 0;
    }
    if (pm) {
      hours += 12;
    }
  } else {
    hours = fromBCD(hoursRaw & 0x3F);
  }
  if (seconds > 59 || minutes > 59 || hours > 23) {
    return false;
  }
  timestamp[0] = '0' + hours / 10;
  timestamp[1] = '0' + hours % 10;
  timestamp[2] = ':';
  timestamp[3] = '0' + minutes / 10;
  timestamp[4] = '0' + minutes % 10;
  timestamp[5] = ':';
  timestamp[6] = '0' + seconds / 10;
  timestamp[7] = '0' + seconds % 10;
  timestamp[8] = '\0';
  return true;
}

// Set the RTC once during initial setup
bool rtcSetTime(uint8_t seconds, uint8_t minutes, uint8_t hours, uint8_t day, uint8_t date, uint8_t month, uint8_t year) {
  if (!twiStart()) {
    twiStop();
    return false;
  }
  if (!twiWrite(0xD0)) {
    twiStop();
    return false;
  }
  if (!twiWrite(0x00)) {
    twiStop();
    return false;
  }
  if (!twiWrite(toBCD(seconds)) || !twiWrite(toBCD(minutes)) || !twiWrite(toBCD(hours)) || !twiWrite(toBCD(day)) || !twiWrite(toBCD(date)) || !twiWrite(toBCD(month)) || !twiWrite(toBCD(year))) {
    twiStop();
    return false;
  }
  twiStop();
  return true;
}

// Print an event with its RTC timestamp
void logEvent(const char *message) {
  char timestamp[9];
  if (rtcAvailable && rtcReadTime(timestamp)) {
    U0putString(timestamp);
  } else {
    U0putString("NO-RTC");
  }
  U0putString(" - ");
  U0putString(message);
  U0putchar('\r');
  U0putchar('\n');
}

// Print both sensor temperatures and humidity once per minute
void logTemperature() {
  char timestamp[9];
  if (rtcAvailable && rtcReadTime(timestamp)) {
    U0putString(timestamp);
  } else {
    U0putString("NO-RTC");
  }
  U0putString(" - NTC: ");
  int ntcTenths = (int)(currentTempF * 10.0 + 0.5);
  U0putNumber(ntcTenths / 10);
  U0putchar('.');
  U0putNumber(ntcTenths % 10);
  U0putString("F, DHT: ");
  if (humidityValid) {
    int dhtTenths = (int)(dhtTempC * 10.0 + 0.5);
    U0putNumber(dhtTenths / 10);
    U0putchar('.');
    U0putNumber(dhtTenths % 10);
    U0putString("C, RH: ");
    U0putNumber((unsigned int)(currentHumidity + 0.5));
    U0putString("%");
  } else {
    U0putString("unavailable");
  }
  U0putString(", Mode: ");
  U0putString(currentMode == AUTO ? "AUTO" : "MANUAL");
  U0putString(", Fan: ");
  U0putNumber((unsigned int)appliedFanSpeed);
  U0putString("%");
  U0putchar('\r');
  U0putchar('\n');
}

// Reset the setpoint, mode, fan, and sensor fault counters
void resetSystem() {
  if (currentState == OFF) {
    return;
  }
  logEvent("RESET button pressed");
  desiredTempF = DEFAULT_SETPOINT;
  currentMode = AUTO;
  manualFanSpeed = 50;
  thermistorFault = false;
  dhtFault = false;
  sensorFault = false;
  dhtFailureCount = 0;
  humidityValid = false;
  temperatureMismatchActive = false;
  setFanSpeed(0);
  enterState(IDLE);
  readTemperature();
  lastSensorTime = millis();
  lastDisplayTime = 0;
  lastLogTime = millis();
  lastDHTReadTime = millis();
}

// Process OFF, RESET, PLUS, and MINUS button presses
void processButtons() {
  updateButtons();
  if (buttonPressed(0)) {
    logEvent("OFF button pressed");
    setFanSpeed(0);
    enterState(OFF);
    return;
  }
  if (buttonPressed(1)) {
    resetSystem();
    return;
  }
  if (currentState == OFF || currentState == ERROR) {
    return;
  }
  if (buttonPressed(2)) {
    if (currentMode == AUTO) {
      desiredTempF += 1.0;
      if (desiredTempF > MAX_SETPOINT) {
        desiredTempF = MAX_SETPOINT;
      }
      logEvent("Temperature setpoint increased");
    } else {
      manualFanSpeed += 10;
      if (manualFanSpeed > 100) {
        manualFanSpeed = 100;
      }
      logEvent("Manual fan speed increased");
    }
    updateControl();
    updateLCD();
  }
  if (buttonPressed(3)) {
    if (currentMode == AUTO) {
      desiredTempF -= 1.0;
      if (desiredTempF < MIN_SETPOINT) {
        desiredTempF = MIN_SETPOINT;
      }
      logEvent("Temperature setpoint decreased");
    } else {
      manualFanSpeed -= 10;
      if (manualFanSpeed < 0) {
        manualFanSpeed = 0;
      }
      logEvent("Manual fan speed decreased");
    }
    updateControl();
    updateLCD();
  }
}

// Initialize all inputs, sensors, displays, and outputs
void setup() {
  U0init(9600);
  adc_init();
  initializeButtons();
  initializeLEDs();
  initializeDHT11();
  initializeMotor();
  initializeLCD();
  initializeRTC();
  dhtPowerOnTime = millis();
  rtcAvailable = false;
  if (SET_RTC_ON_THIS_UPLOAD) {
    rtcSetTime(RTC_SET_SECOND, RTC_SET_MINUTE, RTC_SET_HOUR, RTC_SET_WEEKDAY, RTC_SET_DATE, RTC_SET_MONTH, RTC_SET_YEAR);
  }
  char initialTime[9];
  rtcAvailable = rtcReadTime(initialTime);
  initializeButtonStates();
  currentState = OFF;
  currentMode = AUTO;
  desiredTempF = DEFAULT_SETPOINT;
  manualFanSpeed = 50;
  appliedFanSpeed = 0;
  setFanSpeed(0);
  updateLEDs();
  lcdPrint16(0, "SYSTEM OFF");
  lcdPrint16(1, "P=ON O=OFF RST");
  logEvent("Thermostat initialized");
  attachInterrupt(0, powerISR, FALLING);
}

// Monitor inputs, sensors, control outputs, display, and event logs
void loop() {
  unsigned long now = millis();
  processPowerButton();
  processButtons();
  if (currentState == OFF) {
    return;
  }
  if (currentState == ERROR) {
    return;
  }
  if (now - lastSensorTime >= SENSOR_INTERVAL) {
    lastSensorTime = now;
    readTemperature();
    if (currentState == ERROR) {
      return;
    }
    updateControl();
  }
  if (now - dhtPowerOnTime >= DHT_STARTUP_TIME && now - lastDHTReadTime >= DHT_INTERVAL) {
    lastDHTReadTime = now;
    readHumidity();
    if (currentState == ERROR) {
      return;
    }
  }
  if (now - lastDisplayTime >= DISPLAY_INTERVAL) {
    lastDisplayTime = now;
    updateLCD();
  }
  if (now - lastLogTime >= LOG_INTERVAL) {
    lastLogTime = now;
    logTemperature();
  }
  updateControl();
}
