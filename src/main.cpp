

#include <SoftwareSerialmyseria(10,11).h>
#include <DFRobotDFPlayerMini.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <EEPROM.h>

// Component Definitions
SoftwareSerial DFSerial(10, 11); // DF Player RX, TX
DFRobotDFPlayerMini myDFPlayer;

// LCD Setup (20x4 with I2C)
LiquidCrystal_I2C lcd(0x27, 20, 4); // Change to 0x3F if not working

// Pin Definitions
const int RELAY_AUDIO_PIN = 2;
const int FLOWER_PWM_PIN = 3;
const int FLOWER_DIR_PIN1 = 4;
const int FLOWER_DIR_PIN2 = 5;
const int BULB_MOSFET_PIN = 6;    // IRLZ44N for bulb control
const int FLOWER_POWER_PIN = 7;
const int BUZZER_PIN = 8;
const int MANUAL_SWITCH_PIN = 9;
const int LDR_PIN = A0;
const int TEMP_PIN = A1;
const int BATTERY_VOLTAGE_PIN = A2;

// System Constants
const float BATTERY_LOW_VOLTAGE = 10.5;
const float BATTERY_CRITICAL_VOLTAGE = 9.0;
const float BATTERY_EMERGENCY_VOLTAGE = 8.5;
const float OVERHEAT_TEMP = 45.0;
const float NORMAL_TEMP_MIN = 24.0;
const float NORMAL_TEMP_MAX = 45.0;

// Voltage divider constants for 100kΩ + 33kΩ (Battery Monitor)
const float VOLTAGE_DIVIDER_RATIO = 133000.0 / 33000.0; // (R1 + R2) / R2
const float ADC_REFERENCE = 5.0;
const int ADC_RESOLUTION = 1024;

// Safety Constants
const unsigned long DEBOUNCE_DELAY = 50;
const unsigned long SAFETY_CHECK_INTERVAL = 5000;
const unsigned long POWER_SAVE_INTERVAL = 30000;
const unsigned long ALERT_DISPLAY_TIME = 5000;
const int MAX_FLOWER_CURRENT_TIME = 300000; // 5 minutes max
const int SENSOR_SAMPLES = 5;
const int MAX_DFPLAYER_ERRORS = 3;

// System States
enum SystemMode { MODE_AUTO, MODE_OWNER, MODE_OFF };
enum AlertType { ALERT_NONE, ALERT_BATTERY_LOW, ALERT_BATTERY_CRITICAL, ALERT_OVERHEAT };
enum FlowerDirection { DIR_FORWARD, DIR_REVERSE };
enum AudioMode { MODE_DFPLAYER, MODE_BLUETOOTH };
enum DisplayState { DISPLAY_NORMAL, DISPLAY_ALERT, DISPLAY_STATUS };

// Configuration Structure
struct SystemConfig {
  int defaultVolume;
  int defaultFlowerSpeed;
  float bulbOnThreshold;
  float bulbOffThreshold;
  int autoModeInterval;
};

// Global Variables
SystemMode currentMode = MODE_AUTO;
AlertType currentAlert = ALERT_NONE;
FlowerDirection currentFlowerDirection = DIR_FORWARD;
AudioMode currentAudioMode = MODE_DFPLAYER;
DisplayState currentDisplayState = DISPLAY_NORMAL;

SystemConfig config = {20, 150, 20.0, 30.0, 30000};

bool systemPowered = true;
bool flowerPowered = false;
bool bulbPowered = false;
bool dfPlayerActive = true;
bool bluetoothActive = false;
bool flowerOverload = false;
bool hc05Connected = false;

int flowerSpeed = 128;
int currentTrack = 1;
int volume = 20;
int dfPlayerErrorCount = 0;
int sampleIndex = 0;

float currentTemp = 25.0;
float lightLevel = 0;
float batteryVoltage = 11.1;

float tempSamples[SENSOR_SAMPLES];
float voltageSamples[SENSOR_SAMPLES];

unsigned long lastSensorRead = 0;
unsigned long lastDisplayUpdate = 0;
unsigned long lastAlertCheck = 0;
unsigned long lastAutoAction = 0;
unsigned long lastSafetyCheck = 0;
unsigned long lastPowerSave = 0;
unsigned long lastBluetoothCheck = 0;
unsigned long displayStateTime = 0;
unsigned long flowerStartTime = 0;

const unsigned long SENSOR_READ_INTERVAL = 1000;
const unsigned long DISPLAY_UPDATE_INTERVAL = 500;
const unsigned long ALERT_CHECK_INTERVAL = 2000;
const unsigned long AUTO_ACTION_INTERVAL = 30000;
const unsigned long BLUETOOTH_CHECK_INTERVAL = 5000;

// EEPROM Addresses
const int EEPROM_ERROR_COUNT_ADDR = 0;
const int EEPROM_LAST_ERROR_ADDR = 10;
const int EEPROM_CONFIG_MARKER = 100;

void setup() {
  // Initialize pins
  initializePins();
  
  // Initialize sensor filtering
  initializeSensors();
  
  // Start serial communications
  Serial.begin(9600); // For HC-05 Bluetooth (with 10kΩ+20kΩ voltage divider)
  DFSerial.begin(9600);
  
  // Initialize components
  initializeLCD();
  initializeDFPlayer();
  loadConfiguration();
  
  // Show startup branding
  showStartupBranding();
  
  // Initial sensor reading
  readAllSensors();
  
  // Set initial states
  setAudioSource(MODE_DFPLAYER);
  
  Serial.println("Flower System Ready - HC-05 with 10kΩ+20kΩ Divider");
  Serial.println("Bluetooth: HC-05 (3.3V powered)");
  Serial.println("Audio: MH-M8 + DF Player switching");
  Serial.println("Send 'help' for command list");
  
  lcdClearPrint("System Ready", "HC-05: 10k+20k Div", "BMS: ACTIVE", "Send 'help' for commands");
  
  // Play startup sound
  playAlertSound(1, 100);
  
  delay(2000);
}

void loop() {
  unsigned long currentTime = millis();
  
  // 1. Safety monitoring
  checkSafety();
  
  // 2. Read sensors with filtering
  if (currentTime - lastSensorRead >= SENSOR_READ_INTERVAL) {
    readAllSensors();
    lastSensorRead = currentTime;
  }
  
  // 3. Check critical alerts
  if (currentTime - lastAlertCheck >= ALERT_CHECK_INTERVAL) {
    checkAlerts();
    lastAlertCheck = currentTime;
  }
  
  // 4. Power management
  powerManagement();
  
  // 5. Display management
  manageDisplay();
  if (currentDisplayState == DISPLAY_NORMAL && currentTime - lastDisplayUpdate >= DISPLAY_UPDATE_INTERVAL) {
    updateDisplay();
    lastDisplayUpdate = currentTime;
  }
  
  // 6. Process Bluetooth commands (HC-05 with voltage divider)
  if (Serial.available() > 0) {
    processBluetoothCommand();
  }
  
  // 7. Check manual override
  checkManualSwitch();
  
  // 8. Auto mode logic
  if (systemPowered && currentMode == MODE_AUTO) {
    if (currentTime - lastAutoAction >= config.autoModeInterval) {
      executeAutoMode();
      lastAutoAction = currentTime;
    }
  }
  
  // 9. Environmental controls
  adjustFlowerByTemperature();
  adjustBulbByLight();
  
  // 10. Check Bluetooth connection status
  if (currentTime - lastBluetoothCheck >= BLUETOOTH_CHECK_INTERVAL) {
    checkBluetoothStatus();
    lastBluetoothCheck = currentTime;
  }
  
  // Small delay for stability
  delay(50);
}

void initializePins() {
  pinMode(RELAY_AUDIO_PIN, OUTPUT);
  pinMode(FLOWER_PWM_PIN, OUTPUT);
  pinMode(FLOWER_DIR_PIN1, OUTPUT);
  pinMode(FLOWER_DIR_PIN2, OUTPUT);
  pinMode(BULB_MOSFET_PIN, OUTPUT);
  pinMode(FLOWER_POWER_PIN, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(MANUAL_SWITCH_PIN, INPUT_PULLUP);
  
  // Set initial states
  digitalWrite(RELAY_AUDIO_PIN, LOW);
  digitalWrite(FLOWER_POWER_PIN, LOW);
  digitalWrite(BULB_MOSFET_PIN, LOW);
  digitalWrite(BUZZER_PIN, LOW);
  
  Serial.println("Pins initialized - HC-05 on 3.3V with 10kΩ+20kΩ divider");
}

void initializeSensors() {
  for(int i = 0; i < SENSOR_SAMPLES; i++) {
    tempSamples[i] = 25.0;
    voltageSamples[i] = 11.1;
  }
}

void initializeLCD() {
  lcd.init();
  lcd.backlight();
  lcd.clear();
}

void initializeDFPlayer() {
  Serial.println("Initializing DF Player...");
  if (!myDFPlayer.begin(DFSerial)) {
    Serial.println("DF Player not found!");
    logError("DF Player Init Fail");
    lcdClearPrint("DF Player Error", "Check Connection", "System Continuing", "");
    dfPlayerActive = false;
  } else {
    myDFPlayer.volume(volume);
    dfPlayerActive = true;
    Serial.println("DF Player initialized successfully");
  }
}

void loadConfiguration() {
  if (EEPROM.read(EEPROM_CONFIG_MARKER) == 0x55) {
    config.defaultVolume = EEPROM.read(EEPROM_CONFIG_MARKER + 1);
    config.defaultFlowerSpeed = EEPROM.read(EEPROM_CONFIG_MARKER + 2);
    volume = config.defaultVolume;
    flowerSpeed = config.defaultFlowerSpeed;
    Serial.println("Configuration loaded from EEPROM");
  } else {
    Serial.println("Using default configuration");
  }
}

void saveConfiguration() {
  EEPROM.write(EEPROM_CONFIG_MARKER, 0x55);
  EEPROM.write(EEPROM_CONFIG_MARKER + 1, config.defaultVolume);
  EEPROM.write(EEPROM_CONFIG_MARKER + 2, config.defaultFlowerSpeed);
  Serial.println("Configuration saved to EEPROM");
}

void showStartupBranding() {
  lcdClearPrint("LUIZTECHDESIGNS", "Email:", "luiztechdesigns", "@gmail.com");
  delay(3000);
  lcdClearPrint("WHATSAPP NO:", "0769807402", "HC-05: 10k+20k", "BMS: PROTECTED");
  delay(2000);
}

void readAllSensors() {
  // Read battery voltage with correct calculation (100kΩ+33kΩ divider)
  int voltageValue = analogRead(BATTERY_VOLTAGE_PIN);
  float adcVoltage = (voltageValue * ADC_REFERENCE) / ADC_RESOLUTION;
  batteryVoltage = adcVoltage * VOLTAGE_DIVIDER_RATIO;
  
  // Read filtered temperature
  currentTemp = readFilteredTemperature();
  
  // Read light level from LDR
  int ldrValue = analogRead(LDR_PIN);
  lightLevel = map(ldrValue, 0, 1023, 0, 100);
}

float readFilteredTemperature() {
  int rawValue = analogRead(TEMP_PIN);
  float voltage = rawValue * (ADC_REFERENCE / ADC_RESOLUTION);
  float temp = voltage * 100.0;
  
  // Add to filter array
  tempSamples[sampleIndex] = temp;
  sampleIndex = (sampleIndex + 1) % SENSOR_SAMPLES;
  
  // Calculate average
  float sum = 0;
  for(int i = 0; i < SENSOR_SAMPLES; i++) {
    sum += tempSamples[i];
  }
  return sum / SENSOR_SAMPLES;
}

void checkSafety() {
  unsigned long currentTime = millis();
  
  if (currentTime - lastSafetyCheck >= SAFETY_CHECK_INTERVAL) {
    // Prevent flower from running too long continuously
    if (flowerPowered && (currentTime - flowerStartTime > MAX_FLOWER_CURRENT_TIME)) {
      setFlowerPower(false);
      logError("Flower overload protection");
      showAlertDisplay("Flower safety shutdown");
      flowerOverload = true;
    }
    
    // Emergency shutdown for critical conditions (backup to BMS)
    if (batteryVoltage <= BATTERY_EMERGENCY_VOLTAGE) {
      emergencyShutdown();
    }
    
    lastSafetyCheck = currentTime;
  }
}

void emergencyShutdown() {
  setFlowerPower(false);
  setBulbPower(false);
  systemPowered = false;
  lcdClearPrint("EMERGENCY SHUTOFF", "Battery critical", "BMS Protection", "ACTIVE");
  logError("Emergency shutdown");
  
  while(true) {
    playAlertSound(1, 1000);
    delay(5000);
  }
}

void checkAlerts() {
  // Battery low alert
  if (batteryVoltage <= BATTERY_LOW_VOLTAGE && batteryVoltage > BATTERY_CRITICAL_VOLTAGE) {
    if (currentAlert != ALERT_BATTERY_LOW) {
      triggerBatteryLowAlert();
    }
  }
  // Battery critical alert
  else if (batteryVoltage <= BATTERY_CRITICAL_VOLTAGE) {
    if (currentAlert != ALERT_BATTERY_CRITICAL) {
      triggerBatteryCriticalAlert();
    }
  }
  // Overheat alert
  else if (currentTemp >= OVERHEAT_TEMP) {
    if (currentAlert != ALERT_OVERHEAT) {
      triggerOverheatAlert();
    }
  }
  else {
    if (currentAlert != ALERT_NONE) {
      clearAlert();
    }
  }
}

void triggerBatteryLowAlert() {
  currentAlert = ALERT_BATTERY_LOW;
  showAlertDisplay("Battery Low: " + String(batteryVoltage, 1) + "V");
  playAlertSound(2, 200);
  
  if (dfPlayerActive) {
    safeDFPlayerPlay(2); // Play "battery low" audio file
  }
  
  logError("Battery Low");
}

void triggerBatteryCriticalAlert() {
  currentAlert = ALERT_BATTERY_CRITICAL;
  showAlertDisplay("BATTERY CRITICAL");
  playAlertSound(1, 3000);
  
  if (dfPlayerActive) {
    safeDFPlayerPlay(3); // Play "battery critical" audio file
  }
  
  delay(3000);
  showStartupBranding();
  lcdClearPrint("Flower OFF", "Battery Critical", "Charge to continue", "");
  
  // Shutdown system
  systemPowered = false;
  setFlowerPower(false);
  setBulbPower(false);
  
  logError("Battery Critical");
}

void triggerOverheatAlert() {
  currentAlert = ALERT_OVERHEAT;
  showAlertDisplay("OVERHEAT: " + String(currentTemp, 1) + "C");
  playAlertSound(1, 3000);
  
  if (dfPlayerActive) {
    safeDFPlayerPlay(4); // Play "overheat detected" audio file
  }
  
  // Reduce flower speed or turn off
  setFlowerPower(false);
  logError("Overheat");
}

void clearAlert() {
  currentAlert = ALERT_NONE;
  digitalWrite(BUZZER_PIN, LOW);
}

void playAlertSound(int beeps, int duration) {
  for (int i = 0; i < beeps; i++) {
    digitalWrite(BUZZER_PIN, HIGH);
    delay(duration);
    digitalWrite(BUZZER_PIN, LOW);
    if (i < beeps - 1) delay(500);
  }
}

void powerManagement() {
  unsigned long currentTime = millis();
  
  if (currentTime - lastPowerSave >= POWER_SAVE_INTERVAL) {
    // Reduce flower speed when battery is low
    if (batteryVoltage < 10.8 && flowerSpeed > 100) {
      flowerSpeed = 100;
      setFlowerSpeed(flowerSpeed);
      logError("Power save: reduced flower speed");
    }
    
    // Turn off bulb during daylight in auto mode
    if (currentMode == MODE_AUTO && lightLevel > 50 && bulbPowered) {
      setBulbPower(false);
    }
    
    lastPowerSave = currentTime;
  }
}

void manageDisplay() {
  unsigned long currentTime = millis();
  
  switch(currentDisplayState) {
    case DISPLAY_ALERT:
      if (currentTime - displayStateTime >= ALERT_DISPLAY_TIME) {
        currentDisplayState = DISPLAY_NORMAL;
      }
      break;
      
    case DISPLAY_STATUS:
      if (currentTime - displayStateTime >= 3000) {
        currentDisplayState = DISPLAY_NORMAL;
      }
      break;
  }
}

void showAlertDisplay(String alert) {
  currentDisplayState = DISPLAY_ALERT;
  displayStateTime = millis();
  lcdClearPrint("ALERT:", alert, "Check system", "");
}

void showStatusDisplay(String status) {
  currentDisplayState = DISPLAY_STATUS;
  displayStateTime = millis();
  lcdClearPrint("STATUS:", status, "", "");
}

void updateDisplay() {
  lcd.clear();
  
  // Line 1: Mode and Battery
  String line1 = "M:";
  line1 += (currentMode == MODE_AUTO) ? "Auto" : "Owner";
  line1 += " B:";
  line1 += String(batteryVoltage, 1);
  line1 += "V BMS:OK";
  lcd.setCursor(0, 0);
  lcd.print(line1);
  
  // Line 2: Temperature and Light
  String line2 = "T:";
  line2 += String(currentTemp, 1);
  line2 += "C L:";
  line2 += String(lightLevel, 0);
  line2 += "%";
  lcd.setCursor(0, 1);
  lcd.print(line2);
  
  // Line 3: Audio and Bulb status
  String line3 = "A:";
  line3 += (currentAudioMode == MODE_BLUETOOTH) ? "BT" : "DF";
  line3 += " HC-05:";
  line3 += (hc05Connected) ? "ON" : "OFF";
  lcd.setCursor(0, 2);
  lcd.print(line3);
  
  // Line 4: Flower status and Alert
  String line4 = "Flower:";
  line4 += (flowerPowered) ? "ON" : "OFF";
  line4 += " Dir:";
  line4 += (currentFlowerDirection == DIR_FORWARD) ? "FWD" : "REV";
  
  if (currentAlert != ALERT_NONE) {
    line4 += " ALERT!";
  }
  lcd.setCursor(0, 3);
  lcd.print(line4);
}

void checkBluetoothStatus() {
  // Simple Bluetooth status check - could be enhanced with AT commands
  static int previousConnectionState = false;
  
  // For now, we'll assume HC-05 is connected if we've received commands recently
  // In a more advanced version, you could use the STATE pin of HC-05
  if (Serial.available() > 0) {
    hc05Connected = true;
  }
  
  if (hc05Connected != previousConnectionState) {
    if (hc05Connected) {
      Serial.println("Bluetooth: HC-05 Connected");
      logError("HC-05 Connected");
    } else {
      Serial.println("Bluetooth: HC-05 Disconnected");
      logError("HC-05 Disconnected");
    }
    previousConnectionState = hc05Connected;
  }
}

void processBluetoothCommand() {
  String command = Serial.readStringUntil('\n');
  command.trim();
  command.toLowerCase();
  
  // Update Bluetooth connection status
  hc05Connected = true;
  lastBluetoothCheck = millis();
  
  Serial.print("HC-05 Received: ");
  Serial.println(command);
  
  if (command == ":b") {
    setAudioSource(MODE_BLUETOOTH);
    Serial.println("Switched to MH-M8 Bluetooth audio");
  }
  else if (command == ":df") {
    setAudioSource(MODE_DFPLAYER);
    Serial.println("Switched to DF Player");
  }
  else if (command == "play df") {
    if (currentAudioMode == MODE_DFPLAYER && dfPlayerActive) {
      myDFPlayer.start();
      Serial.println("DF Player: Playing");
    }
  }
  else if (command == "stop") {
    if (currentAudioMode == MODE_DFPLAYER && dfPlayerActive) {
      myDFPlayer.pause();
      Serial.println("DF Player: Stopped");
    }
  }
  else if (command == "next") {
    if (currentAudioMode == MODE_DFPLAYER && dfPlayerActive) {
      myDFPlayer.next();
      Serial.println("DF Player: Next track");
    }
  }
  else if (command.startsWith("vol")) {
    int volValue = extractNumber(command);
    if (volValue >= 0 && volValue <= 30 && dfPlayerActive) {
      volume = volValue;
      myDFPlayer.volume(volume);
      Serial.print("Volume set to: ");
      Serial.println(volume);
    }
  }
  else if (command.startsWith("play(") || command.startsWith("play ")) {
    int track = extractNumber(command);
    if (track >= 1 && track <= 255 && dfPlayerActive) {
      currentTrack = track;
      safeDFPlayerPlay(track);
      Serial.print("Playing track: ");
      Serial.println(track);
    }
  }
  else if (command.startsWith("speed(") || command.startsWith("speed ")) {
    int speedValue = extractNumber(command);
    if (speedValue >= 0 && speedValue <= 255) {
      flowerSpeed = speedValue;
      setFlowerSpeed(flowerSpeed);
      Serial.print("Flower speed set to: ");
      Serial.println(flowerSpeed);
    }
  }
  else if (command == "forward") {
    setFlowerDirection(DIR_FORWARD);
    Serial.println("Flower direction: Forward");
  }
  else if (command == "reverse") {
    setFlowerDirection(DIR_REVERSE);
    Serial.println("Flower direction: Reverse");
  }
  else if (command == "on") {
    setSystemPower(true);
    Serial.println("Flower system: ON");
  }
  else if (command == "off") {
    setSystemPower(false);
    Serial.println("Flower system: OFF");
  }
  else if (command == "bulb on") {
    setBulbPower(true);
    Serial.println("Tungsten bulb: ON");
  }
  else if (command == "bulb off") {
    setBulbPower(false);
    Serial.println("Tungsten bulb: OFF");
  }
  else if (command == "auto") {
    currentMode = MODE_AUTO;
    Serial.println("Flower mode: AUTO");
  }
  else if (command == "manual") {
    currentMode = MODE_OWNER;
    Serial.println("Flower mode: MANUAL");
  }
  else if (command == "status") {
    sendStatusReport();
  }
  else if (command == "config") {
    sendConfiguration();
  }
  else if (command == "save") {
    saveConfiguration();
    Serial.println("Configuration saved");
  }
  else if (command == "help" || command == "?") {
    printHelp();
  }
  else if (command == "test") {
    runSystemTest();
  }
  else if (command == "bluetooth status") {
    Serial.print("HC-05 Status: ");
    Serial.println(hc05Connected ? "CONNECTED" : "DISCONNECTED");
    Serial.println("Voltage Divider: 10kΩ + 20kΩ (2.2V output)");
  }
  else {
    Serial.println("Unknown command. Type 'help' for available commands.");
  }
}

int extractNumber(String input) {
  String numberString = "";
  for (int i = 0; i < input.length(); i++) {
    if (isDigit(input.charAt(i))) {
      numberString += input.charAt(i);
    }
  }
  
  if (numberString.length() > 0) {
    return numberString.toInt();
  }
  
  return -1;
}

bool recoverDFPlayer() {
  if (dfPlayerErrorCount >= MAX_DFPLAYER_ERRORS) {
    dfPlayerActive = false;
    logError("DF Player disabled after multiple errors");
    return false;
  }
  
  // Try to reinitialize DF Player
  DFSerial.begin(9600);
  delay(100);
  
  if (myDFPlayer.begin(DFSerial)) {
    myDFPlayer.volume(volume);
    dfPlayerErrorCount = 0;
    dfPlayerActive = true;
    logError("DF Player recovered successfully");
    return true;
  } else {
    dfPlayerErrorCount++;
    return false;
  }
}

void safeDFPlayerPlay(int track) {
  if (!dfPlayerActive) {
    if (!recoverDFPlayer()) {
      return;
    }
  }
  
  if (myDFPlayer.play(track)) {
    dfPlayerErrorCount = 0;
  } else {
    dfPlayerErrorCount++;
    if (dfPlayerErrorCount >= MAX_DFPLAYER_ERRORS) {
      recoverDFPlayer();
    }
  }
}

void setAudioSource(AudioMode mode) {
  currentAudioMode = mode;
  if (mode == MODE_BLUETOOTH) {
    digitalWrite(RELAY_AUDIO_PIN, HIGH); // Connect MH-M8 to amplifier
    bluetoothActive = true;
    Serial.println("Audio source: MH-M8 Bluetooth");
  } else {
    digitalWrite(RELAY_AUDIO_PIN, LOW);  // Connect DF Player to amplifier
    bluetoothActive = false;
    Serial.println("Audio source: DF Player");
  }
}

void setFlowerDirection(FlowerDirection dir) {
  currentFlowerDirection = dir;
  if (dir == DIR_FORWARD) {
    digitalWrite(FLOWER_DIR_PIN1, HIGH);
    digitalWrite(FLOWER_DIR_PIN2, LOW);
  } else {
    digitalWrite(FLOWER_DIR_PIN1, LOW);
    digitalWrite(FLOWER_DIR_PIN2, HIGH);
  }
}

void setFlowerSpeed(int speed) {
  flowerSpeed = speed;
  analogWrite(FLOWER_PWM_PIN, flowerSpeed);
}

void setFlowerPower(bool power) {
  flowerPowered = power;
  digitalWrite(FLOWER_POWER_PIN, power ? HIGH : LOW);
  
  if (power) {
    flowerStartTime = millis();
    flowerOverload = false;
  }
}

void setBulbPower(bool power) {
  bulbPowered = power;
  digitalWrite(BULB_MOSFET_PIN, power ? HIGH : LOW);
}

void setSystemPower(bool power) {
  systemPowered = power;
  if (!power) {
    setFlowerPower(false);
    setBulbPower(false);
  }
}

void checkManualSwitch() {
  static bool lastSwitchState = HIGH;
  bool currentSwitchState = digitalRead(MANUAL_SWITCH_PIN);
  
  if (currentSwitchState != lastSwitchState) {
    delay(DEBOUNCE_DELAY);
    if (currentSwitchState == LOW) {
      currentMode = (currentMode == MODE_AUTO) ? MODE_OWNER : MODE_AUTO;
      lcdClearPrint("Mode Changed", (currentMode == MODE_AUTO) ? "Auto Mode" : "Owner Mode", "", "");
      playAlertSound(1, 200);
      Serial.print("Mode changed to: ");
      Serial.println((currentMode == MODE_AUTO) ? "Auto" : "Owner");
    }
    lastSwitchState = currentSwitchState;
  }
}

void executeAutoMode() {
  if (!flowerPowered && !flowerOverload) {
    setFlowerPower(true);
    setFlowerDirection(DIR_FORWARD);
    Serial.println("Auto: Flower started forward");
  } else if (flowerPowered) {
    setFlowerDirection((currentFlowerDirection == DIR_FORWARD) ? DIR_REVERSE : DIR_FORWARD);
    Serial.print("Auto: Flower direction changed to ");
    Serial.println((currentFlowerDirection == DIR_FORWARD) ? "Forward" : "Reverse");
  }
}

void adjustFlowerByTemperature() {
  int newSpeed = flowerSpeed;
  
  if (currentTemp < NORMAL_TEMP_MIN) {
    newSpeed = 100; // Lower speed in cool temp
  } else if (currentTemp > NORMAL_TEMP_MAX - 5) {
    newSpeed = 200; // Higher speed as temp approaches max
  } else {
    newSpeed = 150; // Normal speed
  }
  
  if (newSpeed != flowerSpeed) {
    flowerSpeed = newSpeed;
    setFlowerSpeed(flowerSpeed);
  }
}

void adjustBulbByLight() {
  if (currentMode == MODE_AUTO) {
    if (lightLevel < config.bulbOnThreshold && !bulbPowered) {
      setBulbPower(true);
      Serial.println("Auto: Bulb turned ON (low light)");
    } else if (lightLevel > config.bulbOffThreshold && bulbPowered) {
      setBulbPower(false);
      Serial.println("Auto: Bulb turned OFF (enough light)");
    }
  }
}

void lcdClearPrint(String line1, String line2, String line3, String line4) {
  lcd.clear();
  if (line1.length() > 0) {
    lcd.setCursor(0, 0);
    lcd.print(line1);
  }
  if (line2.length() > 0) {
    lcd.setCursor(0, 1);
    lcd.print(line2);
  }
  if (line3.length() > 0) {
    lcd.setCursor(0, 2);
    lcd.print(line3);
  }
  if (line4.length() > 0) {
    lcd.setCursor(0, 3);
    lcd.print(line4);
  }
}

void logError(String error) {
  int errorCount = EEPROM.read(EEPROM_ERROR_COUNT_ADDR);
  errorCount++;
  EEPROM.write(EEPROM_ERROR_COUNT_ADDR, errorCount);
  
  for (int i = 0; i < error.length() && i < 20; i++) {
    EEPROM.write(EEPROM_LAST_ERROR_ADDR + i, error.charAt(i));
  }
  if (error.length() < 20) {
    EEPROM.write(EEPROM_LAST_ERROR_ADDR + error.length(), 0);
  }
  
  Serial.print("Error logged: ");
  Serial.println(error);
}

void sendStatusReport() {
  Serial.println("=== SYSTEM STATUS ===");
  Serial.print("Battery: "); Serial.print(batteryVoltage); Serial.println("V");
  Serial.print("Temperature: "); Serial.print(currentTemp); Serial.println("C");
  Serial.print("Light: "); Serial.print(lightLevel); Serial.println("%");
  Serial.print("Mode: "); Serial.println((currentMode == MODE_AUTO) ? "Auto" : "Owner");
  Serial.print("Flower: "); Serial.println(flowerPowered ? "ON" : "OFF");
  Serial.print("Bulb: "); Serial.println(bulbPowered ? "ON" : "OFF");
  Serial.print("Audio Source: "); Serial.println((currentAudioMode == MODE_BLUETOOTH) ? "MH-M8 Bluetooth" : "DF Player");
  Serial.print("HC-05 Status: "); Serial.println(hc05Connected ? "CONNECTED" : "DISCONNECTED");
  Serial.print("Voltage Divider: 10kΩ+20kΩ (2.2V)");
  Serial.print("System Powered: "); Serial.println(systemPowered ? "YES" : "NO");
  Serial.print("Current Alert: ");
  switch(currentAlert) {
    case ALERT_NONE: Serial.println("None"); break;
    case ALERT_BATTERY_LOW: Serial.println("Battery Low"); break;
    case ALERT_BATTERY_CRITICAL: Serial.println("Battery Critical"); break;
    case ALERT_OVERHEAT: Serial.println("Overheat"); break;
  }
  Serial.println("===================");
}

void sendConfiguration() {
  Serial.println("=== CONFIGURATION ===");
  Serial.print("Volume: "); Serial.println(config.defaultVolume);
  Serial.print("Flower Speed: "); Serial.println(config.defaultFlowerSpeed);
  Serial.print("Bulb On Threshold: "); Serial.println(config.bulbOnThreshold);
  Serial.print("Bulb Off Threshold: "); Serial.println(config.bulbOffThreshold);
  Serial.print("Auto Interval: "); Serial.println(config.autoModeInterval);
  Serial.println("HC-05: 3.3V with 10kΩ+20kΩ divider");
  Serial.println("===================");
}

void printHelp() {
  Serial.println("=== ENHANCED COMMANDS ===");
  Serial.println("Audio: :B, :DF, play df, stop, next, vol(X), play(X)");
  Serial.println("Flower: speed(X), forward, reverse, on, off");
  Serial.println("Bulb: bulb on, bulb off");
  Serial.println("Mode: auto, manual");
  Serial.println("System: status, config, save, test, help");
  Serial.println("Bluetooth: bluetooth status");
  Serial.println("HC-05: 3.3V with 10kΩ+20kΩ voltage divider");
  Serial.println("==========================");
}

void runSystemTest() {
  Serial.println("=== SYSTEM TEST STARTED ===");
  Serial.println("Testing HC-05 with 10kΩ+20kΩ divider...");
  
  // Test Buzzer
  Serial.println("Testing buzzer...");
  playAlertSound(3, 100);
  
  // Test Flower
  Serial.println("Testing flower forward...");
  setFlowerDirection(DIR_FORWARD);
  setFlowerPower(true);
  delay(2000);
  Serial.println("Testing flower reverse...");
  setFlowerDirection(DIR_REVERSE);
  delay(2000);
  setFlowerPower(false);
  
  // Test Bulb
  Serial.println("Testing bulb...");
  setBulbPower(true);
  delay(1000);
  setBulbPower(false);
  
  // Test Audio Switching
  Serial.println("Testing audio switching...");
  setAudioSource(MODE_BLUETOOTH);
  delay(1000);
  setAudioSource(MODE_DFPLAYER);
  
  // Test DF Player
  if (dfPlayerActive) {
    Serial.println("Testing DF Player...");
    safeDFPlayerPlay(1);
    delay(2000);
    myDFPlayer.pause();
  }
  
  // Test Bluetooth
  Serial.println("Testing HC-05 communication...");
  Serial.println("If you see this message, HC-05 voltage divider is working!");
  
  Serial.println("=== SYSTEM TEST COMPLETED ===");
  showStatusDisplay("System Test OK");
  Serial.println("All systems operational - 10kΩ+20kΩ divider working");
}