#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <SoftwareSerial.h>
#include "ELMduino.h"
#include <SPI.h>

LiquidCrystal_I2C lcd(0x27,20,4);  // set the LCD address to 0x27 for a 16 chars and 2 line display
ELM327 vgate;
SoftwareSerial vgateSerial(12, 6);

void setup()
{
  Serial.begin(115200);
  Serial.println("START");
  vgateSerial.begin(38400);
  Serial.println("vgate beginned 6");
  lcd.init();
  lcd.backlight();
  delay(200);
}

void loop()
{
  if(!vgate.connected) {
    connect();
    delay(500);
    return;
  }
  String voltage = getVoltage();
  int32_t regenStatus = getRegenerationStatus();
  if(regenStatus > 0) {
    printRegenerating(regenStatus);
    return;
  }
  printDpfStatus(voltage);
  delay(100);
}

void connect() {
  lcd.clear();
  lcd.setCursor(0,0);
  lcd.print("CONNECTING");
  lcd.setCursor(0,1);
  if (!vgate.begin(vgateSerial))
  {
    Serial.println("Couldn't connect to OBD scanner");
    lcd.print("VGATE UNCONNECTED");
    return;
  }
  if(vgate.sendCommand("AT SH 7E0") != ELM_SUCCESS) {
    Serial.println("Unable to set header to 7E0");
    lcd.print("UNABLE TO SET AT SH 7E0");
    return;
  }
  lcd.print("CONNECTED");
}

void printRegenerating(int32_t regenStatus) {
  int32_t percentRegenerated = map(regenStatus, 0, 255, 0, 100);
  String statusMessage = "      ";
  statusMessage = statusMessage + percentRegenerated + "%      ";
  lcd.clear();
  lcd.setCursor(0,0);
  lcd.print("!!REGENERATING!!");
  lcd.setCursor(0,1);
  lcd.print(statusMessage);
  lcd.noBacklight();
  delay(200);
  lcd.backlight();
  delay(200);
}

void printDpfStatus(String voltage) {
  int32_t kmsSinceDpf = getKmsSinceDpf();
  int32_t dirtLevel = getDpfDirtLevel();
  int32_t oilPressure = getOilPressure();
  uint32_t rpm = vgate.rpm();
  lcd.clear();
  lcd.setCursor(0,0);

  static unsigned long lastSwitch = millis();
  static bool showOil = false;
  unsigned long now = millis();

  if(now - lastSwitch >= 5000UL) {
    lastSwitch = now;
    showOil = !showOil;
  }

  if(showOil) {
    lcd.print("OIL: ");
    if(oilPressure >= 0) {
      lcd.print(oilPressure);
      lcd.print("KPA");
    } else {
      lcd.print("N/A");
    }

    lcd.setCursor(0,1);
    lcd.print("OIL/RPM: ");
    if(oilPressure >= 0 && rpm > 0 && vgate.status == ELM_SUCCESS) {
      lcd.print(oilPressure * 10.0f / rpm, 1);
    } else {
      lcd.print("N/A");
    }
    return;
  }

  String message = "LAST: ";
  message = message + kmsSinceDpf + "KM " + voltage + "V";
  lcd.print(message);
  lcd.setCursor(0,1);
  message = "FILL: ";
  message = message + dirtLevel + "% " + rpm + "RPM";
  lcd.print(message);
}

int32_t getRegenerationStatus() {
  return queryPID(0x22, 0x3274);
}

int32_t getKmsSinceDpf() {
  return queryPID(0x22, 0x3277);
}

int32_t getDpfDirtLevel() {
  return queryPID(0x22, 0x3275);
}

int32_t getOilPressure() {
  return queryPID(0x22, 0x1470)*4-100;
}

String getVoltage() {
  int32_t resp = queryCommand(READ_VOLTAGE);
  if(resp == -1) {
    return "-1";
  }
  String result;
  for(int i =0; i<vgate.recBytes; i++) {
    char character = vgate.payload[i];
    if(isDigit(character) || character == '.') { //sometimes there is some garbage chars in response
      result += character;
    }
  }
  return result;
}

int32_t queryPID(uint8_t service, uint16_t pid) {
  int8_t result = vgate.queryPID(service, pid);
  return handleResponse(pid,result);
}

int32_t queryCommand(const char* command) {
  int8_t result = vgate.sendCommand(command);
  return handleResponse(command, result);
}

int32_t handleResponse(const char* command, uint8_t result) {
  if (vgate.status == ELM_SUCCESS)
  {
    int32_t response = vgate.findResponse();
    Serial.print("SUCCESS:"); Serial.println(response);
    return response;
  }
  return -1;
}
