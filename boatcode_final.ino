/*-------------------------------------------------------------------------
					Design Laboratory - Team 7.4
					Project: Yellow Submarine
					author: Bartłomiej Dąbrowski, Patryk Serwatka
					version: 07.12.2026.
----------------------------------------------------------------------------*/

#include <TinyGPS++.h>
#include <SPI.h>
#include <RadioLib.h>
#include <WiFi.h>
#include "esp_timer.h"


// Comunication PINS
#define PIN_SCK   2
#define PIN_MISO  42
#define PIN_MOSI  5
#define PIN_CS    4
#define PIN_GDO0  1
#define PIN_GDO2  6
//GPS PINS
#define RXD2 18 
#define TXD2 17 
#define GPS_BAUD 9600
//engine PINS
#define ENG_PROP1_1 46
#define ENG_PROP1_2 9
#define ENG_PROP2_1 10
#define ENG_PROP2_2 11
#define ENG_SUB_1 12
#define ENG_SUB_2 13
//TDS PINS and SAMPLE number
#define TDS_PIN 14
#define SAMPLES 30
//some helpful ms counts
#define SUBMERGE_COUNT 10000
#define TIMEOUT_MS1 60000
#define TIMEOUT_MS2 1000
#define HOMING_EXTRA_MS 3000

// creating TinyGPS object
TinyGPSPlus gps;
HardwareSerial gpsSerial(2);

//control
esp_timer_handle_t subOneShotTimer;
volatile uint16_t subDesire = 0;
volatile uint16_t subCount = 0; 
volatile int8_t subDirection = 0; 
volatile bool subStepRunning = false;
volatile bool needsHoming = false;
unsigned long lastOrder = 0;
uint8_t controll = 5;

//communication
volatile bool packetRecieved = false;
unsigned long dataSendTimer;
int16_t radioState;
int16_t state;
char dataToSend[64];
String recievedData;

//tds
uint32_t meanHelp = 0;
uint16_t analogBuff[SAMPLES];
float meanVoltage = 0;
float tdsValue = 0;

//gps
double lat;
double lng;
double alt;

SPISettings spiSettings(4000000, MSBFIRST, SPI_MODE0); //spi settings
CC1101 radio = new Module(PIN_CS, PIN_GDO0, RADIOLIB_NC, PIN_GDO2, SPI, spiSettings); //connection settings

void IRAM_ATTR setFlag() { //reciever interrupt
  packetRecieved = true; //setting up a flag
}

void IRAM_ATTR onSubTimerEnd(void* arg) { //interrupt for ballast purpouses
  digitalWrite(ENG_SUB_1, LOW);
  digitalWrite(ENG_SUB_2, LOW);
  if(subDirection == -1 && subCount != 0) subCount--;
  if(subDirection == 1) subCount++;
  subDirection = 0;
  subStepRunning = false;
}

void initSubTimer() { //setting up inner timer
  const esp_timer_create_args_t timerArgs = {
    .callback = &onSubTimerEnd,
    .name = "sub_step_timer"
  };
  esp_timer_create(&timerArgs, &subOneShotTimer);
}

  void printSerialOUT(){ //check what is sent out
    Serial.print(dataToSend);
    Serial.print("\n");
  }

  void printSerialIN(){ // check what is recieved
    Serial.print(recievedData);
    Serial.print("\n");
  }

// void subSink(){ //old sinking device
//   if(subDesire > subCount){
//       digitalWrite(ENG_SUB_1,HIGH);
//       delay(SUBMERGE_COUNT);
//       subCount++;
//     digitalWrite(ENG_SUB_1,LOW);
//   }else if(subDesire < subCount){
//       digitalWrite(ENG_SUB_2,HIGH);
//       delay(SUBMERGE_COUNT);
//       subCount--;
//     digitalWrite(ENG_SUB_2,LOW);
//   }
// }

void subSink() { //sinking device is a device, which indeed, sinks
  if (subStepRunning) return; //skip if pump is already running

  if (subDesire > subCount) { //submerging
    subDirection = 1;
    subStepRunning = true;
    needsHoming = true;
    digitalWrite(ENG_SUB_1, HIGH);
    digitalWrite(ENG_SUB_2, LOW);
    esp_timer_start_once(subOneShotTimer, SUBMERGE_COUNT * 1000ULL);
  } else if (subDesire < subCount) { //unsubmerging
    subDirection = -1;
    subStepRunning = true;
    digitalWrite(ENG_SUB_1, LOW);
    digitalWrite(ENG_SUB_2, HIGH);
    esp_timer_start_once(subOneShotTimer, SUBMERGE_COUNT * 1000ULL);
  } else if(subDesire == 0 && subCount == 0 && needsHoming){ //safety measure, additional 3 seconds of emptyinig
    subDirection = 0;
    subStepRunning = true;
    needsHoming = false;
    digitalWrite(ENG_SUB_1, LOW);
    digitalWrite(ENG_SUB_2, HIGH);
    esp_timer_start_once(subOneShotTimer, HOMING_EXTRA_MS * 1000ULL);
  }
}

void subMove(){ //moving device is a device, which indeed, moves
  switch(controll){ //here we prefere byte representation for visual appeal
    case 0b11: //forward
      digitalWrite(ENG_PROP1_1,HIGH);
      digitalWrite(ENG_PROP1_2,LOW);  
      digitalWrite(ENG_PROP2_1,HIGH);
      digitalWrite(ENG_PROP2_2,LOW);
      break;
    case 0b01: //right
      digitalWrite(ENG_PROP1_1,HIGH);
      digitalWrite(ENG_PROP1_2,LOW);  
      digitalWrite(ENG_PROP2_1,LOW);
      digitalWrite(ENG_PROP2_2,HIGH);
      break;    
    case 0b10: //left
      digitalWrite(ENG_PROP1_1,LOW);
      digitalWrite(ENG_PROP1_2,HIGH);  
      digitalWrite(ENG_PROP2_1,HIGH);
      digitalWrite(ENG_PROP2_2,LOW);
      break;    
    case 0b00: //backwards
      digitalWrite(ENG_PROP1_1,LOW);
      digitalWrite(ENG_PROP1_2,HIGH);  
      digitalWrite(ENG_PROP2_1,LOW);
      digitalWrite(ENG_PROP2_2,HIGH);
      break;
    default:
      digitalWrite(ENG_PROP1_1,LOW);
      digitalWrite(ENG_PROP1_2,LOW);  
      digitalWrite(ENG_PROP2_1,LOW);
      digitalWrite(ENG_PROP2_2,LOW);
      break;          
  }
}


uint32_t getMean(){ // calculation of mean value for tds purpouse
  meanHelp = 0;
  for(int i = 0; i < SAMPLES; i++) meanHelp += analogBuff[i];
  return meanHelp/SAMPLES; //returns mean value in unsigned integrer
}

float getAnalogReading(){ //reads TDS value SAMPLES times, counts mean value, and brings us ppm value
  for (int i = 0; i < SAMPLES ; i++){
    analogBuff[i] = analogReadMilliVolts(TDS_PIN);
    delay(1);
  }
  meanVoltage = getMean()/1000.0;
  tdsValue = (133.42 * pow(meanVoltage, 3) - 255.86 * pow(meanVoltage, 2) + 857.39 * meanVoltage) * 0.5;
  if (tdsValue < 0) tdsValue = 0;
  return tdsValue; //returns read ppm
}

void getGPSReading(){ //gets us every needed GPS value
  while(gpsSerial.available() > 0){
    gps.encode(gpsSerial.read()); //reads GPS values
  }
  if(gps.location.isValid()){
    lat = gps.location.lat(); //latitude
    lng = gps.location.lng(); //longitude
    alt = gps.altitude.meters(); //altitude
  }
}

void setup() { //setup, self-explanatory
  //serial, only for selfcheck
  Serial.begin(115200);
  //setting up output
  pinMode(ENG_SUB_1, OUTPUT);
  pinMode(ENG_SUB_2, OUTPUT);  
  pinMode(ENG_PROP1_1, OUTPUT);
  pinMode(ENG_PROP1_2, OUTPUT);  
  pinMode(ENG_PROP2_1, OUTPUT);
  pinMode(ENG_PROP2_2, OUTPUT);
  //no movement before main loop  
  digitalWrite(ENG_SUB_2,LOW);
  digitalWrite(ENG_SUB_1,LOW);  
  digitalWrite(ENG_PROP1_1,LOW);
  digitalWrite(ENG_PROP1_2,LOW);  
  digitalWrite(ENG_PROP2_1,LOW);
  digitalWrite(ENG_PROP2_2,LOW);

  //communication setup
  setCpuFrequencyMhz(80);
  WiFi.mode(WIFI_OFF); //we use peripherial communication module
  btStop();  //we dont need bluetooth too
  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CS);
  while(1){
    radioState = radio.begin(); //starts radio communication, until no error
    if(radioState == RADIOLIB_ERR_NONE) {
      radio.variablePacketLengthMode(); //radio modes
      radio.setCrcFiltering();
      break;
    }
    delay(100);
  }
  radio.setGdo0Action(setFlag, RISING); //sets up interrupt
  radio.startReceive();

  //seting up gps
  gpsSerial.begin(GPS_BAUD, SERIAL_8N1, RXD2, TXD2);

  dataSendTimer = millis();//setup for timeouts
  lastOrder = millis();
  initSubTimer(); //init for interrupt timer
}


void loop() {
getGPSReading();
//sending part
  if(millis() - dataSendTimer >= 5000){ //sends data in ~5s intervals
    getAnalogReading();
    snprintf(dataToSend, sizeof(dataToSend), "%.6f,%.6f,%.2f,%.2f", lat, lng, alt, tdsValue); //writes all transmission data into one char table
    state = radio.transmit(dataToSend);
    packetRecieved = false;
    radio.setGdo0Action(setFlag, RISING);
    radio.startReceive();
    dataSendTimer = millis();
    printSerialOUT();
  }

//recieving part
  if (packetRecieved){
    packetRecieved = false; //clear flag
    recievedData = "";
    state = radio.readData(recievedData); //reads radio information and checks errors
    if(state == RADIOLIB_ERR_NONE && recievedData.length() >= 3){
      lastOrder = millis(); //resets watchdog
      subDesire = (recievedData.substring(0, 2).toInt()); //get submerge information
      controll = recievedData.substring(2,3).toInt(); //get horizontal information
      printSerialIN();
    }
    radio.startReceive(); //back to reciever
  }
  
  //using recieved information
  if(millis() - lastOrder > TIMEOUT_MS2){ //watchdog 1
    controll = 5;
  }
  if(millis() - lastOrder > TIMEOUT_MS1){ //watchdog 2, for lost connection 
    subDesire = 0;
  }
  subMove(); //move horizontally
  subSink(); //move vertically

}


