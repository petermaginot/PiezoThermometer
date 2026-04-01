//This program pings one piezo element and listens to the echo signal with a second piezo element. 
// It is helpful if the listening piezo is amplified so that the largest echo signal spans the full analog input signal range of the microcontroller. 
// This code is written for the RP2040 Adalogger microcontroller. The microcontroller's first core controls the pinging piezo and the second core receives signals from the listening piezo. 
// The two cores signal each other with semaphore variables.
// The pinging piezo fires first to generate a sound wave that is reflected back. After firing, the controller listens for a set number of samples at a specified sampling interval (LoggingInterval).
// Once collected, ping is repeated and it listens again.
// The program first (nearly) fills up the controller's RAM with data, pinging as fast as each sampling run is completed (high resolution period). Once saturated, the program continues for LoResPingCount more times, 
// now computing the fast Fourier transform of each run and recording it to the SD card before pinging again. Once all of the low resolution data is collected, the high resolution data that has been sitting in RAM is
// processed with Fast Fourier Transforms and downloaded to the SD card. 
// When finally complete, the controller blinks an LED and generates a tone on the signaling piezo to signal that it's done.

#include <SPI.h>
#include "SdFat.h"
#include "arduinoFFT.h"
#define SD_CS_PIN 23

#define SCL_INDEX 0x00
#define SCL_TIME 0x01
#define SCL_FREQUENCY 0x02
#define SCL_PLOT 0x03

SdFat SD;
FsFile dataFile;
SdSpiConfig config(SD_CS_PIN, DEDICATED_SPI, SD_SCK_MHZ(16), &SPI1);

#define VALVE 28 // Pinging piezo output pin. Why is it called VALVE? Good question - this code was evolved from a program for a microcontroller that controlled a solenoid valve to drive a pneumatic cylinder to tap a water well cap and listen for the resulting echo of the tap sound off of the air-water interface. I think this variable is the only thing still left from that program but, eh, why bother changing it.

const bool TriggerOnSound = true; //whether to trigger on loud sound or not
const uint16_t TriggerThreshold = 3400; //Threshold signal at which to trigger if triggering on sound

const uint16_t samples = 1024; //This value MUST ALWAYS be a power of 2
const uint32_t LoggingInterval = 20; //microseconds between logs - if set to zero, will go as fast as possible
const uint32_t LoResToneInterval = 50000; //minimum waiting time during lo res phase - may go slower if FFT and SD card writing take longer
const uint32_t HiResSamples = 65536; // number of data points to take during hi-res period, must be a multiple of the samples per ping
const uint32_t LoResPingCount = 186; //number of low rew pings to do before downloading hi res data to SD card

//constants calcualted based on above
const uint32_t ToneInterval = LoggingInterval * samples; //Microseconds between tones - must be
const double samplingFrequency = 1000000/LoggingInterval;

const uint32_t FFTReturnHiIndex = 12500*LoggingInterval*samples/1000000; //Last bin to return
const uint32_t FFTReturnLoIndex = 1000*LoggingInterval*samples/1000000; //Index of first FFT bin to return

const uint32_t SamplesPerPing = samples;


double vReal[samples];
double vImag[samples];
double FFTAvg=0.0;
uint32_t FFTSum=0;
float DataModifier[samples];

ArduinoFFT<double> FFT = ArduinoFFT<double>(vReal, vImag, samples, samplingFrequency);

uint32_t ValveOpenTime;

//uint32_t PingIndex = 0;

uint32_t NextLoggerTime = 0;

uint32_t LastDataIndex = 0;
uint32_t CurrentTime = 0;

uint16_t DataLogs[HiResSamples];
uint16_t LoResLog[SamplesPerPing];

volatile bool ToneStartSemaphore = false;
volatile bool LoResSemaphore = false;
//volatile bool MemoryFullSemaphore = false;

void setup() {
  Serial.begin(115200);
  pinMode(VALVE, OUTPUT);
  pinMode(PIN_LED, OUTPUT);
  analogReadResolution(12);
  randomSeed(analogRead(A1));  //Discard first conversion after setup as ref changed
  sleep_ms(200);

  //Pre-populate the Data Modifier array. This digitally amplifies the signal with a defined formula to compensate for sound attenuation. You can play with the formula for different configurations.
  for (uint32_t DataIndex = 0; DataIndex < samples/32;DataIndex++){
    DataModifier[DataIndex] = 1000.0;
  }

  for (uint32_t DataIndex = samples/32; DataIndex < samples; DataIndex++){
    DataModifier[DataIndex] = 6.1385*pow(float(DataIndex)/float(samples), -1.741);
    // Serial.print(DataIndex);
    // Serial.print(",");
    // Serial.println(DataModifier[DataIndex]);
  }
  //Serial.println(2048);

//Zero pad front of FFT array. Not really necessary if you use the Data Modifier array to amplify the later times, but it does help if you use the raw signal for input to the FFT.
  // for (uint32_t DataIndex = 0; DataIndex <  SamplesPerPing; DataIndex++){
  //   vReal[DataIndex] = 0.0;
  //   vImag[DataIndex] = 0.0;
  // }

 while (!SD.begin(config)) {
    Serial.println("initialization failed! Retrying...");
    delay(1000); // Wait for a second before retrying
  }
  FsFile dataFile = SD.open("RAWDATA1.csv", FILE_WRITE | O_TRUNC);
  dataFile.println("FFT bins, Start time");
  dataFile.close();
  
}

void loop() {
    digitalWrite(VALVE, LOW);

    sleep_ms(500);
    Serial.println("Ready and waiting");
    digitalWrite(PIN_LED, HIGH);
    //Begin recording once triggered (if configured)
    
    if (TriggerOnSound){
      while (analogRead(A1) < TriggerThreshold){
          Serial.println(analogRead(A1));
          sleep_us(10);
      }
    }
    digitalWrite(PIN_LED, LOW);
    uint32_t BlowdownStartTime = micros();
    uint32_t NextToneTime = BlowdownStartTime; 
    
    //signal to second core to start recording
    
    ToneStartSemaphore = true;
    
  //wait until second core is done collecting data in hi res phase
    while(ToneStartSemaphore){
      if (micros()>NextToneTime){
        
        NextToneTime = NextToneTime + ToneInterval;
        digitalWrite(VALVE, HIGH);
        sleep_us(100);
        digitalWrite(VALVE, LOW);
      }
      
    }
    //Serial.println("LR strt");
    //hi res phase complete, move on to lo res phase. Takes samples as fast as it can write them to the SD card or whatever the specified lo res tone interval is, whichever is slower
    uint32_t PingTime = 0;
    for (uint16_t LoResIndex =0; LoResIndex <= LoResPingCount; LoResIndex++){
      //Perform two pings, listen to second one. Sometimes the piezo tone generator is lazy if you don't do a few in rapid succession.
      
      while(micros() < NextToneTime){
        sleep_us(1);//wait until time for next tone if necessary
      }
      
      PingTime = micros();
      digitalWrite(VALVE, HIGH);
      sleep_us(100);
      digitalWrite(VALVE, LOW);
      NextToneTime = PingTime + LoResToneInterval;

      while(micros() < NextToneTime){
        sleep_us(1);//wait until time for next tone if necessary
      }
      PingTime = micros();
      LoResSemaphore = true;
      digitalWrite(VALVE, HIGH);
      sleep_us(100);
      digitalWrite(VALVE, LOW);
      NextToneTime = PingTime + LoResToneInterval;
      
      while (LoResSemaphore){
        sleep_us(1); //wait until data collected
      }

      //Uncomment the next loop if you need to move the computation of the average to the first core, for maximum speed ADC sampling
      // for (uint32_t DataIndex = 0; DataIndex <  SamplesPerPing; DataIndex++){
      //   FFTSum = FFTSum + LoResLog[DataIndex];
      // }

      FFTAvg = float( FFTSum / SamplesPerPing);

      //reset FFT sum for next iteration
      FFTSum = 0;
   
      for (uint32_t DataIndex = 0; DataIndex <  samples; DataIndex++){

        vReal[DataIndex] = (float(LoResLog[DataIndex])-FFTAvg)/DataModifier[DataIndex];
        vImag[DataIndex] = 0.0;
      }
      //Apply windowing to the FFT to shave off the ends where nothing is really happening and amplify the signal from the middle of the sample interval.
      FFT.windowing(FFTWindow::Blackman_Harris, FFTDirection::Forward);
      FFT.compute(FFTDirection::Forward);
      FFT.complexToMagnitude();

      //Download to SD card
      FsFile dataFile = SD.open("RAWDATA1.csv",FILE_WRITE);
        dataFile.print(vReal[FFTReturnLoIndex],2);
        dataFile.print(",");
        dataFile.println(PingTime - BlowdownStartTime);
      for (uint32_t DataIndex =  FFTReturnLoIndex + 1; DataIndex <FFTReturnHiIndex; DataIndex++){
        dataFile.println(vReal[DataIndex],2);
      }
      dataFile.close();

    }
    Serial.println("Lo res complete, compute Hi res FFTs");
    //Compute FFT for hi res
    for (uint32_t SampleIndex = 0; SampleIndex < HiResSamples/SamplesPerPing; SampleIndex++){
      //Compute average for this tranche of data
      //Serial.print(SampleIndex);
      //Serial.println(" iteration beginning");
      FFTSum = 0;//reset sum for next iteration
      for (uint32_t DataIndex = SamplesPerPing*SampleIndex; DataIndex <  SamplesPerPing+SamplesPerPing*SampleIndex; DataIndex++){
        FFTSum = FFTSum + DataLogs[DataIndex];
      }
      //Serial.println(FFTSum);
      FFTAvg = float( FFTSum / SamplesPerPing);
      //Serial.println("Average computed");
      for (uint32_t DataIndex = 0; DataIndex <  SamplesPerPing; DataIndex++){
        //Need to adjust this loop if the if first half of FFT array is zero padded add actual data to second half of array
        vReal[DataIndex] = (float(DataLogs[DataIndex+SampleIndex*SamplesPerPing])-FFTAvg)/DataModifier[DataIndex];
        vImag[DataIndex] = 0.0;

      }
      //Serial.println("Data loaded to FFT array");
      FFT.windowing(FFTWindow::Blackman_Harris, FFTDirection::Forward);
      FFT.compute(FFTDirection::Forward);
      FFT.complexToMagnitude();
      //Serial.println("FFT calculations complete. On to logging");
      FsFile dataFile = SD.open("RAWDATA1.csv",FILE_WRITE);
      dataFile.print(vReal[FFTReturnLoIndex],2);
      dataFile.print(",");
      dataFile.println(SampleIndex * SamplesPerPing*LoggingInterval);
      for (uint32_t DataIndex =  FFTReturnLoIndex+1; DataIndex <FFTReturnHiIndex; DataIndex++){
        
        dataFile.println(vReal[DataIndex],2);
      }
      dataFile.close();
    }
  Serial.println("All done");
  for (int i = 0; i<=10; i++){
    tone(VALVE, 440);
    digitalWrite(PIN_LED, HIGH);
    sleep_ms(1000);
    noTone(VALVE);
    sleep_ms(1000);
    digitalWrite(PIN_LED, LOW);
  }

  sleep_ms(1000000);
  ValveOpenTime = micros();
}

//Second core setup, for some reason reading the pin a few hundred times seems to help eliminate offset at the beginning of the run. I dunno why.
void setup1(){
  for (int LoopIndx = 0; LoopIndx < 200; LoopIndx++){
    analogRead(A1);
  }
}

//Second core main loop. Second core is responsible for data collection from the listening piezo.
void loop1(){
  while(!ToneStartSemaphore){
    analogRead(A1);
  }
  ValveOpenTime = micros();
      
  CurrentTime = ValveOpenTime;
  
  NextLoggerTime = ValveOpenTime + LoggingInterval;
    
  for (uint32_t DataIndex = 0; DataIndex <= HiResSamples-1; DataIndex++){

    if (LoggingInterval==0){
      //TimeStamps[DataIndex] = micros()- ValveOpenTime;
      DataLogs[DataIndex] = analogRead(A1);
      
    }else{
      while(CurrentTime < NextLoggerTime){
        CurrentTime = micros();
      }
      //TimeStamps[DataIndex] = micros()- ValveOpenTime;
      DataLogs[DataIndex] = analogRead(A1);
      NextLoggerTime = NextLoggerTime + LoggingInterval;
      
    }
    
  }

  ToneStartSemaphore = false;
  //Hi resolution phase complete. Move on to low resolution phase 
  while(true){
    while(!LoResSemaphore){
      analogRead(A1);
    }
    ValveOpenTime = micros();
      
    CurrentTime = ValveOpenTime;
  
    NextLoggerTime = ValveOpenTime + LoggingInterval;
    for (uint32_t DataIndex =  0; DataIndex <= SamplesPerPing-1; DataIndex++){
      
      if (LoggingInterval==0){
        //TimeStamps[DataIndex] = micros()- ValveOpenTime;
        LoResLog[DataIndex] = analogRead(A1);
        
      }else{
        while(CurrentTime < NextLoggerTime){
          CurrentTime = micros();
        }
        //TimeStamps[DataIndex] = micros()- ValveOpenTime;
        LoResLog[DataIndex] = analogRead(A1);
        NextLoggerTime = NextLoggerTime + LoggingInterval;
        FFTSum = FFTSum + LoResLog[DataIndex]; //might need to move this step to the other core if you're really pushing the ADC speed to the max (<5 us sample time for RP2040)
      }
      
    }
    LoResSemaphore = false;
  }
}
  




