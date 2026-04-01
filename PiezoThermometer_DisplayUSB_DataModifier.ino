//This program pings one piezo element and listens to the echo signal with a second piezo element. 
// It is helpful if the listening piezo is amplified so that the largest echo signal spans the full analog input signal range of the microcontroller. 
// This code is written for the RP2040 Adalogger microcontroller. The microcontroller's first core controls the pinging piezo and the second core receives signals from the listening piezo. 
// The two cores signal each other with semaphore variables.
// The pinging piezo fires first to generate a sound wave that is reflected back. After firing, the controller listens for a set number of samples at a specified sampling interval (LoggingInterval).
// Once collected, ping is repeated and it listens again.
// The program is meant to run while the microcontroller is connected to a serial plotting program on a computer. I found this one to be pretty good - https://github.com/hyOzd/serialplot
// A switch toggles either raw output or a fast Fourier transform output.

#include "arduinoFFT.h"

#define VALVE 28 // Pinging piezo output pin. Why is it called VALVE? Good question - this code was evolved from a program for a microcontroller that controlled a solenoid valve to drive a pneumatic cylinder to tap a water well cap and listen for the resulting echo of the tap sound off of the air-water interface. I think this variable is the only thing still left from that program but, eh, why bother changing it.
#define SWITCHPIN 29 //Switches between reporting raw signal and computing and reporting the fast Fourier transform
//const double signalFrequency = 1000;
//const uint8_t amplitude = 100;

const uint16_t samples = 4096; //This value MUST ALWAYS be a power of 2
const uint32_t LoggingInterval = 5; //microseconds between logs - if set to zero, will go as fast as possible

const double samplingFrequency = 1000000/LoggingInterval;
const uint32_t ToneInterval = LoggingInterval * samples; //Microseconds between tones

const uint32_t FFTReturnLoIndex = 0; //Index of first FFT bin to return
const uint32_t FFTReturnHiIndex = 25000*samples*LoggingInterval/1000000; //Last bin to return ()

double vReal[samples];
double vImag[samples];
double FFTAvg=0.0;
uint32_t FFTSum=0;

ArduinoFFT<double> FFT = ArduinoFFT<double>(vReal, vImag, samples, samplingFrequency);
#define SCL_INDEX 0x00
#define SCL_TIME 0x01
#define SCL_FREQUENCY 0x02
#define SCL_PLOT 0x03
//#define CARDDL 18 //Number of samples to take before dumping to SD card
//minor peak, dead area, peak edge, highest peak, point between peaks, 

const bool TriggerOnSound = false; //whether to trigger on loud sound or not
bool ComputeReportFFT = true; //If true, calculates and reports FFT. If false, reports raw data. Can be switched.

uint32_t ValveOpenTime;

uint32_t NextLoggerTime = 0;

uint32_t LastDataIndex = 0;
uint32_t CurrentTime = 0;

uint16_t DataLogs[samples];
double DataModifier[samples];

volatile bool ToneStartSemaphore = false;

void setup() {
  Serial.begin(256000);
  pinMode(VALVE, OUTPUT);
  pinMode(PIN_LED, OUTPUT);
  pinMode(SWITCHPIN, INPUT);
  analogReadResolution(12);
  randomSeed(analogRead(A1));  //Discard first conversion after setup as ref changed
  sleep_ms(200);
 
  for (uint32_t DataIndex = 0; DataIndex < samples/32;DataIndex++){
    DataModifier[DataIndex] = 1000.0;
  }

  for (uint32_t DataIndex = samples/32; DataIndex < samples; DataIndex++){
    DataModifier[DataIndex] = 6.1385*pow(float(DataIndex)/float(samples), -1.741);
    // Serial.print(DataIndex);
    // Serial.print(",");
    // Serial.println(DataModifier[DataIndex]);
  }
 
}

void loop() {
    
    ComputeReportFFT = digitalRead(SWITCHPIN);//switch
    sleep_ms(500);
    
    //digitalWrite(PIN_LED, HIGH);
    //Begin recording on trigger
    
    if (TriggerOnSound){
      while (analogRead(A1) < 3200){
          //Serial.println(analogRead(A1));
          sleep_us(10);
      }
    }else{
      digitalWrite(VALVE, HIGH);
      sleep_us(samples*LoggingInterval);
      digitalWrite(VALVE, LOW);
      sleep_us(samples*LoggingInterval);
      // //signal to second core to start recording
      
      digitalWrite(VALVE, HIGH);
    }
    ToneStartSemaphore = true;
    //digitalWrite(PIN_LED, LOW);
    // uint32_t BlowdownStartTime = micros();
    // uint32_t NextToneTime = BlowdownStartTime; 
    
    //Piezo amplifier needs a warmup tone at very low frequencies to get started.

  //wait until second core is done collecting data in hi res phase
    
    
    // for (uint32_t DataIndex = 0; DataIndex <  HiResSamples; DataIndex++){
    //   vReal[DataIndex] = 0.0;
    //   vImag[DataIndex] = 0.0;
    // }
    while(ToneStartSemaphore){
      sleep_us(1);
      
    }
   
    digitalWrite(VALVE, LOW);
    
    FFTSum = 0;//reset sum for next iteration
    
    //Compute average for this tranche of data
    for (uint32_t DataIndex = 0; DataIndex <  samples; DataIndex++){
      FFTSum = FFTSum + DataLogs[DataIndex];
    }
          
    FFTAvg = float( FFTSum) / float(samples);


    if (ComputeReportFFT){
    //Compute FFTs

    for (uint32_t DataIndex = 0; DataIndex <  samples; DataIndex++){
      //first half of FFT array is zero padded, add actual data to second half of array
      vReal[DataIndex ] = (float(DataLogs[DataIndex])-FFTAvg)/DataModifier[DataIndex];
      vImag[DataIndex ] = 0.0;

    }

    FFT.windowing(FFTWindow::Blackman_Harris, FFTDirection::Forward);
    FFT.compute(FFTDirection::Forward);
    FFT.complexToMagnitude();
   
    
    for (uint32_t DataIndex =  FFTReturnLoIndex; DataIndex <=FFTReturnHiIndex; DataIndex++){
      
      //You can pre-process the data to try to find overtones (DataIndex divided by integer number)
      Serial.println(vReal[DataIndex]);
      // Serial.print(",");
      // Serial.print(vReal[DataIndex/2]);
      // Serial.print(",");
      // Serial.print(vReal[DataIndex/3]);
      // Serial.print(",");
      // Serial.print(vReal[DataIndex/4]);
      // Serial.print(",");
      // Serial.print(vReal[DataIndex/5]);
      // Serial.print(",");
      // Serial.print(vReal[DataIndex/6]);
      // Serial.print(",");
      // Serial.println(vReal[DataIndex/7]);
    }
    
      
    }else{
      for (uint32_t DataIndex =  0; DataIndex <samples; DataIndex++){
          
          // Serial.print(DataIndex *LoggingInterval );
          // Serial.print(",");
          Serial.print(DataLogs[DataIndex]);
          Serial.print(",");
          Serial.println((float(DataLogs[DataIndex])-FFTAvg)/DataModifier[DataIndex]);
        }
    }
}

void setup1(){
  //for some reason reading the pin a few hundred times seems to help eliminate offset at the beginning of the run
  for (int LoopIndx = 0; LoopIndx < 200; LoopIndx++){
    analogRead(A1);
  }
}

void loop1(){
  while(!ToneStartSemaphore){
    sleep_us(1);
  }
 
    
  ValveOpenTime = micros();
      
  CurrentTime = ValveOpenTime;
  
  NextLoggerTime = ValveOpenTime + LoggingInterval;
    
  for (uint32_t DataIndex = 0; DataIndex < samples; DataIndex++){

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
    
}
  




