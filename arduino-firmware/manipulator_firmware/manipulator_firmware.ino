#include <PID_v1.h>    // Librería PID de Brett Beauregard: https://ou.arduino.cc/Code/PIDLibrary

int servoPin = 46; // The pin to which the servo signal wire is connected

// //  I/O 
const byte    motorA_encA = 2;              // Entrada de la señal A del encoder.
const byte    motorA_encB = 3;              // Entrada de la señal B del encoder.
const byte    motorA_PWM1 = 11;              // IN1 del puente H.
const byte    motorA_PWM2 = 12;              // IN2 del puente H.
const int     enableA = 36;  // Enable pin for the H-bridge

const byte    motorB_encA = 18;              // Entrada de la señal A del encoder.
const byte    motorB_encB = 19;              // Entrada de la señal B del encoder.
const byte    motorB_PWM1 = 9;               // IN1 del puente H.
const byte    motorB_PWM2 = 10;              // IN2 del puente H.

const byte    motorC_encA = 20;              // Entrada de la señal A del encoder.
const byte    motorC_encB = 21;              // Entrada de la señal C del encoder.
const byte    motorC_PWM1 = 6;              // IN1 del puente H.
const byte    motorC_PWM2 = 7;              // IN2 del puente H.

//  Variables PID 
double        SetpointA = 0.0, InputA = 0.0, OutputA = 0.0;  
double        SetpointB = 0.0, InputB = 0.0, OutputB = 0.0;  
double        SetpointC = 0.0, InputC = 0.0, OutputC = 0.0; 
double        DegA=0.0, FeedbackA=0.0;
double        DegB=0.0, FeedbackB=0.0;
double        DegC=0.0, FeedbackC=0.0;
double        kpA = 0.0, kiA = 0.0, kdA = 0.0;               
double        outMaxA = 0.0, outMinA = 0.0;     
double        kpB = 0.0, kiB = 0.0, kdB = 0.0;               
double        outMaxB = 0.0, outMinB = 0.0;     
double        kpC = 0.0, kiC = 0.0, kdC = 0.0;               
double        outMaxC = 0.0, outMinC = 0.0;   

//  Otras Variables
volatile long counterA = 0;           // Pulsos del encoder y que interpreremos como ángulo
volatile long counterB = 0;           // Pulsos del encoder y que interpreremos como ángulo
volatile long counterC = 0;           // Pulsos del encoder y que interpreremos como ángulo
byte        antA = 0, actA = 0;       // Variables para decodificar el encoder (solo se usan los dos primeros bits)
byte        antB = 0, actB = 0;       // Variables para decodificar el encoder (solo se usan los dos primeros bits)
byte        antC = 0, actC = 0;       // Variables para decodificar el encoder (solo se usan los dos primeros bits)
byte          cmd = 0;                // Un byte que utilizamos para la comunicación serie (cmd=comando)
unsigned int  tmpA = 0;                // Tiempo de muestreo.
unsigned int  tmpB = 0;                // Tiempo de muestreo.
unsigned int  tmpC = 0;                // Tiempo de muestreo.
const byte    ledok = 13;             // El motor ya ha llegado a la posición designada (led integrado al Arduino)
bool  qA_ready = false, qB_ready = false, qC_ready = false;
bool  qA_done = false,  qB_done = false,  qC_done = false;
bool allMotorsDone = false, programStarted = false;
double initialDegA = 0.0;
double initialDegB = 0.0;
double initialDegC = 0.0;

PID myPIDA(&InputA, &OutputA, &SetpointA, 0.0, 0.0, 0.0, DIRECT); 
PID myPIDB(&InputB, &OutputB, &SetpointB, 0.0, 0.0, 0.0, DIRECT); 
PID myPIDC(&InputC, &OutputC, &SetpointC, 0.0, 0.0, 0.0, DIRECT); 

void setup()                          // Configuramos los pines de entrada/salida y configuramos el terminal serie.
{
  pinMode(servoPin, OUTPUT);
  qA_ready = false, qB_ready = false, qC_ready = false;
  qA_done = false,  qB_done = false,  qC_done = false;

  initialDegA = DegA;
  initialDegB = DegB;
  initialDegC = DegC;

  Serial.begin(115200);               // Configura la velocidad en baudios del terminal serie.
  pinMode(enableA, OUTPUT);

  // Motor A
  pinMode(motorA_encA, INPUT);               // sets the digital pin 2 as Input
  pinMode(motorA_encB, INPUT);               // sets the digital pin 3 as Input  
  pinMode(motorA_PWM1, OUTPUT);              // Declara las dos salidas PWM para el control del motor (pin 5).
  pinMode(motorA_PWM2, OUTPUT);              //                                                       (pin 6).
  digitalWrite(motorA_PWM1, LOW);            
  digitalWrite(motorA_PWM2, LOW);

  // Motor B
  pinMode(motorB_encA, INPUT);               // sets the digital pin 18 as Input
  pinMode(motorB_encB, INPUT);               // sets the digital pin 19 as Input  
  pinMode(motorB_PWM1, OUTPUT);              // Declara las dos salidas PWM para el control del motor (pin 9).
  pinMode(motorB_PWM2, OUTPUT);              //                                                       (pin 10).
  digitalWrite(motorB_PWM1, LOW);            
  digitalWrite(motorB_PWM2, LOW);  

  // Motor C
  pinMode(motorC_encA, INPUT);               // sets the digital pin 18 as Input
  pinMode(motorC_encB, INPUT);               // sets the digital pin 19 as Input  
  pinMode(motorC_PWM1, OUTPUT);              // Declara las dos salidas PWM para el control del motor (pin 9).
  pinMode(motorC_PWM2, OUTPUT);              //                                                       (pin 10).
  digitalWrite(motorC_PWM1, LOW);            
  digitalWrite(motorC_PWM2, LOW); 

  // La señal PWM está determinada por la velocidad del TIMER.
  // Set timers divisors to     1 for PWM frequency of 31372.55 Hz (fast PWM)
  TCCR0B = TCCR0B & B11111000 | 1;   
  TCCR1B = TCCR1B & B11111000 | 1;  // Set PWM frequency for D11 & D12
  TCCR2B = TCCR2B & B11111000 | 1;  // Set PWM frequency for D9 & D10
  TCCR4B = TCCR4B & B11111000 | 1;  // Set PWM frequency for D6, D7 & D8*/

  attachInterrupt(digitalPinToInterrupt(motorA_encA), encoderA, CHANGE); 
  attachInterrupt(digitalPinToInterrupt(motorA_encB), encoderA, CHANGE); 
  attachInterrupt(digitalPinToInterrupt(motorB_encA), encoderB, CHANGE); 
  attachInterrupt(digitalPinToInterrupt(motorB_encB), encoderB, CHANGE); 
  attachInterrupt(digitalPinToInterrupt(motorC_encA), encoderC, CHANGE); 
  attachInterrupt(digitalPinToInterrupt(motorC_encB), encoderC, CHANGE); 

  outMaxA =  255.0;  outMinA = -outMaxA;    
  tmpA = 25; kpA = 5;  kiA = 0.2; kdA = 20;

  outMaxB =  255.0;  outMinB = -outMaxB;    
  tmpB = 25; kpB = 10;  kiB = 1; kdB = 20;

  outMaxC =  255.0;  outMinC = -outMaxC;    
  tmpC = 25; kpC = 20;  kiC = 2; kdC = 4;

  myPIDA.SetSampleTime(tmpA);             
  myPIDA.SetOutputLimits(outMinA, outMaxA); 
  myPIDA.SetTunings(kpA, kiA, kdA);         
  myPIDA.SetMode(AUTOMATIC);             
  SetpointA = (double)counterA;

  myPIDB.SetSampleTime(tmpB);             
  myPIDB.SetOutputLimits(outMinB, outMaxB); 
  myPIDB.SetTunings(kpB, kiB, kdB);         
  myPIDB.SetMode(AUTOMATIC);             
  SetpointB = (double)counterB;  
  
  myPIDC.SetSampleTime(tmpC);             
  myPIDC.SetOutputLimits(outMinC, outMaxC); 
  myPIDC.SetTunings(kpC, kiC, kdC);         
  myPIDC.SetMode(AUTOMATIC);             
  SetpointC = (double)counterC;        
}

void loop(){
  analogWrite(enableA, 130);
  digitalWrite(servoPin, HIGH); // Open >> Move the servo to 0 degrees
  if (Serial.available() > 0) {
    // Read the incoming data
    String data = Serial.readStringUntil('\n');

    // Check if the incoming data is a command (A, B, C)
    if (data.startsWith("A") && data.indexOf("B") > 0 && data.indexOf("C") > 0) {
      // Extract values of qA, qB, and qC from the received data
      int posA = data.indexOf('A') + 1;
      int posB = data.indexOf('B') + 1;
      int posC = data.indexOf('C') + 1;

      // Convert substrings to doubles
      DegA = data.substring(posA, posB - 1).toDouble();
      DegB = data.substring(posB, posC - 1).toDouble();
      DegC = data.substring(posC).toDouble();
      
      // Handle the received command (e.g., print values or perform actions)
      // ...

    } else if (data.toInt() == 0 || data.toInt() == 1) {
      // Handle the case when the incoming data is a single number (0 or 1)
      int receivedNumber = data.toInt();
      if (receivedNumber == 0) {
        //digitalWrite(servoPin, HIGH); // Open >> Move the servo to 0 degrees
        // Perform actions for the case when 0 is received
        // ...
      } else {
        //digitalWrite(servoPin, LOW);  // Closed >> Move the servo to 40 degrees
        // Perform actions for the case when 1 is received
        // ...
      }
    } 
  }


  // 60 rpm >> 1380 PPR (encoder) >> 5520 PPR (quadrature)
  // 5520/360 >> 15.3333333
  // 60 rpm >> 1380 PPR (encoder) >> *4 = 5520 PPR (quadrature)
  // (polea) 5520 *3 = 16560/360 >> 46
  // 180 rpm >> 374 PPR (encoder) >> 1496 PPR (quadrature)
  // 1496/360 >> 4.155555556
  // 180 rpm >> 374 PPR (encoder) >> *4 = 1496 PPR (quadrature)
  // (polea) 1496 *3 = 4488/360 >> 12.46666667 
  
  SetpointA=DegA*46;  
  FeedbackA=counterA/46;
  InputA = (double)counterA;   

  SetpointB=DegB*46;  
  FeedbackB=counterB/46; 
  InputB = (double)counterB;   

  SetpointC=DegC*12.46666667;  
  FeedbackC=counterC/12.46666667; 
  InputC = (double)counterC;

  while(!myPIDA.Compute());             
  if (((long)SetpointA - counterA) == 0){
    digitalWrite(motorA_PWM1, LOW);          
    digitalWrite(motorA_PWM2, LOW);
    if (! qA_ready) {
      // This block will execute only once when the motor reaches the setpoint
      qA_ready = true;   // Set the flag to true so this block won't execute again      
      if (!qA_done) {
        qA_done = true;  // Set the flag to true to prevent further printing
      }
    } 
  }
  else{
    if (OutputA > 0.0){
      digitalWrite(motorA_PWM2, LOW);
      analogWrite(motorA_PWM1, abs(OutputA));
    }
    else{
      digitalWrite(motorA_PWM1, LOW);
      analogWrite(motorA_PWM2, abs(OutputA));
    }
    // Reset the flags when the motor is not at the setpoint
    qA_ready = false;
    qA_done = false;
    allMotorsDone = false;
 
  }

  while(!myPIDB.Compute());             
  if (((long)SetpointB - counterB) == 0){
    digitalWrite(motorB_PWM1, LOW);          
    digitalWrite(motorB_PWM2, LOW);
    if (!qB_ready) {
      // This block will execute only once when the motor reaches the setpoint
      qB_ready = true;   // Set the flag to true so this block won't execute again      
      if (!qB_done) {
        qB_done = true;  // Set the flag to true to prevent further printing
      }
    } 
  }
  else{
    if (OutputB > 0.0){
      digitalWrite(motorB_PWM2, LOW);
      analogWrite(motorB_PWM1, abs(OutputB));
    }
    else{
      digitalWrite(motorB_PWM1, LOW);
      analogWrite(motorB_PWM2, abs(OutputB));
    }
    // Reset the flags when the motor is not at the setpoint
    qB_ready = false;
    qB_done = false;
    allMotorsDone = false;
  }

 while(!myPIDC.Compute());             
  if (((long)SetpointC - counterC) == 0){
    digitalWrite(motorC_PWM1, LOW);          
    digitalWrite(motorC_PWM2, LOW);
    if (!qC_ready) {
    // This block will execute only once when the motor reaches the setpoint
    qC_ready = true;   // Set the flag to true so this block won't execute again
      if (!qC_done) {
        qC_done = true;  // Set the flag to true to prevent further printing
      }
    } 
  }
  else{
    if (OutputC > 0.0){
      digitalWrite(motorC_PWM2, LOW);
      analogWrite(motorC_PWM1, abs(OutputC));
    }
    else{
      digitalWrite(motorC_PWM1, LOW);
      analogWrite(motorC_PWM2, abs(OutputC));
    }
    // Reset the flags when the motor is not at the setpoint
    qC_ready = false;
    qC_done = false;
    allMotorsDone = false;

  }

  // Additional logic to check if all motors are done and the program has started
  if (programStarted && qA_done && qB_done && qC_done && !allMotorsDone) {
    allMotorsDone = true;  // Set the flag to true to prevent further printing
    Serial.print("done/r/n");
    delay(1000);
  }

  // Check if the program is just starting
  if (!programStarted && qA_ready && qB_ready && qC_ready &&
      (DegA != initialDegA || DegB != initialDegB || DegC != initialDegC)) {
    programStarted = true;
  }
}

void encoderA(){            
    antA=actA;

    if(digitalRead(2)==1) bitSet(actA,0); else bitClear(actA,0);
    if(digitalRead(3)==1) bitSet(actA,1); else bitClear(actA,1);
    
    if(antA==3 && actA==1) counterA++;
    if(antA==1 && actA==0) counterA++;
    if(antA==0 && actA==2) counterA++;
    if(antA==2 && actA==3) counterA++;
  
    if(antA==1 && actA==3) counterA--;
    if(antA==0 && actA==1) counterA--;
    if(antA==2 && actA==0) counterA--;
    if(antA==3 && actA==2) counterA--;
}

void encoderB(){            
    antB=actB;

    if(digitalRead(18)==1) bitSet(actB,0); else bitClear(actB,0);
    if(digitalRead(19)==1) bitSet(actB,1); else bitClear(actB,1);
    
    if(antB==3 && actB==1) counterB++;
    if(antB==1 && actB==0) counterB++;
    if(antB==0 && actB==2) counterB++;
    if(antB==2 && actB==3) counterB++;
  
    if(antB==1 && actB==3) counterB--;
    if(antB==0 && actB==1) counterB--;
    if(antB==2 && actB==0) counterB--;
    if(antB==3 && actB==2) counterB--;
}


void encoderC(){            
    antC=actC;

    if(digitalRead(20)==1) bitSet(actC,0); else bitClear(actC,0);
    if(digitalRead(21)==1) bitSet(actC,1); else bitClear(actC,1);
    
    if(antC==3 && actC==1) counterC++;
    if(antC==1 && actC==0) counterC++;
    if(antC==0 && actC==2) counterC++;
    if(antC==2 && actC==3) counterC++;
  
    if(antC==1 && actC==3) counterC--;
    if(antC==0 && actC==1) counterC--;
    if(antC==2 && actC==0) counterC--;
    if(antC==3 && actC==2) counterC--;
}

