// SmartLine Robot - Firmware Arduino Nano ATmega328P
// ENSA Kenitra 2026 - Said Djamel Ben Imane
// Pinout: IR=D8-D12, TRIG=A0, ECHO=A1
// L298N: ENA=D5, IN1=D3, IN2=D4, ENB=D7, IN3=D6, IN4=D2

const int IR_PINS[5] = {8, 9, 10, 11, 12};
const int TRIG_PIN = A0;
const int ECHO_PIN = A1;
const int ENA=5, IN1=3, IN2=4;
const int ENB=7, IN3=6, IN4=2;

float Kp=30.0, Ki=0.05, Kd=2.0;
float error=0, prevError=0, integral=0;
const int BASE_SPEED = 150;
const float STOP_DIST=18.0, SLOW_DIST=35.0;

String mode = "AUTO";
int manualL=0, manualR=0;
unsigned long lastCmd=0;
unsigned long lastSend=0;

void setup() {
  Serial.begin(115200);
  for(int i=0;i<5;i++) pinMode(IR_PINS[i],INPUT);
  pinMode(TRIG_PIN,OUTPUT); pinMode(ECHO_PIN,INPUT);
  pinMode(ENA,OUTPUT); pinMode(IN1,OUTPUT); pinMode(IN2,OUTPUT);
  pinMode(ENB,OUTPUT); pinMode(IN3,OUTPUT); pinMode(IN4,OUTPUT);
  stopMotors();
  Serial.println("SMARTLINE_READY");
}

void loop() {
  if(Serial.available()){
    String cmd=Serial.readStringUntil('\n');
    cmd.trim(); parseCommand(cmd);
  }
  if(mode=="MANUAL" && (millis()-lastCmd>500)) stopMotors();
  int ir[5];
  for(int i=0;i<5;i++) ir[i]=digitalRead(IR_PINS[i]);
  float dist=measureDistance();
  int leftSpeed=0, rightSpeed=0;
  if(mode=="AUTO"){
    if(dist<STOP_DIST){ stopMotors(); }
    else {
      int weights[5]={-2,-1,0,1,2};
      float num=0,den=0;
      for(int i=0;i<5;i++){
        int active=(ir[i]==0)?1:0;
        num+=weights[i]*active; den+=active;
      }
      error=(den>0)?(num/den):prevError;
      integral+=error; integral=constrain(integral,-100,100);
      float deriv=error-prevError; prevError=error;
      float pid=Kp*error+Ki*integral+Kd*deriv;
      int base=BASE_SPEED;
      if(dist<SLOW_DIST) base=BASE_SPEED/2;
      leftSpeed=constrain(base+(int)pid,0,255);
      rightSpeed=constrain(base-(int)pid,0,255);
      setMotors(leftSpeed,rightSpeed);
    }
  }
  if(millis()-lastSend>=100){
    lastSend=millis();
    Serial.print("IR:");
    for(int i=0;i<5;i++){ Serial.print(ir[i]); if(i<4) Serial.print(","); }
    Serial.print(";DIST:"); Serial.print(dist,1);
    Serial.print(";L:"); Serial.print(leftSpeed);
    Serial.print(";R:"); Serial.print(rightSpeed);
    Serial.print(";PID:"); Serial.print(error,2);
    Serial.print(";UP:"); Serial.println(millis());
  }
}

float measureDistance(){
  digitalWrite(TRIG_PIN,LOW); delayMicroseconds(2);
  digitalWrite(TRIG_PIN,HIGH); delayMicroseconds(10);
  digitalWrite(TRIG_PIN,LOW);
  long d=pulseIn(ECHO_PIN,HIGH,30000);
  return d==0?200.0:(d/2.0)*0.0343;
}

void setMotors(int left,int right){
  if(left>0){digitalWrite(IN1,HIGH);digitalWrite(IN2,LOW);analogWrite(ENA,left);}
  else if(left<0){digitalWrite(IN1,LOW);digitalWrite(IN2,HIGH);analogWrite(ENA,-left);}
  else{digitalWrite(IN1,LOW);digitalWrite(IN2,LOW);analogWrite(ENA,0);}
  if(right>0){digitalWrite(IN3,HIGH);digitalWrite(IN4,LOW);digitalWrite(ENB,HIGH);}
  else if(right<0){digitalWrite(IN3,LOW);digitalWrite(IN4,HIGH);digitalWrite(ENB,HIGH);}
  else{digitalWrite(IN3,LOW);digitalWrite(IN4,LOW);digitalWrite(ENB,LOW);}
}

void stopMotors(){
  analogWrite(ENA,0); digitalWrite(ENB,LOW);
  digitalWrite(IN1,LOW); digitalWrite(IN2,LOW);
  digitalWrite(IN3,LOW); digitalWrite(IN4,LOW);
}

void parseCommand(String cmd){
  if(cmd=="AUTO"){ mode="AUTO"; Serial.println("ACK:AUTO"); }
  else if(cmd=="STOP"){ stopMotors(); Serial.println("ACK:STOP"); }
  else if(cmd.startsWith("M:")){
    mode="MANUAL"; lastCmd=millis();
    int lIdx=cmd.indexOf('L'), rIdx=cmd.indexOf('R',lIdx);
    if(lIdx>=0&&rIdx>=0){
      manualL=cmd.substring(lIdx+1,rIdx-1).toInt();
      manualR=cmd.substring(rIdx+1).toInt();
      setMotors(manualL,manualR);
      Serial.print("ACK:M:L"); Serial.print(manualL);
      Serial.print(",R"); Serial.println(manualR);
    }
  }
}
