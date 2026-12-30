/*
  shotStopper.ino - Example of using an acaia scale to brew by weight with an espresso machine

  Immediately Connects to a nearby acaia scale, 
  tare's the scale when the "in" gpio is triggered (active low),
  and then triggers the "out" gpio to stop the shot once ( goalWeight - weightOffset ) is achieved.

  Tested on a Acaia Pyxis, Arduino nano ESP32, and La Marzocco GS3. 

  Note that only the EEPROM library only supports ESP32-based controllers.

  To set the Weight over BLE, use a BLE app such as LightBlue to connect
  to the "shotStopper" BLE device and read/write to the weight characteristic,
  otherwise the weight is defaulted to 36g.

  Created by Tate Mazer, 2023.

  Released under the MIT license.

  https://github.com/tatemazer/AcaiaArduinoBLE

*/

#include <AcaiaArduinoBLE.h>
#include <EEPROM.h>
#include <esp_timer.h>

#define MAX_OFFSET 5                // In case an error in brewing occured
#define MIN_SHOT_DURATION_S 3       //Useful for flushing the group.
                                    // This ensure that the system will ignore
                                    // "shots" that last less than this duration
#define MAX_SHOT_DURATION_S 50      //Primarily useful for latching switches, since user
                                    // looses control of the paddle once the system
                                    // latches.
#define BUTTON_READ_PERIOD_MS 5
#define WEIGHT_FRESH_MS       1000  // Maximum weight age when taking over a latching paddle
#define START_LIMIT_MS        3000  // Longest the paddle may be on before a scale that was not ready can start the shot
// On Acaia scales the takeover beep is a tare, and the timer commands beep too. The takeover tare can
// stand in for a start tare if the scale was ready late, but it must come before the first coffee: a
// Micra with 2 s/8 s pre-brew delivers none for 10 s. These limits count from when the paddle went on.
#define START_BEEP_LIMIT_MS   1000  // No beeps from here until takeover: they could pass for the takeover beep
#define LATE_START_LIMIT_MS   7000  // No start after this
#define TAKEOVER_LIMIT_MS     7500  // No takeover after this
#define LAST_TARE_MS          9000  // No tare at all after this
#define TARE_ACK_TIMEOUT_MS   800   // Resend a takeover tare not acknowledged after this long; a Lunar can take 0.5 s to act on one
#define TAKEOVER_TARE_RETRIES 2     //  ...at most twice
#define START_TARE_RETRIES    1     // Only without a takeover tare, which otherwise makes up for an ignored start tare
#define NO_ACK_MS             400   // A Lunar acknowledges a command within about 0.2 s, if it accepts commands at all
#define TARE_CONFIRM_BAND_G   0.5   // A tare is confirmed by readings this close to 0 g
#define TARE_CONFIRM_SAMPLES  2     //  ...on this many fresh readings
#define TARE_CONFIRM_GAP_MS   100   //  ...at least this far apart
#define TARE_CONFIRM_TIMEOUT_MS 1500 // Stop the shot if the takeover tare is not confirmed in time
#define STOP_TIMER_RESEND_MS  1000  // Resend the idempotent timer stop once; scales occasionally ignore it
#define DRIP_DELAY_S          3     // Time after the shot ended to measure the final weight
#define LEARN_WINDOW_S        3     //  ...and how much longer to wait for it to settle
#define SETTLED_BAND_G        0.3   // The weight has settled once it stays within this band
#define SETTLED_MS            500   //  ...for this long
#define PADDLE_RETURN_MS      500   // A paddle still on this long after the stop kept the machine running
#define LOOP_STALL_MS         2000  // Release the machine if loop() stops running for this long while holding it on
#define LOOP_RESTART_MS       30000 //  ...and restart if loop() never comes back. Connecting can block for several seconds
#define WATCHER_PERIOD_MS     3     // How often watcher() runs
#define BREAK_READS           10    // The paddle is off after this many off reads in a row. Fewer can come from the mains or a bounce
#define RELEASE_READS         70    //  ...and has been released after this many

#define EEPROM_SIZE 2  // This is 1-Byte
#define WEIGHT_ADDR 0  // Use the first byte of EEPROM to store the goal weight
#define OFFSET_ADDR 1  

#define DEBUG false

#define N 10                        // Number of datapoints used to calculate trend line
#define MAX_DATAPOINTS 1000         // 50 s of a Lunar's weights is about 500
#define STALL_S 0.5                 // After a gap this long the radio may deliver the weights it held up...
#define BURST_S 5.0                 //  ...for this long
#define PACE_S 0.09                 //  ...faster than this. A Lunar sends one about every 0.11 s

//User defined***
#define MOMENTARY false       //Define brew switch style. 
                              // True for momentary switches such as GS3 AV, Silvia Pro
                              // false for latching switches such as Linea Mini/Micra
#define REEDSWITCH false      // Set to true if the brew state is being determined 
                              //  by a reed switch attached to the brew solenoid
#define AUTOTARE true         // Automatically tare when shot is started 
                              // Will tare also 3 seconds after a latching switch brew for non-bookoo scales
                              // (as defined by MOMENTARY)
#define CAN_TARE_START_TIMER false // If set, reset timer, start timer and tare are done in one command (supported by Bookoo scales only)
#define TIMER_ONLY false      // disables brew by weight functionality, and only automates the timer/tare
//***************

// Bench testing only (see tools/bench). Build with -DSHOTSTOPPER_BENCH=1 to replace the
// paddle input with serial commands, allow tare fault injection and disable EEPROM writes.
// A bench build ignores the real paddle: never install one in a machine.
#ifndef SHOTSTOPPER_BENCH
#define SHOTSTOPPER_BENCH 0
#endif

// Board Hardware 
#ifdef ARDUINO_ESP32S3_DEV
  #define LED_RED     46
  #define LED_BLUE    45
  #define LED_GREEN   47
  #define IN          21
  #define OUT         38
  #define REED_IN     18
#elif defined(ARDUINO_ESP32C3_DEV)
  #define LED_RED     21
  #define LED_BLUE    10
  #define LED_GREEN   20
  #define IN          8
  #define OUT         6
  #define REED_IN     7
#else //todo: find nano esp32 identifier
  //LED's are defined by framework
  #define IN          10
  #define OUT         11
  #define REED_IN     9
#endif 

#define BUTTON_STATE_ARRAY_LENGTH 31

typedef enum {BUTTON, WEIGHT, TIME, DISCONNECT, TARE_FAULT, UNDEF} ENDTYPE;

// RGB Colors {Red,Green,Blue}
int RED[3] = {255, 0, 0};
int GREEN[3] = {0, 255, 0};
int BLUE[3] = {0, 0, 255};
int MAGENTA[3] = {255, 0, 255};
int CYAN[3] = {0, 255, 255};
int YELLOW[3] = {255, 255, 0};
int WHITE[3] = {255, 255, 255};
int OFF[3] = {0,0,0};
int currentColor[3] = {0,0,0};

AcaiaArduinoBLE scale(DEBUG);
unsigned long lastWeight_ms = 0;
bool hasWeight = false;
bool warnedStaleWeight = false;
// Set at takeover when the shot-start tare looks ineffective (reading already at
// the stop threshold). Weight stopping pauses until the takeover tare is confirmed.
bool tareSuspect = false;
unsigned long tareRetry_ms = 0;
unsigned long lastTareConfirm_ms = 0;
int tareConfirmSamples = 0;
bool shotLearnable = false;
bool awaitingTare = false;
int tareRetries = 0;
unsigned long tareSent_ms = 0;
bool handshakeRepeated = false;
bool startTareSent = false;
bool timerPending = false; // takeover still has to start the scale's timer
float burstEnd_s = 0;
float settledWeight = 0;
unsigned long settledSince_ms = 0;
bool stopTimerResendPending = false;
unsigned long stopTimerSent_ms = 0;
float currentWeight = 0;
uint8_t goalWeight = 0;      // Goal Weight to be read from EEPROM
float weightOffset = 0;
float error = 0;
int buttonArr[BUTTON_STATE_ARRAY_LENGTH];            // last 4 readings of the button

// button 
int in = REEDSWITCH ? REED_IN : IN;
bool buttonPressed = false; //physical status of button
bool buttonLatched = false; //electrical status of button
bool waitingForPaddleRelease = true; // a paddle already on at power-up is not a new shot
unsigned long lastButtonRead_ms = 0;
unsigned long paddleOn_ms = 0;
int newButtonState = 0;

// Shared with watcher(), which runs in another task
volatile bool holdingMachine = false; // the output has been on since takeover
volatile bool guardReleased = false;
bool watcherRunning = false;          // never take over without it
volatile uint32_t holdStart_ms = 0;
volatile uint32_t loopSeen_ms = 0;
volatile bool paddleSeenOn = false;
volatile bool paddleSeenReleased = false;
volatile uint32_t paddleSeenOn_ms = 0;

struct Shot {
  uint32_t start_ms;       // millis() at the start. Whole milliseconds, so that elapsed time survives the clock wrapping
  float shotTimer;         // Reset when the final drip measurement is made
  float end_s;             // Number of seconds after the shot started
  float expected_end_s;    // Estimated duration of the shot
  float weight[MAX_DATAPOINTS]; // A scatter plot of the weight measurements, along with time_s[]
  float time_s[MAX_DATAPOINTS]; // Number of seconds after the shot starte
  int datapoints;          // Number of datapoitns in the scatter plot
  bool brewing;            // True when actively brewing, otherwise false
  ENDTYPE end;
};

//Initialize shot
Shot shot = {0,0,0,0,{},{},0,false,ENDTYPE::UNDEF};

//BLE peripheral device
BLEService weightService("0x0FFE"); // create service
BLEByteCharacteristic weightCharacteristic("0xFF11",  BLEWrite | BLERead);

#if SHOTSTOPPER_BENCH
bool benchPaddle = false;
bool benchSkipInitialTare = false;
bool benchSkipTakeoverTare = false;

// Serial commands: 1/0 paddle on/off; n normal tares; a skip the shot-start tare;
// b skip both the shot-start and takeover tares; s stall loop() for 5 s; h hang it until the restart.
void benchPollSerial(){
  while(Serial.available()){
    int c = Serial.read();
    if(c == '1' || c == '0'){
      benchPaddle = (c == '1');
      Serial.print("BENCH paddle ");
      Serial.println(benchPaddle ? "ON" : "OFF");
    }else if(c == 'n' || c == 'a' || c == 'b'){
      benchSkipInitialTare = (c != 'n');
      benchSkipTakeoverTare = (c == 'b');
      Serial.print("BENCH mode: ");
      Serial.println(c == 'n' ? "normal tares" : c == 'a' ? "skip initial tare"
                                                         : "skip initial and takeover tares");
    }else if(c == 's' || c == 'h'){
      Serial.println(c == 's' ? "BENCH: loop() stalls for 5 s" : "BENCH: loop() hangs");
      delay(c == 's' ? 5000 : 2 * LOOP_RESTART_MS);
    }
  }
}
#endif

int readPaddle(){
#if SHOTSTOPPER_BENCH
  return benchPaddle;
#else
  return !digitalRead(in); //Active Low
#endif
}

// Fault injection for bench builds; always false otherwise.
bool benchSuppressTare(bool takeover){
#if SHOTSTOPPER_BENCH
  if(takeover ? benchSkipTakeoverTare : benchSkipInitialTare){
    Serial.println(takeover ? "BENCH: takeover tare suppressed" : "BENCH: initial tare suppressed");
    return true;
  }
#endif
  return false;
}

void saveSetting(int address, uint8_t value){
#if SHOTSTOPPER_BENCH
  Serial.print("BENCH: EEPROM write skipped, address ");
  Serial.print(address);
  Serial.print(" value ");
  Serial.println(value);
#else
  EEPROM.write(address, value); //1 byte, 0-255
  EEPROM.commit();
#endif
}

void setup() {
  // A crash or restart leaves the pin as it was. Stop the machine before anything here can block.
  pinMode(OUT, OUTPUT);
  digitalWrite(OUT, LOW);

  setCpuFrequencyMhz(80);
  Serial.begin(9600);
#if SHOTSTOPPER_BENCH
  Serial.println("BENCH TEST BUILD: paddle via serial 1/0, tare faults n/a/b, stalls s/h, EEPROM writes disabled");
#endif
  EEPROM.begin(EEPROM_SIZE);

  // Get stored setpoint and offset
  goalWeight = EEPROM.read(WEIGHT_ADDR);
  weightOffset = EEPROM.read(OFFSET_ADDR)/10.0;
  Serial.print("Goal Weight retrieved: ");
  Serial.println(goalWeight);
  Serial.print("offset retrieved: ");
  Serial.println(weightOffset);

  //If eeprom isn't initialized and has an 
  // unreasonable weight/offset, default to 36g/1.5g
  if( (goalWeight < 10) || (goalWeight > 200) ){
    goalWeight = 36;
    Serial.print("Goal Weight set to: ");
    Serial.println(goalWeight);
  }
  if(weightOffset > MAX_OFFSET){
    weightOffset = 1.5;
    Serial.print("Offset set to: ");
    Serial.println(weightOffset);
  }
  
  // initialize the GPIO hardware
  pinMode(in, INPUT_PULLUP);
  pinMode(LED_RED, OUTPUT);
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_BLUE, OUTPUT);
  setColor(OFF);

  // initialize the BLE hardware
  BLE.begin();
  BLE.setLocalName("shotStopper");
  BLE.setAdvertisedService(weightService);
  weightService.addCharacteristic(weightCharacteristic);
  BLE.addService(weightService);
  weightCharacteristic.writeValue(goalWeight);
  BLE.advertise();

  loopSeen_ms = millis();
  esp_timer_create_args_t timerArgs = {};
  timerArgs.callback = watcher;
  timerArgs.name = "watcher";
  timerArgs.skip_unhandled_events = true; // reads that are due at once say nothing about how long the paddle was off
  esp_timer_handle_t timer;
  watcherRunning = esp_timer_create(&timerArgs, &timer) == ESP_OK
                && esp_timer_start_periodic(timer, WATCHER_PERIOD_MS * 1000ULL) == ESP_OK;
  if(!watcherRunning){
    Serial.println("output guard failed to start, paddle stays in control");
  }
  Serial.println("Bluetooth® device active, waiting for connections...");
}

// loop() cannot read the paddle while a Bluetooth call blocks, and connecting takes seconds. Note since
// when it has been on without a break, and whether it was off for long enough to count as a release.
void watchPaddle(){
  static int offReads = 0;
  if(readPaddle()){
    offReads = 0;
    if(!paddleSeenOn){
      paddleSeenOn_ms = millis();
      paddleSeenOn = true;
    }
  }else if(offReads < RELEASE_READS){
    offReads++;
    if(offReads == BREAK_READS){
      paddleSeenOn = false;
    }
    if(offReads == RELEASE_READS){
      paddleSeenReleased = true;
    }
  }
}

// After takeover nothing else could stop the machine if loop() were stuck: the paddle no longer
// does, and the time limit is part of loop().
void guardOutput(){
  // Read in this order: loop() sets the times before the flag, and on a dual-core chip it can move
  // them on meanwhile. A clock read before them would make that look like a very long stall.
  bool holding = holdingMachine;
  uint32_t seen_ms = loopSeen_ms;
  uint32_t held_ms = holdStart_ms;
  uint32_t now = millis();

  // One second more than loop() allows, so that its own time limit normally comes first.
  if(holding && (now - seen_ms > LOOP_STALL_MS || now - held_ms > (MAX_SHOT_DURATION_S + 1) * 1000UL)){
    digitalWrite(OUT,LOW);
    holdingMachine = false;
    guardReleased = true;
  }
  if(now - seen_ms > LOOP_RESTART_MS){
    esp_restart();
  }
}

// Runs in its own task every WATCHER_PERIOD_MS, even while loop() is blocked or stuck.
void watcher(void*){
  watchPaddle();
  guardOutput();
}

void loop() {
  loopSeen_ms = millis();
#if SHOTSTOPPER_BENCH
  benchPollSerial();
#endif

  if(guardReleased){
    guardReleased = false;
    Serial.println("output guard released the machine");
    if(shot.brewing){
      shot.brewing = false;
      shot.end = ENDTYPE::TIME;
      setBrewingState(false);
    }
  }

  if(scale.isConnected()){
    scaleConnected_task();
  }

  if(!scale.isConnected()){
    lastWeight_ms = 0;
    hasWeight = false;
    stopTimerResendPending = false;
    shotLearnable = false;
    if(shot.brewing){
      shot.brewing = false;
      shot.end = ENDTYPE::DISCONNECT;
      setBrewingState(false);
    }

    // Keep following the paddle, so releasing it while disconnected re-arms the next shot.
    updatePaddle();

    // The machine is already released: connecting can block for a few seconds.
    setColor(RED);
    currentWeight = 0;
    if(scale.init("", true)){
      setColor(YELLOW);
    }
  }
}

// On Acaia scales the takeover beep is also a tare, so a shot that starts late can do without the start tare.
bool takeoverTares(){
  return AUTOTARE && !TIMER_ONLY && !MOMENTARY && scale.beepTares();
}

uint32_t paddleOnFor_ms(){
  return millis() - paddleOn_ms;
}

// Whether a beep now could neither pass for the takeover beep nor, being a tare, erase coffee.
bool mayBeep(){
  return !takeoverTares()
      || (buttonLatched ? shotElapsed_s() * 1000 <= LAST_TARE_MS : paddleOnFor_ms() <= START_BEEP_LIMIT_MS);
}

// A start sends its commands within about 0.3 s, but any of them can block. What comes much later than
// planned could pass for the takeover beep as well.
bool startOnTime(){
  return !takeoverTares() || paddleOnFor_ms() <= START_BEEP_LIMIT_MS + 500;
}

// The Lunar only beeps when it performs a tare, so watch for its acknowledgement.
void expectTare(int retries){
  awaitingTare = true;
  tareRetries = retries;
  tareSent_ms = millis();
}

void setBrewingState(bool brewing){
  if(brewing){
    // On Acaia scales, count from when the paddle went on, even if the scale was only ready later. A
    // late start then takes over at once. It sends nothing before that, so that nothing beeps.
    bool late = !mayBeep();
    Serial.println(late ? "shot started late" : "shot started");
    shot.start_ms = takeoverTares() ? paddleOn_ms : millis();
    shot.end_s = 0; // a previous shot's end time must not be analysed during this one
    shot.shotTimer = 0;
    shot.datapoints = 0;
    shot.expected_end_s = MAX_SHOT_DURATION_S; // don't reuse the previous shot's prediction
    warnedStaleWeight = false;
    tareSuspect = false;
    tareConfirmSamples = 0;
    shotLearnable = false;
    stopTimerResendPending = false; // must not stop the new shot's timer
    handshakeRepeated = false;
    startTareSent = false;
    timerPending = late;
    if (CAN_TARE_START_TIMER && AUTOTARE && !benchSuppressTare(false)) {
      scale.tareStartTimer();
    } else if(!late){
      scale.resetTimer();
      timerPending = !startOnTime();
      if(!timerPending){
        scale.startTimer();
      }
      startTareSent = AUTOTARE && startOnTime();
      if(startTareSent && !benchSuppressTare(false)){
        scale.tare();
      }
    }
    expectTare(takeoverTares() ? 0 : START_TARE_RETRIES);
    awaitingTare = startTareSent;
    Serial.println("Weight Timer End");
  }else{
    // Applies before and after takeover: a paddle still held after an automatic
    // stop or a scale disconnect must not be treated as a new press.
    bool waitForRelease = !TIMER_ONLY && !MOMENTARY
                      && (shot.end == ENDTYPE::TIME || shot.end == ENDTYPE::WEIGHT
                          || shot.end == ENDTYPE::TARE_FAULT
                          || shot.end == ENDTYPE::DISCONNECT);
    if(waitForRelease){
      waitingForPaddleRelease = true;
      paddleSeenReleased = false; // an earlier release does not count
    }
    // The offset models overshoot after a weight stop; other endings say nothing about it.
    shotLearnable = (shot.end == ENDTYPE::WEIGHT);
    tareSuspect = false;
    shot.end_s = shotElapsed_s();
    if(!TIMER_ONLY
    && MOMENTARY
    && (ENDTYPE::WEIGHT == shot.end || ENDTYPE::TIME == shot.end)){
      digitalWrite(OUT,HIGH);Serial.println("wrote high");
      delay(300);
      digitalWrite(OUT,LOW);Serial.println("wrote low");
      buttonPressed = false;
    }else if(!TIMER_ONLY && !MOMENTARY){
      buttonLatched = false;
      buttonPressed = false;
      digitalWrite(OUT,LOW); Serial.println("wrote low");
      holdingMachine = false;
      Serial.println("Button Unlatched and not pressed");
    }

    if(waitForRelease && newButtonState){
      Serial.println("waiting for paddle release before next shot");
    }
    Serial.print("ShotEnded by ");
    switch (shot.end) {
      case ENDTYPE::TIME:
        Serial.println("time");
        break;
      case ENDTYPE::WEIGHT:
        Serial.println("weight");
        break;
      case ENDTYPE::BUTTON:
        Serial.println("button");
        break;
      case ENDTYPE::DISCONNECT:
        Serial.println("disconnect");
        break;
      case ENDTYPE::TARE_FAULT:
        Serial.println("tare fault");
        break;
      case ENDTYPE::UNDEF:
        Serial.println("undef");
        break;
    }

    if(scale.isConnected()){
      scale.stopTimer();
      stopTimerResendPending = true;
      stopTimerSent_ms = millis();
    }
  } 

  // Reset
  shot.end = ENDTYPE::UNDEF;
}
void calculateEndTime(Shot* s){
  
  // Do not  predict end time if there aren't enough espresso measurements yet
  if( (s->datapoints < N) || (s->weight[s->datapoints-1] < 10) ){
    s->expected_end_s = MAX_SHOT_DURATION_S;
  }
  else{
    //Get line of best fit (y=mx+b) from the last 10 measurements 
    float sumXY = 0, sumX = 0, sumY = 0, sumSquaredX = 0, m = 0, b = 0, meanX = 0, meanY = 0;

    for(int i = s->datapoints - N; i < s->datapoints; i++){
      sumXY+=s->time_s[i]*s->weight[i];
      sumX+=s->time_s[i];
      sumY+=s->weight[i];
      sumSquaredX += ( s->time_s[i] * s->time_s[i] );
    }

    m = (N*sumXY-sumX*sumY) / (N*sumSquaredX-(sumX*sumX));
    meanX = sumX/N;
    meanY = sumY/N;
    b = meanY-m*meanX;

    //Calculate time at which goal weight will be reached (x = (y-b)/m)
    // if M is negative (which can happen during a blooming shot when the flow stops) assume max duration (issue #29)
    // With no flow, avoid dividing by zero: the goal is either already reached or not reachable.
    float threshold = goalWeight - weightOffset;
    if(m < 0){
      s->expected_end_s = MAX_SHOT_DURATION_S;
    }else if(m == 0){
      s->expected_end_s = (b >= threshold) ? s->time_s[s->datapoints-1] : MAX_SHOT_DURATION_S;
    }else{
      s->expected_end_s = (threshold - b)/m;
    }
  }
}

float shotElapsed_s(){
  return (uint32_t)(millis() - shot.start_ms) / 1000.0f;
}

void setColor(int rgb[3]){
  analogWrite(LED_RED,   255-rgb[0] );
  analogWrite(LED_GREEN, 255-rgb[1] );
  analogWrite(LED_BLUE,  255-rgb[2] );
  currentColor[0] = rgb[0];
  currentColor[1] = rgb[1];
  currentColor[2] = rgb[2];
}

void updatePaddle(){
  // Off for a while, but only the watcher saw it. Report one pass with the paddle off, which ends the
  // shot or arms the next one, whatever the paddle does now.
  if(paddleSeenReleased){
    paddleSeenReleased = false;
    if(newButtonState){
      memset(buttonArr, 0, sizeof(buttonArr));
      newButtonState = 0;
      waitingForPaddleRelease = false;
      return;
    }
  }

  // Read button every period
  if(millis() - lastButtonRead_ms > BUTTON_READ_PERIOD_MS){
    lastButtonRead_ms = millis();

    //push back for new entry
    for(int i = BUTTON_STATE_ARRAY_LENGTH - 2;i>=0;i--){
      buttonArr[i+1] = buttonArr[i];
    }
    buttonArr[0] = readPaddle();

    //only return 1 if contains 1
    // Also assume the button is off for a few milliseconds
    // after the shot is done, there can be residual noise
    // from the reed switch
    bool wasOn = newButtonState;
    newButtonState = 0;
    for(int i=0; i<BUTTON_STATE_ARRAY_LENGTH; i++){
      if(buttonArr[i]){
        newButtonState = 1;          
      }
      //Serial.print(buttonArr[i]);
    }
    //Serial.println();

    // Only real debounced input can re-arm; the reed ignore window is synthetic.
    if(!newButtonState){
      waitingForPaddleRelease = false;
    }

    //The reed switch measurements require a small amount of delay for accuracy.
    //  if the shot just stopped, assume that the reed switch should read "open" for the first 0.5s
    if(REEDSWITCH && !shot.brewing && shotElapsed_s() < shot.end_s + 1){
      //Serial.println("force reedSwitch Off");
      newButtonState = 0;
    }
    if(newButtonState && !wasOn){
      paddleOn_ms = paddleSeenOn ? paddleSeenOn_ms : millis();
    }
  }
}

void scaleConnected_task(){
  // Check for setpoint updates
  BLE.poll();
  if (weightCharacteristic.written()) {
    int target = weightCharacteristic.value();
    if(target < 10 || target > 200){ // as in setup(): 0 g would stop at once, 255 g would run into the time limit
      Serial.print("goal weight ignored: ");
      Serial.println(target);
      weightCharacteristic.writeValue(goalWeight); // show the app what still applies
    }else{
      Serial.print("goal weight updated from ");
      Serial.print(goalWeight);
      Serial.print(" to ");
      goalWeight = target;
      Serial.println(goalWeight);
      saveSetting(WEIGHT_ADDR, goalWeight);
      calculateEndTime(&shot);
    }
  }

  // Send a heartbeat message to the scale periodically to maintain connection
  if(scale.heartbeatRequired()){
    scale.heartbeat();
  }

  // always call newWeightAvailable to actually receive the datapoint from the scale,
  // otherwise getWeight() will return stale data
  if(scale.newWeightAvailable()){
    currentWeight = scale.getWeight();
    lastWeight_ms = millis();
    hasWeight = true;

    Serial.print(currentWeight);

    if(fabs(currentWeight - settledWeight) > SETTLED_BAND_G){
      settledWeight = currentWeight;
      settledSince_ms = millis();
    }

    // update shot trajectory
    if(shot.brewing && !TIMER_ONLY && tareSuspect){
      // Untrusted reference: only look for the takeover tare taking effect.
      if(fabs(currentWeight) <= TARE_CONFIRM_BAND_G){
        if(tareConfirmSamples == 0 || millis() - lastTareConfirm_ms >= TARE_CONFIRM_GAP_MS){
          tareConfirmSamples++;
          lastTareConfirm_ms = millis();
        }
      }else{
        tareConfirmSamples = 0;
      }
      if(tareConfirmSamples >= TARE_CONFIRM_SAMPLES){
        tareSuspect = false;
        shot.datapoints = 0;
        shot.expected_end_s = MAX_SHOT_DURATION_S;
        Serial.print(" tare confirmed at ");
        Serial.print(shotElapsed_s());
        Serial.print("s, weight stop re-enabled");
      }
    }
    else if(shot.brewing && !TIMER_ONLY && shot.datapoints < MAX_DATAPOINTS){
      // Weights held up by a radio stall arrive in a burst, faster than the scale sends them. One by one
      // they would look like a very fast flow, so keep only the latest.
      float weightAt_s = shotElapsed_s();
      float gap_s = shot.datapoints > 0 ? weightAt_s - shot.time_s[shot.datapoints-1] : 2 * STALL_S;
      if(gap_s > STALL_S){
        burstEnd_s = weightAt_s + BURST_S;
      }else if(gap_s < PACE_S && weightAt_s < burstEnd_s){
        shot.datapoints--;
      }
      shot.time_s[shot.datapoints] = weightAt_s;
      shot.weight[shot.datapoints] = currentWeight;
      shot.shotTimer = shot.time_s[shot.datapoints];
      shot.datapoints++;

      Serial.print(" ");
      Serial.print(shot.shotTimer);

      //get the likely end time of the shot
      calculateEndTime(&shot);
      Serial.print(" ");
      Serial.print(shot.expected_end_s);
    }
    Serial.println();
  }

  if(!scale.isConnected()){
    return; // loop() releases the machine before reconnecting
  }

  if(guardReleased){
    return; // one of these calls blocked for too long. loop() ends the shot
  }

  // Weights arrive, but the scale has acknowledged nothing since it connected. A Lunar acknowledges
  // every command, so it may have missed the identify message and be ignoring them all. Repeat the
  // handshake and the timer commands, once after the start and once after takeover. A scale that
  // never acknowledges anything is not tared again.
  if(shot.brewing && !handshakeRepeated && scale.ignoresCommands()
  && millis() - tareSent_ms >= NO_ACK_MS){
    handshakeRepeated = true;
    scale.repeatHandshakeNow();
    bool quiet = !mayBeep();
    if(!quiet && (!buttonLatched || timerPending)){
      scale.resetTimer();
      quiet = !buttonLatched && !startOnTime();
    }
    if(quiet){
      timerPending = true; // left to takeover
    }else{
      scale.startTimer();
    }
    tareSent_ms = millis() - TARE_ACK_TIMEOUT_MS + NO_ACK_MS; // look for an acknowledgement soon
  }

  // Resend a takeover tare the scale did not act on: it neither beeped nor zeroed the cup.
  else if(awaitingTare){
    if(scale.tareDone()){
      awaitingTare = false;
      Serial.print("tare acknowledged after ");
      Serial.print(millis() - tareSent_ms);
      Serial.println(" ms");
    }else if(!shot.brewing){
      awaitingTare = false;
    }else if(millis() - tareSent_ms >= TARE_ACK_TIMEOUT_MS){
      if(scale.confirmsTare()){
        Serial.println("tare not acknowledged");
      }
      awaitingTare = scale.confirmsTare() && tareRetries > 0 && mayBeep();
      if(awaitingTare){
        tareRetries--;
        scale.tare();
        tareSent_ms = tareRetry_ms = millis(); // a suspect tare gets its full confirmation time again
        shot.datapoints = 0;
        shot.expected_end_s = MAX_SHOT_DURATION_S;
      }
    }
  }

  if(stopTimerResendPending && !shot.brewing
  && millis() - stopTimerSent_ms >= STOP_TIMER_RESEND_MS){
    stopTimerResendPending = false;
    scale.stopTimer();
  }

  updatePaddle();

  bool weightFresh = hasWeight && millis() - lastWeight_ms <= WEIGHT_FRESH_MS;
  if(!TIMER_ONLY && !MOMENTARY && shot.brewing && !buttonLatched
  && newButtonState && shotElapsed_s() > MIN_SHOT_DURATION_S
  && !weightFresh && !warnedStaleWeight){
    Serial.println("no fresh scale data, not taking over, paddle stays in control");
    warnedStaleWeight = true;
  }

  // SHOT INITIATION EVENTS --------------------------------

  // The scale was not ready when the paddle went on. A late start is fine while the cup is still
  // empty; after that its tares would erase coffee, so leave this shot to the paddle.
  if(!MOMENTARY && newButtonState && buttonPressed == false && !waitingForPaddleRelease
  && paddleOnFor_ms() > (takeoverTares() ? LATE_START_LIMIT_MS : START_LIMIT_MS)){
    Serial.println("scale was not ready in time, paddle stays in control until released");
    waitingForPaddleRelease = true;
  }
  
  //button just pressed (and released)
  if(newButtonState && buttonPressed == false && !waitingForPaddleRelease
  && (MOMENTARY || scale.isReady())
  && (mayBeep() || paddleOnFor_ms() > MIN_SHOT_DURATION_S * 1000)){ // a late start waits for takeover
    Serial.println("ButtonPressed");
    buttonPressed = true;
    if(!MOMENTARY || REEDSWITCH){
      shot.brewing = true;
      setBrewingState(shot.brewing);
    }
  }
    
  // button held. Take over for the rest of the shot.
  // Keep elapsed timing independent of packets, but only take over with fresh data.
  else if(!TIMER_ONLY
  && !MOMENTARY 
  && shot.brewing 
  && !buttonLatched 
  && newButtonState
  && readPaddle() // on right now: newButtonState still reads on for about 0.2 s after a release
  && paddleSeenOn && millis() - paddleSeenOn_ms > MIN_SHOT_DURATION_S * 1000 // for 3 s without a break
  && weightFresh
  && watcherRunning
  && (shotElapsed_s() > MIN_SHOT_DURATION_S)
  && (shotElapsed_s() <= MAX_SHOT_DURATION_S)
  && (!takeoverTares() || paddleOnFor_ms() <= TAKEOVER_LIMIT_MS)
  ){
    digitalWrite(OUT,HIGH);
    holdStart_ms = shot.start_ms;
    loopSeen_ms = millis();
    holdingMachine = true; // last, so that guardOutput() never sees it with older times
    buttonLatched = true;
    // Get the scale to beep to inform user. Log afterwards: a slow log line must not delay the tare.
    if(AUTOTARE){
      // A reading already at the stop threshold means the shot-start tare did not take. A late
      // start sent none, so its cup may be untared as well.
      bool suspect = scale.beepTares() && (!startTareSent || currentWeight >= (goalWeight - weightOffset));
      bool suppressed = benchSuppressTare(true);
      if(!suppressed){
        scale.beep();
      }
      if(scale.beepTares()){
        expectTare(TAKEOVER_TARE_RETRIES);
        awaitingTare = !suppressed; // a suppressed tare is not resent either
        handshakeRepeated = false;
        if(timerPending){
          scale.resetTimer();
          scale.startTimer();
        }
        // The beep is an Acaia tare: earlier points and predictions use the old reference.
        shot.datapoints = 0;
        shot.expected_end_s = MAX_SHOT_DURATION_S;
      }
      if(suspect){
        tareSuspect = true;
        tareRetry_ms = millis();
        tareConfirmSamples = 0;
        Serial.print(startTareSent ? "initial tare looks ineffective (" : "no start tare (");
        Serial.print(currentWeight);
        Serial.println("g at takeover), weight stop paused until the takeover tare is confirmed");
      }
    }
    Serial.println("Button Latched");
    Serial.println("wrote high");
  }

  // SHOT COMPLETION EVENTS --------------------------------

  //button released
  else if(!buttonLatched 
  && !newButtonState 
  && buttonPressed == true 
  ){
    Serial.println("Button Released");
    buttonPressed = false;
    shot.brewing = !shot.brewing;
    if(!shot.brewing){
      shot.end = ENDTYPE::BUTTON;
    }
    setBrewingState(shot.brewing);
  }
    
  //Max duration reached
  else if(!TIMER_ONLY 
  && shot.brewing 
  && shotElapsed_s() > MAX_SHOT_DURATION_S ){
    shot.brewing = false;
    Serial.println("Max brew duration reached");
    shot.end = ENDTYPE::TIME;
    setBrewingState(shot.brewing);
  }

  // Takeover tare never confirmed: the weight reference cannot be trusted.
  else if(shot.brewing
  && tareSuspect
  && millis() - tareRetry_ms > TARE_CONFIRM_TIMEOUT_MS){
    shot.brewing = false;
    Serial.print("tare not confirmed, stopping shot at ");
    Serial.print(currentWeight);
    Serial.println("g");
    shot.end = ENDTYPE::TARE_FAULT;
    setBrewingState(shot.brewing);
  }

  //End shot. With half the goal in the cup, compare the prediction with the clock: weights that stop
  // arriving near the goal must not keep the machine on. Before that it is too rough to act on
  // without a newer weight.
  float now_s = currentWeight >= goalWeight / 2.0 ? shotElapsed_s() : shot.shotTimer;
  if(!TIMER_ONLY 
  && shot.brewing 
  && (MOMENTARY || buttonLatched)              // before takeover only the paddle can stop it
  && shot.expected_end_s < MAX_SHOT_DURATION_S // otherwise there is no prediction
  && now_s >= shot.expected_end_s
  && now_s >  MIN_SHOT_DURATION_S
  ){
    Serial.println("weight achieved");
    shot.brewing = false;
    shot.end = ENDTYPE::WEIGHT;
    setBrewingState(shot.brewing); 
  }

  // SHOT ANALYSIS  --------------------------------

  // Learn the offset from the weight left in the cup once it has stopped dripping. Only a settled
  // reading soon after the stop shows the overshoot: not one from before the stop, from a cup that
  // was touched or put back later, or from a machine that a paddle still on kept running.
  if(shotLearnable && !shot.brewing){
    float sinceEnd_s = shotElapsed_s() - shot.end_s;
    if(!MOMENTARY && newButtonState && sinceEnd_s * 1000 > PADDLE_RETURN_MS){
      Serial.println("paddle still on after the stop, offset unchanged");
      shotLearnable = false;
    }else if(weightFresh && currentWeight < goalWeight - weightOffset - MAX_OFFSET){
      Serial.println("cup removed after the stop, offset unchanged");
      shotLearnable = false;
    }else if(sinceEnd_s > DRIP_DELAY_S + LEARN_WINDOW_S){
      Serial.println("no settled final weight, offset unchanged");
      shotLearnable = false;
    }else if(sinceEnd_s > DRIP_DELAY_S
    && weightFresh
    && lastWeight_ms - settledSince_ms >= SETTLED_MS // readings that far apart, not one followed by silence
    && currentWeight >= (goalWeight - weightOffset)){
      shotLearnable = false;

      Serial.print("I detected a final weight of ");
      Serial.print(currentWeight);
      Serial.print("g. The goal was ");
      Serial.print(goalWeight);
      Serial.print("g with a negative offset of ");
      Serial.print(weightOffset);

      if( abs(currentWeight - goalWeight + weightOffset) > MAX_OFFSET ){
        Serial.print("g. Error assumed. Offset unchanged. ");
      }
      else{
        Serial.print("g. Next time I'll create an offset of ");
        weightOffset += currentWeight - goalWeight;
        Serial.print(weightOffset);

        saveSetting(OFFSET_ADDR, weightOffset*10);
      }
      Serial.println();
    }
  }

  showStatus();
}

// Red: no scale (set in loop()). Yellow: connected, but not ready. Green: ready.
// Blinking green and blue: shot running, and the paddle still stops it.
// Blue: the controller has taken over. Magenta: it will not take over this shot, so the paddle stops it.
void showStatus(){
  bool tooLate = shot.brewing && !buttonLatched && takeoverTares() && paddleOnFor_ms() > TAKEOVER_LIMIT_MS;
  if(tooLate || (!shot.brewing && waitingForPaddleRelease && newButtonState)){
    setColor(MAGENTA);
  }else if(shot.brewing){
    setColor( buttonLatched || (millis()/1000)%2 == 0 ? BLUE : GREEN );
  }else{
    setColor(hasWeight && scale.isReady() ? GREEN : YELLOW);
  }
}