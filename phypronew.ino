
#include <Wire.h>
#include <RTClib.h>
#include <LiquidCrystal_I2C.h>
#include <Servo.h>

// ---------- COMPONENTS ----------
RTC_DS3231 rtc;
LiquidCrystal_I2C lcd(0x27, 16, 2);

Servo motor1;  // 180-degree positional servo
Servo motor2;  // 360-degree continuous-rotation servo

// ---------- PINS ----------
const int motor1Pin = 10;
const int motor2Pin = 9;

// ---------- SCHEDULE STRUCTURE ----------
struct ScheduleEntry {
  int hour;
  int min;
  int sec;
  int angle1;
  int angle2;
};

// angle1 = exact angle for 180-degree servo
// angle2 = approximate movement duration setting for continuous servo
const ScheduleEntry scheduleTable[] = {
  {7,  0, 0,  20, 30},
  {8,  0, 0,  35, 45},
  {9,  0, 0,  50, 60},
  {10, 0, 0,  70, 90},
  {11, 0, 0,  90, 120},
  {12, 0, 0, 110, 150},
  {13, 0, 0, 120, 180},
  {14, 0, 0, 100, 150},
  {15, 0, 0,  80, 120},
  {16, 0, 0,  60, 90},
  {17, 0, 0,  30, 45}
};

const int scheduleCount =
  sizeof(scheduleTable) / sizeof(scheduleTable[0]);

// Prevents the same schedule entry running repeatedly that day
int lastExecutedDay[sizeof(scheduleTable) / sizeof(scheduleTable[0])];

// ---------- CONTINUOUS SERVO SETTINGS ----------
const int motor2Stop = 90;
const int motor2Forward = 100;
const int motor2Reverse = 80;

// Adjust this to calibrate movement duration.
// This is NOT a degrees-to-time conversion.
const int motor2TimePerSettingMs = 10;

// ---------- SETUP ----------
void setup() {
  Serial.begin(9600);
  Wire.begin();

  motor1.attach(motor1Pin);
  motor2.attach(motor2Pin);

  motor1.write(90);
  motor2.write(motor2Stop);

  lcd.init();
  lcd.backlight();

  if (!rtc.begin()) {
    lcd.print("RTC not found!");
    while (1);
  }

  // Set RTC to compile time only if its battery/time was lost
  if (rtc.lostPower()) {
    rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
  }

  for (int i = 0; i < scheduleCount; i++) {
    lastExecutedDay[i] = -1;
  }

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Solar Tracker");
  lcd.setCursor(0, 1);
  lcd.print("System Ready");
  delay(2000);
  lcd.clear();
}

// ---------- LOOP ----------
void loop() {
  DateTime now = rtc.now();

  // Display current time
  lcd.setCursor(0, 0);
  lcd.print("TIME: ");
  printTwoDigits(now.hour());
  lcd.print(":");
  printTwoDigits(now.minute());
  lcd.print(":");
  printTwoDigits(now.second());
  lcd.print("  ");

  // Display current 180-degree servo angle
  lcd.setCursor(0, 1);
  lcd.print("M1:");
  lcd.print(motor1.read());
  lcd.print(" deg       ");

  // Check schedule
  for (int i = 0; i < scheduleCount; i++) {
    if (now.hour() == scheduleTable[i].hour &&
        now.minute() == scheduleTable[i].min &&
        now.second() == scheduleTable[i].sec &&
        lastExecutedDay[i] != now.day()) {

      executeSchedule(i);
      lastExecutedDay[i] = now.day();
    }
  }

  delay(200);
}

// ---------- EXECUTE SCHEDULE ----------
void executeSchedule(int index) {
  int targetAngle1 = scheduleTable[index].angle1;
  int movementSetting2 = scheduleTable[index].angle2;

  // Move 180-degree servo to exact position
  motor1.write(constrain(targetAngle1, 0, 180));

  // Continuous-rotation servo: approximate timed movement
  int duration = movementSetting2 * motor2TimePerSettingMs;

  motor2.write(motor2Forward);
  delay(duration);
  motor2.write(motor2Stop);

  // Update LCD
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Schedule Done");
  lcd.setCursor(0, 1);
  lcd.print("M1:");
  lcd.print(targetAngle1);
  lcd.print(" M2: timed");
  delay(1500);
  lcd.clear();

  Serial.print("Schedule entry: ");
  Serial.println(index);
}

// ---------- DISPLAY HELPER ----------
void printTwoDigits(int number) {
  if (number < 10) {
    lcd.print("0");
  }
  lcd.print(number);
}
