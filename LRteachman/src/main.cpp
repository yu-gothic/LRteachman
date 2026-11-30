
#include <Arduino.h>
#include <Wire.h>
#include <PCA9685.h>

PCA9685 pwm(0x40);

// サーボ設定
const int SERVO_MIN = 102;
const int SERVO_MAX = 512;
const int SERVO_COUNT = 5;
const int FIFTH_SERVO = SERVO_COUNT - 1;

// ボタン
const int BUTTON_A = 2;
const int BUTTON_B = 3;

// 角度を指令してからPWMを停止するまでの時間
const unsigned long SERVO_SETTLE_MS = 500;
// サーボ0〜3を動かす段階に入ってから、各サーボが動き始めるまでの時間（ms）
const unsigned long OUTBOUND_START_DELAY_MS[FIFTH_SERVO] = {0, 400, 800, 1050};
const unsigned long RETURN_START_DELAY_MS[FIFTH_SERVO] = {0, 400, 800, 1050};
// 5台目の開始待ち。行きは4台の動作後、帰りは復帰処理の開始時点が基準
const unsigned long FIFTH_SERVO_OUTBOUND_DELAY_MS = 0;
const unsigned long FIFTH_SERVO_RETURN_DELAY_MS = 0;
// 5台目だけ10msごとに最大3°ずつ動かす
const unsigned long FIFTH_SERVO_STEP_INTERVAL = 10;
const int FIFTH_SERVO_ANGLE_STEP = 3;

// 角度B到達後、角度Aに戻るまでの時間
const unsigned long RETURN_DELAY = 6000;

// サーボごとの角度
struct ServoConfig {
    int angleA;
    int angleB;
};

ServoConfig config[SERVO_COUNT] = {
    {135,   5},  // ↖
    { 42, 172},  // ↗
    {165, 177},  // ↙
    { 15,   3},  // ↘
    {  0, 180}   // 5つ目
};

int currentAngle[SERVO_COUNT];
int targetAngle[SERVO_COUNT];
unsigned long commandedAt[SERVO_COUNT] = {0};
bool servoMoving[SERVO_COUNT] = {false};

// ボタンのチャタリング対策
const unsigned long DEBOUNCE_MS = 30;
const int buttonPins[2] = {BUTTON_A, BUTTON_B};

bool lastReading[2] = {HIGH, HIGH};
bool stableState[2] = {HIGH, HIGH};
unsigned long lastChange[2] = {0, 0};


// 動作状態
enum MotionState {
    IDLE,
    MOVING_TO_B,
    STARTING_FIFTH,
    WAITING,
    RETURNING_FIFTH,
    RETURNING
};

MotionState motionState = IDLE;
unsigned long staggeredMoveStartedAt = 0;

unsigned long reachedBAt = 0;
int pendingServo4Angle = 90;

// サーボに角度を指令
void servoWrite(int channel, int angle) {
    angle = constrain(angle, 0, 180);

    int pulse = map(angle, 0, 180, SERVO_MIN, SERVO_MAX);
    pwm.setPWM(channel, 0, pulse);
}

void servoStop(int channel) {
    pwm.setPWM(channel, 0, 0);
}

// サーボ0〜3の移動完了判定
bool firstFourReachedTarget() {
    for (int ch = 0; ch < 4; ch++) {
        if (currentAngle[ch] != targetAngle[ch]) {
            return false;
        }
    }
    return true;
}

// ボタン操作
void activateButton(int buttonIndex, unsigned long now) {
    // 初期位置に戻るまでボタン操作を無視
    if (motionState != IDLE) {
        return;
    }

    // サーボ0〜3を角度Bへ
    for (int ch = 0; ch < 4; ch++) {
        targetAngle[ch] = config[ch].angleB;
    }

    // サーボ4の移動先を予約
    pendingServo4Angle = (buttonIndex == 0) ? 0 : 180;

    staggeredMoveStartedAt = now;
    motionState = MOVING_TO_B;
}

void setup() {
    Serial.begin(115200);
    Wire.begin();

    pinMode(BUTTON_A, INPUT_PULLUP);
    pinMode(BUTTON_B, INPUT_PULLUP);

    pwm.begin();
    pwm.setPWMFreq(50);
    delay(500);

    // 初期位置
    for (int ch = 0; ch < SERVO_COUNT; ch++) {
        int initialAngle = (ch == 4)
            ? 90
            : config[ch].angleA;

        currentAngle[ch] = initialAngle;
        targetAngle[ch] = initialAngle;

        servoWrite(ch, initialAngle);
    }

    delay(1000);

    for (int i = 0; i < 2; i++) {
        lastReading[i] = digitalRead(buttonPins[i]);
        stableState[i] = lastReading[i];
    }
}

void loop() {
    unsigned long now = millis();

    // ボタン入力
    for (int i = 0; i < 2; i++) {
        bool reading = digitalRead(buttonPins[i]);

        if (reading != lastReading[i]) {
            lastChange[i] = now;
        }

        if (now - lastChange[i] >= DEBOUNCE_MS &&
            reading != stableState[i]) {

            stableState[i] = reading;

            if (stableState[i] == LOW) {
                activateButton(i, now);
            }
        }

        lastReading[i] = reading;
    }

    // 目標角度を一度だけ指令し、移動時間を確保してからPWMを停止する
    for (int ch = 0; ch < FIFTH_SERVO; ch++) {
        const unsigned long startDelay = motionState == RETURNING
            ? RETURN_START_DELAY_MS[ch] : OUTBOUND_START_DELAY_MS[ch];
        if ((motionState == MOVING_TO_B || motionState == RETURNING) &&
            now - staggeredMoveStartedAt < startDelay) {
            continue;
        }

        if (!servoMoving[ch] && currentAngle[ch] != targetAngle[ch]) {
            servoWrite(ch, targetAngle[ch]);
            commandedAt[ch] = now;
            servoMoving[ch] = true;
        }

        if (servoMoving[ch] && now - commandedAt[ch] >= SERVO_SETTLE_MS) {
            servoStop(ch);
            currentAngle[ch] = targetAngle[ch];
            servoMoving[ch] = false;
        }
    }

    // 5台目は目標角度まで刻み、最後の指令から移動時間を確保する
    int remainingAngle = targetAngle[FIFTH_SERVO] - currentAngle[FIFTH_SERVO];
    if (remainingAngle != 0 &&
        now - commandedAt[FIFTH_SERVO] >= FIFTH_SERVO_STEP_INTERVAL) {
        currentAngle[FIFTH_SERVO] += constrain(remainingAngle,
            -FIFTH_SERVO_ANGLE_STEP, FIFTH_SERVO_ANGLE_STEP);
        servoWrite(FIFTH_SERVO, currentAngle[FIFTH_SERVO]);
        commandedAt[FIFTH_SERVO] = now;
        servoMoving[FIFTH_SERVO] = true;
    }
    else if (remainingAngle == 0 && servoMoving[FIFTH_SERVO] &&
             now - commandedAt[FIFTH_SERVO] >= SERVO_SETTLE_MS) {
        servoStop(FIFTH_SERVO);
        servoMoving[FIFTH_SERVO] = false;
    }

    // 4個のサーボが角度Bに到達
    if (motionState == MOVING_TO_B &&
        firstFourReachedTarget()) {
        staggeredMoveStartedAt = now;
        motionState = STARTING_FIFTH;
    }

    if (motionState == STARTING_FIFTH &&
        now - staggeredMoveStartedAt >= FIFTH_SERVO_OUTBOUND_DELAY_MS) {
        targetAngle[FIFTH_SERVO] = pendingServo4Angle;

        reachedBAt = now;
        motionState = WAITING;
    }

    // 一定時間後に5台目を先に中央へ戻す
    if (motionState == WAITING &&
        currentAngle[FIFTH_SERVO] == targetAngle[FIFTH_SERVO] &&
        !servoMoving[FIFTH_SERVO] &&
        now - reachedBAt >= RETURN_DELAY) {
        staggeredMoveStartedAt = now;
        motionState = RETURNING_FIFTH;
    }

    if (motionState == RETURNING_FIFTH &&
        now - staggeredMoveStartedAt >= FIFTH_SERVO_RETURN_DELAY_MS) {
        targetAngle[FIFTH_SERVO] = 90;
    }

    // 5台目が戻ってからサーボ0〜3の復帰を始める
    if (motionState == RETURNING_FIFTH &&
        currentAngle[FIFTH_SERVO] == 90 && !servoMoving[FIFTH_SERVO]) {
        for (int ch = 0; ch < 4; ch++) {
            targetAngle[ch] = config[ch].angleA;
        }
        staggeredMoveStartedAt = now;
        motionState = RETURNING;
    }

    // 全台の復帰が終わったらボタン操作を受け付ける
    if (motionState == RETURNING && firstFourReachedTarget()) {
        motionState = IDLE;
    }
}
