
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
const int WIGGLE_ANGLE = 25;
const int WIGGLE_CYCLES = 1;
const unsigned long WIGGLE_MOVE_MS = 150;
// ぴくぴく動作が終わってから通常動作までの待ち時間
const unsigned long AFTER_WIGGLE_DELAY_MS = 350;
// 5台目の開始待ち。行きは4台の動作後、帰りは復帰処理の開始時点が基準
const unsigned long FIFTH_SERVO_OUTBOUND_DELAY_MS = 0;
const unsigned long FIFTH_SERVO_RETURN_DELAY_MS = 0;
// 5台目だけ10msごとに最大3°ずつ動かす
const unsigned long FIFTH_SERVO_STEP_INTERVAL = 10;
const int FIFTH_SERVO_ANGLE_STEP = 3;
// 5台目（CH4）の初期・復帰角度
const int FIFTH_SERVO_HOME_ANGLE = 87;
const int FIFTH_SERVO_BOTH_BUTTONS_ANGLE = 100;

// 角度B到達後、角度Aに戻るまでの時間
const unsigned long RETURN_DELAY = 4000;
const unsigned long BOTH_BUTTONS_RETURN_DELAY_MS = 1000;

// サーボごとの角度
struct ServoConfig {
    int angleA;
    int angleB;
};

ServoConfig config[SERVO_COUNT] = {
    {134,   4},  // ↖
    { 42, 172},  // ↗
    {165, 177},  // ↙
    { 15,   3},  // ↘
    {  0, 175}   // CH4はボタンA、ボタンBの角度
};

int currentAngle[SERVO_COUNT];
int targetAngle[SERVO_COUNT];
unsigned long commandedAt[SERVO_COUNT] = {0};
bool servoMoving[SERVO_COUNT] = {false};
int wiggleMovesRemaining[FIFTH_SERVO] = {0};

// ボタンのチャタリング対策
const unsigned long DEBOUNCE_MS = 30;
const unsigned long BOTH_BUTTONS_WINDOW_MS = 60;
const int buttonPins[2] = {BUTTON_A, BUTTON_B};
int pendingButton = -1;
unsigned long firstButtonPressedAt = 0;

bool lastReading[2] = {HIGH, HIGH};
bool stableState[2] = {HIGH, HIGH};
unsigned long lastChange[2] = {0, 0};


// 動作状態
enum MotionState {
    IDLE,
    WIGGLING,
    WAITING_AFTER_WIGGLE,
    MOVING_TO_B,
    STARTING_FIFTH,
    WAITING,
    RETURNING_FIFTH,
    RETURNING
};

MotionState motionState = IDLE;
unsigned long staggeredMoveStartedAt = 0;

unsigned long reachedBAt = 0;
unsigned long activeReturnDelay = RETURN_DELAY;
int pendingServo4Angle = FIFTH_SERVO_HOME_ANGLE;

// サーボに角度を指令
void servoWrite(int channel, int angle) {
    angle = constrain(angle, 0, 180);

    int pulse = map(angle, 0, 180, SERVO_MIN, SERVO_MAX);
    pwm.setPWM(channel, 0, pulse);
}

void servoStop(int channel) {
    pwm.setPWM(channel, 0, 0);
}

// サーボ0〜3の往復がすべて終わったか確認する
bool wigglesFinished() {
    for (int ch = 0; ch < FIFTH_SERVO; ch++) {
        if (wiggleMovesRemaining[ch] != 0) {
            return false;
        }
    }
    return true;
}

bool firstFourReachedTarget() {
    for (int ch = 0; ch < FIFTH_SERVO; ch++) {
        if (currentAngle[ch] != targetAngle[ch]) {
            return false;
        }
    }
    return true;
}

// ボタン操作
void activateButton(int buttonIndex) {
    // 初期位置に戻るまでボタン操作を無視
    if (motionState != IDLE) {
        return;
    }

    for (int ch = 0; ch < FIFTH_SERVO; ch++) {
        wiggleMovesRemaining[ch] = WIGGLE_CYCLES * 2;
    }

    // サーボ4の移動先を予約
    pendingServo4Angle = (buttonIndex == 0)
        ? config[FIFTH_SERVO].angleA : config[FIFTH_SERVO].angleB;

    motionState = WIGGLING;
}

void setup() {
    Serial.begin(115200);
    Wire.begin();

    pinMode(BUTTON_A, INPUT_PULLUP);
    pinMode(BUTTON_B, INPUT_PULLUP);

    pwm.begin();
    pwm.setPWMFreq(50);

    // PWM周波数を設定したら、各チャンネルを初期角度で上書きする。
    for (int ch = 0; ch < SERVO_COUNT; ch++) {
        int initialAngle = (ch == FIFTH_SERVO)
            ? FIFTH_SERVO_HOME_ANGLE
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

            if (stableState[i] == LOW && motionState == IDLE) {
                if (pendingButton == -1) {
                    pendingButton = i;
                    firstButtonPressedAt = now;
                }
                else if (i != pendingButton && stableState[pendingButton] == LOW &&
                         now - firstButtonPressedAt <= BOTH_BUTTONS_WINDOW_MS) {
                    pendingButton = -1;
                    targetAngle[FIFTH_SERVO] = FIFTH_SERVO_BOTH_BUTTONS_ANGLE;
                    reachedBAt = now;
                    activeReturnDelay = BOTH_BUTTONS_RETURN_DELAY_MS;
                    motionState = WAITING;
                }
            }
        }

        lastReading[i] = reading;
    }

    if (pendingButton != -1 && now - firstButtonPressedAt >= BOTH_BUTTONS_WINDOW_MS) {
        activateButton(pendingButton);
        pendingButton = -1;
    }

    // 往路と復路を交互に指令し、各移動の完了を待つ
    for (int ch = 0; ch < FIFTH_SERVO; ch++) {
        if (motionState != WIGGLING || wiggleMovesRemaining[ch] == 0) {
            continue;
        }

        if (!servoMoving[ch]) {
            const int homeAngle = config[ch].angleA;
            const int direction = config[ch].angleB < homeAngle ? -1 : 1;
            const int moveAngle = (wiggleMovesRemaining[ch] % 2 == 0)
                ? homeAngle + direction * WIGGLE_ANGLE : homeAngle;
            servoWrite(ch, moveAngle);
            commandedAt[ch] = now;
            servoMoving[ch] = true;
        }

        else if (now - commandedAt[ch] >= WIGGLE_MOVE_MS) {
            servoMoving[ch] = false;
            --wiggleMovesRemaining[ch];
        }
    }

    // 通常の動作は各サーボへ目標角度を一度だけ指令する
    if (motionState == MOVING_TO_B || motionState == RETURNING) {
        const unsigned long* startDelays = motionState == RETURNING
            ? RETURN_START_DELAY_MS : OUTBOUND_START_DELAY_MS;
        for (int ch = 0; ch < FIFTH_SERVO; ch++) {
            if (currentAngle[ch] == targetAngle[ch] ||
                now - staggeredMoveStartedAt < startDelays[ch]) {
                continue;
            }

            if (!servoMoving[ch]) {
                servoWrite(ch, targetAngle[ch]);
                commandedAt[ch] = now;
                servoMoving[ch] = true;
            }
            else if (now - commandedAt[ch] >= SERVO_SETTLE_MS) {
                servoStop(ch);
                currentAngle[ch] = targetAngle[ch];
                servoMoving[ch] = false;
            }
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

    if (motionState == WIGGLING && wigglesFinished()) {
        // 往復が終わってから全台の角度指令を停止する。
        for (int ch = 0; ch < SERVO_COUNT; ch++) {
            servoStop(ch);
        }
        staggeredMoveStartedAt = now;
        motionState = WAITING_AFTER_WIGGLE;
    }

    if (motionState == WAITING_AFTER_WIGGLE &&
        now - staggeredMoveStartedAt >= AFTER_WIGGLE_DELAY_MS) {
        for (int ch = 0; ch < FIFTH_SERVO; ch++) {
            targetAngle[ch] = config[ch].angleB;
        }
        staggeredMoveStartedAt = now;
        motionState = MOVING_TO_B;
    }

    if (motionState == MOVING_TO_B && firstFourReachedTarget()) {
        staggeredMoveStartedAt = now;
        motionState = STARTING_FIFTH;
    }

    if (motionState == STARTING_FIFTH &&
        now - staggeredMoveStartedAt >= FIFTH_SERVO_OUTBOUND_DELAY_MS) {
        targetAngle[FIFTH_SERVO] = pendingServo4Angle;

        reachedBAt = now;
        activeReturnDelay = RETURN_DELAY;
        motionState = WAITING;
    }

    // 一定時間後に5台目を先に中央へ戻す
    if (motionState == WAITING &&
        currentAngle[FIFTH_SERVO] == targetAngle[FIFTH_SERVO] &&
        !servoMoving[FIFTH_SERVO] &&
        now - reachedBAt >= activeReturnDelay) {
        staggeredMoveStartedAt = now;
        motionState = RETURNING_FIFTH;
    }

    if (motionState == RETURNING_FIFTH &&
        now - staggeredMoveStartedAt >= FIFTH_SERVO_RETURN_DELAY_MS) {
        targetAngle[FIFTH_SERVO] = FIFTH_SERVO_HOME_ANGLE;
    }

    // 5台目が戻ってからサーボ0〜3を戻す
    if (motionState == RETURNING_FIFTH &&
        currentAngle[FIFTH_SERVO] == FIFTH_SERVO_HOME_ANGLE && !servoMoving[FIFTH_SERVO]) {
        for (int ch = 0; ch < FIFTH_SERVO; ch++) {
            targetAngle[ch] = config[ch].angleA;
        }
        staggeredMoveStartedAt = now;
        motionState = RETURNING;
    }

    if (motionState == RETURNING && firstFourReachedTarget()) {
        motionState = IDLE;
    }
}
