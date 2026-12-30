#include "Arduino.h"
#include "ArduinoBLE.h"
#include "EEPROM.h"
#include <cassert>
#include <climits>
#include <cmath>
#include <cstdio>
#include <random>

#define private public
#include "AcaiaArduinoBLE.h"
#undef private
#include "AcaiaArduinoBLE.cpp"

struct Shot;
void setColor(int[3]);
void updatePaddle();
void expectTare(int);
void scaleConnected_task();
void setBrewingState(bool);
void calculateEndTime(Shot*);
void watchPaddle();
void watcher(void*);
bool takeoverTares();
uint32_t paddleOnFor_ms();
bool mayBeep();
void showStatus();
float shotElapsed_s();
#include SHOTSTOPPER_SKETCH

using Bytes = std::vector<uint8_t>;

Bytes unhex(const char* text) {
    Bytes bytes;
    for (size_t i = 0; i < std::strlen(text); i += 2) {
        bytes.push_back(static_cast<uint8_t>(std::stoul(std::string(text + i, 2), nullptr, 16)));
    }
    return bytes;
}

Bytes frame(uint8_t type, Bytes payload) {
    Bytes bytes = {0xef, 0xdd, 0x0c, static_cast<uint8_t>(payload.size() + 2), type};
    bytes.insert(bytes.end(), payload.begin(), payload.end());
    uint8_t a = 0, b = 0;
    for (size_t i = 3; i < bytes.size(); ++i) {
        if ((i - 3) % 2 == 0) a += bytes[i];
        else b += bytes[i];
    }
    bytes.push_back(a);
    bytes.push_back(b);
    return bytes;
}

Bytes weight(uint16_t tenths, size_t extra = 0) {
    Bytes payload = {static_cast<uint8_t>(tenths), static_cast<uint8_t>(tenths >> 8),
                     0, 0, 1, 0};
    payload.resize(payload.size() + extra, 0);
    return frame(5, payload);
}

void reset() {
    mock::now = 10000;
    mock::serialDelay = 0;
    mock::events.clear();
    mock::writes.clear();
    mock::writeSuccess = true;
    mock::scaleVisible = false;
    mock::linked = true;
    mock::subscribeSuccess = true;
    mock::acknowledges = true;
    mock::missedIdentify = false;
    mock::performedTares = 0;
    mock::acks.clear();
    mock::nextWrite = nullptr;
    mock::acknowledge = [](uint8_t code) {
        auto reply = frame(0x0B, {0x00, code});
        scale.appendRx(reply.data(), static_cast<int>(reply.size()));
    };
    mock::timerPeriod = WATCHER_PERIOD_MS;
    mock::timerDue = millis();
    mock::timerCallback = [](void*) { watchPaddle(); }; // the output guard runs only in tests that start it
    mock::timerSkips = true;
    mock::restarts = 0;
    Serial.output.clear();
    BLE = BLEMock{};
    std::fill(std::begin(mock::inputs), std::end(mock::inputs), HIGH);
    std::fill(std::begin(mock::outputs), std::end(mock::outputs), LOW);
    mock::inputs[in] = LOW;
    scale._type = NEW;
    scale._connected = true;
    scale._lastHeartBeat = millis();
    scale._lastPacket = 0;
    scale._connectedAt = millis();
    scale._hasWeight = false;
    scale._lastWrite = 0;
    scale._lastHandshake = millis();
    scale._requestNext = false;
    scale._scanning = false;
    scale._ackSeen = false;
    scale._tareDone = false;
    scale._dropLink = false;
    scale._currentWeight = 0;
    scale._rxLen = 0;
    keep(scale._read, BLECharacteristic{});
    keep(scale._write, BLECharacteristic{});
    scale._instance = &scale;
    scale._read.setEventHandler(BLEUpdated, AcaiaArduinoBLE::onNotification);
    shot = Shot{};
    shot.brewing = true;
    goalWeight = 36;
    weightOffset = 1.5;
    currentWeight = 0;
    buttonPressed = true;
    buttonLatched = false;
    waitingForPaddleRelease = false;
    newButtonState = 1;
    std::fill(std::begin(buttonArr), std::end(buttonArr), 1);
    lastButtonRead_ms = millis();
    paddleOn_ms = millis();
    awaitingTare = false;
    handshakeRepeated = false;
    startTareSent = true;
    timerPending = false;
    burstEnd_s = 0;
    shotLearnable = false;
    settledWeight = 0;
    settledSince_ms = millis();
    holdingMachine = guardReleased = false;
    watcherRunning = true;
    paddleSeenOn = true;
    paddleSeenOn_ms = millis();
    paddleSeenReleased = false;
    loopSeen_ms = millis();
    lastWeight_ms = 0;
    hasWeight = false;
    warnedStaleWeight = false;
}

void feed(const Bytes& bytes) { scale._read.notify(bytes); }
bool closeWeight(float expected) { return std::abs(scale.getWeight() - expected) < 0.001f; }
size_t tares() {
    return std::count_if(mock::writes.begin(), mock::writes.end(), [](const mock::Write& w) {
        return w.bytes.size() > 2 && w.bytes[2] == 4;
    });
}
void releasePaddle() {
    mock::inputs[in] = HIGH;
    std::fill(std::begin(buttonArr), std::end(buttonArr), 0);
    newButtonState = 0;
    paddleSeenOn = false;
}

size_t logCount(const std::string& message) {
    size_t count = 0;
    for (size_t pos = Serial.output.find(message); pos != std::string::npos;
         pos = Serial.output.find(message, pos + message.size())) {
        ++count;
    }
    return count;
}

void parserTests() {
    // Real Lunar protocol frames, without device identity or host metadata.
    const char* captures[] = {
        "efdd0707021901000b01210e",
        "efdd0c08050000000001000905",
        "efdd080932020101000101010e34",
        "efdd0c0b0b008005000000000100108c",
        "efdd0c0c05000000000100070000021407",
        "efdd0c0e0b00410b0001050000000001001b51",
    };
    Bytes packed;
    // Weights can follow command acknowledgements (0x0B) in the same event frame.
    const bool captureHasWeight[] = {false, true, false, true, true, true};
    size_t captureIndex = 0;
    for (auto hex : captures) {
        auto bytes = unhex(hex);
        bool isWeight = captureHasWeight[captureIndex++];
        for (size_t split = 1; split < bytes.size(); ++split) {
            reset();
            feed(Bytes(bytes.begin(), bytes.begin() + split));
            assert(!scale.newWeightAvailable());
            feed(Bytes(bytes.begin() + split, bytes.end()));
            assert(scale.newWeightAvailable() == isWeight);
            assert(closeWeight(0));
            assert(scale._rxLen == 0);
        }
        packed.insert(packed.end(), bytes.begin(), bytes.end());
    }
    reset();
    feed(packed);
    assert(scale.newWeightAvailable() && closeWeight(0));
    assert(scale._rxLen == 0);

    // Bundled sub-events: the weight is decoded wherever known sub-events place it.
    const Bytes w300 = {0x2c, 0x01, 0, 0, 1, 0};
    auto bundled = [&](uint8_t type, Bytes before, bool truncate = false) {
        before.push_back(0x05);
        before.insert(before.end(), w300.begin(), w300.end() - (truncate ? 2 : 0));
        return frame(type, before);
    };
    reset();
    feed(bundled(0x0B, {0x00, 0x80}));
    assert(scale.newWeightAvailable() && closeWeight(30));
    reset();
    feed(bundled(0x0B, {0x00, 0x41, 0x0B, 0x00, 0x01}));
    assert(scale.newWeightAvailable() && closeWeight(30));
    reset();
    feed(frame(0x05, {0x2c, 0x01, 0, 0, 1, 0, 0x07, 0, 0, 2}));
    assert(scale.newWeightAvailable() && closeWeight(30));
    // A button press ahead of the weight (captured from a Lunar 2021, tatemazer/AcaiaArduinoBLE#7),
    // and a battery level ahead of a tare acknowledgement.
    reset();
    feed(unhex("efdd0c0e080805050000000101070000022310"));
    assert(scale.newWeightAvailable() && closeWeight(0.5f));
    reset();
    feed(frame(0x06, {0x30, 0x0B, 0x00, 0x80}));
    scale.newWeightAvailable();
    assert(scale.tareDone());
    // Unknown sub-event sizes and truncated weights are ignored, not guessed.
    reset();
    feed(bundled(0x0F, {0x00}));
    assert(!scale.newWeightAvailable() && closeWeight(0));
    reset();
    feed(bundled(0x0B, {0x00, 0x80}, true));
    assert(!scale.newWeightAvailable() && closeWeight(0));

    reset();
    std::mt19937 rng(2021);
    const size_t extraBytes[] = {0, 4, 6};
    for (int n = 0; n < 2000; ++n) {
        auto bytes = weight(n % 2000, extraBytes[n % 3]);
        bool decoded = false;
        for (size_t i = 0; i < bytes.size();) {
            size_t count = std::min<size_t>(1 + rng() % 8, bytes.size() - i);
            feed(Bytes(bytes.begin() + i, bytes.begin() + i + count));
            decoded = scale.newWeightAvailable() || decoded;
            i += count;
        }
        assert(decoded && closeWeight((n % 2000) / 10.f));
    }
    for (int index : {3, 5, 11, 12}) {
        reset();
        auto damaged = weight(100);
        damaged[index] ^= 1;
        feed(damaged);
        assert(!scale.newWeightAvailable());
        auto good = weight(123);
        feed(good);
        assert(scale.newWeightAvailable() && closeWeight(12.3f));
    }
    reset();
    feed({0xef, 0xdd, 0x0c, 0x23});
    for (int n = 1; n <= 4; ++n) {
        feed(weight(n * 100));
        assert(scale.newWeightAvailable() == (n >= 3));
        if (n >= 3) assert(closeWeight(n * 10.f));
    }
    for (const auto& prefix : {
        Bytes{0xef, 0xdd, 0x0c, 0}, Bytes{0xef, 0xdd, 0x0c, 255},
        Bytes{0xef, 0xdd, 4, 0, 0, 0}, Bytes{0xef, 0xdd, 0x0c, 1, 0xef, 0xdd}
    }) {
        reset();
        feed(prefix);
        feed(weight(123));
        assert(scale.newWeightAvailable() && closeWeight(12.3f));
    }
    reset();
    feed(frame(5, {123, 0, 0xef, 0xdd, 1, 2}));
    assert(scale.newWeightAvailable() && closeWeight(-12.3f));
    reset();
    for (auto byte : weight(123)) {
        feed({byte});
        scale.newWeightAvailable();
    }
    assert(closeWeight(12.3f) && scale._rxLen == 0);

    reset();
    Bytes overflow(200, 0);
    auto final = weight(321);
    overflow.insert(overflow.end(), final.begin(), final.end());
    feed(overflow);
    assert(scale._rxLen == RX_BUFFER_SIZE);
    assert(scale.newWeightAvailable() && closeWeight(32.1f));
    for (int i = 0; i < 30; ++i) feed(weight(i));
    assert(scale._rxLen <= RX_BUFFER_SIZE);
    assert(scale.newWeightAvailable() && closeWeight(2.9f));
    std::puts("parser framing, checksums, resync, capture fixtures and buffer bounds: PASS");
}

void watchdogTests() {
    reset();
    mock::now += MAX_PACKET_PERIOD_MS;
    BLE.pollStep = 0;
    assert(!scale.newWeightAvailable() && scale.isConnected());
    ++mock::now;
    assert(!scale.newWeightAvailable() && !scale.isConnected());
    assert(Serial.output.find("no weight since connect") != std::string::npos);

    reset();
    mock::now += MAX_PACKET_PERIOD_MS + 1;
    BLE.pending.push_back({scale._read, weight(123)});
    assert(scale.newWeightAvailable() && closeWeight(12.3f) && scale.isConnected());
    mock::now += MAX_PACKET_PERIOD_MS + 1;
    feed(weight(234));
    assert(scale.newWeightAvailable() && closeWeight(23.4f) && scale.isConnected());
    mock::now += MAX_PACKET_PERIOD_MS + 1;
    assert(!scale.newWeightAvailable() && !scale.isConnected());

    reset();
    BLE.pollStep = 0;
    scale._connectedAt = ULONG_MAX - 100;
    mock::now = 0;
    feed(weight(0));
    assert(scale.newWeightAvailable() && scale._hasWeight);
    mock::now = 1;
    assert(!scale.newWeightAvailable() && scale.isConnected());
    scale._lastPacket = ULONG_MAX - 100;
    assert(!scale.newWeightAvailable() && scale.isConnected());
    mock::now = MAX_PACKET_PERIOD_MS;
    assert(!scale.newWeightAvailable() && !scale.isConnected());

    // The paddle is still read once the clock has wrapped.
    reset();
    releasePaddle();
    lastButtonRead_ms = ULONG_MAX - BUTTON_READ_PERIOD_MS;
    mock::now = 10;
    mock::inputs[in] = LOW;
    updatePaddle();
    assert(newButtonState);

    for (scale_type type : {OLD, GENERIC, FELICITA}) {
        reset();
        scale._type = type;
        scale._read.setEventHandler(BLEUpdated, nullptr);
        mock::now += MAX_PACKET_PERIOD_MS * 2;
        assert(!scale.newWeightAvailable() && scale.isConnected());
        Bytes bytes;
        if (type == OLD) bytes = {0, 0, 123, 0, 0, 0, 1, 0, 0, 0};
        if (type == GENERIC) {
            bytes.resize(20);
            bytes[8] = 4;
            bytes[9] = 206;
        }
        if (type == FELICITA) {
            bytes.resize(18);
            const char* digits = "001230";
            std::copy(digits, digits + 6, bytes.begin() + 3);
        }
        feed(bytes);
        assert(scale.newWeightAvailable() && closeWeight(12.3f));
        mock::now += MAX_PACKET_PERIOD_MS + 1;
        assert(!scale.newWeightAvailable() && !scale.isConnected());
    }
    std::puts("initial/existing watchdogs, pending data, rollover and other scale types: PASS");
}

void readinessTests() {
    if (MOMENTARY || TIMER_ONLY) return;
    reset();
    setBrewingState(true);
    mock::now = 13100;
    scaleConnected_task();
    assert(!buttonLatched && mock::outputs[OUT] == LOW && tares() == 1);
    mock::now = 13200;
    scaleConnected_task();
    auto warning = Serial.output.find("no fresh scale data");
    assert(warning != std::string::npos);
    assert(Serial.output.find("no fresh scale data", warning + 1) == std::string::npos);
    releasePaddle();
    scaleConnected_task();
    assert(!shot.brewing && !buttonLatched);
    assert(tares() == 1);

    reset();
    setBrewingState(true);
    mock::now = 11800;
    feed(weight(0));
    scaleConnected_task();
    mock::now = 13100;
    scaleConnected_task();
    assert(!buttonLatched);
    mock::now = 14200;
    feed(weight(0));
    scaleConnected_task();
    assert(buttonLatched && mock::outputs[OUT] == HIGH && tares() == 2);

    // A short gap still satisfies the one-second freshness policy.
    reset();
    setBrewingState(true);
    mock::now = 12500;
    feed(weight(0));
    scaleConnected_task();
    mock::now = 13010;
    scaleConnected_task();
    assert(buttonLatched);

    for (unsigned long age : {static_cast<unsigned long>(WEIGHT_FRESH_MS), WEIGHT_FRESH_MS + 1UL}) {
        reset();
        setBrewingState(true);
        BLE.pollStep = 0;
        mock::now = 13100;
        scale._lastHeartBeat = scale._lastHandshake = millis(); // the clock is frozen: nothing else may be due
        hasWeight = true;
        lastWeight_ms = millis() - age;
        scaleConnected_task();
        assert(buttonLatched == (age == WEIGHT_FRESH_MS));
    }
    reset();
    setBrewingState(true);
    mock::now = 14200;
    releasePaddle();
    feed(weight(0));
    scaleConnected_task();
    assert(!shot.brewing && !buttonLatched && tares() == 1);
    reset();
    setBrewingState(true);
    mock::now = 61000;
    feed(weight(0));
    scaleConnected_task();
    assert(!shot.brewing && !buttonLatched && tares() == 1);
    std::puts("freshness boundaries, delayed takeover, warning and manual release: PASS");
}

void stopTests() {
    for (ENDTYPE reason : {WEIGHT, TIME, BUTTON, DISCONNECT}) {
        reset();
        shot.start_ms = 5000;
        shot.end = reason;
        shot.brewing = false;
        buttonLatched = !MOMENTARY;
        mock::outputs[OUT] = MOMENTARY ? LOW : HIGH;
        scale._lastWrite = millis();
        scale._connected = reason != DISCONNECT;
        auto decision = millis();
        mock::serialDelay = 10;
        setBrewingState(false);
        if (!TIMER_ONLY && (!MOMENTARY || reason == WEIGHT || reason == TIME)) {
            assert(mock::events.front().kind == "gpio");
            assert(mock::events.front().time == decision);
            assert(mock::outputs[OUT] == LOW);
            assert(mock::events.front().value == (MOMENTARY ? HIGH : LOW));
        } else {
            assert(std::none_of(mock::events.begin(), mock::events.end(),
                                [](const mock::Event& e) { return e.kind == "gpio"; }));
        }
        if (reason == DISCONNECT) assert(mock::writes.empty());
    }
    if (!TIMER_ONLY) {
        reset();
        scale._type = OLD; // No first-weight watchdog; exercise the independent maximum.
        setBrewingState(true);
        mock::now = 61000;
        scaleConnected_task();
        assert(!shot.brewing && mock::outputs[OUT] == LOW);
    }
    if (!MOMENTARY && !TIMER_ONLY) {
        reset();
        shot.start_ms = 5000;
        buttonLatched = true;
        mock::outputs[OUT] = HIGH;
        scale._connected = false;
        BLE.onScan = [] {
            assert(mock::outputs[OUT] == LOW);
            mock::now += 5000;
        };
        auto decision = millis();
        loop();
        assert(!shot.brewing && !hasWeight);
        assert(mock::events.front().kind == "gpio");
        assert(mock::events.front().time == decision);
        reset();
        shot.start_ms = 5000;
        buttonLatched = true;
        mock::outputs[OUT] = HIGH;
        scale._hasWeight = true;
        scale._lastPacket = millis() - MAX_PACKET_PERIOD_MS - 1;
        BLE.onScan = [] { assert(mock::outputs[OUT] == LOW); };
        loop();
        assert(!shot.brewing && mock::outputs[OUT] == LOW);
        assert(mock::events[0].kind == "gpio" && mock::events[1].kind == "disconnect");
    }
    std::puts("output ordering, disconnect handling and elapsed maximum: PASS");
}

void healthyShotTest() {
    if (MOMENTARY || TIMER_ONLY) return;
    reset();
    buttonPressed = false;
    shot.brewing = false;
    feed(weight(0));
    scaleConnected_task();
    assert(shot.brewing);
    auto start = static_cast<unsigned long>(shot.start_ms);
    for (int elapsed = 200; elapsed <= 30000 && shot.brewing; elapsed += 200) {
        mock::now = start + elapsed;
        if (buttonLatched && !REEDSWITCH) mock::inputs[in] = HIGH;
        auto packet = weight(std::max(0, elapsed - 3200) / 50, 4);
        feed(Bytes(packet.begin(), packet.begin() + 3));
        scaleConnected_task();
        feed(Bytes(packet.begin() + 3, packet.end()));
        scaleConnected_task();
    }
    assert(tares() == 2 && !shot.brewing && !buttonLatched);
    assert(mock::outputs[OUT] == LOW && shot.end_s > 19 && shot.end_s < 23);
    std::puts("healthy fragmented stream, paddle takeover and automatic weight stop: PASS");
}

void heldPaddleAfterTakeoverTest() {
    if (MOMENTARY || TIMER_ONLY) return;
    reset();
    buttonPressed = false;
    shot.brewing = false;
    feed(weight(0));
    scaleConnected_task();
    assert(shot.brewing);
    auto start = static_cast<unsigned long>(shot.start_ms);
    bool latched = false;
    for (int elapsed = 200; elapsed <= 30000 && shot.brewing; elapsed += 200) {
        mock::now = start + elapsed;
        feed(weight(std::max(0, elapsed - 3200) / 50));
        scaleConnected_task();
        latched = latched || buttonLatched;
    }
    assert(latched && logCount("ShotEnded by weight") == 1);
    assert(!shot.brewing && mock::outputs[OUT] == LOW);

    // Paddle still held after the weight stop: no restart, retare or relatch.
    auto endedAt = millis();
    for (unsigned long t = endedAt; t < endedAt + 60000; t += 100) {
        mock::now = t;
        feed(weight(700));
        scaleConnected_task();
    }
    assert(!shot.brewing && !buttonLatched && mock::outputs[OUT] == LOW);
    assert(logCount("shot started") == 1 && tares() == 2);
    assert(logCount("waiting for paddle release before next shot") == 1);

    mock::inputs[in] = HIGH;
    for (int i = 0; i < BUTTON_STATE_ARRAY_LENGTH * 3; ++i) {
        mock::now += BUTTON_READ_PERIOD_MS + 1;
        scaleConnected_task();
    }
    mock::inputs[in] = LOW;
    mock::now += BUTTON_READ_PERIOD_MS + 1;
    scaleConnected_task();
    assert(shot.brewing && logCount("shot started") == 2);
    std::puts("held paddle after takeover does not restart until released: PASS");
}

// Cup weight stays on the scale because the shot-start tare did not take.
void ineffectiveInitialTareTests() {
    if (MOMENTARY || TIMER_ONLY) return;
    for (bool recovers : {true, false}) {
        reset();
        buttonPressed = false;
        shot.brewing = false;
        feed(weight(2729));
        scaleConnected_task();
        assert(shot.brewing);
        auto start = static_cast<unsigned long>(shot.start_ms);
        unsigned long latchedAt = 0;
        bool stoppedEarly = false;
        for (int elapsed = 100; elapsed <= 30000 && shot.brewing; elapsed += 100) {
            mock::now = start + elapsed;
            if (buttonLatched && !latchedAt) latchedAt = millis();
            if (buttonLatched && !REEDSWITCH && recovers) mock::inputs[in] = HIGH;
            // The takeover tare takes effect about 300 ms after it is sent.
            bool tared = recovers && latchedAt && millis() >= latchedAt + 300;
            uint16_t tenths = tared ? std::max(0, elapsed - 10000) / 50 : 2729;
            feed(weight(tenths));
            scaleConnected_task();
            if (!shot.brewing && elapsed < 10000) stoppedEarly = recovers;
        }
        assert(!stoppedEarly);
        assert(latchedAt && logCount("initial tare looks ineffective") == 1);
        assert(logCount("shot started") == 1 && tares() == 2);
        assert(!shot.brewing && mock::outputs[OUT] == LOW && !buttonLatched);
        if (recovers) {
            assert(logCount("tare confirmed") == 1);
            assert(logCount("ShotEnded by weight") == 1);
            assert(shot.end_s > 25 && shot.end_s < 29);
        } else {
            assert(logCount("ShotEnded by tare fault") == 1);
            assert(logCount("weight achieved") == 0);
            assert(shot.end_s * 1000 < latchedAt - start + TARE_CONFIRM_TIMEOUT_MS + 200);
            // Held paddle and late data: no restart and no learning from the bad reference.
            auto endedAt = millis();
            for (unsigned long t = endedAt; t < endedAt + 60000; t += 100) {
                mock::now = t;
                feed(weight(2729));
                scaleConnected_task();
            }
            assert(!shot.brewing && logCount("shot started") == 1);
            assert(logCount("I detected a final weight") == 0);
        }
    }
    std::puts("ineffective initial tare: takeover tare recovery and bounded fault: PASS");
}

size_t stopTimerWrites() {
    Bytes stop(STOP_TIMER, STOP_TIMER + sizeof(STOP_TIMER));
    return std::count_if(mock::writes.begin(), mock::writes.end(),
                         [&](const mock::Write& w) { return w.bytes == stop; });
}

// Starts a latching shot with the paddle pressed and returns its start time.
unsigned long pressToStart() {
    buttonPressed = false;
    shot.brewing = false;
    feed(weight(0));
    scaleConnected_task();
    assert(shot.brewing);
    return static_cast<unsigned long>(shot.start_ms);
}

void runFor(unsigned long until, uint16_t tenths) {
    while (millis() + 100 <= until) {
        mock::now += 100;
        feed(weight(tenths));
        loop();
    }
}

// Like runFor(), but runs loop() every few milliseconds, as the real board does.
void stream(unsigned long until, uint16_t tenths) {
    for (auto nextWeight = millis(); millis() < until; ++mock::now) {
        if (millis() >= nextWeight) {
            feed(weight(tenths));
            nextWeight = millis() + 100;
        }
        loop();
    }
}

void heldPaddleDisconnectTest() {
    if (MOMENTARY || TIMER_ONLY) return;
    reset();
    auto start = pressToStart();
    runFor(start + 4000, 0);
    assert(buttonLatched && mock::outputs[OUT] == HIGH);

    // Scale lost after takeover with the paddle still on.
    scale._connected = false;
    loop();
    assert(!shot.brewing && mock::outputs[OUT] == LOW);
    assert(logCount("ShotEnded by disconnect") == 1);

    // Reconnecting while still held must not restart, retare or relatch.
    scale._connected = true;
    scale._connectedAt = millis();
    runFor(start + 20000, 0);
    assert(!shot.brewing && !buttonLatched && mock::outputs[OUT] == LOW);
    assert(logCount("shot started") == 1 && tares() == 2);

    mock::inputs[in] = HIGH;
    for (int i = 0; i < BUTTON_STATE_ARRAY_LENGTH * 3; ++i) {
        mock::now += BUTTON_READ_PERIOD_MS + 1;
        loop();
    }
    mock::inputs[in] = LOW;
    runFor(millis() + 200, 0);
    assert(shot.brewing && logCount("shot started") == 2);
    std::puts("held paddle through disconnect does not restart until released: PASS");
}

void learningOnlyAfterWeightStopTests() {
    if (MOMENTARY || TIMER_ONLY) return;
    // A purge stopped with the paddle, then a cup at the target: nothing to learn.
    reset();
    auto start = pressToStart();
    mock::now = start + 1200;
    releasePaddle();
    feed(weight(0));
    scaleConnected_task();
    assert(!shot.brewing && logCount("ShotEnded by button") == 1);
    runFor(start + 10000, 350);
    assert(weightOffset == 1.5f && logCount("I detected a final weight") == 0);

    // An untared cup when fresh weights only return long after the paddle went on: a takeover tare
    // could erase coffee by now, so the paddle keeps the shot, and its time stop teaches nothing.
    reset();
    start = pressToStart();
    mock::now = start + 49200;
    feed(weight(370));
    scaleConnected_task();
    assert(shot.brewing && !buttonLatched && tares() == 1);
    runFor(start + 56000, 370);
    assert(logCount("ShotEnded by time") == 1 && logCount("tare fault") == 0);
    assert(!tareSuspect && weightOffset == 1.5f);
    assert(logCount("I detected a final weight") == 0);

    // A purge must not leave an end time that analyses the next shot mid-brew.
    reset();
    start = pressToStart();
    mock::now = start + 1200;
    releasePaddle();
    feed(weight(0));
    scaleConnected_task();
    mock::inputs[in] = LOW;
    auto second = millis();
    runFor(second + 1500, 0);
    assert(shot.brewing && logCount("shot started") == 2);
    runFor(second + 12000, 0);
    runFor(second + 12300, 370); // sudden on-target reading while brewing
    assert(logCount("I detected a final weight") == 0 && weightOffset == 1.5f);
    std::puts("offset learning only after weight stops: PASS");
}

void flatWeightPredictionTest() {
    if (TIMER_ONLY) return;
    // Exactly representable samples give a zero slope; no infinity may be produced.
    for (float w : {40.0f, 20.0f}) {
        reset();
        shot.datapoints = N;
        for (int i = 0; i < N; ++i) {
            shot.time_s[i] = 10 + i * 0.5f;
            shot.weight[i] = w;
        }
        calculateEndTime(&shot);
        assert(std::isfinite(shot.expected_end_s));
        if (w >= goalWeight - weightOffset) {
            assert(shot.expected_end_s <= shot.time_s[N - 1]);
        } else {
            assert(shot.expected_end_s == MAX_SHOT_DURATION_S);
        }
    }
    std::puts("zero-flow prediction stays finite: PASS");
}

void stopTimerResendTests() {
    if (MOMENTARY || TIMER_ONLY) return;
    reset();
    auto start = pressToStart();
    mock::now = start + 1000;
    releasePaddle();
    feed(weight(0));
    scaleConnected_task();
    assert(!shot.brewing && stopTimerWrites() == 1);
    runFor(start + 3500, 0);
    assert(stopTimerWrites() == 2);
    runFor(start + 8000, 0);
    assert(stopTimerWrites() == 2);

    if (!REEDSWITCH) {
        // A new shot inside the resend window cancels it: its timer keeps running.
        reset();
        start = pressToStart();
        mock::now = start + 1000;
        releasePaddle();
        feed(weight(0));
        scaleConnected_task();
        mock::inputs[in] = LOW;
        runFor(start + 1300, 0);
        assert(shot.brewing && logCount("shot started") == 2);
        runFor(start + 3500, 0);
        assert(shot.brewing && stopTimerWrites() == 1);
    }
    std::puts("timer stop resent once, and never into a new shot: PASS");
}

void heldPaddleCompletionTests() {
    if (MOMENTARY || TIMER_ONLY) return;
    Bytes felicita(18, 0);
    std::fill(felicita.begin() + 3, felicita.begin() + 9, '0');
    struct Profile { scale_type type; Bytes zeroWeight; Bytes tareCommand; };
    const Profile profiles[] = {
        {OLD, {0, 0, 0, 0, 0, 0, 1, 0, 0, 0}, unhex("efdd04000000")},
        {GENERIC, Bytes(20, 0), unhex("030a01000008")},
        {FELICITA, felicita, {0x54}},
    };
    for (const auto& profile : profiles) {
        for (ENDTYPE reason : {TIME, WEIGHT}) {
            reset();
            scale._type = profile.type;
            scale._read.setEventHandler(BLEUpdated, nullptr);
            auto tareCount = [&] {
                return std::count_if(mock::writes.begin(), mock::writes.end(),
                                    [&](const mock::Write& w) {
                                        return w.bytes == profile.tareCommand;
                                    });
            };
            setBrewingState(true);
            auto start = static_cast<unsigned long>(shot.start_ms);
            auto nextWeight = millis();
            auto runUntil = [&](unsigned long end, bool stream) {
                while (millis() < end) {
                    mock::now += 10;
                    if (stream && millis() >= nextWeight) {
                        feed(profile.zeroWeight);
                        nextWeight = millis() + 100;
                    }
                    loop();
                }
            };

            if (reason == TIME) {
                runUntil(start + 50500, false);
                assert(logCount("ShotEnded by time") == 1);
            } else {
                // Exercise the shared completion routine's unlatched WEIGHT path.
                mock::now = start + 4000;
                shot.brewing = false;
                shot.end = WEIGHT;
                setBrewingState(false);
                assert(logCount("ShotEnded by weight") == 1);
            }
            auto endedAt = millis();
            assert(!shot.brewing && !buttonLatched);
            assert(logCount("shot started") == 1 && tareCount() == 1);

            // Pass the reed forced-off window with the real switch still held.
            runUntil(endedAt + 2000, true);
            assert(!shot.brewing && !buttonLatched && mock::outputs[OUT] == LOW);
            assert(logCount("shot started") == 1 && tareCount() == 1);

            // Late data must not restart the shot or keep filling its fixed arrays.
            runUntil(endedAt + 120000, true);
            assert(!shot.brewing && shot.datapoints == 0);
            assert(logCount("shot started") == 1 && tareCount() == 1);
            assert(logCount("beep write successful") == 0);

            // A brief off pulse is not a debounced release.
            mock::inputs[in] = HIGH;
            runUntil(millis() + 50, true);
            mock::inputs[in] = LOW;
            runUntil(millis() + 400, true);
            assert(!shot.brewing && logCount("shot started") == 1);

            mock::inputs[in] = HIGH;
            runUntil(millis() + BUTTON_READ_PERIOD_MS * BUTTON_STATE_ARRAY_LENGTH * 3, true);
            assert(!shot.brewing && logCount("shot started") == 1);
            mock::inputs[in] = LOW;
            runUntil(millis() + 100, true);
            assert(shot.brewing && logCount("shot started") == 2 && tareCount() == 2);
            runUntil(millis() + 3300, true);
            assert(buttonLatched && mock::outputs[OUT] == HIGH);
            assert(logCount("beep write successful") == 1);
            assert(tareCount() == (profile.type == OLD ? 3 : 2));
        }
    }
    std::puts("held-paddle completion, genuine release and re-arming across legacy scales: PASS");
}

size_t eventCount(const std::string& kind) {
    return std::count_if(mock::events.begin(), mock::events.end(),
                         [&](const mock::Event& e) { return e.kind == kind; });
}

size_t commands(uint8_t type) {
    return std::count_if(mock::writes.begin(), mock::writes.end(),
                         [&](const mock::Write& w) { return w.bytes.size() > 2 && w.bytes[2] == type; });
}

void setPaddle(bool on, unsigned long duration) {
    mock::inputs[in] = on ? LOW : HIGH;
    auto until = millis() + duration;
    while (millis() < until) {
        ++mock::now;
        loop();
    }
}

// Paddle off, nothing brewing and the given connection state.
void idle(bool connected) {
    reset();
    releasePaddle();
    buttonPressed = false;
    shot.brewing = false;
    scale._connected = connected;
}

void scaleConnects() {
    scale._connected = true;
    scale._connectedAt = scale._lastHandshake = millis();
}

// Commands between two times that make a Lunar beep: tares and timer commands.
size_t beeps(unsigned long from, unsigned long until) {
    return std::count_if(mock::writes.begin(), mock::writes.end(), [&](const mock::Write& w) {
        return (w.bytes[2] == 0x04 || w.bytes[2] == 0x0D) && w.time >= from && w.time < until;
    });
}

void connectionTests() {
    // One scan stays active across passes, so a scale is picked up as soon as it appears.
    idle(false);
    setPaddle(false, SCAN_RESTART_MS - 100);
    assert(eventCount("scan") == 1);
    mock::scaleVisible = true;
    loop();
    assert(scale.isConnected() && commands(0x0b) == 1 && commands(0x0c) == 1);
    auto subscribed = std::find_if(mock::events.begin(), mock::events.end(),
                                   [](const mock::Event& e) { return e.kind == "subscribe"; });
    assert(mock::writes[0].time - subscribed->time >= CMD_SPACING_MS);
    assert(mock::writes[1].time - mock::writes[0].time >= CMD_SPACING_MS);

    // A failure after connecting must drop the link, or the scale never advertises again.
    for (bool subscribeSuccess : {false, true}) {
        idle(false);
        mock::scaleVisible = true;
        mock::subscribeSuccess = subscribeSuccess;
        mock::writeSuccess = false;
        assert(!scale.init() && !scale.isConnected());
        assert(eventCount("disconnect") == 1);
    }

    if (!MOMENTARY && !TIMER_ONLY) {
        // A dead link releases the machine at once instead of after the weight timeout.
        reset();
        runFor(pressToStart() + 4000, 0);
        assert(buttonLatched && mock::outputs[OUT] == HIGH);
        mock::linked = false;
        loop();
        assert(!shot.brewing && mock::outputs[OUT] == LOW);
    }

    // ArduinoBLE frees the scale's characteristics when the link drops. A command sent before the
    // library notices must fail cleanly (AddressSanitizer reports any use of freed memory).
    idle(false);
    mock::scaleVisible = true;
    assert(scale.init() && scale.isConnected());
    mock::linked = false;
    BLE.poll();
    assert(!scale.heartbeat() && !scale.isConnected());
    std::puts("continuous scan, command settling, failed setup and link loss: PASS");
}

void handshakeTests() {
    // Connected but silent: identify and the notification request repeat, alternating.
    idle(true);
    setPaddle(false, 4000);
    assert(scale.isConnected() && commands(0x0b) >= 3 && commands(0x0c) >= 3);

    // Streaming weights end the repeats. A stall gets one identify, then one request, however the
    // earlier repeats ended: unsent commands on a dead link would fill ArduinoBLE's buffers.
    auto identifies = commands(0x0b), requests = commands(0x0c);
    scale._requestNext = true;
    runFor(millis() + 5000, 0);
    assert(commands(0x0b) == identifies && commands(0x0c) == requests);
    setPaddle(false, STREAM_STALL_MS + HANDSHAKE_RETRY_MS / 2);
    assert(commands(0x0b) == identifies + 1 && commands(0x0c) == requests);
    setPaddle(false, MAX_PACKET_PERIOD_MS - STREAM_STALL_MS - HANDSHAKE_RETRY_MS);
    assert(scale.isConnected());
    assert(commands(0x0b) == identifies + 1 && commands(0x0c) == requests + 1);
    mock::scaleVisible = false;
    setPaddle(false, MAX_PACKET_PERIOD_MS);
    assert(!scale.isConnected());
    std::puts("handshake repeated only while no weights arrive: PASS");
}

void startWhenReadyTests() {
    if (MOMENTARY) return;
    // A silent scale ignores commands, so the shot waits for the first weight.
    idle(true);
    setPaddle(true, 600);
    assert(!shot.brewing && tares() == 0 && logCount("shot started") == 0);
    runFor(millis() + 200, 2500);
    assert(shot.brewing && tares() == 1);

    // The scale connects after the paddle went on. Too late, and coffee may be in the cup: no start
    // or tare until a new press.
    for (bool inTime : {true, false}) {
        idle(false);
        auto pressed = millis();
        setPaddle(true, inTime ? 2000 : (takeoverTares() ? LATE_START_LIMIT_MS : START_LIMIT_MS) + 100);
        scaleConnects();
        stream(pressed + 12000, 0);
        assert(shot.brewing == inTime && (tares() > 0) == inTime);
        mock::inputs[in] = HIGH;
        stream(millis() + 1500, 0);
        if (inTime) continue;
        mock::inputs[in] = LOW;
        stream(millis() + 300, 0);
        assert(shot.brewing && tares() == 1);
    }

    if (!TIMER_ONLY) {
        // Flipping the paddle off and on while disconnected counts as a new press.
        reset();
        runFor(pressToStart() + 1000, 0);
        scale._connected = false;
        loop();
        assert(logCount("ShotEnded by disconnect") == 1);
        setPaddle(false, 1500);
        setPaddle(true, 500);
        assert(logCount("shot started") == 1);
        scale._connected = true;
        scale._connectedAt = scale._lastHandshake = millis();
        runFor(millis() + 200, 0);
        assert(shot.brewing && logCount("shot started") == 2);
    }
    std::puts("shots start only when the scale is ready, and not late: PASS");
}

void tareRetryTests() {
    const uint8_t timerStarted = 0x01, tareDone = 0x80;
    auto ack = [](uint8_t code) { return frame(0x0B, {0x00, code, 0x05, 0, 0, 0, 0, 1, 0}); };
    // The acknowledgements below are fed by hand.
    auto resetSilent = [] {
        reset();
        mock::acknowledges = false;
    };
    if (MOMENTARY || TIMER_ONLY) {
        // No takeover tare makes up for an ignored start tare here, so it is resent once.
        resetSilent();
        setBrewingState(true);
        feed(ack(timerStarted));
        stream(millis() + 5000, 0);
        assert(shot.brewing && tares() == 2);
        std::puts("unacknowledged start tare resent once: PASS");
        return;
    }

    // Acknowledged tares are not repeated.
    resetSilent();
    auto start = pressToStart();
    feed(ack(tareDone));
    runFor(start + 2900, 0);
    assert(tares() == 1);
    runFor(start + 3150, 0);
    assert(buttonLatched && tares() == 2);
    feed(ack(tareDone));
    runFor(start + 12000, 0);
    assert(tares() == 2);

    // One acknowledged as slowly as a real Lunar does is not repeated either.
    resetSilent();
    start = pressToStart();
    feed(ack(timerStarted));
    runFor(start + 850, 0);
    feed(ack(tareDone));
    runFor(start + 2900, 0);
    assert(tares() == 1);

    // Ignored ones are, but only after takeover: a beep before it could pass for the takeover beep.
    const size_t all = 2 + TAKEOVER_TARE_RETRIES;
    resetSilent();
    start = pressToStart();
    feed(ack(timerStarted));
    runFor(start + 2900, 0);
    assert(tares() == 1);
    runFor(start + 5000, 0);
    assert(buttonLatched && tares() == all);
    runFor(start + 12000, 0);
    assert(tares() == all);

    // Nor is one that a late start and a slow pass leave until coffee may be in the cup. Moving the
    // paddle after takeover does not give it more time.
    idle(false);
    mock::acknowledges = false;
    auto pressed = millis();
    setPaddle(true, 6900);
    scaleConnects();
    stream(pressed + 7200, 0);
    feed(ack(timerStarted));
    mock::inputs[in] = HIGH;
    stream(pressed + 8000, 0);
    mock::inputs[in] = LOW;
    stream(pressed + 8500, 0);
    assert(buttonLatched && tares() == 2);
    mock::serialDelay = 600; // the log line in front of it takes this long
    setPaddle(true, 100);
    mock::serialDelay = 0;
    stream(pressed + 9500, 0);
    assert(tares() == 2);

    // With the cup still untared at takeover, the last resend still has time to be confirmed.
    resetSilent();
    start = pressToStart();
    feed(ack(timerStarted));
    runFor(start + 5000, 2729);
    assert(shot.brewing && tareSuspect && tares() == all);
    runFor(start + 7000, 0);
    assert(shot.brewing && !tareSuspect && logCount("tare fault") == 0);

    // A scale that never acknowledges anything gets the handshake again, but no more tares or beeps,
    // even if it does so mid-shot.
    resetSilent();
    start = pressToStart();
    runFor(start + 8000, 0);
    assert(buttonLatched && tares() == 2 && commands(0x0b) == 2);
    feed(ack(timerStarted));
    runFor(start + 12000, 0);
    assert(tares() == 2);
    std::puts("unacknowledged tares resent within a bounded window: PASS");
}

// The scale sends weights but missed the identify message, so it ignores every command.
void ignoredCommandsTests() {
    if (MOMENTARY || TIMER_ONLY) return;
    reset();
    mock::missedIdentify = true;
    auto start = pressToStart();
    stream(start + 2900, 2729);
    assert(commands(0x0b) == 1 && beeps(start + 500, start + 1200) == 2 && beeps(start + 1200, millis()) == 0);
    while (millis() < start + 5000) stream(millis() + 50, mock::performedTares ? 0 : 2729);
    assert(buttonLatched && shot.brewing && !tareSuspect && mock::performedTares == 1 && commands(0x0b) == 1);

    // Late start: the only tare is the takeover tare, and the untared cup is not a finished shot.
    // Slow writes must not use up the time in which that tare has to be confirmed.
    idle(false);
    auto pressed = millis();
    setPaddle(true, 4000);
    scaleConnects();
    mock::missedIdentify = true;
    BLE.pollStep = 99;
    while (millis() < pressed + 8000) stream(millis() + 50, mock::performedTares ? 0 : 2729);
    assert(buttonLatched && shot.brewing && !tareSuspect && mock::performedTares == 1);

    // Recovery shortly before takeover stays silent, so that its beeps do not pass for the takeover beep.
    // Takeover then starts the timer.
    idle(true);
    pressed = millis();
    setPaddle(true, 800);
    mock::missedIdentify = true;
    stream(pressed + 2900, 0);
    assert(shot.brewing && !mock::missedIdentify && beeps(pressed + 1200, millis()) == 0);
    stream(pressed + 3500, 0);
    assert(buttonLatched && mock::performedTares == 1 && beeps(pressed + 2900, millis()) == 3);

    // The same if its first timer command blocks until shortly before takeover.
    idle(true);
    pressed = millis();
    setPaddle(true, 200);
    mock::missedIdentify = true;
    std::function<void()> slowReset = [&] {
        if (commands(0x0b) && mock::writes.back().bytes[2] == 0x0D) {
            mock::now += 1800;
            mock::runTimers();
        } else {
            mock::nextWrite = slowReset;
        }
    };
    mock::nextWrite = slowReset;
    stream(pressed + 2990, 0);
    assert(shot.brewing && !mock::missedIdentify && beeps(pressed + 1200, millis()) == 0);
    stream(pressed + 3600, 0);
    assert(buttonLatched && beeps(pressed + 2990, millis()) == 3);
    std::puts("scale that ignores every command recovers after a repeated handshake: PASS");
}

// The sketch's timer, which keeps running while loop() is blocked.
void startWatcher() {
    mock::timerCallback = watcher;
    mock::timerPeriod = WATCHER_PERIOD_MS;
    mock::timerDue = millis();
}

// Time passes inside a Bluetooth call that blocks. The paddle is on while paddleOn(ms) says so.
void block(int duration, const std::function<bool(int)>& paddleOn) {
    for (int t = 0; t < duration; ++t) {
        mock::inputs[in] = paddleOn(t) ? LOW : HIGH;
        ++mock::now;
        mock::runTimers();
    }
}

// A connection attempt that blocks loop() for 4 s.
void blockConnecting(const std::function<bool(int)>& paddleOn) {
    scale._scanning = false;
    BLE.onScan = [&] { block(4000, paddleOn); };
    loop();
    BLE.onScan = nullptr;
    setPaddle(mock::inputs[in] == LOW, 20);
}

// One loop() pass that receives a weight and then blocks in a heartbeat.
void blockHeartbeat(int duration, uint16_t tenths, const std::function<bool(int)>& paddleOn) {
    scale._lastHeartBeat = millis() - HEARTBEAT_PERIOD_MS - 1;
    mock::nextWrite = [&] { block(duration, paddleOn); };
    feed(weight(tenths));
    loop();
}

// The scale was not ready when the paddle went on: nothing may beep before takeover.
void lateStartTests() {
    if (MOMENTARY || TIMER_ONLY) return;
    for (unsigned long ready : {1100, 5000}) {
        idle(false);
        auto pressed = millis();
        setPaddle(true, ready);
        scaleConnects();
        scale._lastHeartBeat = millis();
        mock::nextWrite = [] { assert(mock::outputs[OUT] == HIGH); };
        auto due = pressed + std::max(ready, 3000UL);
        while (!buttonLatched && millis() < due + 1000) stream(millis() + 20, 2729);
        assert(buttonLatched && mock::outputs[OUT] == HIGH && millis() <= due + 500);
        assert(tares() == 1 && beeps(pressed, due) == 0 && beeps(due, millis()) == 3);
        mock::inputs[in] = HIGH;
        stream(pressed + 10000, 0);
        assert(buttonLatched && !tareSuspect && tares() == 1 && logCount("shot started") == 1);
        for (int tenths = 0; shot.brewing && tenths < 500; tenths += 2) stream(millis() + 100, tenths);
        assert(logCount("ShotEnded by weight") == 1 && currentWeight < 37);
    }

    // The paddle moves while a connection attempt blocks loop() for 4 s. A shot, or a short flush,
    // counts from when it really went on, not from when that was noticed.
    for (int flipped : {500, 3500}) {
        idle(false);
        startWatcher();
        auto began = millis();
        blockConnecting([&](int t) { return t >= flipped; });
        assert(newButtonState && paddleOn_ms - began >= static_cast<unsigned long>(flipped));
        assert(paddleOn_ms - began <= static_cast<unsigned long>(flipped) + 2 * WATCHER_PERIOD_MS);
        scaleConnects();
        stream(std::max(began + flipped + 2500, millis() + 300), 0);
        assert(buttonLatched == (flipped == 500));
        mock::inputs[in] = HIGH;
        stream(millis() + 2000, 0);
        assert(shot.brewing == (flipped == 500) && mock::outputs[OUT] == (flipped == 500 ? HIGH : LOW));
    }
    // A release that loop() could not see re-arms the next shot, but a bounce does not.
    for (int offFor : {600, 150}) {
        const bool released = offFor == 600;
        idle(false);
        startWatcher();
        waitingForPaddleRelease = true;
        setPaddle(true, 300);
        auto began = millis();
        blockConnecting([&](int t) { return t < 1000 || t >= 1000 + offFor; });
        assert(newButtonState && waitingForPaddleRelease == !released);
        if (released) assert(paddleOn_ms - began >= 1600 && paddleOn_ms - began <= 1800);
    }
    if (!REEDSWITCH) {
        // The same goes for a call that blocks during a shot: two presses are two shots.
        reset();
        startWatcher();
        auto start = pressToStart();
        stream(start + 1000, 0);
        blockHeartbeat(4000, 0, [](int t) { return t < 1000 || t >= 2500; });
        stream(start + 5300, 0);
        assert(logCount("ShotEnded by button") == 1 && !buttonLatched);
        stream(start + 7000, 0);
        assert(logCount("shot started") == 2 && buttonLatched && paddleOn_ms - start >= 3500 && paddleOn_ms - start <= 3700);

        // A release before the stop does not re-arm, even if loop() only learns of it afterwards.
        for (bool hung : {false, true}) {
            reset();
            startWatcher();
            start = pressToStart();
            stream(start + 4000, 0);
            assert(buttonLatched);
            mock::writeSuccess = hung; // otherwise the blocked call ends with the connection lost
            blockHeartbeat(hung ? LOOP_STALL_MS + 300 : 1200, 0, [](int t) { return t < 100 || t >= 800; });
            mock::writeSuccess = true;
            scaleConnects();
            stream(millis() + 6000, 0);
            assert(!shot.brewing && logCount("shot started") == 1 && mock::outputs[OUT] == LOW);
        }

        // Every break in the 3 s hold restarts it, even one too short to count as a release, and even if
        // loop() was too busy to see it.
        idle(false);
        startWatcher();
        auto pressed = millis();
        setPaddle(true, 1200);
        scaleConnects();
        stream(pressed + 2800, 0);
        blockHeartbeat(600, 0, [](int t) { return t < 110 || t >= 370; });
        stream(pressed + 3900, 0);
        assert(!buttonLatched);
        mock::inputs[in] = HIGH;
        stream(pressed + 6000, 0);
        assert(!shot.brewing && mock::outputs[OUT] == LOW);
        reset();
        start = pressToStart();
        stream(start + 2960, 0);
        setPaddle(false, 50);
        mock::inputs[in] = LOW;
        stream(start + 5900, 0);
        assert(shot.brewing && !buttonLatched);
        stream(start + 6200, 0);
        assert(buttonLatched);

        // After 7.5 s there is no takeover any more: the paddle keeps the shot.
        reset();
        start = pressToStart();
        for (int at : {2500, 5000}) {
            stream(start + at, 0);
            setPaddle(false, 120);
            mock::inputs[in] = LOW;
        }
        stream(start + 15000, 0);
        assert(shot.brewing && !buttonLatched && tares() == 1 && mock::outputs[OUT] == LOW);
        assert(std::equal(currentColor, currentColor + 3, MAGENTA));

        // A contact that bounces as the paddle goes on does not start the shot twice.
        idle(true);
        startWatcher();
        stream(millis() + 1000, 0);
        scale._lastHeartBeat = millis();
        mock::nextWrite = [] {
            mock::inputs[in] = HIGH;
            mock::timerDue = millis();
            mock::runTimers();
            mock::inputs[in] = LOW;
        };
        mock::inputs[in] = LOW;
        mock::timerDue = millis() + 10; // loop() sees the first contact before the watcher does
        stream(millis() + 2000, 0);
        assert(shot.brewing && logCount("shot started") == 1);
    }

    // Slow log lines do not hold up the takeover tare.
    idle(false);
    auto pressed = millis();
    setPaddle(true, 6900);
    scaleConnects();
    scale._lastHeartBeat = millis();
    while (!shot.brewing) stream(millis() + 1, 0);
    mock::serialDelay = 1500;
    loop();
    mock::serialDelay = 0;
    assert(buttonLatched && commands(0x04) == 1 && beeps(pressed, pressed + 7200) >= 1);

    // A timer command that blocks must not push the ones after it towards takeover.
    idle(true);
    pressed = millis();
    setPaddle(true, 500);
    scale._lastHeartBeat = millis();
    mock::nextWrite = [] { block(2000, [](int) { return true; }); };
    stream(pressed + 2950, 0);
    assert(shot.brewing && tares() == 0 && beeps(pressed + 700, millis()) == 0);
    stream(pressed + 3500, 0);
    assert(buttonLatched && tares() == 1 && beeps(pressed + 2950, millis()) == 3);

    // A controller that restarts mid-shot finds the paddle on. That is not a new shot either.
    idle(true);
    waitingForPaddleRelease = true;
    setPaddle(true, 200);
    stream(millis() + 5000, 200);
    assert(!shot.brewing && tares() == 0);
    assert(std::equal(currentColor, currentColor + 3, MAGENTA));
    std::puts("late start takes over with one beep, or leaves the shot to the paddle: PASS");
}

// The debounced paddle still reads on for about 0.2 s after a release.
void releaseBeforeTakeoverTest() {
    if (MOMENTARY || TIMER_ONLY) return;
    for (unsigned long releasedAt : {2850, 2950, 2999}) {
        reset();
        auto start = pressToStart();
        stream(start + releasedAt, 0);
        mock::inputs[in] = HIGH;
        stream(start + 5000, 0);
        assert(!shot.brewing && logCount("ShotEnded by button") == 1 && logCount("Button Latched") == 0);
    }
    std::puts("returning the paddle just before takeover ends the shot: PASS");
}

// The machine's signal may follow the mains, so that a paddle that is on reads on only part of the time.
void flickeringPaddleTest() {
    if (MOMENTARY || TIMER_ONLY) return;
    for (double hz : {50.0, 60.0}) {
        for (unsigned long releasedAt : {2900, 4000}) {
            idle(true);
            startWatcher();
            stream(millis() + 500, 0);
            mock::mainsHz = hz;
            auto pressed = millis();
            mock::inputs[in] = LOW;
            stream(pressed + releasedAt, 0);
            assert(shot.brewing && buttonLatched == (releasedAt == 4000));
            mock::inputs[in] = HIGH;
            stream(pressed + 6000, 0);
            assert(shot.brewing == (releasedAt == 4000) && logCount("shot started") == 1);
        }
    }
    mock::mainsHz = 0;
    std::puts("paddle input that flickers at mains frequency: PASS");
}

void outputGuardTests() {
    // The pin keeps its level when the controller crashes and restarts.
    reset();
    mock::outputs[OUT] = HIGH;
    setup();
    assert(mock::outputs[OUT] == LOW && mock::events.front().kind == "gpio");
    if (MOMENTARY || TIMER_ONLY) return;
    assert(mock::timerPeriod == WATCHER_PERIOD_MS && mock::timerSkips);
    auto takeOver = [] {
        reset();
        startWatcher();
        auto start = pressToStart();
        stream(start + 4000, 0);
        assert(buttonLatched && mock::outputs[OUT] == HIGH);
        return start;
    };

    // loop() hangs in a Bluetooth call while the controller holds the machine on.
    takeOver();
    auto hung = millis();
    while (mock::outputs[OUT] == HIGH && millis() < hung + 60000) BLE.poll();
    assert(millis() - hung <= LOOP_STALL_MS + 2 * WATCHER_PERIOD_MS && !mock::restarts);
    // It comes back: the shot is over, and the paddle still on does not start another.
    stream(millis() + 5000, 0);
    assert(!shot.brewing && mock::outputs[OUT] == LOW && logCount("shot started") == 1);
    // It does not: restart.
    hung = loopSeen_ms;
    while (!mock::restarts && millis() < hung + 2 * LOOP_RESTART_MS) BLE.poll();
    assert(millis() - hung > LOOP_RESTART_MS && millis() - hung <= LOOP_RESTART_MS + 2 * WATCHER_PERIOD_MS);

    // loop() runs, but its own time limit fails.
    auto start = takeOver();
    while (mock::outputs[OUT] == HIGH && millis() < start + 120000) {
        loopSeen_ms = millis();
        BLE.poll();
    }
    assert(millis() - start <= (MAX_SHOT_DURATION_S + 1) * 1000 + 2 * WATCHER_PERIOD_MS);

    // One Bluetooth call blocks past the predicted end. That was not a weight stop: nothing to learn.
    start = takeOver();
    mock::inputs[in] = HIGH;
    stream(start + 10000, 0);
    for (int tenths = 2; tenths <= 330; tenths += 2) stream(millis() + 100, tenths);
    assert(shot.brewing);
    blockHeartbeat(LOOP_STALL_MS + 200, 354, [](int) { return false; });
    assert(mock::outputs[OUT] == LOW);
    stream(millis() + 8000, 350);
    assert(logCount("ShotEnded by time") == 1 && logCount("ShotEnded by weight") == 0 && weightOffset == 1.5f);

    // A pass that blocked before takeover does not count as a stall after it.
    reset();
    startWatcher();
    start = pressToStart();
    stream(start + 2500, 0);
    blockHeartbeat(LOOP_STALL_MS + 200, 0, [](int) { return true; });
    assert(buttonLatched);
    stream(millis() + 1000, 0);
    assert(shot.brewing && mock::outputs[OUT] == HIGH);

    // Without the guard the paddle stays in control.
    reset();
    mock::timerStarts = false;
    setup();
    mock::timerStarts = true;
    start = pressToStart();
    stream(start + 10000, 0);
    assert(shot.brewing && !buttonLatched && mock::outputs[OUT] == LOW);
    std::puts("output released at power-up and without loop(), restart after a hang, no takeover without the guard: PASS");
}

// The chip's clock is 32 bits and wraps after 49.7 days.
void clockWrapTest() {
    if (MOMENTARY || TIMER_ONLY) return;
    const unsigned long wrap = 1UL << 32;
    reset();
    mock::now = wrap - 6000;
    lastButtonRead_ms = paddleOn_ms = settledSince_ms = scale._lastHeartBeat = scale._connectedAt = millis();
    auto start = pressToStart();
    for (unsigned long elapsed = 300; elapsed < 60000 && shot.brewing; elapsed += 100) {
        mock::now = (start + elapsed) % wrap;
        feed(weight(0));
        loop();
    }
    assert(logCount("Button Latched") == 1 && logCount("ShotEnded by time") == 1);
    assert(mock::outputs[OUT] == LOW && shot.end_s > 49 && shot.end_s < 51);
    std::puts("time limit survives the clock wrapping mid-shot: PASS");
}

// Pours 2 g/s from t=10 s and returns when the shot ends. Weights stop once `last` tenths are in.
unsigned long pour(int last = 10000) {
    auto start = pressToStart();
    stream(start + 4000, 0);
    assert(buttonLatched);
    mock::inputs[in] = HIGH;
    stream(start + 10000, 0);
    int tenths = 0;
    while (shot.brewing && millis() < start + 60000) {
        tenths += 2;
        if (tenths <= last) stream(millis() + 100, tenths);
        else setPaddle(false, 100);
    }
    return start;
}

void predictedStopTests() {
    if (MOMENTARY || TIMER_ONLY) return;
    // 34.5 g is due 17.3 s into the pour. Without the last weights, the shot still ends then.
    reset();
    auto start = pour();
    auto normal = millis() - start;
    assert(logCount("ShotEnded by weight") == 1);
    for (int last : {300, 330}) {
        reset();
        start = pour(last);
        assert(logCount("ShotEnded by weight") == 1 && mock::outputs[OUT] == LOW);
        assert(std::abs(static_cast<long>(millis() - start - normal)) <= 400);
    }

    // Early in the pour a splash gives a far too early prediction. Missing weights must not end the shot then.
    reset();
    start = pressToStart();
    stream(start + 10000, 0);
    for (int tenths = 2; tenths <= 120; tenths += 11) stream(millis() + 100, tenths);
    assert(shot.expected_end_s < shotElapsed_s() + 3);
    setPaddle(true, 3500);
    assert(shot.brewing && scale.isConnected());
    for (int tenths = 180; shot.brewing && tenths < 400; tenths += 2) stream(millis() + 100, tenths);
    assert(logCount("ShotEnded by weight") == 1 && currentWeight > 34 && currentWeight < 35);

    // Weights held up by a radio stall arrive in a burst. That is not a fast flow either.
    for (int stalled = 200; stalled <= 300; stalled += 10) {
        reset();
        start = pressToStart();
        stream(start + 10000, 0);
        int tenths = 2;
        for (; tenths <= stalled; tenths += 2) stream(millis() + 100, tenths);
        setPaddle(true, 1200);
        for (; tenths <= stalled + 24; tenths += 2) {
            feed(weight(tenths));
            loop();
        }
        for (; shot.brewing && tenths < 400; tenths += 2) stream(millis() + 100, tenths);
        assert(logCount("ShotEnded by weight") == 1 && currentWeight > 34 && currentWeight < 35);
    }
    // Nor if they trickle in and stop again.
    int tenths;
    struct Trickle { int every, last, pause, next; };
    for (Trickle t : {Trickle{20, 182, 2100, 224}, Trickle{40, 202, 3500, 274}, Trickle{60, 244, 3600, 316}}) {
        reset();
        start = pressToStart();
        stream(start + 10000, 0);
        for (tenths = 2; tenths <= 120; tenths += 2) stream(millis() + 100, tenths);
        setPaddle(true, 2500);
        for (; tenths <= t.last; tenths += 2) {
            feed(weight(tenths));
            setPaddle(true, t.every);
        }
        setPaddle(true, t.pause);
        assert(shot.brewing && scale.isConnected());
        for (tenths = t.next; shot.brewing && tenths < 400; tenths += 2) stream(millis() + 100, tenths);
        assert(logCount("ShotEnded by weight") == 1 && currentWeight > 34 && currentWeight < 35);
    }
    // Weights that do arrive at the scale's pace all count, or a shot that speeds up would overrun. Here
    // half of them get lost, and the flow rises from 1.5 to 5 g/s.
    reset();
    start = pressToStart();
    stream(start + 10000, 0);
    float grams = 0;
    for (int t = 10000; shot.brewing && t < 40000; t += 100) {
        grams += 0.1f * (t < 22000 ? 1.5f : std::min(5.f, 1.5f + 3.5f * (t - 22000) / 2000));
        if (t < 15000 || t % 1000 < 500) feed(weight(static_cast<uint16_t>(grams * 10)));
        setPaddle(true, 100);
    }
    assert(logCount("ShotEnded by weight") == 1 && grams > 33 && grams < 36);

    // So do those of a scale that sends them faster.
    reset();
    start = pressToStart();
    for (grams = -20; shot.brewing && grams < 60; grams += 0.08f) {
        feed(weight(static_cast<uint16_t>(std::max(0.f, grams * 10))));
        setPaddle(true, 40);
    }
    assert(logCount("ShotEnded by weight") == 1 && grams > 34 && grams < 35.5f);

    // A new target counts at once, even while weights are missing.
    reset();
    start = pressToStart();
    stream(start + 10000, 0);
    for (tenths = 2; tenths <= 330; tenths += 2) stream(millis() + 100, tenths);
    weightCharacteristic.phoneWrites(50);
    setPaddle(true, 1500);
    assert(shot.brewing);
    for (tenths = 362; shot.brewing && tenths < 600; tenths += 2) stream(millis() + 100, tenths);
    assert(logCount("ShotEnded by weight") == 1 && currentWeight > 48 && currentWeight < 49);

    // Without a prediction the shot runs into the time limit, which is not a weight stop.
    reset();
    start = pressToStart();
    stream(start + 49500, 0);
    currentWeight = 20;
    mock::now = start + MAX_SHOT_DURATION_S * 1000 - 2; // two polls before it compares the times
    loop();
    assert(shot.brewing);
    stream(start + 51000, 0);
    assert(logCount("ShotEnded by time") == 1 && logCount("ShotEnded by weight") == 0);

    // Without takeover only the paddle stops the shot, whatever the scale reads.
    reset();
    watcherRunning = false;
    start = pressToStart();
    stream(start + 10000, 400);
    assert(shot.brewing && !buttonLatched);

    // The sample arrays have a fixed size.
    reset();
    pressToStart();
    shot.datapoints = MAX_DATAPOINTS;
    shot.time_s[MAX_DATAPOINTS - 1] = 1;
    feed(weight(0));
    scaleConnected_task();
    assert(shot.datapoints == MAX_DATAPOINTS);
    std::puts("shot ends at the predicted time without further weights: PASS");
}

void offsetLearningTests() {
    if (MOMENTARY || TIMER_ONLY) return;
    const float before = 1.5f;
    auto learned = [] { return logCount("Next time I'll create an offset"); };

    // A settled final weight of 36.5 g against a goal of 36 g.
    reset();
    pour();
    stream(millis() + 8000, 365);
    assert(learned() == 1 && std::abs(weightOffset - 2.0f) < 0.01f);

    // No more weights soon after the stop: the last ones are from before the drips.
    reset();
    pour();
    stream(millis() + 1500, 350);
    setPaddle(false, 3000);
    assert(scale.isConnected() && learned() == 0 && weightOffset == before);

    // Only one, so nothing shows that it had settled.
    reset();
    pour();
    stream(millis() + 2400, 350);
    feed(weight(380));
    setPaddle(false, 4000);
    assert(scale.isConnected() && learned() == 0 && weightOffset == before);

    // Cup lifted, and something else put on the scale soon or much later.
    for (int away : {1000, 9000}) {
        reset();
        pour();
        stream(millis() + 1000, 360);
        stream(millis() + away, 0);
        stream(millis() + 5000, 380);
        assert(learned() == 0 && weightOffset == before);
    }

    // Connection lost: the scale may have been switched off, which loses the tare.
    reset();
    pour();
    stream(millis() + 1000, 360);
    scale._connected = false;
    loop();
    scaleConnects();
    stream(millis() + 5000, 365);
    assert(learned() == 0 && weightOffset == before);

    // Cup touched when the weight would be read: wait until it has settled again.
    reset();
    pour();
    stream(millis() + 2800, 365);
    for (int i = 0; i < 10; ++i) stream(millis() + 100, 375 + i * 5);
    assert(learned() == 0);
    stream(millis() + 1000, 365);
    assert(learned() == 1 && std::abs(weightOffset - 2.0f) < 0.01f);

    // It never does in time.
    reset();
    pour();
    for (int i = 0; i < 70; ++i) stream(millis() + 100, i % 2 ? 370 : 380);
    stream(millis() + 2000, 380);
    assert(learned() == 0 && weightOffset == before);

    // Paddle left on past the stop: the machine kept running, which is not overshoot.
    reset();
    auto start = pressToStart();
    stream(start + 10000, 0);
    for (int tenths = 2; shot.brewing; tenths += 2) stream(millis() + 100, tenths);
    stream(millis() + 1200, 370);
    mock::inputs[in] = HIGH;
    stream(millis() + 8000, 385);
    assert(logCount("ShotEnded by weight") == 1 && learned() == 0 && weightOffset == before);
    std::puts("offset learned only from a settled weight soon after the stop: PASS");
}

void statusLightTests() {
    if (MOMENTARY || TIMER_ONLY) return;
    auto shows = [](const int* color) { return std::equal(currentColor, currentColor + 3, color); };
    idle(true);
    setPaddle(false, 50);
    assert(shows(YELLOW));
    stream(millis() + 300, 0);
    assert(shows(GREEN));
    reset();
    auto start = pressToStart();
    int green = 0, blue = 0;
    while (millis() < start + 2900) {
        stream(millis() + 50, 0);
        green += shows(GREEN);
        blue += shows(BLUE);
    }
    assert(green && blue);
    stream(start + 3200, 0);
    while (millis() < start + 6000) {
        stream(millis() + 50, 0);
        assert(shows(BLUE));
    }
    std::puts("status light tells takeover from paddle control: PASS");
}

void phoneTargetTest() {
    for (int target : {0, 9, 201, 255, 40}) {
        reset();
        weightCharacteristic.phoneWrites(target);
        scaleConnected_task();
        assert(goalWeight == (target == 40 ? 40 : 36) && weightCharacteristic.value() == goalWeight);
    }
    std::puts("target weight from a phone limited to 10-200 g: PASS");
}

#if SHOTSTOPPER_BENCH
// Bench builds: the virtual paddle replaces the real input, tare faults can be
// injected, and nothing is written to EEPROM.
void benchModeTests() {
    reset();
    buttonPressed = false;
    shot.brewing = false;
    benchPaddle = false;
    std::fill(std::begin(buttonArr), std::end(buttonArr), 0);
    newButtonState = 0;
    paddleSeenOn = false;
    mock::inputs[in] = LOW; // real paddle "on" must be ignored
    auto start = millis();
    runFor(start + 1000, 400);
    assert(!shot.brewing && logCount("shot started") == 0);

    // Skip both tares with a cup above the stop threshold: bounded tare fault. The scale
    // acknowledges other commands, but a suppressed tare must not be resent either.
    feed(frame(0x0B, {0x00, 0x01}));
    Serial.input = "b1";
    runFor(millis() + 6000, 400);
    assert(logCount("BENCH mode: skip initial and takeover tares") == 1);
    assert(logCount("BENCH: initial tare suppressed") == 1);
    assert(logCount("BENCH: takeover tare suppressed") == 1);
    assert(logCount("ShotEnded by tare fault") == 1 && tares() == 0);
    assert(!shot.brewing && mock::outputs[OUT] == LOW);

    // Release, normal tares, press again: a normal start with its tare.
    Serial.input = "0";
    for (int i = 0; i < BUTTON_STATE_ARRAY_LENGTH * 3; ++i) {
        mock::now += BUTTON_READ_PERIOD_MS + 1;
        loop();
    }
    Serial.input = "n1";
    runFor(millis() + 500, 0);
    assert(shot.brewing && logCount("shot started") == 2 && tares() == 1);

    // A stall after takeover releases the output, and a hang restarts the controller.
    startWatcher();
    runFor(millis() + 3500, 0);
    assert(buttonLatched && mock::outputs[OUT] == HIGH);
    Serial.input = "s";
    runFor(millis() + 6000, 0);
    assert(logCount("output guard released the machine") == 1 && logCount("ShotEnded by time") == 1);
    assert(!shot.brewing && mock::outputs[OUT] == LOW && !mock::restarts);
    Serial.input = "h";
    loop();
    assert(mock::restarts);

    saveSetting(OFFSET_ADDR, 20);
    assert(EEPROM.writes == 0 && EEPROM.commits == 0);
    assert(logCount("BENCH: EEPROM write skipped") == 1);
    std::puts("bench build: virtual paddle, tare fault injection, no EEPROM writes: PASS");
}

int main() {
    std::setbuf(stdout, nullptr);
    benchModeTests();
}
#else
int main() {
    std::setbuf(stdout, nullptr);
    assert(waitingForPaddleRelease); // at power-up
    parserTests();
    watchdogTests();
    readinessTests();
    stopTests();
    healthyShotTest();
    heldPaddleAfterTakeoverTest();
    ineffectiveInitialTareTests();
    heldPaddleDisconnectTest();
    learningOnlyAfterWeightStopTests();
    flatWeightPredictionTest();
    stopTimerResendTests();
    heldPaddleCompletionTests();
    connectionTests();
    handshakeTests();
    startWhenReadyTests();
    tareRetryTests();
    // These run loop() continuously, so the scale can answer as fast as the real one (134-182 ms).
    mock::ackDelay = 180;
    ignoredCommandsTests();
    lateStartTests();
    releaseBeforeTakeoverTest();
    flickeringPaddleTest();
    outputGuardTests();
    clockWrapTest();
    predictedStopTests();
    offsetLearningTests();
    statusLightTests();
    phoneTargetTest();
}
#endif
