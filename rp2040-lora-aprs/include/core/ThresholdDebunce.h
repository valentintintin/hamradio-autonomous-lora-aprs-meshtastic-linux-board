#pragma once

#include "Timer.h"

class ThresholdDebounce {
public:
    enum class State {
        MinArmed,
        Min,
        Normal,
        MaxArmed,
        Max
    };

    ThresholdDebounce(const float minValue, const float maxValue, const unsigned long confirmDelayMs)
        : _minValue(minValue),
          _maxValue(maxValue),
          _minDelay(confirmDelayMs),
          _maxDelay(confirmDelayMs) {}

    void update(const float value) {
        const bool atMin = value <= _minValue;
        const bool atMax = value >= _maxValue;

        if (atMin) {
            if (_state > State::MinArmed) {
                _timer.setInterval(_minDelay);
                _state = State::MinArmed;
            } else if (_timer.hasExpired()) {
                _state = State::Min;
            }
        } else {
            if (_state == State::Min || _state == State::MinArmed) {
                _state = State::Normal;
            }
        }

        if (atMax) {
            if (_state < State::MaxArmed) {
                _timer.setInterval(_maxDelay);
                _state = State::MaxArmed;
            } else if (_timer.hasExpired()) {
                _state = State::Max;
            }
        } else {
            if (_state == State::Max || _state == State::MaxArmed) {
                _state = State::Normal;
            }
        }
    }

    State getState() const { return _state; }

    void setMinValue(const float minValue) {
        if (minValue == _minValue) {
            return;
        }

        _minValue = minValue;
        if (_state == State::Min || _state == State::MinArmed) _state = State::Normal;
    }

    void setMaxValue(const float maxValue) {
        if (maxValue == _maxValue) {
            return;
        }
        _maxValue = maxValue;
        if (_state == State::Max || _state == State::MaxArmed) _state = State::Normal;
    }

    void setMinDelay(const unsigned long delayMs, const bool shouldRestart = true) {
        _minDelay = delayMs;
        if (_state == State::MinArmed) {
            _timer.setInterval(delayMs, shouldRestart);
        }
    }

    void setMaxDelay(const unsigned long delayMs, const bool shouldRestart = true) {
        _maxDelay = delayMs;
        if (_state == State::MaxArmed) {
            _timer.setInterval(delayMs, shouldRestart);
        }
    }

    void setDelay(const unsigned long delayMs, const bool shouldRestart = true) {
        setMinDelay(delayMs, shouldRestart);
        setMaxDelay(delayMs, shouldRestart);
    }

    float getMinValue() const { return _minValue; }
    float getMaxValue() const { return _maxValue; }

    unsigned long getTimeLeft() const { return _timer.getTimeLeft(); }

private:
    float _minValue;
    float _maxValue;

    unsigned long _minDelay;
    unsigned long _maxDelay;

    Timer _timer;

    State _state = State::Normal;
};