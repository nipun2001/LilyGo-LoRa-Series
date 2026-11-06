#pragma once

#include <Arduino.h>

// SPSC PCM ring buffer. Producer and consumer may run on different tasks.
class PcmRingBuffer {
public:
    explicit PcmRingBuffer(size_t capacitySamples)
        : capacity(capacitySamples),
          head(0),
          tail(0),
          count(0),
          overflows(0),
          underflows(0)
    {
        data = new int16_t[capacitySamples];
    }

    size_t available() const
    {
        portENTER_CRITICAL(&mux);
        const size_t n = count;
        portEXIT_CRITICAL(&mux);
        return n;
    }

    size_t freeSpace() const
    {
        portENTER_CRITICAL(&mux);
        const size_t n = capacity - count;
        portEXIT_CRITICAL(&mux);
        return n;
    }

    size_t occupancyPercent() const
    {
        portENTER_CRITICAL(&mux);
        const size_t n = count;
        portEXIT_CRITICAL(&mux);
        return (n * 100) / capacity;
    }

    bool push(int16_t sample)
    {
        portENTER_CRITICAL(&mux);
        if (count >= capacity) {
            overflows++;
            portEXIT_CRITICAL(&mux);
            return false;
        }
        data[head] = sample;
        head = (head + 1) % capacity;
        count++;
        portEXIT_CRITICAL(&mux);
        return true;
    }

    bool pop(int16_t* sample)
    {
        portENTER_CRITICAL(&mux);
        if (count == 0) {
            underflows++;
            portEXIT_CRITICAL(&mux);
            return false;
        }
        *sample = data[tail];
        tail = (tail + 1) % capacity;
        count--;
        portEXIT_CRITICAL(&mux);
        return true;
    }

    size_t popN(int16_t* dest, size_t n)
    {
        size_t got = 0;
        while (got < n) {
            if (!pop(&dest[got])) {
                break;
            }
            got++;
        }
        return got;
    }

    uint32_t overflowCount() const
    {
        portENTER_CRITICAL(&mux);
        const uint32_t n = overflows;
        portEXIT_CRITICAL(&mux);
        return n;
    }

    uint32_t underflowCount() const
    {
        portENTER_CRITICAL(&mux);
        const uint32_t n = underflows;
        portEXIT_CRITICAL(&mux);
        return n;
    }

    const size_t capacity;

private:
    int16_t* data;
    size_t head;
    size_t tail;
    size_t count;
    uint32_t overflows;
    uint32_t underflows;
    mutable portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
};
