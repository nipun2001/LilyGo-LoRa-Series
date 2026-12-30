#pragma once

#include <Arduino.h>
#include <string.h>

#include "LinkConfig.h"

// Fixed-size compressed packets waiting on the radio task.
class PacketQueue {
public:
    enum : size_t { kSlots = 8, kBytes = 128 };

    size_t available() const
    {
        portENTER_CRITICAL(&mux);
        const size_t n = count;
        portEXIT_CRITICAL(&mux);
        return n;
    }

    uint32_t overflowCount() const
    {
        portENTER_CRITICAL(&mux);
        const uint32_t n = overflows;
        portEXIT_CRITICAL(&mux);
        return n;
    }

    bool push(const uint8_t* src, size_t n)
    {
        if (n == 0 || n > kBytes) {
            return false;
        }
        portENTER_CRITICAL(&mux);
        if (count >= kSlots) {
            overflows++;
            portEXIT_CRITICAL(&mux);
            return false;
        }
        memcpy(slots[head], src, n);
        lengths[head] = n;
        head = (head + 1) % kSlots;
        count++;
        portEXIT_CRITICAL(&mux);
        return true;
    }

    bool pop(uint8_t* dest, size_t cap, size_t* nOut)
    {
        portENTER_CRITICAL(&mux);
        if (count == 0) {
            portEXIT_CRITICAL(&mux);
            return false;
        }
        const size_t n = lengths[tail];
        if (n > cap) {
            portEXIT_CRITICAL(&mux);
            return false;
        }
        memcpy(dest, slots[tail], n);
        tail = (tail + 1) % kSlots;
        count--;
        portEXIT_CRITICAL(&mux);
        *nOut = n;
        return true;
    }

private:
    uint8_t slots[kSlots][kBytes];
    size_t lengths[kSlots] = {};
    size_t head = 0;
    size_t tail = 0;
    size_t count = 0;
    uint32_t overflows = 0;
    mutable portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
};

#if defined(USE_CODEC)
static_assert(PACKET_SIZE <= PacketQueue::kBytes, "PACKET_SIZE must fit a PacketQueue slot");
#endif
