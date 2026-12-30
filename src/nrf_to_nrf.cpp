

#include "nrf_to_nrf.h"

#if defined NRF54_CCM_ENCRYPTION
    #include <nrf54l15_hal.h>
static xiao_nrf54l15::Ccm nrf54Ccm;
static xiao_nrf54l15::CracenRng nrf54Rng;
#endif

#ifndef __REV
    #define __REV(x) __builtin_bswap32(x);
#endif

#if defined(NRF52832_XXAA) || defined(NRF52832_XXAB) || defined(NRF52811_XXAA) || defined(NRF52810_XXAA) || defined(NRF52805_XXAA)
    // TX power range (Product Specification): -20 .. +4dbm, configurable in 4 dB steps
    #define TXPOWER_PA_MIN  0xF4 // -12dBm
    #define TXPOWER_PA_LOW  0xFC // -4dBm
    #define TXPOWER_PA_HIGH 0x00 // 0dBm
    #define TXPOWER_PA_MAX  0x04 // 4dBm
#elif !defined(ARDUINO_NRF54L15) // nRF52840, nRF52833, nRF52820
    // TX power range (Product Specification): -20 .. +8dbm, configurable in 4 dB steps
    #define TXPOWER_PA_MIN  0xF4 // -12dBm
    #define TXPOWER_PA_LOW  0x02 // 2dBm
    #define TXPOWER_PA_HIGH 0x06 // 6dBm
    #define TXPOWER_PA_MAX  0x08 // 8dBm
#else
    #define TXPOWER_PA_MIN  0x6  // -12dBm
    #define TXPOWER_PA_LOW  0x1F // 2dBm
    #define TXPOWER_PA_HIGH 0x33 // 6dBm
    #define TXPOWER_PA_MAX  0x3F // 8dBm
#endif
// Note that 250Kbit mode is deprecated and might not work reliably on all devices.
// See: https://devzone.nordicsemi.com/f/nordic-q-a/78469/250-kbit-s-nordic-proprietary-radio-mode-on-nrf52840
#ifndef RADIO_MODE_MODE_Nrf_250Kbit
    #define RADIO_MODE_MODE_Nrf_250Kbit (2UL)
#endif
#ifdef ARDUINO_NRF54L15
    #define RADIO_MODE_MODE_Nrf_4Mbit_OBT4 (10UL)
    #define RADIO_MODE_MODE_Nrf_4Mbit_OBT6 (9UL)
#endif

#define DEFAULT_TIMEOUT 250

/**********************************************************************************************************/

// The count ends the wait if millis() doesn't advance inside the radio interrupt
static bool waitForEvent(volatile uint32_t* event, uint32_t timeout = DEFAULT_TIMEOUT)
{
    uint32_t start = millis();
    for (uint32_t count = 0; *event == 0; count++) {
        if (millis() - start > timeout || count > 4000000) {
            return false;
        }
    }
    return true;
}

/**********************************************************************************************************/

#ifndef ARDUINO_NRF54L15
// Waits until a clock's status register reports it running. Other code (the USB stack on
// Adafruit-based cores) can start the same clock and clear its STARTED event before we see it,
// so the event alone isn't reliable.
static bool waitForClockRunning(const volatile uint32_t* status, uint32_t runningMask, uint32_t timeout = DEFAULT_TIMEOUT)
{
    uint32_t start = millis();
    for (uint32_t count = 0; (*status & runningMask) != runningMask; count++) {
        if (millis() - start > timeout || count > 4000000) {
            return false;
        }
    }
    return true;
}

/**********************************************************************************************************/

// The radio needs the crystal oscillator (HFXO) as its clock, but other code can stop it after
// begin(). The USB stack on Adafruit-based nRF52840 cores can (for example when USB is removed),
// and the radio then runs from the less accurate RC oscillator and loses packets. Starts the
// crystal again if it isn't running, and returns true if it had to.
static bool restartCrystalIfStopped()
{
    const uint32_t running = CLOCK_HFCLKSTAT_SRC_Msk | CLOCK_HFCLKSTAT_STATE_Msk;
    if ((NRF_CLOCK->HFCLKSTAT & running) == running) {
        return false;
    }
    NRF_CLOCK->TASKS_HFCLKSTART = 1;
    waitForClockRunning(&NRF_CLOCK->HFCLKSTAT, running);
    return true;
}
#endif

/**********************************************************************************************************/

#if defined(ARDUINO_NRF54L15)
    #define RX_IRQ_NUMBER  RADIO_1_IRQn
    #define RX_IRQ_MASK    (RADIO_INTENSET10_CRCOK_Msk | RADIO_INTENSET10_CRCERROR_Msk)
    #define RX_IRQ_SET     INTENSET10
    #define RX_IRQ_CLEAR   INTENCLR10
    #define RX_IRQ_HANDLER RADIO_1_IRQHandler // The nRF54 HAL defines RADIO_0_IRQHandler
#else
    #define RX_IRQ_NUMBER RADIO_IRQn
    #define RX_IRQ_MASK   (RADIO_INTENSET_CRCOK_Msk | RADIO_INTENSET_CRCERROR_Msk)
    #define RX_IRQ_SET    INTENSET
    #define RX_IRQ_CLEAR  INTENCLR
    #if defined(__MBED__)
        #define RX_IRQ_HANDLER RADIO_IRQHandler_v
    #else
        #define RX_IRQ_HANDLER RADIO_IRQHandler
    #endif
#endif

// Only enabled by enableRxInterrupt(), which also sets the radio to use
static nrf_to_nrf* rxIrqRadio = nullptr;

extern "C" __attribute__((__used__)) void RX_IRQ_HANDLER(void)
{
    if (rxIrqRadio == nullptr) {
        NRF_RADIO->RX_IRQ_CLEAR = RX_IRQ_MASK;
        (void)NRF_RADIO->RX_IRQ_CLEAR;
        return;
    }
    rxIrqRadio->handleInterrupt();
}

static void rxIrqDisable()
{
    NRF_RADIO->RX_IRQ_CLEAR = RX_IRQ_MASK;
    (void)NRF_RADIO->RX_IRQ_CLEAR; // Writes are buffered, so make sure this has taken effect
}

// Stops the interrupt handler from using buffers and the CCM peripheral while this is in scope
struct RadioIrqLock
{
    bool locked;
    RadioIrqLock(bool lock) : locked(lock)
    {
        if (locked) {
            NVIC_DisableIRQ(RX_IRQ_NUMBER);
        }
    }
    ~RadioIrqLock()
    {
        if (locked) {
            NVIC_EnableIRQ(RX_IRQ_NUMBER);
        }
    }
};

/**********************************************************************************************************/

// Function to do bytewise bit-swap on an unsigned 32-bit value
static uint32_t bytewise_bit_swap(uint8_t const* p_inp)
{
    uint32_t inp = (p_inp[3] << 24) | (p_inp[2] << 16) | (p_inp[1] << 8) | (p_inp[0]);
    inp = (inp & 0xF0F0F0F0) >> 4 | (inp & 0x0F0F0F0F) << 4;
    inp = (inp & 0xCCCCCCCC) >> 2 | (inp & 0x33333333) << 2;
    inp = (inp & 0xAAAAAAAA) >> 1 | (inp & 0x55555555) << 1;
    return inp;
}

/**********************************************************************************************************/

// Convert a base address from nRF24L format to nRF5 format
static uint32_t addr_conv(uint8_t const* p_addr)
{
    return __REV(
        bytewise_bit_swap(p_addr)); // lint -esym(628, __rev) -esym(526, __rev) */
}

/**********************************************************************************************************/

uint32_t nrf_to_nrf::addrConv32(uint32_t addr)
{

    uint8_t buffer[4];
    buffer[0] = addr & 0xFF;
    buffer[1] = (addr >> 8) & 0xFF;
    buffer[2] = (addr >> 16) & 0xFF;
    buffer[3] = (addr >> 24) & 0xFF;

    return addr_conv(buffer);
}

/**********************************************************************************************************/

nrf_to_nrf::nrf_to_nrf()
{
    DPL = false;
    staticPayloadSize = 32;
    retries = 5;
    retryDuration = 5;
    ackPayloadsEnabled = false;
    ackPipe = 0;
    inRxMode = false;
    arcCounter = 0;
    ackTimeout = ACK_TIMEOUT_1MBPS;
    payloadAvailable = false;
    rxQueue = nullptr;
    rxQueueHead = 0;
    rxQueueTail = 0;
    ackQueue = nullptr;
    ackQueueHead = 0;
    ackQueueCount = 0;
    ackBuffer[0] = 0;
    ackPayloadSent = false;
    inInterrupt = false;
    interframeSpacing = 150;

#if defined CCM_ENCRYPTION_ENABLED
    #if !defined NRF54_CCM_ENCRYPTION
    NRF_CCM->INPTR = (uint32_t)inBuffer;
    NRF_CCM->OUTPTR = (uint32_t)outBuffer;
    NRF_CCM->CNFPTR = (uint32_t)&ccmData;
    NRF_CCM->SCRATCHPTR = (uint32_t)scratchPTR;
    #endif
    ccmData.counter = 12345;
    enableEncryption = false;
#endif
};

/**********************************************************************************************************/

bool nrf_to_nrf::begin()
{

#ifndef ARDUINO_NRF54L15
    NRF_CLOCK->TASKS_HFCLKSTART = 1;

    /* Wait for the external oscillator to be running */
    if (!waitForClockRunning(&NRF_CLOCK->HFCLKSTAT, CLOCK_HFCLKSTAT_SRC_Msk | CLOCK_HFCLKSTAT_STATE_Msk))
        return false;
#else
    NRF_POWER->TASKS_CONSTLAT = 1;
    NRF_CLOCK->EVENTS_XOSTARTED = 0;
    NRF_CLOCK->TASKS_XOSTART = 1;

    if (!waitForEvent(&NRF_CLOCK->EVENTS_XOSTARTED))
        return false;
#endif

#ifndef ARDUINO_NRF54L15
    NRF_CLOCK->TASKS_LFCLKSTART = 1;

    /* Wait for the low frequency clock to be running */
    if (!waitForClockRunning(&NRF_CLOCK->LFCLKSTAT, CLOCK_LFCLKSTAT_STATE_Msk))
        return false;
#else
    NRF_CLOCK->EVENTS_LFCLKSTARTED = 0;
    NRF_CLOCK->TASKS_LFCLKSTART = 1;

    if (!waitForEvent(&NRF_CLOCK->EVENTS_LFCLKSTARTED))
        return false;
#endif

#ifndef ARDUINO_NRF54L15
    NRF_RADIO->POWER = 1;
#endif

    NRF_RADIO->PCNF0 = (1 << RADIO_PCNF0_S0LEN_Pos) | (0 << RADIO_PCNF0_LFLEN_Pos) | (1 << RADIO_PCNF0_S1LEN_Pos);

    NRF_RADIO->PCNF1 = (RADIO_PCNF1_WHITEEN_Disabled << RADIO_PCNF1_WHITEEN_Pos) | (RADIO_PCNF1_ENDIAN_Big << RADIO_PCNF1_ENDIAN_Pos) | (4 << RADIO_PCNF1_BALEN_Pos) | (staticPayloadSize << RADIO_PCNF1_STATLEN_Pos) | (staticPayloadSize << RADIO_PCNF1_MAXLEN_Pos);

    NRF_RADIO->BASE0 = 0xE7E7E7E7; /* Base address 0 */
    NRF_RADIO->BASE1 = 0x43434343;
    NRF_RADIO->PREFIX0 = 0x23C343E7; /* Prefixes bytes for logical addresses 0 */
    NRF_RADIO->PREFIX1 = 0x13E363A3;
    NRF_RADIO->RXADDRESSES = 0x01;
    NRF_RADIO->TXADDRESS = 0x00;
    /* Receive address select    */
    txBase = NRF_RADIO->BASE0;
    txPrefix = NRF_RADIO->PREFIX0;
    rxBase = NRF_RADIO->BASE0;
    rxPrefix = NRF_RADIO->PREFIX0;
    // Configure CRC for 16-bit
    NRF_RADIO->CRCCNF = RADIO_CRCCNF_LEN_Two; /* CRC configuration: 16bit */
    NRF_RADIO->CRCINIT = 0xFFFFUL;            // Initial value
    NRF_RADIO->CRCPOLY = 0x11021UL;           // CRC poly: x^16+x^12^x^5+1

    NRF_RADIO->PACKETPTR = (uint32_t)radioData;
    NRF_RADIO->MODE = (RADIO_MODE_MODE_Nrf_1Mbit << RADIO_MODE_MODE_Pos);

#ifndef ARDUINO_NRF54L15
    NRF_RADIO->MODECNF0 = 0x201;
#else
    NRF_RADIO->TIMING = 0x1;
#endif
    NRF_RADIO->TXPOWER = (TXPOWER_PA_MAX << RADIO_TXPOWER_TXPOWER_Pos);
    NRF_RADIO->FREQUENCY = 0x4C;

    DPL = false;
    // Enable auto ack on all pipes by default
    setAutoAck(1);

#ifdef ARDUINO_NRF54L15
    NRF_RADIO->TASKS_START = 1;
#endif
    enableRxInterrupt();

    return 1;
}

/**********************************************************************************************************/

#ifdef NRF_HAS_ENERGY_DETECT
    #define ED_RSSISCALE 4 // From electrical specifications
uint8_t nrf_to_nrf::sample_ed(void)
{
    int val;
    RadioIrqLock lock(rxQueue != nullptr);
    NRF_RADIO->EVENTS_EDEND = 0;
    NRF_RADIO->TASKS_EDSTART = 1; // Start
    if (!waitForEvent(&NRF_RADIO->EVENTS_EDEND))
        return 0;

    val = NRF_RADIO->EDSAMPLE; // Read level
    return (uint8_t)(val > 63
                         ? 255
                         : val * ED_RSSISCALE); // Convert to IEEE 802.15.4 scale
}
#endif

/**********************************************************************************************************/

bool nrf_to_nrf::available()
{
    uint8_t pipe_num = 0;
    return available(&pipe_num);
}

/**********************************************************************************************************/

bool nrf_to_nrf::enableRxInterrupt(uint8_t depth)
{
    if (rxQueue != nullptr || depth == 0 || depth == 255) {
        return false;
    }
    // One slot stays empty to tell a full queue from an empty one
    // Each slot holds the pipe number, payload length and payload
    rxQueueSlots = depth + 1;
    rxQueueSlotSize = staticPayloadSize + 2;
    rxQueue = (uint8_t*)malloc(rxQueueSlots * rxQueueSlotSize);
    if (rxQueue == nullptr) {
        return false;
    }
    if (ackPayloadsEnabled) {
        allocateAckQueue();
    }

    rxIrqRadio = this;
    NVIC_SetPriority(RX_IRQ_NUMBER, 7);
    NVIC_ClearPendingIRQ(RX_IRQ_NUMBER);
    NVIC_EnableIRQ(RX_IRQ_NUMBER);
    if (inRxMode) {
        NRF_RADIO->RX_IRQ_SET = RX_IRQ_MASK;
    }
    return true;
}

/**********************************************************************************************************/

void nrf_to_nrf::disableRxInterrupt()
{
    if (rxQueue == nullptr) {
        return;
    }
    rxIrqDisable();
    NVIC_DisableIRQ(RX_IRQ_NUMBER);

    free(rxQueue);
    rxQueue = nullptr;
    rxQueueHead = 0;
    rxQueueTail = 0;

    if (ackQueue != nullptr) {
        // Polling mode re-sends one ACK payload, so keep the newest one
        if (ackQueueCount) {
            const uint8_t* slot = &ackQueue[((ackQueueHead + ackQueueCount - 1) % ackQueueDepth) * ackQueueSlotSize];
            ackPipe = slot[0];
            memcpy(ackBuffer, &slot[1], slot[1] + 1);
            ackPayloadSent = false;
        }
        free(ackQueue);
        ackQueue = nullptr;
        ackQueueHead = 0;
        ackQueueCount = 0;
    }
}

/**********************************************************************************************************/

void nrf_to_nrf::allocateAckQueue()
{
    // Call with the RX interrupt disabled or locked
    if (rxQueue == nullptr || ackQueue != nullptr) {
        return;
    }
    ackQueueDepth = rxQueueSlots - 1;
    ackQueueSlotSize = rxQueueSlotSize;
    ackQueueHead = 0;
    ackQueueCount = 0;
    ackQueue = (uint8_t*)malloc(ackQueueDepth * ackQueueSlotSize);
}

/**********************************************************************************************************/

void nrf_to_nrf::loadAckPayload(uint8_t pipe)
{
    // Called for each new packet, not retransmissions: the payload sent with the last ACK is done
    if (ackPayloadSent) {
        ackBuffer[0] = 0;
        ackPayloadSent = false;
    }
    if (ackQueue == nullptr) {
        return; // Polling mode keeps an unsent payload for its pipe
    }
    // Move the oldest queued payload for this pipe into ackBuffer, or send a plain ACK
    ackPipe = pipe;
    ackBuffer[0] = 0;
    for (uint8_t i = 0; i < ackQueueCount; i++) {
        uint8_t* slot = &ackQueue[((ackQueueHead + i) % ackQueueDepth) * ackQueueSlotSize];
        if (slot[0] != pipe) {
            continue;
        }
        memcpy(ackBuffer, &slot[1], slot[1] + 1);
        // Close the gap by moving older payloads for other pipes up one slot
        for (uint8_t j = i; j > 0; j--) {
            memcpy(&ackQueue[((ackQueueHead + j) % ackQueueDepth) * ackQueueSlotSize],
                   &ackQueue[((ackQueueHead + j - 1) % ackQueueDepth) * ackQueueSlotSize], ackQueueSlotSize);
        }
        ackQueueHead = (ackQueueHead + 1) % ackQueueDepth;
        ackQueueCount--;
        return;
    }
}

/**********************************************************************************************************/

void nrf_to_nrf::handleInterrupt()
{
    const uint8_t next = (rxQueueHead + 1) % rxQueueSlots;
    if (next == rxQueueTail) {
        NRF_RADIO->EVENTS_CRCOK = 0;
        NRF_RADIO->EVENTS_CRCERROR = 0;
        NRF_RADIO->TASKS_START = 1;
        (void)NRF_RADIO->EVENTS_CRCERROR;
        return;
    }

    uint8_t pipe = 0;
    inInterrupt = true;
    if (pollRadio(&pipe)) {
        uint8_t* slot = &rxQueue[rxQueueHead * rxQueueSlotSize];
        const uint8_t length = min((uint16_t)rxBuffer[0], (uint16_t)(rxQueueSlotSize - 2));
        slot[0] = pipe;
        slot[1] = length;
        memcpy(&slot[2], &rxBuffer[1], length);
        payloadAvailable = false;
        __DMB();
        rxQueueHead = next;
    }
    inInterrupt = false;
    (void)NRF_RADIO->EVENTS_CRCOK; // Writes are buffered, so make sure the event is clear before returning
}

/**********************************************************************************************************/

uint8_t* nrf_to_nrf::rxQueueFront()
{
    // An ACK payload from write() is read through rxBuffer, as usual
    if (rxQueue == nullptr || (!inRxMode && ackPayloadAvailable) || rxQueueTail == rxQueueHead) {
        return nullptr;
    }
    return &rxQueue[rxQueueTail * rxQueueSlotSize];
}

/**********************************************************************************************************/

bool nrf_to_nrf::available(uint8_t* pipe_num)
{
#ifndef ARDUINO_NRF54L15
    if (inRxMode && restartCrystalIfStopped()) {
        RadioIrqLock lock(rxQueue != nullptr);
        startListening(false); // Ramp the receiver up again on the crystal clock
    }
#endif
    if (rxQueue == nullptr) {
        return pollRadio(pipe_num);
    }
    if (!inRxMode && ackPayloadAvailable) {
        *pipe_num = ackAvailablePipeNo;
        return true;
    }
    const uint8_t* slot = rxQueueFront();
    if (slot == nullptr) {
        return false;
    }
    *pipe_num = slot[0];
    return true;
}

/**********************************************************************************************************/

bool nrf_to_nrf::pollRadio(uint8_t* pipe_num)
{

    if (payloadAvailable) {
        *pipe_num = (uint8_t)NRF_RADIO->RXMATCH;
        return true;
    }

    if (!inRxMode) {
        if (ackPayloadAvailable) {
            *pipe_num = ackAvailablePipeNo;
            return true;
        }
    }
    if (NRF_RADIO->EVENTS_CRCOK) {
        NRF_RADIO->EVENTS_CRCOK = 0;
        if (DPL) {
            if (radioData[0] > ACTUAL_MAX_PAYLOAD_SIZE - (2 + NRF_RADIO->CRCCNF) || radioData[0] == 0) {
                return restartReturnRx();
            }
        }

        *pipe_num = (uint8_t)NRF_RADIO->RXMATCH;
        if (!DPL && acksEnabled(0) == false) {
#if defined CCM_ENCRYPTION_ENABLED
            if (enableEncryption) {
                memcpy(&rxBuffer[1], &radioData[CCM_IV_SIZE + CCM_COUNTER_SIZE], staticPayloadSize - CCM_IV_SIZE - CCM_COUNTER_SIZE);
                memcpy(ccmData.iv, &radioData[0], CCM_IV_SIZE);
                memcpy(&ccmData.counter, &radioData[CCM_IV_SIZE], CCM_COUNTER_SIZE);
            }
            else {
#endif
                memcpy(&rxBuffer[1], &radioData[0], staticPayloadSize);
#if defined CCM_ENCRYPTION_ENABLED
            }
#endif
        }
        else {
#if defined CCM_ENCRYPTION_ENABLED
            if (enableEncryption) {
                if (DPL) {
                    memcpy(&rxBuffer[1], &radioData[2 + CCM_IV_SIZE + CCM_COUNTER_SIZE], max(0, (int16_t)radioData[0] - CCM_IV_SIZE - CCM_COUNTER_SIZE));
                }
                else {
                    memcpy(&rxBuffer[1], &radioData[CCM_IV_SIZE + CCM_COUNTER_SIZE], max(0, (int16_t)staticPayloadSize - CCM_IV_SIZE - CCM_COUNTER_SIZE));
                }
                memcpy(ccmData.iv, &radioData[2], CCM_IV_SIZE);
                memcpy(&ccmData.counter, &radioData[2 + CCM_IV_SIZE], CCM_COUNTER_SIZE);
            }
            else {
#endif
                if (DPL) {
                    memcpy(&rxBuffer[1], &radioData[2], radioData[0]);
                }
                else {
                    memcpy(&rxBuffer[1], &radioData[2], staticPayloadSize);
                }
#if defined CCM_ENCRYPTION_ENABLED
            }
#endif
        }

        rxFifoAvailable = true;
        uint8_t packetCtr = 0;
        if (DPL) {
            packetCtr = radioData[1];
            rxBuffer[0] = radioData[0];
        }
        else {
            packetCtr = radioData[0];
            rxBuffer[0] = staticPayloadSize;
        }

        ackPID = packetCtr;
        uint16_t packetData = NRF_RADIO->RXCRC;
        // If ack is enabled on this receiving pipe
        if (acksEnabled(NRF_RADIO->RXMATCH)) {
            // If the packet has the same ID number and data, it is most likely a duplicate
            const bool duplicate = NRF_RADIO->CRCCNF != 0 && packetCtr == lastPacketCounter && packetData == lastData;
            // A retransmission means the last ACK was lost, so it gets the same ACK payload again
            if (!duplicate) {
                loadAckPayload(*pipe_num);
            }
            stopListening(false, false);
            uint32_t txAddress = NRF_RADIO->TXADDRESS;
            NRF_RADIO->TXADDRESS = NRF_RADIO->RXMATCH;
            delayMicroseconds(75);
            if (ackPayloadsEnabled) {
                if (*pipe_num == ackPipe) {
                    write(&ackBuffer[1], ackBuffer[0], 1, 0);
                    ackPayloadSent = ackBuffer[0] > 0;
                }
                else {
                    write(0, 0, 1, 0);
                }
            }
            else {
                uint8_t payloadSize = 0;
                if (!DPL) {
                    payloadSize = getPayloadSize();
                    setStaticLength(0);
                }
                write(0, 0, 1, 0); // Send an ACK
                if (!DPL) {
                    setStaticLength(payloadSize);
                }
            }
            NRF_RADIO->TXADDRESS = txAddress;
            startListening(false);

            if (duplicate) {
                return restartReturnRx();
            }
        }

#if defined CCM_ENCRYPTION_ENABLED
        if (enableEncryption) {
            uint8_t bufferLength = 0;
            if (DPL) {
                bufferLength = rxBuffer[0] - CCM_IV_SIZE - CCM_COUNTER_SIZE;
            }
            else {
                bufferLength = staticPayloadSize - CCM_IV_SIZE - CCM_COUNTER_SIZE;
            }
            if (!decrypt(&rxBuffer[1], bufferLength)) {
                if (!inInterrupt) {
                    Serial.println("DECRYPT FAIL");
                }
                return restartReturnRx();
            }

            memset(&rxBuffer[1], 0, sizeof(rxBuffer) - 1);

            if (DPL) {
                rxBuffer[0] -= (CCM_MIC_SIZE + CCM_IV_SIZE + CCM_COUNTER_SIZE);
                memcpy(&rxBuffer[1], &outBuffer[CCM_START_SIZE], rxBuffer[0]);
            }
            else {
                memcpy(&rxBuffer[1], &outBuffer[CCM_START_SIZE], staticPayloadSize - (CCM_MIC_SIZE + CCM_IV_SIZE + CCM_COUNTER_SIZE));
            }
        }
#endif
        lastPacketCounter = packetCtr;
        lastData = packetData;

        if (inRxMode && !acksEnabled(NRF_RADIO->RXMATCH)) {
            NRF_RADIO->TASKS_START = 1;
        }
        if ((DPL && rxBuffer[0]) || !DPL) {
            payloadAvailable = true;
            return 1;
        }
    }
    if (NRF_RADIO->EVENTS_CRCERROR) {
        NRF_RADIO->EVENTS_CRCERROR = 0;
        NRF_RADIO->TASKS_START = 1;
    }
    return 0;
}

/**********************************************************************************************************/

bool nrf_to_nrf::restartReturnRx()
{
    if (inRxMode) {
        NRF_RADIO->TASKS_START = 1;
    }
    return 0;
}

/**********************************************************************************************************/

void nrf_to_nrf::read(void* buf, uint8_t len)
{
    const uint8_t* slot = rxQueueFront();
    if (slot != nullptr) {
        memcpy(buf, &slot[2], min((uint16_t)len, (uint16_t)(rxQueueSlotSize - 2)));
        rxQueueTail = (rxQueueTail + 1) % rxQueueSlots;
        return;
    }
    memcpy(buf, &rxBuffer[1], len);
    ackPayloadAvailable = false;
    payloadAvailable = false;
}

/**********************************************************************************************************/

bool nrf_to_nrf::write(void* buf, uint8_t len, bool multicast, bool doEncryption)
{
    #ifndef ARDUINO_NRF54L15
    restartCrystalIfStopped();
    #endif
    
    uint8_t PID = ackPID;
    if (DPL) {
        PID = ((ackPID += 1) % 7) << 1;
    }
    else {
        PID = ackPID++;
    }
    uint8_t payloadSize = 0;

#if defined CCM_ENCRYPTION_ENABLED

    if (enableEncryption && doEncryption) {
        if (len) {

            if (!generateIV(ccmData.iv)) {
                return 0;
            }
            ccmData.counter = packetCounter;

            if (!encrypt(buf, len)) {
                return 0;
            }

            len += CCM_IV_SIZE + CCM_COUNTER_SIZE + CCM_MIC_SIZE;
            packetCounter++;
            if (packetCounter > 200000) {
                packetCounter = 0;
            }
        }
    }
#endif

    for (int i = 0; i < (retries + 1); i++) {
        arcCounter = i;
        if (DPL) {
            radioData[0] = len;
            radioData[1] = PID;
        }
        else {
            radioData[1] = 0;
            radioData[0] = PID;
        }

        uint8_t dataStart = 0;

#if defined CCM_ENCRYPTION_ENABLED

        if (enableEncryption && doEncryption) {
            dataStart = (!DPL && acksEnabled(0) == false) ? CCM_IV_SIZE + CCM_COUNTER_SIZE : CCM_IV_SIZE + CCM_COUNTER_SIZE + 2;
        }
        else {
#endif
            dataStart = (!DPL && acksEnabled(0) == false) ? 0 : 2;
#if defined CCM_ENCRYPTION_ENABLED
        }
#endif

#if defined CCM_ENCRYPTION_ENABLED
        if (enableEncryption && doEncryption) {
            memcpy(&radioData[dataStart - CCM_COUNTER_SIZE], &ccmData.counter, CCM_COUNTER_SIZE);
            memcpy(&radioData[dataStart - CCM_IV_SIZE - CCM_COUNTER_SIZE], ccmData.iv, CCM_IV_SIZE);
            memcpy(&radioData[dataStart], &outBuffer[CCM_START_SIZE], len - (CCM_IV_SIZE + CCM_COUNTER_SIZE));
        }
        else {
#endif
            memcpy(&radioData[dataStart], buf, len);
#if defined CCM_ENCRYPTION_ENABLED
        }
#endif
#ifdef ARDUINO_NRF54L15
        uint32_t timeout = millis();
        while (NRF_RADIO->STATE != 10) {
            if (!inInterrupt) {
                yield();
            }
            if (millis() - timeout > 250) {
                return 0;
            }
        }
#endif
        NRF_RADIO->EVENTS_END = 0;
        NRF_RADIO->TASKS_START = 1;
        if (!waitForEvent(&NRF_RADIO->EVENTS_END))
            return false;

        NRF_RADIO->EVENTS_END = 0;
        if (!multicast && acksPerPipe[NRF_RADIO->TXADDRESS] == true) {
            uint32_t rxAddress = NRF_RADIO->RXADDRESSES;
            NRF_RADIO->RXADDRESSES = 1 << NRF_RADIO->TXADDRESS;
            if (!DPL) {
                payloadSize = getPayloadSize();
                setStaticLength(0);
            }
#ifndef ARDUINO_NRF54L15
            NRF_RADIO->MODECNF0 = 0x201;  // fast RX ramp-up, so we're listening before the ACK (~130 us after TX end)
#else
            NRF_RADIO->TIMING = 0x1;
#endif
            startListening(false);

            int32_t realAckTimeout = (int32_t)ackTimeout;
            if (!DPL) {
                if (NRF_RADIO->MODE == (RADIO_MODE_MODE_Nrf_1Mbit << RADIO_MODE_MODE_Pos)) {
                    realAckTimeout -= ACK_TIMEOUT_1MBPS_OFFSET;
                }
                else if (NRF_RADIO->MODE == (RADIO_MODE_MODE_Nrf_250Kbit << RADIO_MODE_MODE_Pos)) {
                    realAckTimeout -= ACK_TIMEOUT_250KBPS_OFFSET;
                }
                else {
                    realAckTimeout -= ACK_TIMEOUT_2MBPS_OFFSET;
                }
            }
            else {
                if (ackPayloadsEnabled && staticPayloadSize <= DEFAULT_MAX_PAYLOAD_SIZE) {
                    realAckTimeout += 200;
                }
                else {
                    realAckTimeout += ACK_PAYLOAD_TIMEOUT_OFFSET;
                }
            }
            if (realAckTimeout < 0) {
                realAckTimeout = 0;
            }

            uint32_t ack_timeout = micros();
            while (!NRF_RADIO->EVENTS_CRCOK && !NRF_RADIO->EVENTS_CRCERROR) {
                if (micros() - ack_timeout > realAckTimeout) {
                    break;
                }
            }
            if (NRF_RADIO->EVENTS_CRCOK) {
                if (ackPayloadsEnabled && radioData[0] > 0) {
#if defined CCM_ENCRYPTION_ENABLED
                    if (enableEncryption && doEncryption) {
                        memcpy(&rxBuffer[1], &radioData[2 + CCM_COUNTER_SIZE + CCM_IV_SIZE], max(0, radioData[0] - CCM_COUNTER_SIZE - CCM_IV_SIZE));
                    }
                    else {
                        memcpy(&rxBuffer[1], &radioData[2], radioData[0]);
                    }
#else
                    memcpy(&rxBuffer[1], &radioData[2], radioData[0]);
#endif

#if defined CCM_ENCRYPTION_ENABLED
                    if (enableEncryption && radioData[0] > 0) {
                        memcpy(ccmData.iv, &radioData[2], CCM_IV_SIZE);
                        memcpy(&ccmData.counter, &radioData[2 + CCM_IV_SIZE], CCM_COUNTER_SIZE);

                        if (!decrypt(&rxBuffer[1], radioData[0])) {
                            Serial.println("DECRYPT FAIL");
                            return 0;
                        }
                        if (radioData[0] >= CCM_MIC_SIZE + CCM_COUNTER_SIZE + CCM_IV_SIZE) {
                            radioData[0] -= CCM_MIC_SIZE + CCM_COUNTER_SIZE + CCM_IV_SIZE;
                        }
                        memcpy(&rxBuffer[1], &outBuffer[CCM_START_SIZE], radioData[0]);
                    }
#endif
                    rxBuffer[0] = radioData[0];
                    ackPayloadAvailable = true;
                    ackAvailablePipeNo = NRF_RADIO->RXMATCH;
                }
                NRF_RADIO->EVENTS_CRCOK = 0;
#ifndef ARDUINO_NRF54L15
                NRF_RADIO->MODECNF0 = 0x200;  // back to normal ramp-up
#else
                NRF_RADIO->TIMING = 0x0;
#endif
                stopListening(false, false);
                if (!DPL) {
                    setStaticLength(payloadSize);
                }
                NRF_RADIO->RXADDRESSES = rxAddress;
                lastTxResult = true;
                return 1;
            }
            else if (NRF_RADIO->EVENTS_CRCERROR) {
                NRF_RADIO->EVENTS_CRCERROR = 0;
            }
            uint32_t duration = 258 * retryDuration;
            delayMicroseconds(duration);
#ifndef ARDUINO_NRF54L15
            NRF_RADIO->MODECNF0 = 0x200;  // ADDED: back to normal ramp-up
#endif
            stopListening(false, false);
            if (!DPL) {
                setStaticLength(payloadSize);
            }
            NRF_RADIO->RXADDRESSES = rxAddress;
        }
        else {
            lastTxResult = true;
            return 1;
        }
    }
    lastTxResult = false;
    return 0;
}

/**********************************************************************************************************/

bool nrf_to_nrf::startWrite(void* buf, uint8_t len, bool multicast, bool doEncryption)
{

    #ifndef ARDUINO_NRF54L15
    restartCrystalIfStopped();
    #endif

    uint8_t PID = ackPID;
    if (DPL) {
        PID = ((ackPID += 1) % 7) << 1;
    }
    else {
        PID = ackPID++;
    }

#if defined CCM_ENCRYPTION_ENABLED
    uint8_t tmpIV[CCM_IV_SIZE];
    uint32_t tmpCounter = 0;

    if (enableEncryption && doEncryption) {
        if (len) {

            if (!generateIV(tmpIV)) {
                return 0;
            }
            memcpy(ccmData.iv, tmpIV, CCM_IV_SIZE);
            tmpCounter = packetCounter;
            ccmData.counter = tmpCounter;

            if (!encrypt(buf, len)) {
                return 0;
            }

            len += CCM_IV_SIZE + CCM_COUNTER_SIZE + CCM_MIC_SIZE;
            packetCounter++;
            if (packetCounter > 200000) {
                packetCounter = 0;
            }
        }
    }
#endif

    //   for (int i = 0; i < retries; i++) {
    arcCounter = 0;
    if (DPL) {
        radioData[0] = len;
        radioData[1] = PID;
    }
    else {
        radioData[1] = 0;
        radioData[0] = PID;
    }

    uint8_t dataStart = 0;

#if defined CCM_ENCRYPTION_ENABLED

    if (enableEncryption && doEncryption) {
        dataStart = (!DPL && acksEnabled(0) == false) ? CCM_IV_SIZE + CCM_COUNTER_SIZE : CCM_IV_SIZE + CCM_COUNTER_SIZE + 2;
    }
    else {
#endif
        dataStart = (!DPL && acksEnabled(0) == false) ? 0 : 2;
#if defined CCM_ENCRYPTION_ENABLED
    }
#endif

#if defined CCM_ENCRYPTION_ENABLED
    if (enableEncryption && doEncryption) {
        memcpy(&radioData[dataStart - CCM_COUNTER_SIZE], &tmpCounter, CCM_COUNTER_SIZE);
        memcpy(&radioData[dataStart - CCM_IV_SIZE - CCM_COUNTER_SIZE], &tmpIV[0], CCM_IV_SIZE);
        memcpy(&radioData[dataStart], &outBuffer[CCM_START_SIZE], len - (CCM_IV_SIZE + CCM_COUNTER_SIZE));
    }
    else {
#endif
        memcpy(&radioData[dataStart], buf, len);
#if defined CCM_ENCRYPTION_ENABLED
    }
#endif

    NRF_RADIO->EVENTS_END = 0;
    NRF_RADIO->TASKS_START = 1;
    lastTxResult = true;

    return true;
}

/**********************************************************************************************************/

bool nrf_to_nrf::writeAckPayload(uint8_t pipe, void* buf, uint8_t len)
{
    RadioIrqLock lock(rxQueue != nullptr);

    uint16_t sendLength = len;
#if defined CCM_ENCRYPTION_ENABLED
    if (enableEncryption && len) {
        sendLength += CCM_IV_SIZE + CCM_COUNTER_SIZE + CCM_MIC_SIZE;
    }
#endif

    // With the RX interrupt, ACK payloads are queued and each one is sent once
    uint8_t* dest = ackBuffer; // Length byte followed by the payload
    if (rxQueue != nullptr) {
        if (ackQueue == nullptr) {
            return false; // ACK payloads aren't enabled, or there wasn't enough memory
        }
        if (ackQueueCount >= ackQueueDepth || sendLength > ackQueueSlotSize - 2) {
            return false;
        }
        uint8_t* slot = &ackQueue[((ackQueueHead + ackQueueCount) % ackQueueDepth) * ackQueueSlotSize];
        slot[0] = pipe;
        dest = &slot[1];
    }
    else if (sendLength > ACTUAL_MAX_PAYLOAD_SIZE) {
        return false;
    }

#if defined CCM_ENCRYPTION_ENABLED
    if (enableEncryption) {
        if (len) {

            if (!generateIV(ccmData.iv)) {
                return 0;
            }
            memcpy(&dest[1], ccmData.iv, CCM_IV_SIZE);

            ccmData.counter = packetCounter;
            memcpy(&dest[1 + CCM_IV_SIZE], &ccmData.counter, CCM_COUNTER_SIZE);

            if (!encrypt(buf, len)) {
                return 0;
            }

            len += CCM_IV_SIZE + CCM_COUNTER_SIZE + CCM_MIC_SIZE;
            memcpy(&dest[1 + CCM_IV_SIZE + CCM_COUNTER_SIZE], &outBuffer[CCM_START_SIZE], len - CCM_IV_SIZE - CCM_COUNTER_SIZE);
            packetCounter++;
            if (packetCounter > 200000) {
                packetCounter = 0;
            }
        }
    }
    else {
#endif
        memcpy(&dest[1], buf, len);
#if defined CCM_ENCRYPTION_ENABLED
    }
#endif
    dest[0] = len;
    if (dest == ackBuffer) {
        ackPipe = pipe;
        ackPayloadSent = false;
    }
    else {
        ackQueueCount++;
    }
    return true;
}

/**********************************************************************************************************/

void nrf_to_nrf::enableAckPayload()
{
    RadioIrqLock lock(rxQueue != nullptr);
    ackPayloadsEnabled = true;
    allocateAckQueue();
}

/**********************************************************************************************************/

void nrf_to_nrf::enableDynamicAck() { dynamicAckEnabled = true; }

/**********************************************************************************************************/

void nrf_to_nrf::disableAckPayload()
{
    RadioIrqLock lock(rxQueue != nullptr);
    ackPayloadsEnabled = false;
    free(ackQueue);
    ackQueue = nullptr;
    ackQueueHead = 0;
    ackQueueCount = 0;
}

/**********************************************************************************************************/

void nrf_to_nrf::startListening(bool resetAddresses)
{
    // Only the library's own calls, which manage the interrupt themselves, pass false
    if (resetAddresses && rxQueue != nullptr) {
        rxIrqDisable();
    }

    #ifndef ARDUINO_NRF54L15
    restartCrystalIfStopped();
    #endif
    // The shortcuts from stopListening() would start the transmitter as soon as the radio is disabled
    NRF_RADIO->SHORTS = 0x0;
    NRF_RADIO->EVENTS_DISABLED = 0;
    NRF_RADIO->TASKS_DISABLE = 1;
    if (!waitForEvent(&NRF_RADIO->EVENTS_DISABLED))
        return;
    NRF_RADIO->EVENTS_DISABLED = 0;

    if (resetAddresses == true) {
        NRF_RADIO->BASE0 = rxBase;
        NRF_RADIO->PREFIX0 = rxPrefix;
#ifndef ARDUINO_NRF54L15
        NRF_RADIO->MODECNF0 = 0x201;
#else
        NRF_RADIO->TIMING = 0x1;
#endif
        // NRF_RADIO->MODECNF0 = 0x201;
        NRF_RADIO->TIFS = 0;
    }
#if defined(NRF52832_XXAA)
    NRF_RADIO->EVENTS_READY = 0;
#else
    NRF_RADIO->EVENTS_RXREADY = 0;
#endif
    NRF_RADIO->EVENTS_CRCOK = 0;
    NRF_RADIO->TASKS_RXEN = 1;
#if defined(NRF52832_XXAA)
    if (!waitForEvent(&NRF_RADIO->EVENTS_READY))
        return;
#else
    if (!waitForEvent(&NRF_RADIO->EVENTS_RXREADY))
        return;
#endif
    NRF_RADIO->TASKS_START = 1;
    inRxMode = true;
    if (resetAddresses && rxQueue != nullptr) {
        NRF_RADIO->RX_IRQ_SET = RX_IRQ_MASK;
    }
}

/**********************************************************************************************************/

void nrf_to_nrf::stopListening(bool setWritingPipe, bool resetAddresses)
{
    if (resetAddresses && rxQueue != nullptr) {
        rxIrqDisable();
    }

    #ifndef ARDUINO_NRF54L15
    restartCrystalIfStopped();
    #endif
    NRF_RADIO->EVENTS_DISABLED = 0;
    NRF_RADIO->TASKS_DISABLE = 1;
    if (!waitForEvent(&NRF_RADIO->EVENTS_DISABLED))
        return;
    NRF_RADIO->EVENTS_DISABLED = 0;

    if (resetAddresses) {
        NRF_RADIO->BASE0 = txBase;
        NRF_RADIO->PREFIX0 = txPrefix;
    }
    if (setWritingPipe) {
        NRF_RADIO->TXADDRESS = 0x00;
        NRF_RADIO->TIFS = interframeSpacing;
#ifndef ARDUINO_NRF54L15
        NRF_RADIO->MODECNF0 = 0x200;
#else
        NRF_RADIO->TIMING = 0x0;
#endif
    }
#ifndef ARDUINO_NRF54L15
    NRF_RADIO->SHORTS = 0x6;
#else
    NRF_RADIO->SHORTS = 0x80004;
#endif
    if (NRF_RADIO->STATE < 9) {
#if defined(NRF52832_XXAA)
        NRF_RADIO->EVENTS_READY = 0;
#else
        NRF_RADIO->EVENTS_TXREADY = 0;
#endif
        NRF_RADIO->TASKS_TXEN = 1;
#if defined(NRF52832_XXAA)
        if (!waitForEvent(&NRF_RADIO->EVENTS_READY))
            return;
        NRF_RADIO->EVENTS_READY = 0;
#else
        if (!waitForEvent(&NRF_RADIO->EVENTS_TXREADY))
            return;
        NRF_RADIO->EVENTS_TXREADY = 0;
#endif
    }

    inRxMode = false;
}

/**********************************************************************************************************/

void nrf_to_nrf::stopListening(const uint8_t* txAddress, bool setWritingPipe, bool resetAddresses)
{
    stopListening(setWritingPipe, resetAddresses);
    openWritingPipe(txAddress);
}

/**********************************************************************************************************/

uint8_t nrf_to_nrf::getDynamicPayloadSize()
{
    const uint8_t* slot = rxQueueFront();
    if (slot != nullptr) {
        return slot[1];
    }
    uint8_t size = min(staticPayloadSize, rxBuffer[0]);
    return size;
}

/**********************************************************************************************************/

bool nrf_to_nrf::isValid()
{

    uint32_t freq = NRF_RADIO->FREQUENCY;
    NRF_RADIO->FREQUENCY = 0x4C;
    if (NRF_RADIO->FREQUENCY == 0x4C) {
        NRF_RADIO->FREQUENCY = freq;
        return 1;
    }
    return 0;
}

/**********************************************************************************************************/

void nrf_to_nrf::setChannel(uint8_t channel, bool map) { NRF_RADIO->FREQUENCY = channel | map << RADIO_FREQUENCY_MAP_Pos; }

/**********************************************************************************************************/

uint8_t nrf_to_nrf::getChannel() { return (uint8_t)NRF_RADIO->FREQUENCY; }

/**********************************************************************************************************/

void nrf_to_nrf::setAutoAck(bool enable)
{

    for (int i = 0; i < 8; i++) {
        acksPerPipe[i] = enable;
    }
    if (!DPL) {
        disableDynamicPayloads(); // Called to re-configure the PCNF0 register
    }
}

/**********************************************************************************************************/

void nrf_to_nrf::setAutoAck(uint8_t pipe, bool enable)
{

    acksPerPipe[pipe] = enable;
    if (!DPL) {
        disableDynamicPayloads(); // Called to re-configure the PCNF0 register
    }
}

/**********************************************************************************************************/

void nrf_to_nrf::enableDynamicPayloads(uint8_t payloadSize)
{

    if (!DPL) {
        DPL = true;
        staticPayloadSize = payloadSize;

        if (payloadSize <= 63) {
            NRF_RADIO->PCNF0 = (0 << RADIO_PCNF0_S0LEN_Pos) | (6 << RADIO_PCNF0_LFLEN_Pos) | (3 << RADIO_PCNF0_S1LEN_Pos);
        }
        else {
            // Using 8 bits for length
            NRF_RADIO->PCNF0 = (0 << RADIO_PCNF0_S0LEN_Pos) | (8 << RADIO_PCNF0_LFLEN_Pos) | (3 << RADIO_PCNF0_S1LEN_Pos);
        }

        NRF_RADIO->PCNF1 &= ~(0xFF << RADIO_PCNF1_MAXLEN_Pos | 0xFF << RADIO_PCNF1_STATLEN_Pos);
        NRF_RADIO->PCNF1 |= payloadSize << RADIO_PCNF1_MAXLEN_Pos;
        resizeRxQueue();
    }
}

/**********************************************************************************************************/

void nrf_to_nrf::disableDynamicPayloads()
{
    DPL = false;

    uint8_t lenConfig = 0;
    if (acksEnabled(0)) {
        lenConfig = 1;
    }
    NRF_RADIO->PCNF0 = (lenConfig << RADIO_PCNF0_S0LEN_Pos) | (0 << RADIO_PCNF0_LFLEN_Pos) | (lenConfig << RADIO_PCNF0_S1LEN_Pos);

    NRF_RADIO->PCNF1 &= ~(0xFF << RADIO_PCNF1_MAXLEN_Pos | 0xFF << RADIO_PCNF1_STATLEN_Pos);
    NRF_RADIO->PCNF1 |= staticPayloadSize << RADIO_PCNF1_STATLEN_Pos | staticPayloadSize << RADIO_PCNF1_MAXLEN_Pos;
}

/**********************************************************************************************************/

void nrf_to_nrf::setPayloadSize(uint8_t size)
{
    setStaticLength(size);
    resizeRxQueue();
}

/**********************************************************************************************************/

void nrf_to_nrf::setStaticLength(uint8_t size)
{
    staticPayloadSize = size;
    DPL = false;

    uint8_t lenConfig = 0;
    if (acksEnabled(0)) {
        lenConfig = 1;
    }
    NRF_RADIO->PCNF0 = (lenConfig << RADIO_PCNF0_S0LEN_Pos) | (0 << RADIO_PCNF0_LFLEN_Pos) | (lenConfig << RADIO_PCNF0_S1LEN_Pos);

    NRF_RADIO->PCNF1 &= ~(0xFF << RADIO_PCNF1_MAXLEN_Pos | 0xFF << RADIO_PCNF1_STATLEN_Pos);
    NRF_RADIO->PCNF1 |= staticPayloadSize << RADIO_PCNF1_STATLEN_Pos | staticPayloadSize << RADIO_PCNF1_MAXLEN_Pos;
}

/**********************************************************************************************************/

void nrf_to_nrf::resizeRxQueue()
{
    if (rxQueue != nullptr && rxQueueSlotSize != staticPayloadSize + 2) {
        uint8_t depth = rxQueueSlots - 1;
        disableRxInterrupt();
        enableRxInterrupt(depth);
    }
}

/**********************************************************************************************************/

uint8_t nrf_to_nrf::getPayloadSize()
{
    return staticPayloadSize;
}

/**********************************************************************************************************/

void nrf_to_nrf::setRetries(uint8_t retryVar, uint8_t attempts)
{

    retries = attempts;
    retryDuration = retryVar;
}

/**********************************************************************************************************/

void nrf_to_nrf::openReadingPipe(uint8_t child, uint64_t address)
{
    uint32_t base = addrConv32(address >> 8);
    uint32_t prefix = addrConv32(address & 0xFF) >> 24;

    openReadingPipe(child, base, prefix);
}

/**********************************************************************************************************/

void nrf_to_nrf::openWritingPipe(uint64_t address)
{
    uint32_t base = addrConv32(address >> 8);
    uint32_t prefix = addrConv32(address & 0xFF) >> 24;

    openWritingPipe(base, prefix);
}

/**********************************************************************************************************/

void nrf_to_nrf::openReadingPipe(uint8_t child, const uint8_t* address)
{
    uint32_t base = addr_conv(&address[1]);
    uint32_t prefix = addr_conv(&address[0]) >> 24;

    openReadingPipe(child, base, prefix);
}

/**********************************************************************************************************/

void nrf_to_nrf::openReadingPipe(uint8_t child, uint32_t base, uint32_t prefix)
{

    // Using pipes 1-7 for reading pipes, leaving pipe0 for a tx pipe
    if (!child) {
        NRF_RADIO->PREFIX0 = rxPrefix;
        NRF_RADIO->BASE0 = base;
        NRF_RADIO->PREFIX0 &= ~(0xFF);
        NRF_RADIO->PREFIX0 |= prefix;
        rxBase = NRF_RADIO->BASE0;
        rxPrefix = NRF_RADIO->PREFIX0;
    }
    else if (child < 4) { // prefixes AP1-3 are in prefix0
        NRF_RADIO->PREFIX0 = rxPrefix;
        NRF_RADIO->BASE1 = base;
        NRF_RADIO->PREFIX0 &= ~(0xFF << (8 * child));
        NRF_RADIO->PREFIX0 |= prefix << (8 * child);
        rxPrefix = NRF_RADIO->PREFIX0;
    }
    else {
        NRF_RADIO->BASE1 = base;
        NRF_RADIO->PREFIX1 &= ~(0xFF << (8 * (child - 4)));
        NRF_RADIO->PREFIX1 |= prefix << (8 * (child - 4));
    }
    NRF_RADIO->RXADDRESSES |= 1 << child;
}

/**********************************************************************************************************/

void nrf_to_nrf::openWritingPipe(const uint8_t* address)
{

    uint32_t base = addr_conv(&address[1]);
    uint32_t prefix = addr_conv(&address[0]) >> 24;

    openWritingPipe(base, prefix);
}

/**********************************************************************************************************/

void nrf_to_nrf::openWritingPipe(uint32_t base, uint32_t prefix)
{

    NRF_RADIO->BASE0 = base;
    NRF_RADIO->PREFIX0 &= ~(0xFF);
    NRF_RADIO->PREFIX0 |= prefix;
    NRF_RADIO->TXADDRESS = 0x00;
    txBase = NRF_RADIO->BASE0;
    txPrefix = NRF_RADIO->PREFIX0;
}
/**********************************************************************************************************/

bool nrf_to_nrf::txStandBy()
{
    return lastTxResult;
}

/**********************************************************************************************************/

bool nrf_to_nrf::txStandBy(uint32_t timeout, bool startTx)
{
    return lastTxResult;
}

/**********************************************************************************************************/

bool nrf_to_nrf::writeFast(void* buf, uint8_t len, bool multicast)
{
    lastTxResult = write(buf, len, multicast);
    return lastTxResult;
}

/**********************************************************************************************************/

bool nrf_to_nrf::acksEnabled(uint8_t pipe)
{

    if (acksPerPipe[pipe]) {
        return 1;
    }
    return 0;
}

/**********************************************************************************************************/

bool nrf_to_nrf::isChipConnected() { return isValid(); }

/**********************************************************************************************************/

bool nrf_to_nrf::setDataRate(uint8_t speed)
{

    if (speed == NRF_1MBPS) {
        NRF_RADIO->MODE = (RADIO_MODE_MODE_Nrf_1Mbit << RADIO_MODE_MODE_Pos);
        ackTimeout = ACK_TIMEOUT_1MBPS;
    }
    else if (speed == NRF_250KBPS) {
        NRF_RADIO->MODE = (RADIO_MODE_MODE_Nrf_250Kbit << RADIO_MODE_MODE_Pos);
        ackTimeout = ACK_TIMEOUT_250KBPS;
    }
    else if (speed == NRF_2MBPS) { // NRF_2MBPS
        NRF_RADIO->MODE = (RADIO_MODE_MODE_Nrf_2Mbit << RADIO_MODE_MODE_Pos);
        ackTimeout = ACK_TIMEOUT_2MBPS;
    }
#ifdef ARDUINO_NRF54L15
    else if (speed == NRF_4MBPS_OBT4) {
        NRF_RADIO->MODE = (RADIO_MODE_MODE_Nrf_4Mbit_OBT4 << RADIO_MODE_MODE_Pos);
        ackTimeout = ACK_TIMEOUT_2MBPS;
    }
    else {
        NRF_RADIO->MODE = (RADIO_MODE_MODE_Nrf_4Mbit_OBT6 << RADIO_MODE_MODE_Pos);
        ackTimeout = ACK_TIMEOUT_2MBPS;
    }
#endif

    return 1;
}

/**********************************************************************************************************/

void nrf_to_nrf::setPALevel(uint8_t level, bool lnaEnable)
{

    uint8_t paLevel = 0x00;

    if (level == NRF_PA_MIN) {
        paLevel = TXPOWER_PA_MIN;
    }
    else if (level == NRF_PA_LOW) {
        paLevel = TXPOWER_PA_LOW;
    }
    else if (level == NRF_PA_HIGH) {
        paLevel = TXPOWER_PA_HIGH;
    }
    else if (level == NRF_PA_MAX) {
        paLevel = TXPOWER_PA_MAX;
    }
    NRF_RADIO->TXPOWER = paLevel;
}

/**********************************************************************************************************/

uint8_t nrf_to_nrf::getPALevel()
{

    uint8_t paLevel = NRF_RADIO->TXPOWER;

    if (paLevel == TXPOWER_PA_MIN) {
        return NRF_PA_MIN;
    }
    else if (paLevel == TXPOWER_PA_LOW) {
        return NRF_PA_LOW;
    }
    else if (paLevel == TXPOWER_PA_HIGH) {
        return NRF_PA_HIGH;
    }
    else if (paLevel == TXPOWER_PA_MAX) {
        return NRF_PA_MAX;
    }
    else {
        return NRF_PA_ERROR;
    }
}

/**********************************************************************************************************/

uint8_t nrf_to_nrf::getARC()
{
    return arcCounter;
}

/**********************************************************************************************************/

void nrf_to_nrf::setCRCLength(nrf_crclength_e length)
{
    if (length == NRF_CRC_24) {
        NRF_RADIO->CRCCNF = RADIO_CRCCNF_LEN_Three; /* CRC configuration: 24bit */
        NRF_RADIO->CRCINIT = 0x555555UL;            // Initial value
        NRF_RADIO->CRCPOLY = 0x65BUL;
    }
    else if (length == NRF_CRC_16) {
        NRF_RADIO->CRCCNF = RADIO_CRCCNF_LEN_Two; /* CRC configuration: 16bit */
        NRF_RADIO->CRCINIT = 0xFFFFUL;            // Initial value
        NRF_RADIO->CRCPOLY = 0x11021UL;           // CRC poly: x^16+x^12^x^5+1
    }
    else if (length == NRF_CRC_8) {
        NRF_RADIO->CRCCNF = RADIO_CRCCNF_LEN_One; /* CRC configuration: 8bit */
        NRF_RADIO->CRCINIT = 0xFFUL;
        NRF_RADIO->CRCPOLY = 0x107UL;
    }
    else {
        NRF_RADIO->CRCCNF = 0; /* CRC configuration: Disabled */
        NRF_RADIO->CRCINIT = 0x00L;
        NRF_RADIO->CRCPOLY = 0x00UL;
    }
}

/**********************************************************************************************************/

void nrf_to_nrf::disableCRC() { setCRCLength(NRF_CRC_DISABLED); }

/**********************************************************************************************************/

nrf_crclength_e nrf_to_nrf::getCRCLength()
{
    if (NRF_RADIO->CRCCNF == 0) {
        return NRF_CRC_DISABLED;
    }
    else if (NRF_RADIO->CRCCNF == RADIO_CRCCNF_LEN_One) {
        return NRF_CRC_8;
    }
    if (NRF_RADIO->CRCCNF == RADIO_CRCCNF_LEN_Two) {
        return NRF_CRC_16;
    }
    else {
        return NRF_CRC_24;
    }
}

/**********************************************************************************************************/

bool nrf_to_nrf::testCarrier(uint8_t RSSI)
{
#ifndef ARDUINO_NRF54L15
    RadioIrqLock lock(rxQueue != nullptr);
    NRF_RADIO->EVENTS_RSSIEND = 0;
    NRF_RADIO->TASKS_RSSISTART = 1;
    if (!waitForEvent(&NRF_RADIO->EVENTS_RSSIEND))
        return false;

    if (NRF_RADIO->RSSISAMPLE < RSSI) {
        return 1;
    }
#endif
    return 0;
}

/**********************************************************************************************************/

bool nrf_to_nrf::testRPD(uint8_t RSSI)
{
    return testCarrier(RSSI);
}

/**********************************************************************************************************/

uint8_t nrf_to_nrf::getRSSI()
{
#ifndef ARDUINO_NRF54L15
    RadioIrqLock lock(rxQueue != nullptr);
    NRF_RADIO->EVENTS_RSSIEND = 0;
    NRF_RADIO->TASKS_RSSISTART = 1;
    if (!waitForEvent(&NRF_RADIO->EVENTS_RSSIEND))
        return 0;

    return (uint8_t)NRF_RADIO->RSSISAMPLE;
#endif
    return 0;
}

/**********************************************************************************************************/

uint8_t nrf_to_nrf::flush_rx()
{
    rxQueueTail = rxQueueHead;
    payloadAvailable = false;
    ackPayloadAvailable = false;
    return 0;
}

/**********************************************************************************************************/

uint8_t nrf_to_nrf::flush_tx()
{
    RadioIrqLock lock(rxQueue != nullptr);
    ackQueueHead = 0;
    ackQueueCount = 0;
    ackBuffer[0] = 0;
    ackPayloadSent = false;
    return 0;
}

/**********************************************************************************************************/

void nrf_to_nrf::powerUp()
{
#ifndef ARDUINO_NRF54L15
    NRF_CLOCK->EVENTS_HFCLKSTARTED = 0;
    NRF_CLOCK->TASKS_HFCLKSTART = 1;

    /* Wait for the external oscillator to start up */
    waitForClockRunning(&NRF_CLOCK->HFCLKSTAT, CLOCK_HFCLKSTAT_SRC_Msk | CLOCK_HFCLKSTAT_STATE_Msk);

    NRF_RADIO->POWER = 1;
#else
    NRF_POWER->TASKS_CONSTLAT = 1;
    NRF_CLOCK->EVENTS_XOSTARTED = 0;
    NRF_CLOCK->TASKS_XOSTART = 1;

    waitForEvent(&NRF_CLOCK->EVENTS_XOSTARTED);
#endif

#ifdef CCM_ENCRYPTION_ENABLED
    if (enableEncryption) {
    #if defined NRF54_CCM_ENCRYPTION
        nrf54Rng.begin(); // The Ccm class enables CCM00 for each operation
    #else
        NRF_RNG->CONFIG = 1;
        NRF_RNG->TASKS_START = 1;
        NRF_CCM->ENABLE = 2;
    #endif
    }
#endif
}

/**********************************************************************************************************/

void nrf_to_nrf::powerDown()
{
#ifndef ARDUINO_NRF54L15
    NRF_RADIO->POWER = 0;
    NRF_CLOCK->TASKS_HFCLKSTOP = 1;
#else
    NRF_CLOCK->TASKS_XOSTOP = 1;
#endif

#ifdef CCM_ENCRYPTION_ENABLED
    if (enableEncryption) {
    #if defined NRF54_CCM_ENCRYPTION
        nrf54Rng.end();
    #else
        NRF_RNG->TASKS_STOP = 1;
        NRF_RNG->CONFIG = 0;
        NRF_CCM->ENABLE = 0;
    #endif
    }
#endif
}

/**********************************************************************************************************/
void nrf_to_nrf::setAddressWidth(uint8_t a_width)
{
    NRF_RADIO->PCNF1 &= ~(0xFF << RADIO_PCNF1_BALEN_Pos);
    NRF_RADIO->PCNF1 |= (a_width - 1) << RADIO_PCNF1_BALEN_Pos;
}

/**********************************************************************************************************/

void nrf_to_nrf::printDetails()
{
    uint8_t addressWidth = ((NRF_RADIO->PCNF1 >> 16) & 0xFF) + 1;

    Serial.println("================ Radio Configuration ================");
    Serial.print("STATUS\t\t= ");
    Serial.println(NRF_RADIO->STATE);

    // Serial.println(addrConv32(NRF_RADIO->PREFIX0);
    Serial.print("RX_ADDR_P0-1\t= 0x");
    uint32_t base = addrConv32(NRF_RADIO->BASE0);
    for (int i = addressWidth - 2; i > -1; i--) {
        Serial.print((base >> (i * 8)) & 0xFF, HEX);
    }
    uint32_t prefixes = addrConv32(NRF_RADIO->PREFIX0);
    uint8_t prefix = (prefixes >> 24) & 0xFF;
    Serial.print(prefix, HEX);
    Serial.print(" 0x");
    base = addrConv32(NRF_RADIO->BASE1);
    for (int i = addressWidth - 2; i > -1; i--) {
        Serial.print((base >> (i * 8)) & 0xFF, HEX);
    }
    prefix = (prefixes >> 16) & 0xFF;
    Serial.println(prefix, HEX);

    Serial.print("RX_ADDR_P2-7\t= 0x");
    prefix = (prefixes >> 8) & 0xFF;
    Serial.print(prefix, HEX);
    Serial.print(" 0x");
    prefix = (prefixes) & 0xFF;
    Serial.print(prefix, HEX);
    Serial.print(" 0x");
    prefixes = addrConv32(NRF_RADIO->PREFIX1);
    prefix = (prefixes >> 24) & 0xFF;
    Serial.print(prefix, HEX);
    Serial.print(" 0x");
    prefix = (prefixes >> 16) & 0xFF;
    Serial.print(prefix, HEX);
    Serial.print(" 0x");
    prefix = (prefixes >> 8) & 0xFF;
    Serial.print(prefix, HEX);
    Serial.print(" 0x");
    prefix = (prefixes) & 0xFF;
    Serial.println(prefix, HEX);

    uint8_t enAA = 0;
    for (int i = 0; i < 6; i++) {
        enAA |= acksPerPipe[i] << i;
    }
    Serial.print("EN_AA\t\t= 0x");
    Serial.println(enAA, HEX);
    Serial.print("EN_RXADDR\t= 0x");
    Serial.println(NRF_RADIO->RXADDRESSES, HEX);
    Serial.print("RF_CH\t\t= 0x");
    Serial.println(NRF_RADIO->FREQUENCY, HEX);
    Serial.println("DYNPD/FEATURE\t= 0x");
    Serial.print("Data Rate\t= ");
    Serial.println(NRF_RADIO->MODE ? "2 MBPS" : "1MBPS");
    Serial.println("Model\t\t= NRF52");
    Serial.print("CRC Length\t= ");
    uint8_t crcLen = getCRCLength();
    if (crcLen == NRF_CRC_16) {
        Serial.println("16 bits");
    }
    else if (crcLen == NRF_CRC_8) {
        Serial.println("8 bits");
    }
    else {
        Serial.println("Disabled");
    }
    Serial.print("PA Power\t= ");
    uint8_t paLevel = getPALevel();
    if (paLevel == NRF_PA_MAX) {
        Serial.println("PA_MAX");
    }
    else if (paLevel == NRF_PA_HIGH) {
        Serial.println("PA_HIGH");
    }
    else if (paLevel == NRF_PA_LOW) {
        Serial.println("PA_LOW");
    }
    else if (paLevel == NRF_PA_MIN) {
        Serial.println("PA_MIN");
    }
    else {
        Serial.println("?");
    }
    Serial.print("ARC\t\t= ");
    Serial.println(arcCounter);
}

/**********************************************************************************************************/

#if defined CCM_ENCRYPTION_ENABLED

    #if defined NRF54_CCM_ENCRYPTION

// The nRF54L15 CCM takes the key and nonce in registers and the data through EasyDMA job lists.
// The core's Ccm class handles that and builds the same Bluetooth LE nonce (packet counter,
// direction bit, IV) as the nRF52 CCM, so frames are compatible with nRF52 nodes and RF24CCM.
// The result goes to outBuffer[CCM_START_SIZE] and its length to outBuffer[1], as on the nRF52.

uint8_t nrf_to_nrf::encrypt(void* bufferIn, uint8_t size)
{
    if (!size || size > MAX_PACKET_SIZE) {
        return 0;
    }
    memset(outBuffer, 0, sizeof(outBuffer));

    uint8_t length = 0;
    if (!nrf54Ccm.encryptBlePacket(ccmData.key, ccmData.iv, ccmData.counter, ccmData.direction, 0, static_cast<const uint8_t*>(bufferIn), size,
                                   &outBuffer[CCM_START_SIZE], &length, xiao_nrf54l15::CcmBleDataRate::k2Mbit)) {
        return 0;
    }
    outBuffer[1] = length;
    return length;
}

/**********************************************************************************************************/

uint8_t nrf_to_nrf::decrypt(void* bufferIn, uint8_t size)
{
    if (!size || size > MAX_PACKET_SIZE) {
        return 0;
    }
    memset(outBuffer, 0, sizeof(outBuffer));

    // Decryption runs at the pace of the data rate, so use the fastest BLE rate
    uint8_t length = 0;
    bool macValid = false;
    if (!nrf54Ccm.decryptBlePacket(ccmData.key, ccmData.iv, ccmData.counter, ccmData.direction, 0, static_cast<const uint8_t*>(bufferIn), size,
                                   &outBuffer[CCM_START_SIZE], &length, &macValid, xiao_nrf54l15::CcmBleDataRate::k2Mbit)
        || !macValid) {
        return 0;
    }
    outBuffer[1] = length;
    return length;
}

/**********************************************************************************************************/

void nrf_to_nrf::setKey(uint8_t key[CCM_KEY_SIZE])
{
    nrf54Rng.begin();
    memcpy(ccmData.key, key, CCM_KEY_SIZE);
}

    /**********************************************************************************************************/

    #else

uint8_t nrf_to_nrf::encrypt(void* bufferIn, uint8_t size)
{
    NRF_CCM->MODE = 0 | 1 << 24 | 1 << 16;

    if (!size) {
        return 0;
    }
    if (size > MAX_PACKET_SIZE) {
        return 0;
    }

    inBuffer[0] = 0;
    inBuffer[1] = size;
    inBuffer[2] = 0;

    memcpy(&inBuffer[CCM_START_SIZE], bufferIn, size);
    memset(outBuffer, 0, sizeof(outBuffer));

    NRF_CCM->EVENTS_ENDKSGEN = 0;
    NRF_CCM->EVENTS_ENDCRYPT = 0;
    NRF_CCM->TASKS_KSGEN = 1;
    if (!waitForEvent(&NRF_CCM->EVENTS_ENDCRYPT))
        return 0;

    if (NRF_CCM->EVENTS_ERROR) {
        return 0;
    }
    return outBuffer[1];
}

/**********************************************************************************************************/

uint8_t nrf_to_nrf::decrypt(void* bufferIn, uint8_t size)
{
    NRF_CCM->MODE = 1 | 1 << 24 | 1 << 16;

    if (!size) {
        return 0;
    }
    if (size > MAX_PACKET_SIZE) {
        return 0;
    }

    memcpy(&inBuffer[CCM_START_SIZE], bufferIn, size);

    inBuffer[0] = 0;
    inBuffer[1] = size;
    inBuffer[2] = 0;

    memset(outBuffer, 0, sizeof(outBuffer));

    NRF_CCM->EVENTS_ENDKSGEN = 0;
    NRF_CCM->EVENTS_ENDCRYPT = 0;
    NRF_CCM->TASKS_KSGEN = 1;

    if (!waitForEvent(&NRF_CCM->EVENTS_ENDCRYPT))
        return 0;

    if (NRF_CCM->EVENTS_ERROR) {
        return 0;
    }

    if (NRF_CCM->MICSTATUS == (CCM_MICSTATUS_MICSTATUS_CheckFailed << CCM_MICSTATUS_MICSTATUS_Pos)) {
        return 0;
    }

    return outBuffer[1];
}

/**********************************************************************************************************/

void nrf_to_nrf::setKey(uint8_t key[CCM_KEY_SIZE])
{

    NRF_CCM->MODE = 1 << 24 | 1 << 16;
        #ifndef NRF52832_XXAA
    NRF_CCM->MAXPACKETSIZE = MAX_PACKET_SIZE > 251 ? 251 : MAX_PACKET_SIZE;
        #endif
    NRF_CCM->SHORTS = 1;
    NRF_CCM->ENABLE = 2;

    NRF_RNG->CONFIG = 1;
    NRF_RNG->TASKS_START = 1;

    memcpy(ccmData.key, key, CCM_KEY_SIZE);
}

    #endif // defined NRF54_CCM_ENCRYPTION

/**********************************************************************************************************/

void nrf_to_nrf::setCounter(uint64_t counter)
{

    ccmData.counter = counter;
    packetCounter = counter;
}
/**********************************************************************************************************/

void nrf_to_nrf::setIV(uint8_t IV[CCM_IV_SIZE])
{

    for (int i = 0; i < CCM_IV_SIZE; i++) {
        ccmData.iv[i] = IV[i];
    }
}

/**********************************************************************************************************/

bool nrf_to_nrf::generateIV(uint8_t iv[CCM_IV_SIZE])
{
    #if defined NRF54_CCM_ENCRYPTION
    return nrf54Rng.fill(iv, CCM_IV_SIZE);
    #else
    for (int i = 0; i < CCM_IV_SIZE; i++) {
        if (!waitForEvent(&NRF_RNG->EVENTS_VALRDY, 100)) {
            return false;
        }
        NRF_RNG->EVENTS_VALRDY = 0;
        iv[i] = NRF_RNG->VALUE;
    }
    return true;
    #endif
}

#endif // defined CCM_ENCRYPTION_ENABLED
