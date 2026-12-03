#include "crazyradio/Crazyradio.hpp"


#include <sstream>
#include <algorithm>
#include <iostream>
#include <stdexcept>
#include <cstring>

#include <libusb-1.0/libusb.h>
namespace libradio::crazyradio {
namespace {
Crazyradio::Datarate toCrazyradioDatarate(uint8_t datarate)
{
    switch (datarate) {
        case 0: return Crazyradio::Datarate_250KPS;
        case 1: return Crazyradio::Datarate_1MPS;
        case 2: return Crazyradio::Datarate_2MPS;
        default:
            throw std::invalid_argument("Invalid link data rate: " + std::to_string(datarate));
    }
}
} // namespace

enum
{
    SET_RADIO_CHANNEL   = 0x01,
    SET_RADIO_ADDRESS   = 0x02,
    SET_DATA_RATE       = 0x03,
    SET_RADIO_POWER     = 0x04,
    SET_RADIO_ARD       = 0x05,
    SET_RADIO_ARC       = 0x06,
    ACK_ENABLE          = 0x10,
    SET_CONT_CARRIER    = 0x20,
    SCANN_CHANNELS      = 0x21,
    SET_INLINE_MODE     = 0x23,
    DS_START_STOP       = 0x23, // same request number in the old DynamicSwarms firmware
    LAUNCH_BOOTLOADER   = 0xFF,
};

Crazyradio::Crazyradio(bool logToFile, bool logToSocket, uint8_t channel,
    const std::filesystem::path & logRoot)
    : IRadio(logToFile, logToSocket, channel, logRoot, "USB")
    , USBDevice(0x1915, 0x7777)
    , m_radioLogger(logToFile, m_logger.directory(), channel)
{
    bool success = false;
    auto devices = enumerate();
    for (size_t deviceId = 0; deviceId < devices.size(); deviceId++) {
        if (tryOpenAndClaim(devices[deviceId].get())) {
            success = true;
            break;
        }
    }
    if (!success) {
        throw std::runtime_error("No available Crazyradio device found.");
    }
    
    auto applySettings = [this] {
        setContCarrier(false);
        setPower(Power_0DBM);
        setArc(1); // libcrtp handles retries, however most transmission errors are fixed by the first retry -> avoid to many backoffs
        setArdBytes(32);
    };
    applySettings();

    const auto version = this->version();
    if (version.first == 0x99) {
        throw std::runtime_error("Crazyradio PA is not supported.");
    }
    // Inline mode 2 with RSSI needs Crazyradio 2.0 firmware >= 5.3
    m_legacy = version.first < 5 || (version.first == 5 && version.second < 3);

    if (m_legacy && version.first < 5) {
        // Old DynamicSwarms firmware (crazyradio2-firmware, archive/pre-official-sync) accepts
        // request 0x23 as START_STOP and drops every packet until started. Official pre-5.0
        // firmware stalls on 0x23. Not probed on 5.x, where 0x23 is SET_INLINE_MODE.
        try {
            sendVendorSetup(DS_START_STOP, 1, 0, NULL, 0);
            m_dsLegacy = true;
            applySettings(); // START re-initialises the radio
        } catch (const std::runtime_error &) {}
    }

    if (m_dsLegacy) {
        std::cerr << "Crazyradio with old DynamicSwarms firmware (reports " << version.first << "."
                  << version.second << "): address-prefixed legacy mode (no RSSI, lower throughput)." << std::endl;
    } else if (m_legacy) {
        std::cerr << "Crazyradio firmware " << version.first << "." << version.second
                  << " < 5.3: legacy mode (no inline mode, no RSSI, lower throughput)." << std::endl;
    } else {
        setInlineMode(2);
        std::cerr << "Crazyradio USB initialized with RSSI Inline Mode 2 enabled." << std::endl;
    }
}

Crazyradio::~Crazyradio()
{   
    if (m_dsLegacy) {
        try { sendVendorSetup(DS_START_STOP, 0, 0, NULL, 0); } catch (const std::runtime_error &) {}
    }
    std::cerr << "Crazyradio USB stopped." << std::endl;
}



bool Crazyradio::sendCrtpPacket(
        const libcrtp::CrtpLinkIdentifier * link,
        const libcrtp::CrtpPacket * packet,
        libcrtp::CrtpPacket * responsePacket)
{   
    std::lock_guard<std::mutex> lock(m_stateMutex);

    if (packet->dataLength > sizeof(packet->data))
        throw std::runtime_error("CRTP payload exceeds 31 bytes");

    SafeLinkState * safeLink = nullptr;
    if (!link->isBroadcast) {
        auto& state = m_safeLinkStates[safeLinkKey(link)];
        if (!state.initialized) {
            state.enabled = enableSafeLink(link);
            state.initialized = true;
            state.up = 0;
            state.down = 0;
        }
        safeLink = &state;
    }

    uint8_t data[32];
    data[0] = packet->port << 4 | (packet->channel & 0x03);
    if (safeLink && safeLink->enabled) data[0] |= (safeLink->up << 3) | (safeLink->down << 2);
    memcpy(&data[1], &packet->data, packet->dataLength);

    InlineAck ack;
    sendPacketInline(
        data,
        1 + packet->dataLength, 
        toCrazyradioDatarate(link->datarate),
        link->channel,
        link->address,
        ! link->isBroadcast,
        ack
    );
    recordCommunication(link, packet, ack);

    if (ack.usb_reply_malformed || ack.invalid_settings) return false;
    if (link->isBroadcast) return true;
    if (!ack.ack) return false;

    if (safeLink && safeLink->enabled) 
        safeLink->up ^= 1;

    if (ack.data_length == 0)
    {
        memcpy(responsePacket, &libcrtp::nullPacket, sizeof(libcrtp::CrtpPacket));
        std::cerr << "Empty ACK data. Fabricated null packet." << std::endl;
        return true;
    }

    if (safeLink && safeLink->enabled) 
    {
        if (((ack.data[0] >> 2) & 0x01) == safeLink->down)
        {
            safeLink->down ^= 1;
            ack.data[0] &= 0xF3;
        } else {
            // If the down counter does not match, this is a reapeted ack and the payload needs to be dropped
            memcpy(responsePacket, &libcrtp::nullPacket, sizeof(libcrtp::CrtpPacket));
            std::cerr << "SafeLink: Down bit mismatch. Fabricated null packet." << std::endl;
            return true;
        }
    }

    ackToCrtpPacket(&ack, responsePacket);
    return true;
}

void Crazyradio::recordCommunication(
    const libcrtp::CrtpLinkIdentifier * link,
    const libcrtp::CrtpPacket * packet,
    const InlineAck & ack)
{
    const Transfer transfer{++m_transferIndex, std::chrono::system_clock::now()};
    libcrtp::CrtpPacket receivedPacket{};
    const bool acknowledged = ack.ack && !ack.usb_reply_malformed && !ack.invalid_settings;
    const bool responseValid = !link->isBroadcast && acknowledged && ack.data_length > 0;

    if (responseValid) ackToCrtpPacket(&ack, &receivedPacket);
    m_logger.log(link, packet, &receivedPacket, responseValid, transfer);
    m_radioLogger.log(transfer, ack, !link->isBroadcast);

    if (link->isBroadcast) return;

    const double delivery = acknowledged ? 1.0 / (ack.retry + 1.0) : 0.0;
    const std::optional<int> rssi = acknowledged && ack.rssi_valid ? std::optional<int>(ack.rssi_dbm) : std::nullopt;

    m_linkQualities[safeLinkKey(link)].addSample(delivery, rssi);
}

void Crazyradio::LinkQuality::addSample(
    double delivery,
    std::optional<int> rssi)
{
    // Replace the delivery sample. Unused slots contain zero.
    sum -= samples[next];
    samples[next] = delivery;
    sum += delivery;
    if (count < samples.size()) ++count;

    // Replace the RSSI sample, if present.
    if (rssiSamples[next]) {
        rssiSum -= *rssiSamples[next];
        --rssiCount;
    }

    rssiSamples[next] = rssi;
    if (rssi) {
        rssiSum += *rssi;
        ++rssiCount;
    }

    next = (next + 1) % samples.size();
}


Crazyradio::SafeLinkKey Crazyradio::safeLinkKey(
    const libcrtp::CrtpLinkIdentifier * link) const
{
    return {link->channel, link->address, link->datarate};
}

bool Crazyradio::enableSafeLink(
    const libcrtp::CrtpLinkIdentifier * link)
{
    const libcrtp::CrtpPacket requestPacket{libcrtp::LINK_LAYER, 0x0F, {0x05, 0x01}, 2, false, 0, false, {}};
    // Deliberately "wrong" channel, however logs show it
    // Do not mask channel with 0x03 here: negotiation must send FF 05 01.
    const uint8_t request[] = {
        static_cast<uint8_t>(requestPacket.port << 4 | requestPacket.channel),
        requestPacket.data[0], 
        requestPacket.data[1]};

    for (int attempt = 0; attempt < 10; ++attempt) {
        InlineAck ack;
        sendPacketInline(
            request,
            sizeof(request),
            toCrazyradioDatarate(link->datarate),
            link->channel,
            link->address,
            true,
            ack);
        recordCommunication(link, &requestPacket, ack);

        if (ack.ack && !ack.usb_reply_malformed && !ack.invalid_settings && ack.data_length == 3 &&
            ack.data[0] == 0xFF && ack.data[1] == 0x05 && ack.data[2] == 0x01) {
            return true;
        }
    }

    std::cerr << "SafeLink negotiation failed after 10 attempts for cf" 
              << std::to_string(link->address & 0xFF) + " on channel " + std::to_string(link->channel)
              << std::endl;
    return false;
}

void Crazyradio::resetLink(const libcrtp::CrtpLinkIdentifier * link)
{
    std::lock_guard<std::mutex> lock(m_stateMutex);
    std::cerr << "Link Reset for CF 0x" << std::hex << (int)(uint8_t)(link->address & 0xFF) << std::dec << std::endl;
    m_safeLinkStates.erase(safeLinkKey(link));
    m_linkQualities.erase(safeLinkKey(link));
}

double Crazyradio::getLinkQuality(const libcrtp::CrtpLinkIdentifier * link) const
{
    std::lock_guard<std::mutex> lock(m_stateMutex);
    if (link->isBroadcast) return 1.0;
    const auto quality = m_linkQualities.find(safeLinkKey(link));
    if (quality == m_linkQualities.end() || quality->second.count == 0) return 1.0;
    return quality->second.sum / quality->second.count;
}

std::optional<double> Crazyradio::getLinkRssi(const libcrtp::CrtpLinkIdentifier * link) const
{
    std::lock_guard<std::mutex> lock(m_stateMutex);
    if (link->isBroadcast) return std::nullopt;
    const auto quality = m_linkQualities.find(safeLinkKey(link));
    if (quality == m_linkQualities.end() || quality->second.rssiCount == 0) return std::nullopt;
    return static_cast<double>(quality->second.rssiSum) / quality->second.rssiCount;
}

void Crazyradio::sendPacketInline(
    const uint8_t* data,
    uint32_t length, 
    Datarate datarate,
    uint8_t channel,
    uint64_t address,
    bool ackEnabled,
    InlineAck& result
)
{
    if (length > 32) throw std::runtime_error("Radio payload exceeds 32 bytes");

    if (m_legacy) {
        // Only reconfigure what changed since the last packet.
        if (channel != m_legacyChannel) {
            sendVendorSetup(SET_RADIO_CHANNEL, channel, 0, NULL, 0);
            m_legacyChannel = channel;
        }
        if (datarate != m_legacyDatarate) {
            sendVendorSetup(SET_DATA_RATE, datarate, 0, NULL, 0);
            m_legacyDatarate = datarate;
        }
        // Old DynamicSwarms firmware takes the address in front of every packet and enables
        // ACK (and the USB reply) only for addresses starting with 0xE7.
        uint8_t prefixed[5 + 32];
        if (m_dsLegacy) {
            for (int i = 0; i < 5; i++) prefixed[i] = static_cast<uint8_t>(address >> (8 * (4 - i)));
            memcpy(&prefixed[5], data, length);
            data = prefixed;
            length += 5;
            ackEnabled = prefixed[0] == 0xE7;
        } else if (address != m_legacyAddress) {
            const uint8_t a[5] = {
                static_cast<uint8_t>(address >> 32), static_cast<uint8_t>(address >> 24),
                static_cast<uint8_t>(address >> 16), static_cast<uint8_t>(address >> 8),
                static_cast<uint8_t>(address)};
            sendVendorSetup(SET_RADIO_ADDRESS, 0, 0, a, sizeof(a));
            m_legacyAddress = address;
        }
        if (!m_dsLegacy && ackEnabled != m_legacyAck) {
            sendVendorSetup(ACK_ENABLE, ackEnabled, 0, NULL, 0);
            m_legacyAck = ackEnabled;
        }

        result = InlineAck{};
        if (!m_handle) throw std::runtime_error("No valid device handle!");
        int transferred = 0;
        int status = libusb_bulk_transfer(m_handle, (0x01 | LIBUSB_ENDPOINT_OUT),
            const_cast<uint8_t*>(data), length, &transferred, /*timeout*/ 100);
        if (status != LIBUSB_SUCCESS) throw std::runtime_error(libusb_error_name(status));

        // Like cflib's send_packet_no_ack: no-ack packets get no USB reply.
        if (!ackEnabled) return;

        // Legacy reply: status byte (bit0 ack, bit1 power detector, bits 4-7 retries), then payload.
        uint8_t reply[64]{};
        transferred = 0;
        status = libusb_bulk_transfer(m_handle, (0x81 | LIBUSB_ENDPOINT_IN),
            reply, sizeof(reply), &transferred, /*timeout*/ 100);
        if (status != LIBUSB_SUCCESS)
            throw std::runtime_error("USB readback failed: " + std::string(libusb_error_name(status)));

        result.received_length = transferred;
        result.usb_reply_malformed = transferred < 1 || transferred > 33;
        if (result.usb_reply_malformed) return;
        result.ack = reply[0] & 0x01;
        result.weak_signal = reply[0] & 0x02;
        result.retry = reply[0] >> 4;
        result.data_length = static_cast<uint8_t>(transferred - 1);
        std::copy_n(reply + 1, result.data_length, result.data);
        return;
    }

    uint8_t inlineData[40];
    inlineData[0] = 8 + length;
    inlineData[1] = datarate | (ackEnabled << 4);
    inlineData[2] = channel;
    inlineData[3] = (address >> 32) & 0xFF;
    inlineData[4] = (address >> 24) & 0xFF;
    inlineData[5] = (address >> 16) & 0xFF;
    inlineData[6] = (address >> 8) & 0xFF;
    inlineData[7] = (address >> 0) & 0xFF;
    memcpy(&inlineData[8], data, length);

    sendPacket(inlineData, 8 + length, result);
}

void Crazyradio::sendPacket(
    const uint8_t * data,
    uint32_t length,
    InlineAck& result
)
{
    result = InlineAck{};

    int status, transferred;

    if (!m_handle) throw std::runtime_error("No valid device handle!");

    status = libusb_bulk_transfer(
        m_handle, 
        (0x01 | LIBUSB_ENDPOINT_OUT),
        (uint8_t *)data,
        length, 
        &transferred,
        /*timeout*/ 100);

    if (status != LIBUSB_SUCCESS) throw std::runtime_error(libusb_error_name(status));

    if (length != (uint32_t)transferred) {
        std::stringstream sstr;
        sstr << "Did transfer " << transferred << " but " << length << " was requested!";
        throw std::runtime_error(sstr.str());
    }

    // Read result; in inline mode also ackDisabled packets will send a response.
    transferred = 0;
    uint8_t reply[64]{};
    status = libusb_bulk_transfer(
        m_handle,
        /* endpoint*/ (0x81 | LIBUSB_ENDPOINT_IN),
        reply,
        sizeof(reply),
        &transferred,
        /*timeout*/ 10);
        
    if (status != LIBUSB_SUCCESS) 
        throw std::runtime_error("USB readback failed: " + std::string(libusb_error_name(status)));
    result = decodeInlineAck(reply, static_cast<std::size_t>(transferred));
}

void Crazyradio::setPower(Power power)
{
    sendVendorSetup(SET_RADIO_POWER, power, 0, NULL, 0);
}

void Crazyradio::setArc(uint8_t arc)
{
    sendVendorSetup(SET_RADIO_ARC, arc, 0, NULL, 0);
}

void Crazyradio::setArdTime(uint16_t us)
{
    // Auto Retransmit Delay:
    // 0000 - Wait 250uS
    // 0001 - Wait 500uS
    // 0010 - Wait 750uS
    // ........
    // 1111 - Wait 4000uS

    // Round down, to value representing a multiple of 250uS
    int t = (us / 250) - 1;
    if (t < 0) {
        t = 0;
    }
    if (t > 0xF) {
        t = 0xF;
    }
    sendVendorSetup(SET_RADIO_ARD, t, 0, NULL, 0);
}

void Crazyradio::setArdBytes(uint8_t nbytes)
{
    sendVendorSetup(SET_RADIO_ARD, 0x80 | nbytes, 0, NULL, 0);
}

void Crazyradio::setContCarrier(bool active)
{
    sendVendorSetup(SET_CONT_CARRIER, active, 0, NULL, 0);
}

void Crazyradio::setInlineMode(uint8_t mode)
{
    sendVendorSetup(SET_INLINE_MODE, mode, 0, NULL, 0);
}

void Crazyradio::ackToCrtpPacket(const InlineAck * ack, libcrtp::CrtpPacket * packet)
{
    if (ack->usb_reply_malformed || ack->data_length == 0 || ack->data_length > 32)
        throw std::runtime_error("Invalid ACK payload length");

    packet->port = (libcrtp::CrtpPort)((ack->data[0] >> 4) & 0xF);
    packet->channel = ack->data[0] & 0b11;
    for (int i = 0; i < ack->data_length - 1; i++)
        packet->data[i] = ack->data[i + 1];
    packet->dataLength = ack->data_length - 1;
}




} // namepsace libcrazyradio
