#include "rc_handset/elrs/ElrsParameterProtocol.h"

#include "lora_link/protocol.h"

#include <string.h>

namespace rc_handset {
namespace elrs {

using lora_link::crsfCrc8;

namespace {

bool parseSettingsEntryPayload(const uint8_t* buf, uint8_t len, ParsedParameterEntry& out) {
    // buf layout: [address][length][type][dest][origin][fieldIndex]
    //             [chunksRemaining][parent][type|hidden][name\0][value...][crc]
    if (buf[2] != kFrameParameterSettingsEntry) return false;
    if (crsfCrc8(&buf[2], len - 1) != buf[len + 1]) return false;

    const uint8_t payloadLen = static_cast<uint8_t>(len - 2); // drop type + crc
    const uint8_t* payload = &buf[3];
    if (payloadLen < 7) return false; // dest+origin+fieldIdx+chunksRem+parent+type+min 1-byte name

    out.fieldIndex = payload[2];
    out.chunksRemaining = payload[3];
    out.parentIndex = payload[4];
    const uint8_t typeByte = payload[5];
    out.hidden = (typeByte & 0x80) != 0;
    out.type = static_cast<ElrsParamType>(typeByte & 0x7Fu);

    const uint8_t* nameStart = &payload[6];
    size_t nameLen = 0;
    while (static_cast<size_t>(6 + nameLen) < payloadLen && nameStart[nameLen] != '\0') {
        ++nameLen;
    }
    if (static_cast<size_t>(6 + nameLen) >= payloadLen) {
        return false; // no terminator inside this chunk -- truncated/malformed
    }
    out.label = reinterpret_cast<const char*>(nameStart);

    const size_t valueOffset = 6 + nameLen + 1;
    if (valueOffset <= payloadLen) {
        out.value = &payload[valueOffset];
        out.valueLen = payloadLen - valueOffset;
    } else {
        out.value = nullptr;
        out.valueLen = 0;
    }
    return true;
}

bool labelContains(const char* label, const char* needle) {
    if (!label || !needle) return false;
    return strstr(label, needle) != nullptr;
}

}  // namespace

size_t encodeElrsExtendedFrame(uint8_t frameType, const uint8_t* body, size_t bodyLen,
                               uint8_t* out, size_t outLen) {
    const size_t payloadLen = 2 + bodyLen; // [destination][origin] + body
    const size_t frameLen = payloadLen + 4; // address + length + type + payload + crc
    if (!out || payloadLen > 60 || outLen < frameLen) return 0;

    out[0] = kElrsModuleAddress;
    out[1] = static_cast<uint8_t>(payloadLen + 2); // type + payload + crc
    out[2] = frameType;
    out[3] = kElrsModuleAddress;
    out[4] = kElrsHandsetAddress;
    if (bodyLen) memcpy(&out[5], body, bodyLen);
    out[5 + bodyLen] = crsfCrc8(&out[2], out[1] - 1);
    return frameLen;
}

size_t encodeParameterReadFrame(uint8_t fieldChunk, uint8_t* out, size_t outLen) {
    const uint8_t body[2] = {fieldChunk, 0}; // [field_index][chunk_index]
    return encodeElrsExtendedFrame(kFrameParameterRead, body, sizeof(body), out, outLen);
}

size_t encodeParameterWriteStringFrame(uint8_t fieldIndex, const char* value, uint8_t* out, size_t outLen) {
    if (!value) return 0;
    size_t valueLen = 0;
    while (value[valueLen] != '\0' && valueLen < 56) ++valueLen;

    uint8_t body[58];
    body[0] = fieldIndex;
    memcpy(&body[1], value, valueLen);
    body[1 + valueLen] = '\0';
    return encodeElrsExtendedFrame(kFrameParameterWrite, body, valueLen + 2, out, outLen);
}

size_t encodeParameterWriteU8Frame(uint8_t fieldIndex, uint8_t value, uint8_t* out, size_t outLen) {
    const uint8_t body[2] = {fieldIndex, value};
    return encodeElrsExtendedFrame(kFrameParameterWrite, body, sizeof(body), out, outLen);
}

size_t encodeDevicePingFrame(uint8_t* out, size_t outLen) {
    return encodeElrsExtendedFrame(kFrameDevicePing, nullptr, 0, out, outLen);
}

bool ParameterEntryParser::feed(uint8_t byte, ParsedParameterEntry& out) {
    if (pos_ == 0 && byte != kElrsHandsetAddress && byte != kElrsModuleAddress) {
        return false;
    }
    buf_[pos_++] = byte;
    if (pos_ == 2 && (buf_[1] < 7 || buf_[1] > 62)) {
        pos_ = 0;
        return false;
    }
    if (pos_ >= 2 && pos_ == static_cast<uint8_t>(buf_[1] + 2)) {
        const uint8_t len = buf_[1];
        const bool parsed = parseSettingsEntryPayload(buf_, len, out);
        pos_ = 0;
        return parsed;
    }
    if (pos_ >= sizeof(buf_)) pos_ = 0;
    return false;
}

bool looksLikeBindingPhraseField(const ParsedParameterEntry& entry) {
    return entry.type == ElrsParamType::String && labelContains(entry.label, "hrase");
}

bool looksLikeBindCommandField(const ParsedParameterEntry& entry) {
    return entry.type == ElrsParamType::Command &&
           labelContains(entry.label, "ind") &&
           !labelContains(entry.label, "hrase");
}

}  // namespace elrs
}  // namespace rc_handset
