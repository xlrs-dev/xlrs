#pragma once

#include <stddef.h>
#include <stdint.h>

namespace rc_handset {
namespace elrs {

// Standard CRSF frame types used by the ELRS parameter/command protocol --
// none of this is XLRS-specific; any CRSF TX module that implements the
// Lua/parameter tree (which ExpressLRS does) understands these.
// See https://github.com/crsf-wg/crsf/wiki/Packet-Types.
constexpr uint8_t kFrameDevicePing = 0x28;
constexpr uint8_t kFrameDeviceInfo = 0x29;
constexpr uint8_t kFrameParameterSettingsEntry = 0x2B;
constexpr uint8_t kFrameParameterRead = 0x2C;
constexpr uint8_t kFrameParameterWrite = 0x2D;
constexpr uint8_t kFrameCommand = 0x32;

// CRSF "extended" frames (all of the above) carry an extra [destination]
// [origin] pair as the first two payload bytes, on top of the normal CRSF
// [address][length][type] envelope -- this is separate from the routing
// address in the envelope itself. Values match the private CRSF address
// constants this project already uses for the same two roles in
// src/protocol.cpp / src/rc_rp2350_crsf_main.cpp (kCrsfAddressCrsfTransmitter
// / kCrsfAddressRadioTransmitter) -- duplicated here rather than shared
// since those are file-local, not exposed via a header.
//
// NOTE: this byte layout follows the crsf-wg spec as documented, but has
// not been bench-verified against a real ELRS module from this codebase --
// see AGENTS.md on validating safety/protocol-sensitive changes. Confirm
// against a live module (or a USB-UART proxy session into the ExpressLRS
// Configurator/Lua) before trusting it in the field.
constexpr uint8_t kElrsModuleAddress = 0xEE;   // the ELRS CRSF TX module
constexpr uint8_t kElrsHandsetAddress = 0xEA;  // this handset ("radio transmitter")

enum class ElrsParamType : uint8_t {
    Uint8 = 0x00,
    Int8 = 0x01,
    Uint16 = 0x02,
    Int16 = 0x03,
    Float = 0x08,
    Select = 0x09,
    String = 0x0A,
    Folder = 0x0B,
    Info = 0x0C,
    Command = 0x0D,
};

// CRSF parameter COMMAND (type 0x0D) step values. Writing "Click" is how the
// handset remotely "presses" a command entry -- e.g. the module's own Bind
// button in its Lua/web config tree.
enum class ElrsCommandStep : uint8_t {
    Idle = 0,
    Click = 1,
    Executing = 2,
    AskConfirm = 3,
    Confirmed = 4,
    Cancel = 5,
    Query = 6,
};

// One parsed PARAMETER_SETTINGS_ENTRY. `label` and `value` point into the
// buffer owned by the parser instance that produced this entry -- valid
// only until the next byte is fed to that same parser.
struct ParsedParameterEntry {
    uint8_t fieldIndex = 0;
    uint8_t chunksRemaining = 0;
    uint8_t parentIndex = 0;
    ElrsParamType type = ElrsParamType::Info;
    bool hidden = false;
    const char* label = nullptr;
    const uint8_t* value = nullptr;
    size_t valueLen = 0;
};

// Encodes a PING/PARAMETER_READ/PARAMETER_WRITE/COMMAND frame addressed to
// an ELRS-style CRSF module. `body`/`bodyLen` is the frame-type-specific
// payload that follows the [destination][origin] pair (e.g. [fieldChunk]
// for a read, [fieldIndex][value...] for a write). Returns the encoded
// length, or 0 if `out` is too small.
size_t encodeElrsExtendedFrame(uint8_t frameType, const uint8_t* body, size_t bodyLen,
                               uint8_t* out, size_t outLen);

size_t encodeParameterReadFrame(uint8_t fieldChunk, uint8_t* out, size_t outLen);
size_t encodeParameterWriteStringFrame(uint8_t fieldIndex, const char* value, uint8_t* out, size_t outLen);
size_t encodeParameterWriteU8Frame(uint8_t fieldIndex, uint8_t value, uint8_t* out, size_t outLen);
size_t encodeDevicePingFrame(uint8_t* out, size_t outLen);

// Byte-at-a-time parser, one instance per independent stream. Feed one byte
// per call; returns true (and fills `out`) once a complete, CRC-valid
// PARAMETER_SETTINGS_ENTRY frame has been assembled. Resets automatically
// on a malformed frame so a corrupt byte can't wedge the parser.
class ParameterEntryParser {
public:
    bool feed(uint8_t byte, ParsedParameterEntry& out);

private:
    uint8_t buf_[96] = {};
    uint8_t pos_ = 0;
};

// True if `entry` looks like the module's binding-phrase field: a STRING
// parameter whose label contains "hrase" (matches "Binding Phrase", "Bind
// phrase", etc. regardless of capitalization on the first letter).
bool looksLikeBindingPhraseField(const ParsedParameterEntry& entry);

// True if `entry` looks like the module's "start bind" command: a COMMAND
// parameter whose label mentions binding but isn't the phrase field itself.
bool looksLikeBindCommandField(const ParsedParameterEntry& entry);

}  // namespace elrs
}  // namespace rc_handset
