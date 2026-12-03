// Hardware-independent NFC logic shared by the UnitNFC sketches.
// Kept free of Arduino/I2C code so it can be unit tested on a PC (see NFC_UnitTests/).

#pragma once

#include <cstdio>
#include <cstring>
#include <string>

#include <nfc/nfc.hpp>               // m5::nfc::NFCForumTag
#include <nfc/ndef/ndef_record.hpp>  // m5::nfc::ndef::Record, TNF

namespace nfclogic {

// Requirement 1: human-readable NFC Forum tag type ("Type 2", "Type 4", "Type 5", ...)
inline const char* forumTypeName(m5::nfc::NFCForumTag t)
{
    using m5::nfc::NFCForumTag;
    switch (t) {
        case NFCForumTag::Type1: return "Type 1";
        case NFCForumTag::Type2: return "Type 2";
        case NFCForumTag::Type3: return "Type 3";
        case NFCForumTag::Type4: return "Type 4";
        case NFCForumTag::Type5: return "Type 5";
        default:                 return "Unknown";
    }
}

// Requirement 6: decide when a tag that was already reported has really left the field.
// Call update() once per presence check. It returns true exactly once, when the tag has been
// missed `remove_after` times in a row; a single successful check resets the count, so brief
// dropouts (vibration, movement) never cause the same tag to be reported again.
class PresenceTracker {
public:
    explicit PresenceTracker(int remove_after = 3) : _limit(remove_after < 1 ? 1 : remove_after) {}

    bool update(bool seen)
    {
        if (seen) {
            _misses = 0;
            return false;
        }
        if (++_misses >= _limit) {
            _misses = 0;
            return true;  // tag removed
        }
        return false;
    }
    void reset() { _misses = 0; }
    int misses() const { return _misses; }

private:
    int _limit;
    int _misses = 0;
};

// Requirement 2: the text printed for one NDEF record (after the "[n] " prefix).
// Text records are decoded by the library (status byte + language code stripped, UTF-8 kept).
inline std::string describeRecord(const m5::nfc::ndef::Record& r)
{
    using m5::nfc::ndef::TNF;
    if (r.tnf() == TNF::Wellknown) {
        const std::string s = r.payloadAsString();
        if (std::strcmp(r.type(), "T") == 0) return "TEXT: " + s;
        if (std::strcmp(r.type(), "U") == 0) return "URL:  " + s;
        return std::string("Type ") + r.type() + ": " + s;
    }
    char buf[96];
    std::snprintf(buf, sizeof(buf), "Other record: TNF=%u type=%s size=%u", (unsigned)r.tnf(), r.type(),
                  (unsigned)r.payloadSize());
    return buf;
}

}  // namespace nfclogic
