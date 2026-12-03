// Requirement 2 (decode Text record, UTF-8) and requirement 5 (bad tags must not crash).
//
// Each test feeds raw tag memory - an NDEF TLV exactly as the reader gets it from a
// Type 2 / Type 5 tag - into the same M5Unit-NFC decoder the sketches use, then checks
// the line the sketch would print (nfclogic::describeRecord).

#include <unity.h>

#include <cstdint>
#include <string>
#include <vector>

#include <nfc/ndef/ndef_tlv.hpp>
#include "nfc_logic.h"

using namespace m5::nfc::ndef;

void setUp() {}
void tearDown() {}

// Decode a buffer; returns the number of bytes consumed (0 = rejected)
static uint32_t decode(TLV& msg, const std::vector<uint8_t>& raw)
{
    return msg.decode(raw.data(), static_cast<uint32_t>(raw.size()));
}

// ---------------------------------------------------------------------------
// Valid tags
// ---------------------------------------------------------------------------

// The real NTAG215 from the phone test: one Text record, lang "en", "Hello Drone!" (19-byte record)
void test_hello_drone_text_record()
{
    const std::vector<uint8_t> raw = {
        0x03, 0x13,                    // NDEF Message TLV, length 19
        0xD1, 0x01, 0x0F, 0x54,        // MB|ME|SR, TNF=Well-known, type len 1, payload 15, type 'T'
        0x02, 'e', 'n',                // status: UTF-8, lang length 2, "en"
        'H', 'e', 'l', 'l', 'o', ' ', 'D', 'r', 'o', 'n', 'e', '!',
        0xFE,                          // Terminator TLV
    };
    TLV msg;
    TEST_ASSERT_EQUAL_UINT32(21, decode(msg, raw));
    TEST_ASSERT_TRUE(msg.isMessageTLV());
    TEST_ASSERT_EQUAL(1, msg.records().size());
    TEST_ASSERT_EQUAL_STRING("T", msg.records()[0].type());
    TEST_ASSERT_EQUAL_STRING("TEXT: Hello Drone!", nfclogic::describeRecord(msg.records()[0]).c_str());
}

// UTF-8 multi-byte characters must come through unchanged: "Café ✓"
void test_utf8_multibyte_text()
{
    const std::vector<uint8_t> raw = {
        0x03, 0x10,
        0xD1, 0x01, 0x0C, 0x54,
        0x02, 'e', 'n',
        'C', 'a', 'f', 0xC3, 0xA9, ' ', 0xE2, 0x9C, 0x93,  // "Café ✓" in UTF-8
        0xFE,
    };
    TLV msg;
    TEST_ASSERT_NOT_EQUAL(0, decode(msg, raw));
    TEST_ASSERT_EQUAL(1, msg.records().size());
    TEST_ASSERT_EQUAL_STRING("TEXT: Caf\xC3\xA9 \xE2\x9C\x93", nfclogic::describeRecord(msg.records()[0]).c_str());
}

// A longer language code ("en-US") must be skipped, not printed as part of the text
void test_language_code_is_stripped()
{
    const std::vector<uint8_t> raw = {
        0x03, 0x0D,
        0xD1, 0x01, 0x09, 0x54,
        0x05, 'e', 'n', '-', 'U', 'S',
        'G', 'o', '!',
        0xFE,
    };
    TLV msg;
    TEST_ASSERT_NOT_EQUAL(0, decode(msg, raw));
    TEST_ASSERT_EQUAL_STRING("TEXT: Go!", nfclogic::describeRecord(msg.records()[0]).c_str());
}

// URI record with the "https://" abbreviation byte (0x04)
void test_url_record()
{
    const std::vector<uint8_t> raw = {
        0x03, 0x10,
        0xD1, 0x01, 0x0C, 0x55,        // type 'U'
        0x04,                          // "https://"
        'e', 'x', 'a', 'm', 'p', 'l', 'e', '.', 'c', 'o', 'm',
        0xFE,
    };
    TLV msg;
    TEST_ASSERT_NOT_EQUAL(0, decode(msg, raw));
    TEST_ASSERT_EQUAL_STRING("URL:  https://example.com", nfclogic::describeRecord(msg.records()[0]).c_str());
}

// Two records in one message: both are returned, in order
void test_multiple_records()
{
    const std::vector<uint8_t> raw = {
        0x03, 0x16,
        0x91, 0x01, 0x05, 0x54, 0x02, 'e', 'n', 'H', 'i',             // MB, Text "Hi"
        0x51, 0x01, 0x0C, 0x55, 0x04,                                 // ME, URI
        'e', 'x', 'a', 'm', 'p', 'l', 'e', '.', 'c', 'o', 'm',
        0xFE,
    };
    TLV msg;
    TEST_ASSERT_NOT_EQUAL(0, decode(msg, raw));
    TEST_ASSERT_EQUAL(2, msg.records().size());
    TEST_ASSERT_EQUAL_STRING("TEXT: Hi", nfclogic::describeRecord(msg.records()[0]).c_str());
    TEST_ASSERT_EQUAL_STRING("URL:  https://example.com", nfclogic::describeRecord(msg.records()[1]).c_str());
}

// A record that isn't Well-known (here a MIME "text/plain" record) is described, not decoded
void test_non_wellknown_record()
{
    const std::vector<uint8_t> raw = {
        0x03, 0x10,
        0xD2, 0x0A, 0x03,              // MB|ME|SR, TNF=2 (MIME), type len 10, payload 3
        't', 'e', 'x', 't', '/', 'p', 'l', 'a', 'i', 'n',
        'a', 'b', 'c',
        0xFE,
    };
    TLV msg;
    TEST_ASSERT_NOT_EQUAL(0, decode(msg, raw));
    TEST_ASSERT_EQUAL_STRING("Other record: TNF=2 type=text/plain size=3",
                             nfclogic::describeRecord(msg.records()[0]).c_str());
}

// A formatted tag with an empty NDEF message: no records, no crash
void test_empty_message()
{
    const std::vector<uint8_t> raw = {0x03, 0x00, 0xFE};
    TLV msg;
    decode(msg, raw);
    TEST_ASSERT_EQUAL(0, msg.records().size());
}

// ---------------------------------------------------------------------------
// Invalid / corrupted tags (requirement 5): rejected cleanly, never crash
// ---------------------------------------------------------------------------

// Tag pulled away mid-read: the length says 19 bytes but only 8 arrived
void test_truncated_message_is_rejected()
{
    const std::vector<uint8_t> raw = {0x03, 0x13, 0xD1, 0x01, 0x0F, 0x54, 0x02, 'e'};
    TLV msg;
    TEST_ASSERT_EQUAL_UINT32(0, decode(msg, raw));
}

// Record header claims a payload larger than the message
void test_record_length_overflow_is_rejected()
{
    const std::vector<uint8_t> raw = {
        0x03, 0x08,
        0xD1, 0x01, 0xF0, 0x54,        // payload length 240, but only 4 bytes follow
        0x02, 'e', 'n', 'X',
        0xFE,
    };
    TLV msg;
    TEST_ASSERT_EQUAL_UINT32(0, decode(msg, raw));
}

// Not an NDEF TLV at all (unknown tag byte)
void test_unknown_tlv_is_rejected()
{
    const std::vector<uint8_t> raw = {0x04, 0x00};
    TLV msg;
    TEST_ASSERT_EQUAL_UINT32(0, decode(msg, raw));
}

// Text record whose language length (0x3F = 63) is longer than the whole payload
void test_bad_language_length_gives_empty_text()
{
    const std::vector<uint8_t> raw = {
        0x03, 0x07,
        0xD1, 0x01, 0x03, 0x54,
        0x3F, 'e', 'n',
        0xFE,
    };
    TLV msg;
    TEST_ASSERT_NOT_EQUAL(0, decode(msg, raw));
    TEST_ASSERT_EQUAL_STRING("TEXT: ", nfclogic::describeRecord(msg.records()[0]).c_str());
}

// Erased / never-written tag memory
void test_blank_memory_has_no_message()
{
    const std::vector<uint8_t> zeros(64, 0x00);
    TLV msg;
    decode(msg, zeros);
    TEST_ASSERT_FALSE(msg.isMessageTLV() && !msg.records().empty());
}

// 5000 random buffers: whatever a damaged tag returns, decoding and printing must not crash
void test_random_garbage_never_crashes()
{
    uint32_t seed = 12345;
    auto next = [&seed]() { seed = seed * 1103515245u + 12345u; return static_cast<uint8_t>(seed >> 16); };

    for (int i = 0; i < 5000; ++i) {
        std::vector<uint8_t> raw(next() % 64);
        for (auto& b : raw) b = next();
        if (!raw.empty() && (i % 2)) raw[0] = 0x03;  // half of them look like an NDEF TLV
        TLV msg;
        if (decode(msg, raw) && msg.isMessageTLV()) {
            for (auto&& r : msg.records()) (void)nfclogic::describeRecord(r);
        }
    }
    TEST_PASS();
}

int main(int, char**)
{
    UNITY_BEGIN();
    RUN_TEST(test_hello_drone_text_record);
    RUN_TEST(test_utf8_multibyte_text);
    RUN_TEST(test_language_code_is_stripped);
    RUN_TEST(test_url_record);
    RUN_TEST(test_multiple_records);
    RUN_TEST(test_non_wellknown_record);
    RUN_TEST(test_empty_message);
    RUN_TEST(test_truncated_message_is_rejected);
    RUN_TEST(test_record_length_overflow_is_rejected);
    RUN_TEST(test_unknown_tlv_is_rejected);
    RUN_TEST(test_bad_language_length_gives_empty_text);
    RUN_TEST(test_blank_memory_has_no_message);
    RUN_TEST(test_random_garbage_never_crashes);
    return UNITY_END();
}
