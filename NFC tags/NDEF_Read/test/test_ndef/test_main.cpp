// Unit tests for the NDEF Text record decoder (ndef_parse.h).
//
// Requirement: The drone shall read the NDEF message and decode the
// Text record (UTF-8).
//
// Runs on your computer, no ESP32 or tag needed:
//   pio test -e native

#include <unity.h>

#include <stdint.h>
#include <string.h>
#include <string>

// ---------------------------------------------------------------------
// Minimal stand-ins for the Arduino String and Serial used by the parser
// ---------------------------------------------------------------------

class String : public std::string {
public:
  String() {}
  String(const char *s) : std::string(s) {}
  String &operator+=(char c) {
    push_back(c);
    return *this;
  }
};

struct FakeSerial {
  void print(const char *) {}
  void println(const char * = "") {}
  void write(const uint8_t *, size_t) {}
} Serial;

#include "../../ndef_parse.h"

// ---------------------------------------------------------------------
// Helpers to build tag memory the way it is laid out on an NTAG215
// ---------------------------------------------------------------------

static uint8_t memory[NTAG215_MEMORY_SIZE];
static uint8_t records[NTAG215_MEMORY_SIZE];

// Append one short Text record. header: 0xD1 = only record,
// 0x91 = first of several, 0x51 = last of several.
static uint16_t addTextRecord(uint16_t pos, uint8_t header,
                              const char *lang, const char *text) {
  uint8_t langLen = strlen(lang);
  uint8_t textLen = strlen(text);

  records[pos++] = header;
  records[pos++] = 1;                       // type length
  records[pos++] = 1 + langLen + textLen;   // payload length
  records[pos++] = 'T';                     // Text record type
  records[pos++] = langLen;                 // status: UTF-8 + lang length
  memcpy(records + pos, lang, langLen);
  pos += langLen;
  memcpy(records + pos, text, textLen);
  pos += textLen;

  return pos;
}

// Wrap the records in an NDEF TLV (0x03, length ... 0xFE) in tag memory.
static void writeTLV(uint16_t recordsLength, uint8_t leadingNulls = 0) {
  memset(memory, 0, sizeof(memory));

  uint16_t pos = leadingNulls;   // Null TLVs are 0x00 bytes

  memory[pos++] = 0x03;
  memory[pos++] = recordsLength;
  memcpy(memory + pos, records, recordsLength);
  pos += recordsLength;
  memory[pos++] = 0xFE;
}

// Run the full decode: tag memory -> NDEF message -> text.
static bool decode(String &text) {
  uint8_t ndef[NTAG215_MEMORY_SIZE];
  uint16_t ndefLength = 0;

  if (!extractNDEF(memory, ndef, ndefLength)) {
    return false;
  }

  return parseNDEF(ndef, ndefLength, text);
}

void setUp() {
  memset(records, 0, sizeof(records));
}

void tearDown() {}

// ---------------------------------------------------------------------
// Decoding Text records
// ---------------------------------------------------------------------

void test_decodes_single_text_record() {
  writeTLV(addTextRecord(0, 0xD1, "en", "HELLO DRONE"));

  String text;
  TEST_ASSERT_TRUE(decode(text));
  TEST_ASSERT_EQUAL_STRING("HELLO DRONE", text.c_str());
}

void test_keeps_multibyte_utf8_intact() {
  // "café ✈" in UTF-8
  const char *utf8 = "caf\xC3\xA9 \xE2\x9C\x88";
  writeTLV(addTextRecord(0, 0xD1, "en", utf8));

  String text;
  TEST_ASSERT_TRUE(decode(text));
  TEST_ASSERT_EQUAL_STRING(utf8, text.c_str());
}

void test_skips_longer_language_code() {
  writeTLV(addTextRecord(0, 0xD1, "en-US", "WAYPOINT 3"));

  String text;
  TEST_ASSERT_TRUE(decode(text));
  TEST_ASSERT_EQUAL_STRING("WAYPOINT 3", text.c_str());
}

void test_decodes_empty_text() {
  writeTLV(addTextRecord(0, 0xD1, "en", ""));

  String text = "unchanged";
  TEST_ASSERT_TRUE(decode(text));
  TEST_ASSERT_EQUAL_STRING("", text.c_str());
}

void test_decodes_longest_short_record() {
  // TLV short length limit: record (4 + 1 + 2 + text) <= 254
  char longText[248];
  memset(longText, 'A', 247);
  longText[247] = '\0';
  writeTLV(addTextRecord(0, 0xD1, "en", longText));

  String text;
  TEST_ASSERT_TRUE(decode(text));
  TEST_ASSERT_EQUAL_STRING(longText, text.c_str());
}

void test_finds_text_after_another_record() {
  // URI record ("U") first, then the Text record
  uint16_t pos = 0;
  const uint8_t uri[] = {0x91, 0x01, 0x04, 'U', 0x04, 'a', '.', 'b'};
  memcpy(records, uri, sizeof(uri));
  pos += sizeof(uri);
  pos = addTextRecord(pos, 0x51, "en", "AFTER URI");
  writeTLV(pos);

  String text;
  TEST_ASSERT_TRUE(decode(text));
  TEST_ASSERT_EQUAL_STRING("AFTER URI", text.c_str());
}

// ---------------------------------------------------------------------
// Finding the NDEF message in tag memory (TLV)
// ---------------------------------------------------------------------

void test_skips_leading_null_tlvs() {
  writeTLV(addTextRecord(0, 0xD1, "en", "A"), 3);

  String text;
  TEST_ASSERT_TRUE(decode(text));
  TEST_ASSERT_EQUAL_STRING("A", text.c_str());
}

void test_skips_other_tlv_before_ndef() {
  uint16_t length = addTextRecord(0, 0xD1, "en", "B");
  memset(memory, 0, sizeof(memory));

  // Lock Control TLV (0x01, length 3) before the NDEF TLV
  const uint8_t lockTLV[] = {0x01, 0x03, 0xA0, 0x0C, 0x34};
  memcpy(memory, lockTLV, sizeof(lockTLV));
  uint16_t pos = sizeof(lockTLV);
  memory[pos++] = 0x03;
  memory[pos++] = length;
  memcpy(memory + pos, records, length);
  memory[pos + length] = 0xFE;

  String text;
  TEST_ASSERT_TRUE(decode(text));
  TEST_ASSERT_EQUAL_STRING("B", text.c_str());
}

void test_blank_tag_has_no_ndef() {
  memset(memory, 0, sizeof(memory));
  memory[0] = 0xFE;   // Terminator only

  uint8_t ndef[NTAG215_MEMORY_SIZE];
  uint16_t ndefLength = 0;
  TEST_ASSERT_FALSE(extractNDEF(memory, ndef, ndefLength));
}

void test_empty_ndef_tlv_rejected() {
  memset(memory, 0, sizeof(memory));
  memory[0] = 0x03;
  memory[1] = 0x00;   // NDEF TLV with length 0
  memory[2] = 0xFE;

  uint8_t ndef[NTAG215_MEMORY_SIZE];
  uint16_t ndefLength = 0;
  TEST_ASSERT_FALSE(extractNDEF(memory, ndef, ndefLength));
}

void test_tlv_length_past_memory_rejected() {
  memset(memory, 0, sizeof(memory));
  memory[0] = 0x03;
  memory[1] = 0xFF;   // 3-byte length format
  memory[2] = 0x02;   // 0x0258 = 600 bytes, more than the tag holds
  memory[3] = 0x58;

  uint8_t ndef[NTAG215_MEMORY_SIZE];
  uint16_t ndefLength = 0;
  TEST_ASSERT_FALSE(extractNDEF(memory, ndef, ndefLength));
}

// ---------------------------------------------------------------------
// Records that must not be decoded as UTF-8 text
// ---------------------------------------------------------------------

void test_utf16_text_not_decoded() {
  uint16_t length = addTextRecord(0, 0xD1, "en", "AB");
  records[4] |= 0x80;   // status byte: UTF-16 flag
  writeTLV(length);

  String text;
  TEST_ASSERT_FALSE(decode(text));
}

void test_non_text_record_not_decoded() {
  const uint8_t uri[] = {0xD1, 0x01, 0x04, 'U', 0x04, 'a', '.', 'b'};
  memcpy(records, uri, sizeof(uri));
  writeTLV(sizeof(uri));

  String text;
  TEST_ASSERT_FALSE(decode(text));
}

void test_truncated_payload_rejected() {
  uint16_t length = addTextRecord(0, 0xD1, "en", "HELLO");
  records[2] = 200;   // claims a payload longer than the message
  writeTLV(length);

  String text;
  TEST_ASSERT_FALSE(decode(text));
}

void test_message_too_short_for_header() {
  uint8_t ndef[] = {0xD1};   // header byte only, no type length

  String text;
  TEST_ASSERT_FALSE(parseNDEF(ndef, sizeof(ndef), text));
}

int main() {
  UNITY_BEGIN();

  RUN_TEST(test_decodes_single_text_record);
  RUN_TEST(test_keeps_multibyte_utf8_intact);
  RUN_TEST(test_skips_longer_language_code);
  RUN_TEST(test_decodes_empty_text);
  RUN_TEST(test_decodes_longest_short_record);
  RUN_TEST(test_finds_text_after_another_record);

  RUN_TEST(test_skips_leading_null_tlvs);
  RUN_TEST(test_skips_other_tlv_before_ndef);
  RUN_TEST(test_blank_tag_has_no_ndef);
  RUN_TEST(test_empty_ndef_tlv_rejected);
  RUN_TEST(test_tlv_length_past_memory_rejected);

  RUN_TEST(test_utf16_text_not_decoded);
  RUN_TEST(test_non_text_record_not_decoded);
  RUN_TEST(test_truncated_payload_rejected);
  RUN_TEST(test_message_too_short_for_header);

  return UNITY_END();
}
