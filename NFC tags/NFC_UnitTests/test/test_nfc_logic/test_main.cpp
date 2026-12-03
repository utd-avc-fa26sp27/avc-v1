// Requirement 1 (tag type names) and requirement 6 (no repeated events while a tag stays in range).
// Tests the shared logic both UnitNFC sketches use (../common/nfc_logic.h).

#include <unity.h>

#include "nfc_logic.h"

using m5::nfc::NFCForumTag;
using nfclogic::PresenceTracker;

void setUp() {}
void tearDown() {}

// ---------------------------------------------------------------------------
// Requirement 1: NFC Forum type names
// ---------------------------------------------------------------------------

void test_required_tag_types_are_named()
{
    TEST_ASSERT_EQUAL_STRING("Type 2", nfclogic::forumTypeName(NFCForumTag::Type2));
    TEST_ASSERT_EQUAL_STRING("Type 4", nfclogic::forumTypeName(NFCForumTag::Type4));
    TEST_ASSERT_EQUAL_STRING("Type 5", nfclogic::forumTypeName(NFCForumTag::Type5));
}

void test_other_tag_types_are_named()
{
    TEST_ASSERT_EQUAL_STRING("Type 1", nfclogic::forumTypeName(NFCForumTag::Type1));
    TEST_ASSERT_EQUAL_STRING("Type 3", nfclogic::forumTypeName(NFCForumTag::Type3));
    TEST_ASSERT_EQUAL_STRING("Unknown", nfclogic::forumTypeName(NFCForumTag::None));
}

// ---------------------------------------------------------------------------
// Requirement 6: PresenceTracker (decides when a reported tag has really left)
// ---------------------------------------------------------------------------

// Tag held still for a long time: never reported as removed -> never re-reported
void test_tag_held_in_range_never_triggers()
{
    PresenceTracker p(3);
    for (int i = 0; i < 10000; ++i) TEST_ASSERT_FALSE(p.update(true));
}

// Removal is reported after exactly 3 consecutive misses, and only once
void test_removed_after_three_misses()
{
    PresenceTracker p(3);
    TEST_ASSERT_FALSE(p.update(false));
    TEST_ASSERT_FALSE(p.update(false));
    TEST_ASSERT_TRUE(p.update(false));
    TEST_ASSERT_EQUAL(0, p.misses());
}

// Brief dropouts (vibration) shorter than the limit never count as removal
void test_brief_dropouts_are_ignored()
{
    PresenceTracker p(3);
    const bool pattern[] = {true, false, true, false, false, true, false, true, true, false, false, true};
    for (bool seen : pattern) TEST_ASSERT_FALSE(p.update(seen));
}

// After a removal, the next tag gets a fresh count
void test_tracker_rearms_for_next_tag()
{
    PresenceTracker p(3);
    p.update(false);
    p.update(false);
    TEST_ASSERT_TRUE(p.update(false));
    // new tag arrives
    TEST_ASSERT_FALSE(p.update(true));
    TEST_ASSERT_FALSE(p.update(false));
    TEST_ASSERT_FALSE(p.update(false));
    TEST_ASSERT_TRUE(p.update(false));
}

void test_reset_clears_partial_misses()
{
    PresenceTracker p(3);
    p.update(false);
    p.update(false);
    p.reset();
    TEST_ASSERT_FALSE(p.update(false));
    TEST_ASSERT_FALSE(p.update(false));
    TEST_ASSERT_TRUE(p.update(false));
}

void test_limit_below_one_is_clamped()
{
    PresenceTracker p(0);
    TEST_ASSERT_TRUE(p.update(false));  // treated as "remove after 1 miss", never stuck
}

// ---------------------------------------------------------------------------
// End-to-end model of the sketch loop: count how many times a tag gets reported
// ---------------------------------------------------------------------------

// Mirrors the sketches: report once when a tag is detected, then only run presence checks
// until the tracker says it left. `in_field[i]` = whether the tag answers at check i.
static int countReports(const bool* in_field, int n)
{
    PresenceTracker p(3);
    bool has_tag = false;
    int reports = 0;
    for (int i = 0; i < n; ++i) {
        if (!has_tag) {
            if (in_field[i]) {  // detect()
                has_tag = true;
                p.reset();
                ++reports;      // readNdef() + print, once
            }
        } else if (p.update(in_field[i])) {
            has_tag = false;    // "Tag removed"
        }
    }
    return reports;
}

void test_one_report_while_tag_stays_with_dropouts()
{
    // Tag arrives, stays ~2 s with a few short dropouts, then leaves
    const bool field[] = {false, true, true, false, true, true, false, false, true, true, true, false,
                          true,  true, true, true,  true, false, false, false, false, false};
    TEST_ASSERT_EQUAL(1, countReports(field, sizeof(field)));
}

void test_tag_removed_and_returned_is_reported_again()
{
    const bool field[] = {true, true, true, false, false, false, false, true, true, true};
    TEST_ASSERT_EQUAL(2, countReports(field, sizeof(field)));
}

int main(int, char**)
{
    UNITY_BEGIN();
    RUN_TEST(test_required_tag_types_are_named);
    RUN_TEST(test_other_tag_types_are_named);
    RUN_TEST(test_tag_held_in_range_never_triggers);
    RUN_TEST(test_removed_after_three_misses);
    RUN_TEST(test_brief_dropouts_are_ignored);
    RUN_TEST(test_tracker_rearms_for_next_tag);
    RUN_TEST(test_reset_clears_partial_misses);
    RUN_TEST(test_limit_below_one_is_clamped);
    RUN_TEST(test_one_report_while_tag_stays_with_dropouts);
    RUN_TEST(test_tag_removed_and_returned_is_reported_again);
    return UNITY_END();
}
