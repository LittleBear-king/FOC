/* Unity Test Framework — public API
 * Lightweight unit testing for C, designed for embedded toolchains.
 * Based on ThrowTheSwitch Unity API (MIT license).
 * This is a minimal but complete implementation for this project.
 */
#ifndef UNITY_H
#define UNITY_H

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ── test runner ────────────────────────────────────────────────── */

void UnityBegin(const char *test_file);
int  UnityEnd(void);

/* register a test function by name; use via RUN_TEST macro */
void UnityTestRunner(const char *name, void (*test)(void), int line);

#define RUN_TEST(func) \
    UnityTestRunner(#func, func, __LINE__)

#define TEST_ASSERT_EQUAL_INT(expected, actual) \
    UnityAssertEqualInt((expected), (actual), __LINE__, NULL)

#define TEST_ASSERT_EQUAL_INT_MESSAGE(expected, actual, msg) \
    UnityAssertEqualInt((expected), (actual), __LINE__, (msg))

#define TEST_ASSERT_EQUAL_UINT(expected, actual) \
    UnityAssertEqualUint((expected), (actual), __LINE__, NULL)

#define TEST_ASSERT_EQUAL_UINT_MESSAGE(expected, actual, msg) \
    UnityAssertEqualUint((expected), (actual), __LINE__, (msg))

/* ── boolean ────────────────────────────────────────────────────── */

#define TEST_ASSERT_TRUE(condition) \
    UnityAssertTrue((condition), __LINE__, NULL)

#define TEST_ASSERT_TRUE_MESSAGE(condition, msg) \
    UnityAssertTrue((condition), __LINE__, (msg))

#define TEST_ASSERT_FALSE(condition) \
    UnityAssertFalse((condition), __LINE__, NULL)

#define TEST_ASSERT_FALSE_MESSAGE(condition, msg) \
    UnityAssertFalse((condition), __LINE__, (msg))

#define TEST_FAIL() \
    UnityFail(__LINE__, NULL)

#define TEST_FAIL_MESSAGE(msg) \
    UnityFail(__LINE__, (msg))

/* ── pointers ───────────────────────────────────────────────────── */

#define TEST_ASSERT_NULL(ptr) \
    UnityAssertNull((const void *)(ptr), __LINE__, NULL)

#define TEST_ASSERT_NULL_MESSAGE(ptr, msg) \
    UnityAssertNull((const void *)(ptr), __LINE__, (msg))

#define TEST_ASSERT_NOT_NULL(ptr) \
    UnityAssertNotNull((const void *)(ptr), __LINE__, NULL)

#define TEST_ASSERT_NOT_NULL_MESSAGE(ptr, msg) \
    UnityAssertNotNull((const void *)(ptr), __LINE__, (msg))

/* ── floats ─────────────────────────────────────────────────────── */

#define TEST_ASSERT_EQUAL_FLOAT(expected, actual) \
    UnityAssertEqualFloat((expected), (actual), __LINE__, NULL)

#define TEST_ASSERT_EQUAL_FLOAT_MESSAGE(expected, actual, msg) \
    UnityAssertEqualFloat((expected), (actual), __LINE__, (msg))

#define TEST_ASSERT_FLOAT_WITHIN(delta, expected, actual) \
    UnityAssertFloatWithin((delta), (expected), (actual), __LINE__, NULL)

#define TEST_ASSERT_FLOAT_WITHIN_MESSAGE(delta, expected, actual, msg) \
    UnityAssertFloatWithin((delta), (expected), (actual), __LINE__, (msg))

/* ── strings ────────────────────────────────────────────────────── */

#define TEST_ASSERT_EQUAL_STRING(expected, actual) \
    UnityAssertEqualString((expected), (actual), __LINE__, NULL)

#define TEST_ASSERT_EQUAL_STRING_MESSAGE(expected, actual, msg) \
    UnityAssertEqualString((expected), (actual), __LINE__, (msg))

/* ── memory ─────────────────────────────────────────────────────── */

#define TEST_ASSERT_EQUAL_MEMORY(expected, actual, len) \
    UnityAssertEqualMemory((expected), (actual), (len), __LINE__, NULL)

#define TEST_ASSERT_EQUAL_MEMORY_MESSAGE(expected, actual, len, msg) \
    UnityAssertEqualMemory((expected), (actual), (len), __LINE__, (msg))

/* ── implementation functions ───────────────────────────────────── */

void UnityFail(int line, const char *msg);

void UnityAssertTrue(int condition, int line, const char *msg);
void UnityAssertFalse(int condition, int line, const char *msg);
void UnityAssertNull(const void *ptr, int line, const char *msg);
void UnityAssertNotNull(const void *ptr, int line, const char *msg);

void UnityAssertEqualInt(int expected, int actual, int line, const char *msg);
void UnityAssertEqualUint(unsigned int expected, unsigned int actual, int line, const char *msg);

void UnityAssertEqualFloat(float expected, float actual, int line, const char *msg);
void UnityAssertFloatWithin(float delta, float expected, float actual, int line, const char *msg);

void UnityAssertEqualString(const char *expected, const char *actual, int line, const char *msg);
void UnityAssertEqualMemory(const void *expected, const void *actual, size_t len, int line, const char *msg);

#ifdef __cplusplus
}
#endif

#endif /* UNITY_H */
