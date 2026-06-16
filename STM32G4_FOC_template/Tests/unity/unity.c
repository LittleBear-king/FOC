/* Unity Test Framework — core implementation
 * Lightweight unit testing for C, designed for embedded toolchains.
 */

#include "unity.h"
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

/* ── internal state ─────────────────────────────────────────────── */

static unsigned int g_tests_run;
static unsigned int g_tests_failed;
static unsigned int g_checks;
static unsigned int g_failures;
static const char *g_current_test;
static const char *g_test_file;

/* ── runner ─────────────────────────────────────────────────────── */

void UnityBegin(const char *test_file)
{
    g_tests_run    = 0U;
    g_tests_failed = 0U;
    g_checks       = 0U;
    g_failures     = 0U;
    g_test_file    = test_file;
}

int UnityEnd(void)
{
    if (g_tests_failed != 0U)
    {
        printf("\nFAIL: %u/%u test(s), %u/%u check(s) failed\n",
               g_tests_failed, g_tests_run, g_failures, g_checks);
        return 1;
    }
    printf("\nPASS: %u test(s), %u checks\n", g_tests_run, g_checks);
    return 0;
}

void UnityTestRunner(const char *name, void (*test)(void), int line)
{
    (void)line;
    unsigned int checks_before = g_checks;
    unsigned int failures_before = g_failures;

    g_current_test = name;
    printf("  %s ... ", name);
    fflush(stdout);
    test();
    g_tests_run++;

    if (g_failures == failures_before)
    {
        printf("OK (%u checks)\n", g_checks - checks_before);
    }
    else
    {
        g_tests_failed++;
        printf("FAILED\n");
    }
}

/* ── helpers ────────────────────────────────────────────────────── */

static void UnityRecordFailure(int line, const char *msg)
{
    g_failures++;
    g_checks++;
    printf("\n    %s:%d: FAIL", g_test_file ? g_test_file : "??", line);
    if (msg != NULL)
    {
        printf(" — %s", msg);
    }
    printf("\n");
}

static void UnityRecordSuccess(void)
{
    g_checks++;
}

/* ── assertions ─────────────────────────────────────────────────── */

void UnityFail(int line, const char *msg)
{
    UnityRecordFailure(line, msg);
}

void UnityAssertTrue(int condition, int line, const char *msg)
{
    if (condition)
    {
        UnityRecordSuccess();
    }
    else
    {
        UnityRecordFailure(line,
            msg ? msg : "expected TRUE but was FALSE");
    }
}

void UnityAssertFalse(int condition, int line, const char *msg)
{
    if (!condition)
    {
        UnityRecordSuccess();
    }
    else
    {
        UnityRecordFailure(line,
            msg ? msg : "expected FALSE but was TRUE");
    }
}

void UnityAssertNull(const void *ptr, int line, const char *msg)
{
    if (ptr == NULL)
    {
        UnityRecordSuccess();
    }
    else
    {
        UnityRecordFailure(line,
            msg ? msg : "expected NULL pointer");
    }
}

void UnityAssertNotNull(const void *ptr, int line, const char *msg)
{
    if (ptr != NULL)
    {
        UnityRecordSuccess();
    }
    else
    {
        UnityRecordFailure(line,
            msg ? msg : "expected non-NULL pointer");
    }
}

void UnityAssertEqualInt(int expected, int actual, int line, const char *msg)
{
    if (expected == actual)
    {
        UnityRecordSuccess();
    }
    else
    {
        char buf[128];
        snprintf(buf, sizeof(buf),
            "%s expected %d but was %d",
            msg ? msg : "int mismatch", expected, actual);
        UnityRecordFailure(line, buf);
    }
}

void UnityAssertEqualUint(unsigned int expected, unsigned int actual,
                          int line, const char *msg)
{
    if (expected == actual)
    {
        UnityRecordSuccess();
    }
    else
    {
        char buf[128];
        snprintf(buf, sizeof(buf),
            "%s expected %u but was %u",
            msg ? msg : "uint mismatch", expected, actual);
        UnityRecordFailure(line, buf);
    }
}

void UnityAssertEqualFloat(float expected, float actual, int line,
                           const char *msg)
{
    /* exact float compare: use FLOAT_WITHIN for tolerance */
    if ((!isfinite(expected) && !isfinite(actual)) ||
        (expected == actual))
    {
        UnityRecordSuccess();
    }
    else
    {
        char buf[128];
        snprintf(buf, sizeof(buf),
            "%s expected %g but was %g",
            msg ? msg : "float mismatch",
            (double)expected, (double)actual);
        UnityRecordFailure(line, buf);
    }
}

void UnityAssertFloatWithin(float delta, float expected, float actual,
                            int line, const char *msg)
{
    float diff = (actual > expected) ? (actual - expected)
                                     : (expected - actual);
    if (isfinite(actual) && isfinite(expected) && (diff <= delta))
    {
        UnityRecordSuccess();
    }
    else
    {
        char buf[128];
        snprintf(buf, sizeof(buf),
            "%s expected %g +/- %g but was %g",
            msg ? msg : "float within",
            (double)expected, (double)delta, (double)actual);
        UnityRecordFailure(line, buf);
    }
}

void UnityAssertEqualString(const char *expected, const char *actual,
                            int line, const char *msg)
{
    if ((expected == NULL && actual == NULL) ||
        (expected != NULL && actual != NULL && strcmp(expected, actual) == 0))
    {
        UnityRecordSuccess();
    }
    else
    {
        char buf[256];
        snprintf(buf, sizeof(buf),
            "%s expected \"%s\" but was \"%s\"",
            msg ? msg : "string mismatch",
            expected ? expected : "(null)",
            actual ? actual : "(null)");
        UnityRecordFailure(line, buf);
    }
}

void UnityAssertEqualMemory(const void *expected, const void *actual,
                            size_t len, int line, const char *msg)
{
    if ((expected == NULL && actual == NULL) ||
        (expected != NULL && actual != NULL && len == 0U) ||
        (expected != NULL && actual != NULL &&
         memcmp(expected, actual, len) == 0))
    {
        UnityRecordSuccess();
    }
    else
    {
        UnityRecordFailure(line,
            msg ? msg : "memory mismatch");
    }
}
