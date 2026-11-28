// Minimal zero-dependency test harness (mirrors sfwa/airlink and sfwa/airside).
#pragma once

#include <cmath>
#include <cstdio>

namespace airspeed::test {

inline int failures = 0;
inline int checks = 0;

inline void fail(const char* file, int line, const char* expr)
{
    std::fprintf(stderr, "FAIL %s:%d: %s\n", file, line, expr);
    failures++;
}

}  // namespace airspeed::test

#define CHECK(expr)                                                     \
    do {                                                                \
        ::airspeed::test::checks++;                                     \
        if (!(expr)) ::airspeed::test::fail(__FILE__, __LINE__, #expr); \
    } while (0)

#define CHECK_NEAR(a, b, tol)                                                                           \
    do {                                                                                                \
        ::airspeed::test::checks++;                                                                     \
        const double _a = static_cast<double>(a);                                                       \
        const double _b = static_cast<double>(b);                                                       \
        if (!(std::fabs(_a - _b) <= (tol))) {                                                           \
            std::fprintf(stderr, "FAIL %s:%d: |%g - %g| > %g\n", __FILE__, __LINE__, _a, _b, (double)(tol)); \
            ::airspeed::test::failures++;                                                               \
        }                                                                                               \
    } while (0)

#define TEST_MAIN(body)                                                                             \
    int main()                                                                                      \
    {                                                                                               \
        body;                                                                                       \
        std::printf("%s: %d checks, %d failures\n", __FILE__, ::airspeed::test::checks,             \
                    ::airspeed::test::failures);                                                    \
        return ::airspeed::test::failures == 0 ? 0 : 1;                                             \
    }
