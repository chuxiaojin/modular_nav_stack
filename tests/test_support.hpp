#pragma once

#include <cmath>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <sstream>
#include <stdexcept>

namespace test_support {

[[noreturn]] inline void fail(const char* file, int line, const char* expression)
{
    std::ostringstream message;
    message << file << ':' << line << ": " << expression;
    throw std::runtime_error(message.str());
}

inline void check(bool condition, const char* file, int line, const char* expression)
{
    if (!condition) {
        fail(file, line, expression);
    }
}

inline void checkNear(double actual, double expected, double tolerance,
                      const char* file, int line, const char* expression)
{
    if (!(std::abs(actual - expected) <= tolerance)) {
        std::ostringstream message;
        message << expression << " (actual " << actual << ", expected " << expected
                << ", tolerance " << tolerance << ')';
        fail(file, line, message.str().c_str());
    }
}

template <typename Function>
int run(Function function)
{
    try {
        function();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}

}  // namespace test_support

#define CHECK(...) \
    ::test_support::check(static_cast<bool>((__VA_ARGS__)), __FILE__, __LINE__, #__VA_ARGS__)

#define CHECK_NEAR(actual, expected, tolerance) \
    ::test_support::checkNear((actual), (expected), (tolerance), __FILE__, __LINE__, \
                              #actual " near " #expected)
