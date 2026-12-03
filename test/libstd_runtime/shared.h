#pragma once

#include <new>
#include <stdexcept>

struct Sample {
    long value;
};

Sample* makeSample(long value);       // second.cpp
int* makeArray(std::size_t count);    // second.cpp
const char* errorMessage();           // third.cpp
void releaseSample(Sample* sample);   // third.cpp
