#include "shared.h"

Sample* makeSample(long value) { return new Sample{value}; }
int* makeArray(std::size_t count) { return new int[count]; }
