#include "shared.h"

const char* errorMessage() {
    static const std::out_of_range error("third");
    return error.what();
}
void releaseSample(Sample* sample) { delete sample; }
