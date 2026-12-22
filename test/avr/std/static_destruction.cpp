/// @brief exit destroys the static objects and calls the atexit functions in the reverse order of the end of their
/// construction and of their registration ([support.start.term]), also for the registrations made during the dynamic
/// initialization and for the static objects of block scope
#include "report.h"

#include <stdlib.h>

namespace {

char trace[8];
uint8_t length;

void note(char event) {
    if (length < sizeof(trace))
        trace[length++] = event;
}

bool traced(const char *expected) {
    uint8_t i = 0;
    for (; expected[i] != '\0'; ++i)
        if (i >= length || trace[i] != expected[i])
            return false;
    return i == length;
}

// Registered first: runs last, after every destructor
void finish() {
    etl_harness::check(traced("DmCBAaF"), __LINE__);
    report_and_stop();
}

struct Tracer {
    char event;
    explicit Tracer(char e) : event(e) {}
    ~Tracer() { note(event); }
};

// Registers during its construction: the function runs after the destructor of the object, which is registered when
// the construction ends, and after those of the objects constructed later
struct Registering : Tracer {
    Registering(char e, void (*function)()) : Tracer(e) { etl_harness::check(atexit(function) == 0, __LINE__); }
};

Registering first('F', finish);
Registering second('A', [] { note('a'); });
Tracer third('B');

} // namespace

int main() {
    static const Tracer inMain('C');
    etl_harness::check(atexit([] { note('m'); }) == 0, __LINE__);
    static const Tracer last('D');
    exit(0);
}
