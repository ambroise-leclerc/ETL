// Minimal profile: avr-libc and libgcc services, no C++ ABI library
#include <new>

volatile long input;
volatile long result;
int* volatile pointer;

int main() {
    result = input / (input + 3);  // libgcc division
    pointer = new int(1);          // avr-libc heap
    delete pointer;
    return 0;
}
