#include <new>
#include <stdlib.h>

int* make(int value);  // allocates in the other unit

int* volatile pointer;

int main() {
    pointer = make(1);
    delete pointer;
    pointer = new (std::nothrow) int[4];
    delete[] pointer;
    void* volatile block = ::malloc(4);
    block = ::realloc(block, 8);
    ::free(block);
    return 0;
}
