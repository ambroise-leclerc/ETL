#include <new>

int* make(int value);  // allocates in the other unit

int* volatile pointer;

int main() {
    pointer = make(1);
    delete pointer;
    pointer = new (std::nothrow) int[4];
    delete[] pointer;
    return 0;
}
