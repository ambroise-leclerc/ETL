// Full profile: what needs the C++ ABI with exceptions and RTTI
#include <exception>
#include <new>
#include <stdexcept>

volatile int input;
volatile int result;

struct Shape {
    virtual ~Shape() = default;
    virtual int sides() const = 0;  // pure virtual handling
};
struct Triangle : Shape {
    int sides() const override { return 3; }
};

struct Initialized {
    int value;
    Initialized() : value(input) {}
};

static int guarded() {
    static const Initialized once;  // static local initialization guard
    return once.value;
}

int main() {
    Shape* volatile shape = new Triangle;
    Triangle* const triangle = dynamic_cast<Triangle*>(static_cast<Shape*>(shape));  // RTTI
    result = triangle != nullptr ? triangle->sides() : guarded();
    delete shape;
    try {
        if (input != 0) {
            throw std::out_of_range("probe");  // exception allocation and throw
        }
        int* volatile many = new int[8];  // may throw std::bad_alloc
        delete[] many;
    } catch (const std::exception& error) {
        result = error.what()[0];
    }
    return result;
}
