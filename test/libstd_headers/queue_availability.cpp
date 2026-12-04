// No <deque>: queue has no default Container
// A global declaration of the same name is ambiguous after the using directive if std declares it
#include <queue>

struct priority_queue {};
struct deque {};

using namespace std;

priority_queue absent_priority_queue;
deque absent_deque;

