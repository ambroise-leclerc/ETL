// A global declaration of the same name is ambiguous after the using directive if std declares it
#include <string>

struct stoi {};
struct stol {};
struct stoul {};
struct stoll {};
struct stoull {};
struct stof {};
struct stod {};
struct stold {};
struct to_string {};
struct to_wstring {};
struct getline {};
namespace pmr {}

using namespace std;

stoi absent_stoi;
stol absent_stol;
stoul absent_stoul;
stoll absent_stoll;
stoull absent_stoull;
stof absent_stof;
stod absent_stod;
stold absent_stold;
to_string absent_to_string;
to_wstring absent_to_wstring;
getline absent_getline;
namespace probe = pmr;
